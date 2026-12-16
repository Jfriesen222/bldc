// Optional rolling-start experiment. The controller sees means and RMS of
// undriven phase voltages. Open-circuit flux and its angle derivative are
// from the plant. No current, encoder, mechanical data or poles are passed
// to hfi_sat_motion.
#include "controller.h"
#include <math.h>
#include <stdlib.h>

static vec_t linkage(plant_t *p, double theta) {
	initialize(p, theta, 0.);
	double c = cos(theta), s = sin(theta);
	return (vec_t){c * p->x.d - s * p->x.q, s * p->x.d + c * p->x.q};
}

hfi_launch_t coast(controller_t *d, const plant_t *plant, bool stress) {
	plant_t p = *plant;
	double dt = d->cfg.dt;
	int n = (int)round(.004 / dt);
	double w = plant->x.speed;
	double angle = plant->x.theta - 2 * n * w * dt;
	vec_t a = linkage(&p, angle);
	double full = fmax(3.3 * 41.2 / 2.2, 1.18 * p.inv.bus);
	double step = full / 4095.;
	double offset[3], gain[3];
	uint32_t seed = p.rng ^ 0xc3c3c3c3u;
	bool ideal = p.inv.adc_step == 0.;
	for (int j = 0; j < 3; j++) {
		offset[j] = (stress ? 2. : .5) * step * random_signed(&seed);
		gain[j] = 1. + (stress ? .02 : .005) * random_signed(&seed);
	}
	// Before the bridge is active the divider network and diode leakage
	// set a common mode. Approximate the lowest terminal at the lower
	// rail, allow a small negative clamp, then quantize each terminal.
	double signal[2][3] = {{0}};
	double power = 0;
	for (int k = 0; k < 2 * n; k++) {
		angle += dt * w;
		vec_t b = linkage(&p, angle);
		double v[3];
		phase_currents((vec_t){(b.x - a.x) / dt, (b.y - a.y) / dt}, v);
		a = b;
		double minimum = fmin(v[0], fmin(v[1], v[2]));
		double maximum = fmax(v[0], fmax(v[1], v[2]));
		if (maximum - minimum > .95 * p.inv.bus) {
			return HFI_WAIT;
		}
		double drop = fmin(stress ? .38 : .18, -minimum);
		for (int j = 0; j < 3; j++) {
			double noise = random_signed(&seed) * (stress ? 2.5 : 1.0) * step;
			double sample = (v[j] - minimum - drop) * gain[j] + offset[j] + noise;
			double code = nearbyint(fmax(0., fmin(sample / step, 4095.)));
			v[j] = ideal ? v[j] : code * step;
			signal[k / n][j] += v[j] / n;
		}
		double alpha = (2 * v[0] - v[1] - v[2]) / 3.;
		double beta = (v[1] - v[2]) / sqrt(3.);
		power += alpha * alpha + beta * beta;
	}
	hfi_vec_t mean[2];
	for (int k = 0; k < 2; k++) {
		const double *v = signal[k];
		mean[k] = (hfi_vec_t){(2 * v[0] - v[1] - v[2]) / 3., (v[1] - v[2]) / sqrt(3.)};
	}
	hfi_motion_t est;
	hfi_launch_t mode = hfi_sat_motion(&d->cfg, mean[0], mean[1], sqrt(power / (2 * n)), n * dt, &est);
	if (mode != HFI_USE_EMF) {
		return mode;
	}
	float bus = d->motor.m_motor_state.v_bus;
	if (fabsf(est.vq) > .42f * bus) {
		return HFI_WAIT;
	}
	d->motor.m_pll_phase = d->motor.m_phase_before_speed_est = est.angle;
	d->motor.m_pll_speed = d->motor.m_speed_est_fast = est.speed;
	d->motor.m_motor_state.vq_int = est.vq;
	d->conf.foc_cc_decoupling = FOC_CC_DECOUPLING_CROSS;
	// Capture only. Leave modulation for ripple, regulation and the
	// measured uncertainty in Lq before allowing a torque request.
	float ceiling = d->cfg.low_side ? fminf(.9f, .96f - 960.f / d->motor.p_svm_top) : .95f;
	float reserve = fminf(.5f * d->cfg.run, .12f * bus * ONE_BY_SQRT3);
	float range = (ceiling * bus * ONE_BY_SQRT3 - reserve) * .79f;
	float emf = fabsf(est.vq);
	float cross = fabsf(est.speed) * d->cfg.lq + d->cfg.resistance;
	d->available = .9f * sqrtf(fmaxf(0.f, range * range - emf * emf)) / cross;
	d->motor.m_hfi.angle = d->motor.m_phase_now_observer = est.angle;
	d->motor.m_hfi.est_done_cnt = d->conf.foc_hfi_start_samples;
	d->motor.m_hfi.double_integrator = -est.speed;
	hfi_sat_seed(&d->sat, &d->cfg, d->sat.cal, est.angle, est.speed, false);
	if (!hfi_sat_active(&d->sat)) {
		return HFI_WAIT;
	}
	d->resolved = d->sat.status == HFI_TRACKING;
	// Preload the first compare values with the estimate too. A zero
	// vector for a whole period would brake a spinning machine.
	float v = 1.5f * est.vq / bus;
	foc_svm(-sinf(est.angle) * v, cosf(est.angle) * v, &d->motor, &d->write.a, &d->write.b, &d->write.c);
	d->applied = d->write;
	return mode;
}
