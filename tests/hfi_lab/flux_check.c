// SPDX-License-Identifier: GPL-3.0-or-later
// Independent co-energy differences for the production flux observer.
#include "foc_math.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static mc_configuration conf;
static motor_all_state_t motor;
static bool deep_saturation;

static double energy(double a, double b, double angle) {
	const foc_flux_state_t *f = &motor.m_flux;
	double d = a * cos(angle) + b * sin(angle);
	double q = b * cos(angle) - a * sin(angle);
	if (deep_saturation) {
		// Reference the energy itself (independent of the ISR's analytic
		// derivatives and shared reciprocals). Differentiating also checks
		// cross-saturation when the current lies on either side of Id = 0.
		double pm = conf.foc_motor_flux_linkage;
		double path = (1. - f->cross * d) * f->lq - f->leak;
		double u = .5 * f->ld * d / pm;
		double bias = path + .5 * f->knee * f->coupling * d * d * (1. + u * u);
		return pm * d + .5 * (f->ld * d * d + f->leak * q * q) +
				(hypot(bias, sqrt(f->knee) * path * q) - bias) / f->knee;
	}
	double t = 1. / sqrt(1. + f->knee * q * q);
	return conf.foc_motor_flux_linkage * d +
			.5 * ((f->ld - f->coupling * (1. - t)) * d * d + f->leak * q * q) +
			((1. - f->cross * d) * f->lq - f->leak) * q * q * t / (1. + t);
}

static double flux(double a, double b, double angle, int axis) {
	double h = .0001 * conf.foc_motor_flux_linkage / motor.m_flux.lq;
	double x = axis ? 0. : h, y = axis ? h : 0.;
	return (energy(a + x, b + y, angle) - energy(a - x, b - y, angle)) / (2. * h);
}

static void check(float a, float b) {
	double pm = conf.foc_motor_flux_linkage;
	double p[2], g[2];
	for (int k = 0; k < 2; k++) {
		p[k] = flux(a, b, 0., k);
		// Differentiate at fixed stationary current, including axis motion.
		double da = .0001;
		g[k] = (flux(a, b, da, k) - flux(a, b, -da, k)) / (2. * da);
	}

	float dt = 1.f / motor.p_fs;
	float gain = motor.m_flux.gain * dt;
	for (int k = 0; k < 2; k++) {
		// Offset each component in turn. Cancel the half-interval
		// resistive drop so only the specified flux residual remains.
		double h = .03 * pm;
		double target = h * g[k] / (g[0] * g[0] + g[1] * g[1] + .09 * pm * pm);
		observer_state state = {.x1 = p[0] + (k ? 0. : h) + .5 * dt * conf.foc_motor_r * a,
				.x2 = p[1] + (k ? h : 0.) + .5 * dt * conf.foc_motor_r * b, .lambda_est = pm};
		float phase = 0.f;
		motor.m_flux.tracking = true;
		motor.m_flux.angle = motor.m_flux.speed = 0.f;
		foc_flux_update(&motor, &state, &phase, a, b, dt);
		assert(fabs(motor.m_flux.psi_d - p[0]) < .00001 * pm);
		assert(fabs(motor.m_flux.psi_q - p[1]) < .00001 * pm);
		// The current controller uses the local slope, which can be
		// much smaller than the ratio of total q flux to q current.
		double step = .0002 * pm / motor.m_flux.lq;
		double slope = (flux(a, b + step, 0., 1) - flux(a, b - step, 0., 1)) / (2. * step);
		if (deep_saturation) {
			assert(slope > 0.);
		}
		assert(fabs(motor.m_flux.lqq - fmax(slope, motor.m_flux.leak)) < .00005 * motor.m_flux.lq);
		assert(fabs(phase / gain - target) < .00002);
	}
}

// At the first sample after coasting the bridge is off. There is no
// previous PWM voltage, even if the modulation fields still contain one.
static void pickup(mc_foc_control_sample_mode mode, float speed) {
	conf.foc_control_sample_mode = mode;
	motor.m_pwm_mode = FOC_PWM_DISABLED;
	motor.m_speed_est_fast = speed;
	float pm = conf.foc_motor_flux_linkage;
	float dt = 1.f / motor.p_fs;
	float turn = .5f * dt * speed;
#if PHASE
	if (mode == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
		turn *= 2.f;
	}
#endif
	observer_state previous = {0};
	for (int k = 0; k < 2; k++) {
		motor.m_flux.tracking = false;
		motor.m_motor_state.mod_alpha_raw = k * .37f;
		motor.m_motor_state.mod_beta_raw = k * -.52f;
		observer_state state = {0};
		float phase = -speed * dt;
		foc_flux_update(&motor, &state, &phase, 0.f, 0.f, dt);
		assert(fabs(state.x1 - pm * cos(turn)) < .0002 * pm);
		assert(fabs(state.x2 - pm * sin(turn)) < .002 * pm);
		if (k) {
			assert(state.x1 == previous.x1 && state.x2 == previous.x2);
		}
		previous = state;
	}

	// The voltage is applied half a PWM period after the ADC sample.
	// Measure its phase lead independently of the pickup calculation.
	motor.m_motor_state.mod_alpha_raw = 1.f;
	motor.m_motor_state.mod_beta_raw = 0.f;
	motor.m_flux.speed = speed;
	motor.p_dt = dt;
	foc_flux_advance(&motor);
	float lead = speed * dt * (mode == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL ? .75f :
			PHASE && mode == FOC_CONTROL_SAMPLE_MODE_V0_V7 ? 1.5f : 1.f);
	assert(fabs(motor.m_motor_state.mod_alpha_raw - cos(lead)) < .00001);
	assert(fabs(motor.m_motor_state.mod_beta_raw - sin(lead)) < .00001);
}

static void sensor_handover(void) {
	motor_state_t *st = &motor.m_motor_state;
	conf.foc_control_sample_mode = FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL;
	const mc_foc_sensor_mode modes[] = {
		FOC_SENSOR_MODE_HALL, FOC_SENSOR_MODE_HFI_START, FOC_SENSOR_MODE_SENSORLESS
	};
	for (unsigned k = 0; k < sizeof(modes) / sizeof(modes[0]); k++) {
		conf.foc_sensor_mode = FOC_SENSOR_MODE_ENCODER;
		motor.m_using_encoder = true;
		motor.m_flux.tracking = true;
		foc_flux_configure(&motor);
		assert(!foc_flux_controls_angle(&motor));
		conf.foc_sensor_mode = modes[k];
		foc_flux_configure(&motor);
		assert(foc_flux_controls_angle(&motor));
		motor.m_using_hall = modes[k] == FOC_SENSOR_MODE_HALL;
		assert(foc_flux_controls_angle(&motor) == !motor.m_using_hall);
	}

	st->phase = .7f;
	for (int sign = -1; sign <= 1; sign += 2) {
		motor.m_speed_est_fast = sign * 300.f;
		motor.m_flux.speed = sign * 400.f;
		for (int source = 0; source < 4; source++) {
			motor.m_using_hall = source == 1;
			motor.m_using_encoder = source == 2;
			motor.m_phase_override = source == 3;
			st->mod_alpha_raw = sign * .11f * source;
			st->mod_beta_raw = -.23f + .06f * source;
			float phase = foc_flux_interpolate(&motor, motor.p_dt);
			assert(motor.m_flux.first_alpha == st->mod_alpha_raw);
			assert(motor.m_flux.first_beta == st->mod_beta_raw);
			float omega = source ? .5f * motor.m_speed_est_fast : 1.25f * motor.m_flux.speed;
			assert(fabsf(phase - (st->phase + omega * motor.p_dt)) < 1.e-6f);
		}
	}
	motor.m_phase_override = false;
}

// Start on the open-circuit flux circle at arbitrary rotor positions.
// The old product of denominators underflowed near the minimum PM flux.
static void small_flux(void) {
	static const int count = 4096;
	const float pm = 1.1e-6f;
	conf.foc_motor_flux_linkage = pm;
	motor.p_flux_linkage_inv = 1.f / pm;
	motor.p_ld = 1.e-6f;
	motor.p_lq = 1.5e-6f;
	motor.m_motor_state.mod_alpha_raw = 0.f;
	motor.m_motor_state.mod_beta_raw = 0.f;
	motor.m_pwm_mode = FOC_PWM_DISABLED;
	motor.m_speed_est_fast = 0.f;
	foc_flux_configure(&motor);
	assert(motor.m_flux.lq > 0.f);
	double drift = 0.;
	for (int i = 0; i < count; i++) {
		float phase = i * (2.f * (float)M_PI / count);
		motor.m_flux.tracking = false;
		observer_state state = {0};
		foc_flux_update(&motor, &state, &phase, 0.f, 0.f, 1.f / motor.p_fs);
		double x = state.x1 / pm, y = state.x2 / pm;
		assert(isfinite(phase) && isfinite(motor.m_flux.r_bias));
		assert(fabs(x * sin(phase) - y * cos(phase)) < .00011);
		assert(fabs(x * x + y * y - 1.) < .00033);
		drift += x * x + y * y - 1.;
	}
	assert(fabs(drift / count) < .000001);
}

int main(void) {
	motor.m_conf = &conf;
	motor.p_fs = 20000.f;
	motor.m_motor_state.v_bus = 48.f;
	conf.foc_f_zv = 40000.f;
	conf.foc_motor_r = .012f;
	conf.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	conf.foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR;
	const float cases[][5] = {
		// PM flux, Ld, Lq, Lq correction (%), saturation
		{.003f, 10.e-6f, 11.e-6f, 0, 0},
		{.003f, 10.e-6f, 11.e-6f, 96, .10f},
		{.012f, 28.e-6f, 39.e-6f, 108, .17f},
		{.026f, .0001f, .0005f, 158, .10f},
		{.083f, .004f, .007f, 114, .34f},
		{.075f, 70.e-6f, 258.e-6f, 101, .16f},
		{.11f, 214.e-6f, 983.e-6f, 95, .244f}
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(*cases); i++) {
		const float *c = cases[i];
		conf.foc_motor_flux_linkage = c[0];
		conf.foc_observer_gain = 1.e3f / (c[0] * c[0]);
		motor.p_flux_linkage_inv = 1.f / c[0];
		motor.p_ld = c[1];
		motor.p_lq = c[2];
		conf.foc_flux_lq = c[3];
		conf.foc_sat_comp = c[4];
		foc_flux_configure(&motor);
		assert(fabs(motor.m_flux.ld - c[1] * (c[3] && c[3] < 100.f ? c[3] * .01f : 1.f)) < 1.e-6f * c[1]);
		deep_saturation = i >= 5;
		float step = .25f * c[0] / motor.m_flux.lq;
		for (int d = deep_saturation ? -20 : -4; d <= 2; d++) {
			for (int q = -12; q <= 12; q++) check(d * step, q * step);
		}
	}
	for (int sign = -1; sign <= 1; sign += 2) {
		pickup(FOC_CONTROL_SAMPLE_MODE_V0, sign * 4000.f);
		pickup(FOC_CONTROL_SAMPLE_MODE_V0_V7, sign * 4000.f);
		pickup(FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL, sign * 4000.f);
	}
	sensor_handover();
	small_flux();
	puts("Flux gradient, angle sensitivity, pickup and low flux checks passed");
}
