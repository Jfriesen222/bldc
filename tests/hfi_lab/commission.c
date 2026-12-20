// Host adapter for the free-shaft test. The commissioning C file receives
// the current controller, no rotor state. Truth is used solely in diagnostics
// and to flag an invalid numerical simulation.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cases.h"
#include "hfi_calibration.h"

typedef struct {
	controller_t d;
	plant_t p;
	setup_t s;
	pwm_t command;
	double bus, dt, peak, travel, speed;
	bool stress, trace;
} rig_t;

static bool cycle(rig_t *r, hfi_drive_t req) {
	controller_t *d = &r->d;
	d->wind = req.mode == HFI_WIND;
	d->align = req.mode == HFI_DAMP || req.mode == HFI_ALIGN || req.mode == HFI_FORCE ||
			req.mode == HFI_FORCE_FAST;
	d->damp = req.mode == HFI_ALIGN;
	d->align_angle = req.angle;
	d->align_current = req.id;
	d->q_gain = (req.mode == HFI_PROBE_FAST || req.mode == HFI_FORCE_FAST || d->wind) ? .22f : 0;
	for (int h = 0; h < 2; h++) {
		double t = r->p.time;
		r->p.inv.bus = r->bus * (r->stress ? supply_ripple(t) : 1);
		double abc[3];
		sample_adc(&r->p, h, abc);
		double a = (2 * abc[0] - abc[1] - abc[2]) / 3.;
		double b = (abc[1] - abc[2]) / sqrt(3.);
		if (!h || !r->p.inv.low_side) {
			r->peak = fmax(r->peak, hypot(a, b));
		}
		if (r->peak > r->s.reference || r->p.time > 8.) {
			return false;
		}
		pwm_t next = interrupt_step(d, h, abc, r->p.inv.bus, req.iq, 0);
		if (req.mode == HFI_DAMP) {
			next = d->write = (pwm_t){0};
			d->motor.m_motor_state.vd_int = 0;
			d->motor.m_motor_state.vq_int = 0;
		}
		switch_half(&r->p, r->command, d->motor.p_svm_top, h, r->dt);
		r->command = next;
		r->travel += fabs(r->p.x.speed) * r->dt;
		r->speed = fmax(r->speed, fabs(r->p.x.speed));
		if (r->p.outside) {
			return false;
		}
	}
	if (r->trace) {
		hfi_sat_t *s = &d->sat;
		const hfi_carrier_t idle = {0};
		const hfi_carrier_t *t = s->status == HFI_TRACKING || s->status == HFI_SETTLING ? &s->carrier : &idle;
		printf("%.8f,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%d,%.7g,%.7g,"
			   "%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n",
				r->p.time, req.mode, req.iq, r->p.x.theta, r->p.x.speed, r->p.at.id, r->p.at.iq, r->peak,
				s->status, t->fresh, t->operating.x, t->operating.y, t->rho.x, t->rho.y, s->angle, s->snr,
				s->spatial.x, s->spatial.y, s->cross, s->saliency, s->lag, t->g, t->tref, t->bias, t->reduction,
				s->axial);
	}
	return true;
}

// Run one current-control period per command, in place of the ADC ISR.
static bool execute(hfi_fixture_t *d, hfi_step_t step, void *pattern) {
	for (int k = 0;; k++) {
		hfi_drive_t request = step(d, pattern, k);
		if (request.mode == HFI_END) {
			return true;
		}
		if (!cycle(d->context, request)) {
			return false;
		}
	}
}

int commission(job_t *j, bool report, bool detail) {
	rig_t r = {.trace = detail};
	prepare(j, &r.p, &r.s);
	initialize(&r.p, j->angle * M_PI / 180, 0);
	r.p.driven = false;
	r.p.friction = (r.p.m.model == LRK || r.p.m.model == TEN || r.p.m.model == LRK_AC || r.p.m.model == TEN_AC)
			? .000012
			: rc_motor(r.p.m.model) ? 4.7e-6 : .00015;
	r.bus = r.p.inv.bus;
	r.dt = 1. / r.s.f_zv;
	r.stress = stress_supply(j);
	configure(&r.d, r.s, 0);
	unsigned z = r.d.motor.p_svm_top / 2;
	r.command = (pwm_t){z, z, z};
	static uint32_t scratch[HFI_CAL_SCRATCH / 4];
	hfi_fixture_t drive = {.state = &r.d.sat, .cfg = &r.d.cfg, .bus = r.s.bus, .execute = execute, .context = &r,
			.scratch = scratch};
	hfi_cal_t result = {0};
	hfi_cal_result_t code = hfi_calibrate(&drive, &result);
	if (report && !detail) {
		printf("%s,%s,%d,%.6g,%d,%d,%d,%.8g,%.8g,%.6f,%.6g,%.6g,%.6g,%.6g,%d\n", j->motor, j->env, j->seed,
				j->angle, code, result.mode, result.invert, result.a, result.b, r.p.time,
				r.peak / r.s.reference, r.p.max_current / r.s.reference, r.travel, r.speed * 30 / M_PI,
				r.p.outside);
	}
	j->cal = result;
	return code;
}
