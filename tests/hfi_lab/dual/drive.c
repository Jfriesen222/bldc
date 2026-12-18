// SPDX-License-Identifier: GPL-3.0-or-later
// Dual V0 control. Both ADC groups are sampled before one real ISR.
// The plant, motion fixture and reporting code alone see rotor truth.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hfi_foc.h"
#include "mcconf_default.h"
#include "cases.h"
#include "board.h"

typedef struct {
	job_t job;
	double shift;
	int hz, ratio, mode, invert;
	float current, r, dead, drop, ref, a, b;
} fit_t;

typedef struct {
	plant_t p;
	int starts, locks, up, down, samples, n[2], last, staged, fault;
	double sum, worst, torque[2], speed[2], lock_ms, kick;
	bool on, skip, enabled, expect_odd;
	int skipped, short_dt, long_dt;
	bool follow, handover;
	float next[3], total[3];
	pwm_t first;
} axis_t;

static bool read_fit(fit_t *f) {
	char line[512], env[32];
	if (!fgets(line, sizeof(line), stdin)) return false;
	*f = (fit_t){.job = {.method = "new", .profile = "hold", .gain = .3, .volts = 1.}};
	job_t *j = &f->job;
	int n = sscanf(line, "%lf%31s%31s%d%d%lf%lf%*f%*f%31s%d%f%lf%lf%f%f%d%f%f%d%d%f%f",
			&f->shift, j->motor, j->env, &j->seed, &j->board, &j->angle, &j->freq, env, &f->hz,
			&f->current, &j->ld, &j->lq, &f->r, &f->dead, &f->ratio, &f->drop, &f->ref,
			&f->mode, &f->invert, &f->a, &f->b);
	assert(n == 21 && !strcmp(j->env, env));
	return true;
}

static void setup(axis_t *x, int i, fit_t f, int dir) {
	setup_t s;
	plant_t *p = &x->p;
	f.job.seed += 49 + dir;
	prepare(&f.job, p, &s);
	assert(s.f_zv == f.hz && fabsf(s.deadtime - HW_DEAD_TIME_NSEC * 1e-9f) < 1e-12f);
	assert(p->inv.low_side && fabs(p->inv.adc_step - FAC_CURRENT1) < 1e-6);
	if (i == 0) bus = s.bus;
	assert(s.bus == bus);
	s.r = f.r;
	s.ld = f.job.ld;
	s.lq = f.job.lq;
	s.max_current = f.current;
#ifdef DUAL_BW
	s.bandwidth = DUAL_BW;
#endif
	configure(drive + i, s, 0.f);
	motor_all_state_t *m = &drive[i].motor;
	mc_configuration *c = m->m_conf;
#ifdef DUAL_KP
	c->foc_current_kp = DUAL_KP * m->p_ld * m->p_fs;
#endif
	c->motor_type = MOTOR_TYPE_FOC;
	c->cc_min_current = MCCONF_CC_MIN_CURRENT;
	c->p_pid_ang_div = MCCONF_P_PID_ANG_DIV;
	c->l_current_min = -f.current;
	c->l_current_min_scale = c->l_current_max_scale = 1.f;
	c->lo_in_current_min = c->lo_current_min = -f.current;
	c->lo_in_current_max = c->lo_current_max = f.current;
	for (int k = 0; k < 3; k++) c->foc_offsets_current[k] = 2048.f;
	c->foc_current_sample_mode = FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO;
	c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c->foc_hfi_sat_mode = f.mode;
	c->foc_hfi_sat_current = f.ref;
	c->foc_hfi_sat_a = f.a;
	c->foc_hfi_sat_b = f.b;
	c->foc_hfi_sat_invert = f.invert;
	c->foc_hfi_sat_gain = .30f;
	c->foc_hfi_sat_scale = 1.f;
	c->foc_sl_erpm_hfi = 3000;
	c->foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c->foc_observer_gain = 1e3f / SQ(s.pm);
	c->foc_observer_gain_slow = MCCONF_FOC_OBSERVER_GAIN_SLOW;
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
	c->foc_flux_lq = f.ratio;
	c->foc_dt_us = f.dead;
	c->foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR;
	c->foc_sat_comp = f.drop;
	c->foc_cc_decoupling = FOC_CC_DECOUPLING_CROSS_BEMF;
	c->foc_phase_filter_enable = MCCONF_FOC_PHASE_FILTER_ENABLE;
	c->foc_phase_filter_max_erpm = MCCONF_FOC_PHASE_FILTER_MAX_ERPM;
	c->foc_phase_filter_disable_fault = MCCONF_FOC_PHASE_FILTER_DISABLE_FAULT;
	assert(hfi_foc_config_ok(c, FAC_CURRENT1));
	foc_precalc_values(m);
	m->m_gamma_now = 4.f * c->foc_observer_gain * c->foc_observer_gain_slow;
	assert(!m->m_using_encoder);
	assert((168000000 / f.hz < 5500) == hfi_foc_is_subrate(m));
	timers[i] = (TIM_TypeDef){.ARR = m->p_svm_top};
	timers[i].CCR1 = timers[i].CCR2 = timers[i].CCR3 = m->p_svm_top / 2;
	mcpwm_foc_stop_pwm(i);
	p->inv.sample_delay = f.shift * 1e-6;
	p->voltage_tau = 208.25e-6;
	initialize(p, (f.job.angle + 73.427 * dir) * M_PI / 180., 0.);
}

static void sample(int i, plant_t *p, bool v7) {
	double abc[3], v[3];
	sample_adc(p, v7, abc);
	phase_currents(p->terminal, v);
	for (int k = 0; k < 3; k++) {
		adc[i][k] = 2048.f + nearbyint(abc[k] / p->inv.adc_step);
		phase[i][k] = v[k];
	}
}

static pwm_t preload(int i) {
	TIM_TypeDef *t = timers + i;
	assert(!(t->CR1 & TIM_CR1_UDIS) && t->CCR1 <= t->ARR && t->CCR2 <= t->ARR && t->CCR3 <= t->ARR);
	return (pwm_t){t->CCR1, t->CCR2, t->CCR3};
}

// Align the reported electrical phase with the ADC sample that produced it.
static void score(axis_t *x, int i, int k, int hz) {
	motor_all_state_t *m = &drive[i].motor;
	hfi_foc_t *h = &m_sat[i];
	const motor_state_t *s = &m->m_motor_state;
	if (!x->on) {
		assert(!h->injecting && !h->observer && !pwm_pending(&timers[i]));
		return;
	}
	if (h->injecting && !h->locked) assert(!s->id_target && !s->iq_target);
	if (x->locks != x->starts && h->locked) {
		x->locks++;
		x->lock_ms = fmax(x->lock_ms, 1e3 * (k - x->last) / hz);
		x->last = k;
	}
	if (x->locks != x->starts) return;
	double error = remainder(s->phase - x->p.x.theta, 2. * M_PI) * 180. / M_PI;
	assert(isfinite(error));
	x->sum += error * error;
	x->worst = fmax(x->worst, fabs(error));
	x->samples++;
	int d = m->m_iq_set < 0;
	x->speed[d] = fmax(x->speed[d], (d ? -1. : 1.) * x->p.x.speed);
}

// Integrate the torque over all switching segments. Exclude the first
// 10 ms after lock or a torque step and the light load before stopping.
static void advance(axis_t *a, int i, bool v7, int k, int hz, pwm_t active) {
	plant_t *p = &a->p;
	double iq = drive[i].motor.m_iq_set;
	p->wave.running = true;
	p->wave.score = a->locks == a->starts && k > a->last + hz / 100 && fabs(iq) > 1.;
	p->wave.target = iq;
	double before = p->wave.torque;
	switch_half(p, active, timers[i].ARR, v7, 1. / hz);
	if (p->wave.score) {
		double demand = 1.5 * p->m.pairs * p->m.pm * iq;
		a->torque[iq < 0] += hz * (p->wave.torque - before) / demand;
		a->n[iq < 0]++;
	}
	if (!a->enabled && a->starts > 1) a->kick = hypot(p->at.id, p->at.iq);
}

typedef struct {
	pwm_t pwm;
	float angle, speed, iq;
	unsigned enabled, stagger;
} trace_t;

_Static_assert(sizeof(trace_t) == 8 * sizeof(uint32_t), "Trace must have no padding");

// The low-side sample sees the sum of two physical voltages. Reconstruct
// each line voltage independently of the firmware's SVM and zero sequence.
static void check_lines(pwm_t pwm, const float ticks[3]) {
	float v[3] = {pwm.a, pwm.b, pwm.c};
	for (int j = 0; j < 3; j++) {
		int k = (j + 1) % 3;
		assert(fabsf((v[j] - v[k]) - (ticks[j] - ticks[k])) < 1.01f);
	}
}

static void check_split(axis_t *x, const motor_all_state_t *m, const hfi_foc_t *h, int half, pwm_t first) {
	const motor_state_t *st = &m->m_motor_state;
	const hfi_pulse_t *p = &h->sat.pending;
	float room = (h->ceiling_s3 - hypotf(st->mod_alpha_raw, st->mod_beta_raw)) * st->v_bus * (2.f / 3.f);
	float inner = fminf(2.9f, room / fabsf(p->volts));
	for (int j = 0; j < 2; j++) {
		float sign = half ? -1.f : 1.f;
		float magnitude = (j == half ? 2.f - inner : inner) * sign * p->volts;
		float scale = 1.5f * magnitude / st->v_bus;
		float a = (st->mod_alpha_raw + scale * p->axis.x) * m->p_svm_top;
		float b = (st->mod_beta_raw + scale * p->axis.y) * m->p_svm_top;
		x->next[0] = 2.f * a / 3.f;
		x->next[1] = -a / 3.f + b / sqrtf(3.f);
		x->next[2] = -a / 3.f - b / sqrtf(3.f);
		if (!j) {
			check_lines(first, x->next);
		}
	}
	for (int j = 0; j < 3; j++) {
		x->total[j] = 2.f * m->p_svm_top * h->duty[half][j];
	}
	x->first = first;
	x->follow = true;
}

// Check cadence and staged compares against the estimator's own history,
// without reading the private queue or reproducing its decision logic.
static void verify(axis_t *x, int i, bool v7, bool observer, pwm_t active, pwm_t written) {
	motor_all_state_t *m = &drive[i].motor;
	hfi_foc_t *h = &m_sat[i];
	bool sub = hfi_foc_is_subrate(m);
	// On the first observer V0, finish both halves of the return pulse.
	// Its successor is the first regular command, written in the peer ISR.
	bool handover = sub && !v7 && x->skip && !observer && h->observer;
	if (handover) {
		x->handover = true;
	} else if (x->handover) {
		assert(v7 && x->on);
		uint32_t a, b, c;
		foc_svm(m->m_motor_state.mod_alpha_raw, m->m_motor_state.mod_beta_raw, m, &a, &b, &c);
		assert(written.a == a && written.b == b && written.c == c);
		x->handover = false;
		return;
	}
	if (!v7) {
		if (sub) {
			assert(x->expect_odd == !loop_dt);
			x->expect_odd = loop_dt && h->injecting && !observer;
		}
		if (loop_dt) {
			assert(loop_dt == m->p_dt || loop_dt == 2.f * m->p_dt);
			x->short_dt += x->skip && loop_dt == m->p_dt;
			x->long_dt += !x->skip && loop_dt > m->p_dt;
		} else {
			assert(!x->skip && h->injecting && (sub || h->locked));
			x->skipped++;
		}
		x->skip = !loop_dt;
		if (!sub || loop_dt) {
			for (int j = 0; j < 3; j++) assert(m->m_currents_adc[j] == adc[i][j]);
		}
	}
	int half = -1;
	if (sub && v7) {
		half = x->staged - 1;
		x->staged = 0;
	} else if (h->injecting && !observer) {
		assert(h->cfg.spare_v7 == sub && h->cfg.dt == (sub ? 2.f : 1.f) * m->p_dt);
		if (sub) x->staged = loop_dt ? 1 : 2;
		else half = v7;
	}
	// Each new compare also bounds the other motor's V0 aperture.
	if (half >= 0 || x->follow) {
		uint32_t low = sub ? HFI_SUBRATE_EDGE_TICKS : 0;
		uint32_t high = m->p_svm_top - HFI_SAT_SETTLE_TICKS;
		assert(written.a >= low && written.a <= high);
		assert(written.b >= low && written.b <= high);
		assert(written.c >= low && written.c <= high);
	}
	if (x->follow) {
		assert(!v7 && !memcmp(&active, &x->first, sizeof(active)));
		x->follow = false;
		check_lines(written, x->next);
		assert(written.a + active.a == roundf(x->total[0]));
		assert(written.b + active.b == roundf(x->total[1]));
		assert(written.c + active.c == roundf(x->total[2]));
		return;
	}
	if (sub && v7 && half >= 0 && h->locked && h->sat.pending.volts &&
			(h->sat.cal.mode == HFI_AXIS || h->sat.cal.mode == HFI_AXIS_SIX)) {
		check_split(x, m, h, half, written);
	} else if (half >= 0) {
		float *d = h->duty[half];
		assert(written.a == roundf(d[0] * timers[i].ARR));
		assert(written.b == roundf(d[1] * timers[i].ARR));
		assert(written.c == roundf(d[2] * timers[i].ARR));
	} else if (v7 || handover || (x->staged && timers[i].enabled) || !x->on) {
		assert(!memcmp(&written, &active, sizeof(written)));
	}
}

static void tick(axis_t x[2], int k, int hz, int mask, trace_t *trace) {
	int now = k & 1;
	pwm_t active[2];
	// Both timer extrema precede the ADC interrupt. Its writes take
	// effect at the NEXT extremum, including those from the other motor.
	for (int i = 0; i < 2; i++) {
		active[i] = preload(i);
		timers[i].CR1 = i == now ? TIM_CR1_DIR : 0;
	}
	mcpwm_foc_tim_sample_int_handler();
	for (int i = 0; i < 2; i++) {
		sample(i, &x[i].p, i != now);
		assert(timers[i].enabled == (drive[i].motor.m_pwm_mode == FOC_PWM_ENABLED));
	}
	bool was[2] = {m_sat[0].observer, m_sat[1].observer};
	loop_dt = 0.f;
	// Reproduce only the startup delay when replaying one motor in isolation.
	replay_stagger = mask == 3 ? -1 : (int)trace[now].stagger;
	mcpwm_foc_adc_int_handler(NULL, 0);
	replay_stagger = -1;
	assert(!m_isr_motor);
	for (int i = 0; i < 2; i++) {
		axis_t *a = x + i;
		motor_all_state_t *m = &drive[i].motor;
		trace_t t = {preload(i), m->m_motor_state.phase, m->m_speed_est_fast,
				m->m_motor_state.iq_target, timers[i].enabled, m_sat[i].stagger};
		if (a->on && m->m_state != MC_STATE_RUNNING) {
			a->fault = 1 + m_sat[i].sat.status;
			a->on = false;
		}
		if (!a->fault) verify(a, i, i != now, was[i], active[i], t.pwm);
		if (mask == 3) trace[i] = t;
		else if (mask & (1 << i)) assert(!memcmp(trace + i, &t, sizeof(t)));
		if (was[i] != m_sat[i].observer) {
			if (was[i]) a->down++; else a->up++;
		}
		if (i == now && (loop_dt || !hfi_foc_is_subrate(m))) score(a, i, k, hz);
		if (timers[i].enabled) advance(a, i, i != now, k, hz, active[i]);
		a->enabled = timers[i].enabled;
	}
}

typedef enum { DYNO, HOLD, FREE, COAST } trial_kind;
static const char *names[] = {"dyno", "restart", "free", "coast"};
static const int duration_ms[] = {280, 150, 420, 515};

static void command(axis_t *a, int i, int k, int hz, int dir, trial_kind test) {
	selected = i;
	double ms = hz / 1000.;
	int reverse = (test == FREE ? 180 : 120) * ms;
	plant_t *p = &a->p;
	if (test == COAST || test == HOLD) {
		// Stop between V0 and V7. In HOLD a subrate pulse is staged.
		bool coast = test == COAST;
		int stop_ms = coast ? (i ? 227 : 206) : (i ? 83 : 56);
		int stop = (stop_ms * hz / 1000 & ~1) + i + 1;
		reverse = stop + (coast ? 220 : 10) * ms;
		if (k == stop) {
			if (coast) {
				assert(m_sat[i].observer);
			} else {
				assert(m_sat[i].injecting && m_sat[i].locked);
				assert(!hfi_foc_is_subrate(&drive[i].motor) || a->staged);
			}
			mcpwm_foc_stop_pwm(i);
			assert(!timers[i].enabled && !pwm_pending(&timers[i]));
			a->on = a->skip = a->expect_odd = a->follow = false;
			a->staged = 0;
			memset(p->inv.shunt, 0, sizeof(p->inv.shunt));
		}
		if (k >= stop && k < reverse) {
			// Open circuit. COAST brakes externally, then dwells at
			// rest before re-enabling. Winding current decay is omitted.
			p->x.theta += p->x.speed / hz;
			p->x.speed = dir * fmax(0., dir * p->x.speed - 15000. / hz);
			double emf = p->x.speed * p->m.pm;
			p->terminal = (vec_t){-sin(p->x.theta) * emf, cos(p->x.theta) * emf};
			if (k + 1 == reverse) initialize(p, p->x.theta, 0.);
			return;
		}
		if (coast) {
			p->acceleration = dir * (k >= 40 * ms && k < 180 * ms ? 15000. : 0.);
		} else if (k < i * 11 * ms) {
			return;
		}
	}
	float iq = (test == FREE ? .32f : .20f) * drive[i].conf.l_current_max * dir * (k < reverse ? 1 : -1);
	if (!a->on) {
		a->starts++;
		a->on = true;
	}
	if (test == COAST && k >= 185 * ms && k < reverse) iq = dir * .5f;
	if (iq != drive[i].motor.m_iq_set) a->last = k;
	mcpwm_foc_set_current(iq);
	if (test == DYNO) {
		p->acceleration = dir * (k < 40 * ms ? 0. : k < 100 * ms ? 10000. :
				k < 130 * ms ? 0. : k < 250 * ms ? -10000. : 0.);
	}
}

static bool report(const axis_t *a, int i, fit_t f, int dir, trial_kind test) {
	double pos = a->n[0] ? a->torque[0] / a->n[0] : 0.;
	double neg = a->n[1] ? a->torque[1] / a->n[1] : 0.;
	double rms = a->samples ? sqrt(a->sum / a->samples) : NAN;
	double iq_error = a->p.wave.duration ? sqrt(a->p.wave.iq_err / a->p.wave.duration) : NAN;
	bool ok = !a->fault && !a->short_dt && !a->long_dt && a->kick < .5 && a->starts == a->locks && a->lock_ms < 35 && a->samples &&
			rms < 20. && a->worst < 45. && pos > .60 && neg > .60 && a->p.max_current < 1.5 * f.current &&
			!a->p.inv.early && !a->p.inv.clipped && !a->p.outside &&
			(test == COAST ? a->up == 1 && !a->down : test == HOLD ? !a->up && !a->down :
					a->up == 2 && a->down == 1 && a->speed[0] > 350 && a->speed[1] > 350);
	printf("%d,%d,%s,%s,%d,%d,%.3f,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.4f,%d,%d,%d,%.3f,%d,%d\n",
			f.hz, i + 1, f.job.motor, names[test], dir, a->locks, a->lock_ms, a->up, a->down,
			rms, a->worst, a->p.max_current, pos, neg, a->speed[0], a->speed[1], a->kick,
			a->skipped, a->short_dt, a->long_dt, iq_error, a->fault, ok);
	fflush(stdout);
	return ok;
}

static bool run(fit_t f[2], int sign, trial_kind test) {
	int hz = f[0].hz;
	int steps = duration_ms[test] * hz / 1000;
	trace_t *trace = calloc(steps * 2, sizeof(trace_t));
	assert(trace);
	bool ok = true;
	// Replay each axis with the other bridge silent. PWM, gating, phase,
	// speed and q target must agree bit for bit on every interrupt.
	for (int mask = 3; mask > 0; mask--) {
		axis_t x[2] = {0};
		memset(m_sat, 0, sizeof(m_sat));
		for (int i = 0; i < 2; i++) {
			setup(x + i, i, f[i], i ? -sign : sign);
			if (test == FREE) {
				plant_t *p = &x[i].p;
				p->driven = false;
				p->friction = 1.5 * SQ(p->m.pairs) * p->m.pm * .32 * f[i].current / 600.;
			}
		}
		for (int k = 0; k < steps; k++) {
			for (int i = 0; i < 2; i++) {
				if (!x[i].fault && (mask & (1 << i))) command(x + i, i, k, hz, i ? -sign : sign, test);
			}
			tick(x, k, hz, mask, trace + 2 * k);
		}
		if (mask == 3) {
			for (int i = 0; i < 2; i++) ok &= report(x + i, i, f[i], i ? -sign : sign, test);
		}
	}
	free(trace);
	return ok;
}

#include "trip.h"

// At 40 kHz the longest possible line voltage uses both window limits.
// A larger span cannot protect both bridges, even after a common shift.
static void window_limits(void) {
	hfi_sat_t s = {.status = HFI_TRACKING, .v0_only = true};
	const uint32_t last = 4200 - HFI_SAT_SETTLE_TICKS;
	const uint32_t span = last - HFI_SUBRATE_EDGE_TICKS;
	for (int mode = 0; mode <= HFI_AXIS_SIX; mode++) {
		s.cal.mode = mode;
		uint32_t d[3] = {0, 1300, span};
		assert(hfi_sat_window3(&s, d, 4200, HFI_SAT_SETTLE_TICKS));
		assert(d[0] == HFI_SUBRATE_EDGE_TICKS && d[2] == last);
		assert(d[1] == d[0] + 1300);
		d[2]++;
		assert(!hfi_sat_window3(&s, d, 4200, HFI_SAT_SETTLE_TICKS));
	}
}

int main(int argc, char **argv) {
	bool trip = argc == 2 && !strcmp(argv[1], "trip");
	if (argc != 1 && !trip) return 2;
	(void)hfi_update;
	window_limits();
	load_noise();
	load_map("data/lrk.bin");
	fit_t f[2];
	int pairs = 0;
	bool ok = true;
	puts(trip ? "hz,channel,skipped,slow,test,limit_A,phase_A,vector_A,callback_over,posted,stopped,ok" :
			"hz,channel,motor,test,dir,locks,lock_ms,up,down,rms_deg,peak_deg,peak_A,torque_pos,torque_neg,"
			"forward,reverse,kick_A,skipped,short_dt,long_dt,iq_rms_A,fault,ok");
	while (read_fit(f)) {
		if (!read_fit(f + 1) || f[0].hz != f[1].hz) return 2;
		if (trip) {
			for (int i = 0; i < 2; i++) ok &= trip_test(f, i);
		} else {
			for (trial_kind test = DYNO; test <= COAST; test++) {
				ok &= run(f, 1, test);
				ok &= run(f, -1, test);
			}
		}
		pairs++;
	}
	assert(pairs);
	return !ok;
}
