// SPDX-License-Identifier: GPL-3.0-or-later
// Replays the hardware timer, dispatch, FOC, HFI + observer path against
// a switched electrical model. The ADC is the only path from plant to drive.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hfi_foc.h"
#include "cases.h"
#include "record.h"
#include "mechanics.h"
#include "dual/board.h"
#ifdef HW_HAS_DUAL_MOTORS
#define BRIDGES 2
#else
#define BRIDGES 1
#endif

// The longest supported ten-millisecond window at 40 kHz.
#define TORQUE_WINDOW_MAX 400

typedef struct {
	plant_t p;
	job_t j;
	mc_configuration c;
	int profile, dir, channel, delay;
	float load;
	float goal, lock, rev, done, last;
	int switches, samples, code, pi, holds, fault, status;
	double sum, worst, hfi, flux, peak_speed, observer_ms, sample_peak;
	double torque[2], target[2], wrong[2];
	double history[TORQUE_WINDOW_MAX], window_sum, min_torque;
	int window_count;
	bool sample_road;
} run_t;

static void configure_run(run_t *r) {
	int i = r->channel;
	plant_t *p = &r->p;
	setup_t spec = {0};
	r->j.seed += 49 + r->dir;
	prepare(&r->j, p, &spec);
	shaft_load(p, r->j.motor);
	p->driven = true;
	p->inv.dead = spec.deadtime;
	// Duet samples M2 on the next ADC rank. The acquisition takes
	// 15 ADC clocks and the conversion adds 12 before rank two.
	if (i)
		p->inv.sample_delay = (2. / 168. + (15. + 27.) / 42.) * 1.e-6;
	p->voltage_tau = 208.25e-6;
	initialize(p, (r->j.angle + 73.427 * r->dir) * M_PI / 180., 0.);
	if (!i) {
		bus = p->inv.bus;
		shunt_step = p->inv.adc_step;
		blank_ns = spec.deadtime * 1e9f;
	}
	assert(fabs(bus - p->inv.bus) <= 1.e-5);
	assert(fabs(shunt_step - p->inv.adc_step) < 1.e-7);
	assert(fabs(blank_ns - spec.deadtime * 1e9f) < .005);
	controller_t *dst = &drive[i];
	*dst = (controller_t){0};
	dst->three = true;
	dst->algo = RESEARCH;
	dst->conf = r->c;
	mc_configuration *c = &dst->conf;
	motor_all_state_t *m = &dst->motor;
	m->m_conf = c;
	m->m_motor_state.v_bus = bus;
	m->m_motor_state.max_duty = c->l_max_duty;
	assert(c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT ||
	       c->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS);
	assert(c->motor_type == MOTOR_TYPE_FOC && c->lo_current_max > 0.f);
	assert(c->foc_offsets_current[0] == 2048.f && c->foc_f_zv == spec.f_zv);
	if (!hfi_foc_config_ok(c, shunt_step))
		r->code = 7;
	update_hfi_samples(c->foc_hfi_samples, m);
	foc_precalc_svm(m, (uint32_t)(168000000.f / c->foc_f_zv));
	foc_precalc_values(m);
	m->m_gamma_now = 4.f * c->foc_observer_gain * c->foc_observer_gain_slow;
	timers[i] = (TIM_TypeDef){.ARR = m->p_svm_top};
	timers[i].CCR1 = timers[i].CCR2 = timers[i].CCR3 = m->p_svm_top / 2;
	hfi_foc_reset(M_SAT(m));
	M_SAT(m)->step = shunt_step;
	mcpwm_foc_stop_pwm(i);
	// Demand reachable by the measured motor at the selected load.
	float lq = c->foc_motor_l + .5f * c->foc_motor_ld_lq_diff;
	r->goal =
	    fmin(840., fmin(.075 * c->foc_f_zv,
	                    .39 * bus / hypot(c->foc_motor_flux_linkage, lq * r->load * c->lo_current_max)));
}

static void read_inputs(int i, plant_t *p, bool v7) {
	double currents[3], volts[3];
	sample_adc(p, v7, currents);
	phase_currents(p->terminal, volts);
	for (int k = 0; k < 3; k++) {
		adc[i][k] = 2048.f + (float)currents[k] / shunt_step;
		phase[i][k] = volts[k];
	}
}

static void update_command(run_t *r, int k, float t) {
	int i = r->channel;
	motor_all_state_t *m = &drive[i].motor;
	mc_configuration *c = m->m_conf;
	if (k % (int)round(c->foc_f_zv / 1000.) == 0) {
		m->m_gamma_now = 4.f * c->foc_observer_gain *
		                 fmaxf(c->foc_observer_gain_slow,
		                       fabsf(m->m_motor_state.duty_now) * m->m_motor_state.v_bus / 40.f);
	}
	if (k < r->delay || r->done || r->code)
		return;
	float dt = r->lock ? t - r->lock : 0.f;
	bool stall = r->profile == 2;
	if (dt >= (stall ? .189f : .253f)) {
		r->done = t;
		return;
	}
	if (!r->rev && dt > (stall ? .083f : .114f))
		r->rev = t;
	if (!stall)
		r->p.acceleration = r->dir * r->goal *
		                    (dt < .025f   ? 0.
		                     : dt < .095f ? 1. / .07
		                     : dt < .122f ? 0.
		                     : dt < .232f ? -2. / .11
		                                  : 0.);
	selected = i;
	mcpwm_foc_set_current(r->dir * (r->rev ? -1.f : 1.f) * r->load * c->lo_current_max);
}

// Detect sustained torque against the command even if the mean for the
// whole leg is positive. Ignore carrier ripple and never mix directions.
static void score_torque(run_t *r, int leg, double ratio, int hz) {
	int length = hz / 100;
	assert(length > 0 && length <= TORQUE_WINDOW_MAX);
	if (!r->target[leg]) {
		r->window_count = 0;
		r->window_sum = 0.;
	}
	int i = r->window_count % length;
	if (r->window_count >= length)
		r->window_sum -= r->history[i];
	r->history[i] = ratio;
	r->window_sum += ratio;
	if (++r->window_count >= length)
		r->min_torque = fmin(r->min_torque, r->window_sum / length);
	r->torque[leg] += ratio;
	r->target[leg]++;
	if (ratio < -.1)
		r->wrong[leg]++;
}

static void sample_terminal(run_t *r, double theta, double speed, double dt);

static void tick(run_t *r, int channels, int k, float t, float hz) {
	int now = k & 1;
	pwm_t active[BRIDGES];
	bool was[BRIDGES];
	for (int i = 0; i < BRIDGES; i++) {
		TIM_TypeDef *timer = timers + i;
		assert(!(timer->CR1 & TIM_CR1_UDIS));
		assert(timer->CCR1 <= timer->ARR && timer->CCR2 <= timer->ARR && timer->CCR3 <= timer->ARR);
		active[i] = (pwm_t){timer->CCR1, timer->CCR2, timer->CCR3};
		timer->CR1 = now == i ? TIM_CR1_DIR : 0;
		was[i] = M_SAT(&drive[i].motor)->observer;
	}
	mcpwm_foc_tim_sample_int_handler();
	for (int i = 0; i < channels; i++) {
		plant_t *p = &r[i].p;
		if (!timers[i].enabled && p->driven && p->x.speed != 0.) {
			if (i == now)
				sample_terminal(r + i, p->x.theta, p->x.speed, 2. / hz);
		} else {
			read_inputs(i, p, i != now);
		}
	}
	loop_dt = 0.f;
	posted = 0;
	fault_code = FAULT_CODE_NONE;
	mcpwm_foc_adc_int_handler(NULL, 0);
	for (int i = 0; i < channels; i++) {
		run_t *a = &r[i];
		plant_t *p = &a->p;
		motor_all_state_t *m = &drive[i].motor;
		hfi_foc_t *h = M_SAT(m);
		if (a->code || a->done || k < a->delay)
			continue;
		// Log the controller estimate separately from substep current ripple.
		a->sample_peak = fmax(a->sample_peak, m->m_motor_state.i_abs);
		if (m->m_state != MC_STATE_RUNNING || posted == i + 1) {
			a->code = 1;
			a->status = h->sat.status;
			a->fault = fault_code;
			continue;
		}
		a->switches += was[i] != h->observer;
		if (!a->lock && h->locked)
			a->lock = t;
		if (now == i && a->lock) {
			if (loop_dt)
				a->pi++;
			else
				a->holds++;
			double e = fabs(remainder(m->m_motor_state.phase - p->x.theta, 2. * M_PI) * 180. / M_PI);
			if (getenv("HFI_TRACE"))
				fprintf(stderr, "%.6f %.3f %.3f %.3f %.2f %.2f %.3f %.3f %.3f %d\n", t,
				        remainder(m->m_motor_state.phase - p->x.theta, 2. * M_PI) * 180. / M_PI, p->at.id,
				        p->at.iq, p->x.speed, h->sat.speed, h->sat.volts,
				        h->sat.ripple, m->m_motor_state.iq_target, h->observer);
			a->sum += e * e;
			a->samples++;
			a->worst = fmax(a->worst, e);
			a->peak_speed = fmax(a->peak_speed, fabs(p->x.speed));
			if (h->observer) {
				a->observer_ms += 2000. / hz;
				a->flux = fmax(a->flux, e);
			} else
				a->hfi = fmax(a->hfi, e);
			if (!isfinite(e) || e > 90.)
				a->code = 2;
		}
		if (timers[i].enabled) {
			int after = a->rev > 0;
			double torque = p->wave.torque;
			p->wave.running = true;
			p->wave.target = m->m_iq_set;
			p->wave.score = a->sample_road || (a->lock && t - (after ? a->rev : a->lock) > .015);
			if (m->m_pwm_mode == FOC_PWM_FULL_BRAKE)
				active[i] = (pwm_t){0};
			pwm_t next = {timers[i].CCR1, timers[i].CCR2, timers[i].CCR3};
			switch_to_sample(p, active[i], timers[i].ARR, i != now, 1. / hz, &next);
			if (p->wave.score && !a->sample_road) {
				double demand = 1.5 * p->m.pairs * p->m.pm * m->m_iq_set;
				double ratio = hz * (p->wave.torque - torque) / demand;
				score_torque(a, after, ratio, (int)hz);
			}
		} else if (p->driven && p->x.speed != 0.) {
			// While a COM event is pending the motor is still coasting.
			// Advance it through the open half period. Freezing its angle
			// would insert a spurious speed-dependent jump on the first PWM.
			double dt = 1. / hz;
			double dw = dt * p->acceleration;
			gearbox_t gear = p->gear;
			initialize(p, p->x.theta + dt * (p->x.speed + .5 * dw), p->x.speed + dw);
			p->gear = gear;
			p->time += dt;
		}
		if (p->outside)
			a->code = 3;
		else if (p->inv.clipped)
			a->code = 4;
		else if (p->inv.early)
			a->code = 8;
		else if (p->max_current > 1.5 * a->c.lo_current_max)
			a->code = 5;
	}
}

static bool parse(run_t *r, int i) {
	char line[1280];
	if (!fgets(line, sizeof(line), stdin))
		return false;
	*r = (run_t){.channel = i, .j = {.method = "new", .profile = "hold", .volts = 1.}};
	job_t *j = &r->j;
	int n = 0;
	if (sscanf(line, "%31s %31s %d %d %lf %d %d %f %n", j->motor, j->env, &j->seed, &j->board, &j->angle,
	           &r->dir, &r->profile, &r->load, &n) != 8)
		exit(2);
	assert((r->profile == 2 || r->profile == 0) && abs(r->dir) == 1 && r->load > 0 && r->load <= 1.f);
	if (!read_record(&r->c, line + n)) {
		fprintf(stderr, "Invalid configuration for %s\n", r->j.motor);
		exit(2);
	}
	j->freq = r->c.foc_f_zv;
	return true;
}

static void report(run_t *r, int hz) {
	printf("%s,%d,%d,%d,%d,%.3f,%d,%d,%d,%.5g,%d,%.6g,%.6g,%.6g,%.6g,%.6g,"
	       "%.5g,%.6g,%.5g,%.5g,%.5g,%.5g,%d,%.6g,%.6g,%d,%d,%d,%d,%d,%.6g,%.6g,%.5g,%.5g,%.6g,%.6g,%.6g,%u,%u\n",
	       r->j.motor, r->j.board, hz, HFI_SAT_LOW_SIDE, r->c.foc_hfi_sat_bias, r->load, r->dir,
	       r->profile, r->samples, r->goal, r->code, sqrt(r->sum / fmax(r->samples, 1)), r->worst, r->hfi,
	       r->flux, r->p.max_current / r->c.lo_current_max, r->lock, r->peak_speed, r->rev, r->done,
	       r->observer_ms, r->c.foc_sl_erpm_hfi * M_PI / 30., r->switches, r->c.lo_current_max,
	       r->c.foc_hfi_sat_current, r->channel + 1, r->pi, r->holds, r->fault, r->status,
	       r->torque[0] / fmax(r->target[0], 1.), r->torque[1] / fmax(r->target[1], 1.),
	       r->wrong[0] / fmax(r->target[0], 1.), r->wrong[1] / fmax(r->target[1], 1.),
	       r->sample_peak / r->c.lo_current_max, r->min_torque, r->p.inv.sample_delay * 1.e6,
	       r->p.inv.crossings[0], r->p.inv.crossings[1]);
	fflush(stdout);
}
#include "coast-isr.h"
#include "road-isr.h"
#include "stress-isr.h"
#include "brake-isr.h"
int main(int argc, char **argv) {
	(void)hfi_update; // Legacy HFI thread is idle on this profile.
	if (argc < 2)
		return 2;
	int channels = !strcmp(argv[1], "pair") ? 2 : 1;
	assert(channels <= BRIDGES);
	load_noise();
	load_map("data/lrk.bin");
	if (!strcmp(argv[1], "stress"))
		return stress_pickup();
	if (!strcmp(argv[1], "road"))
		return roads();
	if (!strcmp(argv[1], "brake"))
		return run_brakes();
	if (!strcmp(argv[1], "rolling"))
		return run_pickups();
	puts("motor,board,hz,low,mode,load,dir,profile,samples,goal,stop,rms,peak,hfi,flux,current_pu,"
	     "lock,speed,reverse,done,observer_ms,crossover,transitions,limit,reference,channel,pi,holds,"
	     "fault,status,"
	     "forward,reverse_torque,wrong_first,wrong_last,adc_pu,opposing_10ms,aperture_us,edges_v0,edges_v7");
	if (channels == 1 && strcmp(argv[1], "drives"))
		return 2;
	static run_t r[2];
	while (parse(r, 0)) {
		if (channels == 2) {
			if (!parse(r + 1, 1))
				return 2;
			r[1].delay = argc > 2 ? atoi(argv[2]) : 0;
		}
		setup_bridges(r, channels);
		int hz = r[0].c.foc_f_zv;
		for (int k = 0; k < hz * .6; k++) {
			float t = (float)k / hz;
			bool active = false;
			for (int i = 0; i < channels; i++) {
				update_command(r + i, k, t);
				active |= !r[i].done && !r[i].code;
			}
			if (!active)
				break;
			tick(r, channels, k, t, hz);
		}
		for (int i = 0; i < channels; i++)
			report(r + i, hz);
	}
	return ferror(stdin) || ferror(stdout);
}
