// SPDX-License-Identifier: GPL-3.0-or-later
// Compare the ordinary FOC observers on the same simulated controllers.
// The dynamometer forces speed. After the common initial condition only
// ADC samples, timer compares and the current command enter the controller.
#include "cases.h"
#include "foc_flux_calibration.h"
#include "firmware.c"
#include <stdio.h>

// The limit on the sum of the phase currents in foc_raw.c
static float raw_sum_limit(float amps_per_count) {
	float allowance = 48.f * amps_per_count;
	return allowance > 4.5f ? allowance : 4.5f;
}

#ifdef HFI_LAB_LOW_SIDE
#define SHUNTS "low"
#else
#define SHUNTS "phase"
#endif

typedef struct {
	job_t job;
	double loss, margin, resistance, current, r_fit, dead, percent, drop, peak, elapsed;
	int result, measured;
} assembly_t;

// Stress assemblies perturb the DC link independently of nominal motor
// voltage. Give all controllers the same bus reading and filter delay.
static void sample_bus(plant_t *p, motor_all_state_t *m, float voltage) {
	p->inv.bus = voltage * supply_ripple(p->time);
	ema_step(&m->m_motor_state.v_bus, p->inv.bus, m->p_alpha_v_bus);
}

static void free_shaft(plant_t *p, double angle) {
	p->driven = false;
	p->friction = rc_motor(p->m.model) ? 4.7e-6 : .00015;
	initialize(p, angle * M_PI / 180., 0.);
}

// Reproduce the steps, current controller and 1 ms readings used by
// measure_r_l_imax() and mcpwm_foc_measure_resistance(). The optional
// higher integral gain models a board set up for a large dead-time loss.
static bool resistance(assembly_t *a, bool standard) {
	controller_t d;
	plant_t p;
	setup_t s;
	prepare(&a->job, &p, &s);
	bool ripple = stress_supply(&a->job);
	s.bus = p.inv.bus;
	free_shaft(&p, a->job.angle);
	s.f_zv = 10000.f;
	configure(&d, s, 0.f);
	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	m->m_pwm_mode = FOC_PWM_ENABLED;
	m->m_using_encoder = false;
	st->phase_cos = 1.f;
	d.conf.foc_current_kp = .0005f;
	d.conf.foc_current_ki = 1.f;
	float target = fmaxf(MCCONF_L_CURRENT_MAX / 50.f, 1.1f * MCCONF_CC_MIN_CURRENT);
	if (!standard) {
		// Reach the nominal switching drop during the first 200 ms ramp.
		d.conf.foc_current_ki = fmaxf(1.f, 12.f * s.bus * s.deadtime * s.f_zv / target);
	}
	bool last = false;
	for (;;) {
		int wait = (int)ceilf(fmaxf(0.f, target - st->iq_target - .001f) * 200.f / target) + 50;
		float amps = 0.f, volts = 0.f;
		for (int ms = 0; ms < wait + (last ? 100 : 5); ms++) {
			utils_step_towards(&st->iq_target, target, target / 200.f);
			for (int i = 0; i < 5; i++) {
				pwm_t preload = d.write;
				if (ripple) sample_bus(&p, m, s.bus);
				double abc[3];
				sample_adc(&p, false, abc);
				longest_zero(m, preload, false, abc[0], abc[1], abc[2]);
				control_current(m, m->p_dt);
				switch_half(&p, preload, m->p_svm_top, false, 1. / s.f_zv);
				switch_half(&p, d.write, m->p_svm_top, true, 1. / s.f_zv);
			}
			if (ms >= wait) {
				amps += hypotf(st->id, st->iq);
				volts += hypotf(st->vd, st->vq);
			}
		}
		if (!(amps > 0.f && volts > 0.f) || p.outside || p.inv.clipped || p.inv.early) {
			return false;
		}
		if (last) {
			a->resistance = volts / amps;
			a->current = target;
			return isfinite(a->resistance);
		}
		if (1.5 * target * target * volts >= amps * a->loss / 5. || 1.5 * target >= MCCONF_L_CURRENT_MAX) {
			last = true;
		} else {
			target *= 1.5f;
		}
	}
}

// Apply the same sample checks as the MK3 firmware. Use the voltage
// and current range of each simulated inverter, including the 660 V cases.
static bool current_ok(const double *abc, float current, float sum_limit) {
	double a = (2. * abc[0] - abc[1] - abc[2]) / 3.;
	double b = (abc[1] - abc[2]) * ONE_BY_SQRT3;
	double limit = .96 * current;
	return a * a + b * b <= limit * limit && fabs(abc[0] + abc[1] + abc[2]) < sum_limit &&
			fabs(abc[0]) < limit + 1. && fabs(abc[1]) < limit + 1. && fabs(abc[2]) < limit + 1.;
}

static float probe_room(unsigned top, float bus) {
	float room = .94f * (1.f - 1920.f / top) * ONE_BY_SQRT3 * bus;
	return getenv("MK3_BUS") ? fminf(.94f * 9.f, room) : room;
}

// The sensorless calibration runs separately from the HFI profile. Both
// the voltage reconstruction and the plant use the rounded timer compares.
static void calibrate(assembly_t *a, bool standard, bool paired, float probe_scale) {
	if (!resistance(a, standard)) {
		a->result = 1;
		return;
	}
	job_t *j = &a->job;
	measurement_t l = detect_at(j, a->current, a->resistance, false);
	j->ld = l.ld;
	j->lq = l.lq;
	if (!(l.ld > 0 && l.lq > 0)) {
		a->result = 2;
		return;
	}
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	bool ripple = stress_supply(j);
	s.bus = p.inv.bus;
	free_shaft(&p, j->angle + 103.);
	s.r = a->resistance;
	controller_t d;
	configure(&d, s, 0.f);
	unsigned top = d.motor.p_svm_top;
	float dt = 2.f / s.f_zv;
	float limit = paired ? s.max_current : sqrtf(a->loss / (1.5f * s.r));
	if (getenv("MK3_BUS")) {
		limit = fminf(120.f, limit);
	}
	float room = probe_room(top, s.bus);
	foc_flux_test_t test;
	if (!foc_flux_begin(&test, dt, limit, room, s.ld, s.lq, s.pm, s.r)) {
		a->result = 3;
		return;
	}
	// A bench-only sweep changes the q probe independently of the DC
	// alignment. Reserve no more than the simulated overload envelope.
	if (probe_scale != 1.f) {
		test.current = fminf(limit * probe_scale, a->margin);
		if (probe_scale > 1.f) {
			limit = fmaxf(limit, a->margin);
		}
	}
	float sum_limit = raw_sum_limit(p.inv.adc_step);
	a->result = 4;
	for (int tick = 0; tick * dt < 3.6f; tick++) {
		if (ripple) sample_bus(&p, &d.motor, s.bus);
		double abc[3];
		sample_adc(&p, false, abc);
		if (!current_ok(abc, limit, sum_limit)) {
			a->result = 6;
			break;
		}
		float ia = (2.f * abc[0] - abc[1] - abc[2]) / 3.f;
		float ib = (abc[1] - abc[2]) * ONE_BY_SQRT3;
		float x, y;
		float scale = (float)p.inv.bus / top;
		float va = scale * (2.f * d.write.a - d.write.b - d.write.c) / 3.f;
		float vb = scale * ((float)d.write.b - d.write.c) * ONE_BY_SQRT3;
		foc_flux_result status = foc_flux_step(&test, p.inv.bus, ia, ib, va, vb, &x, &y);
		a->elapsed = (tick + 1) * dt;
		if (status != FLUX_MEASURING) {
			float low, drop;
			if (status == FLUX_COMPLETE && foc_flux_fit(&test, &low, &drop)) {
				a->result = 0;
				a->percent = low;
				a->drop = roundf(1000.f * drop) * .001f;
				a->r_fit = test.resistance;
				a->dead = test.dead_us;
				a->measured = test.probe > 0.f;
			}
			break;
		}
		pwm_t old = d.write;
		float k = 1.5f / d.motor.m_motor_state.v_bus;
		foc_svm(k * x, k * y, &d.motor, &d.write.a, &d.write.b, &d.write.c);
		switch_half(&p, old, top, false, .5 * dt);
#ifdef HW_HAS_PHASE_SHUNTS
		sample_adc(&p, true, abc);
		if (!current_ok(abc, limit, sum_limit)) {
			a->result = 7;
			a->peak = p.max_current;
			break;
		}
#endif
		switch_half(&p, d.write, top, true, .5 * dt);
		a->peak = p.max_current;
		if (p.outside || p.inv.clipped || p.inv.early || !(p.max_current < limit)) {
			a->result = 5;
			break;
		}
	}
}

// Feed both free-shaft measurements straight into the reversal test.
// Keep the detector's Ld and Lq. Only the flux observer applies the low
// frequency correction to Lq.
static void pair(assembly_t *a) {
	job_t *j = &a->job;
	strcpy(j->method, "new");
	strcpy(j->profile, "hold");
	j->seed++;
	j->angle += 157.;
	if (a->result || commission(j, false, false)) {
		fprintf(stderr, "%s %s calibration failed\n", j->motor, j->env);
		exit(1);
	}
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	printf("%s %.0f %.1f %.9g %.9g %.9g %.9g %.0f %.3f %.1f %d %d %.9g %.9g\n",
			j->env, s.f_zv, s.max_current, j->ld, j->lq, a->r_fit, a->dead, a->percent,
			a->drop, s.reference, j->cal.mode + 1, j->cal.invert, j->cal.a, j->cal.b);
}

static void identify(bool standard, bool paired, float probe_scale) {
	if (!paired) {
		puts("motor,env,seed,board,angle,rate,loss,margin,r,probe,ld,lq,code,pulsed,r_fit,dead_us,lq_pct,drop,peak,seconds");
	}
	char line[384];
	while (fgets(line, sizeof(line), stdin)) {
		assembly_t a = {.job = {.method = "encoder", .profile = "warm_hold", .gain = .3, .volts = 1.}};
		job_t *j = &a.job;
		if (sscanf(line, "%31s %31s %d %d %lf %lf %lf %lf", j->motor, j->env, &j->seed, &j->board,
				&j->angle, &j->freq, &a.loss, &a.margin) != 8 || !valid_rate(j->freq)) {
			fprintf(stderr, "Invalid assembly %s", line);
			exit(2);
		}
		// Commission before demagnetization for the drift test.
		bool drift = !strcmp(j->motor, "drift");
		if (drift) {
			strcpy(j->motor, "skate");
		}
		calibrate(&a, standard, paired, probe_scale);
		if (paired) {
			pair(&a);
			continue;
		}
		if (drift) {
			strcpy(j->motor, "drift");
		}
		printf("%s,%s,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
				j->motor, j->env, j->seed, j->board, j->angle, j->freq, a.loss, a.margin, a.resistance,
				a.current, j->ld, j->lq, a.result, a.measured, a.r_fit, a.dead, a.percent, a.drop, a.peak, a.elapsed);
	}
}

// Every recipe sees the same motor measurements and current command.
// Matched runs isolate the new observer from the improvement in voltage
// reconstruction, the R estimate, and feedforward in the PI controller.
enum { CURVE = -1, STOCK, FACTOR, LAMBDA, BOTH, MATCHED, LINEAR, NOMINAL, ADAPTIVE, FITTED, ENCODED };
static const char *const recipes[] = {
		"stock", "factor", "lambda", "both", "matched", "linear", "nominal", "adaptive", "fitted", "encoder", NULL};
enum { FLIP, WEAKEN, BRAKE, SINE, CHOP, RAMP, UNLOAD };
static const char *const commands[] = {"flip", "weaken", "brake", "sine", "chop", "ramp", "unload", NULL};

// Optional baseline setting for the exhaustive stock comparison.
typedef struct {
	int observer, mode, percent;
	char name[32];
} setting_t;

typedef struct {
	assembly_t fit;
	const setting_t *setting;
	int command, sampling;
	double fraction, speed, initial_angle, initial_speed, heat, seconds;
} drive_t;

static int lookup(const char *key, const char *const *names) {
	for (int i = 0; names[i]; i++) {
		if (!strcmp(names[i], key)) {
			return i;
		}
	}
	fprintf(stderr, "Unknown option %s\n", key);
	exit(2);
}

static void setup_drive(controller_t *d, setup_t s, const drive_t *u, int recipe, float phase, float speed) {
	const assembly_t *a = &u->fit;
	bool fitted = recipe >= MATCHED;
	bool nonlinear = recipe >= LINEAR;
	s.r = fitted ? a->r_fit : a->resistance;
	configure(d, s, phase);
	motor_all_state_t *m = &d->motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = m->m_conf;
	c->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	c->foc_control_sample_mode = u->sampling;
	c->foc_observer_type = nonlinear ? FOC_OBSERVER_SATURATED_FLUX : FOC_OBSERVER_MXLEMMING_LAMBDA_COMP;
	c->foc_cc_decoupling = fitted ? FOC_CC_DECOUPLING_CROSS_BEMF : FOC_CC_DECOUPLING_DISABLED;
	c->foc_sat_comp_mode = 0;
	c->foc_flux_drop = 0.f;
	if (fitted) {
		c->foc_dt_us = a->dead;
	}
	if (nonlinear) {
		c->foc_flux_lq = recipe == NOMINAL ? 111 : (uint8_t)a->percent;
		// The drop also turns on the tracking of the magnet flux. The old
		// LAMBDA mode without the factor has no setting of its own any more.
		c->foc_flux_drop = recipe == LINEAR ? 0.f : recipe == NOMINAL ? .106f : a->drop;
	}
	// The saturation compensation of the stock observers is now the model of
	// foc_sat_iq and the others, which these motors have no parameters for.
	// FACTOR, LAMBDA and BOTH run as STOCK.
	if (u->setting) {
		c->foc_observer_type = u->setting->observer;
		c->foc_sat_comp_mode = u->setting->mode;
	}
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
	c->foc_observer_gain = 1e3f / SQ(s.pm);
	c->foc_observer_gain_slow = MCCONF_FOC_OBSERVER_GAIN_SLOW;
	foc_precalc_values(m);
	m->m_gamma_now = 4.f * c->foc_observer_gain * c->foc_observer_gain_slow;
	m->m_pwm_mode = FOC_PWM_ENABLED;
	m->m_using_encoder = false;
	m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = speed;

	// Emulate a running handover with a configurable initial error.
	// Prime the previous PWM pulse and the stock modulation low pass.
	float step = speed * m->p_dt;
	float prev = phase - step;
	utils_norm_angle_rad(&prev);
	m->m_phase_now_observer = m->m_phase_before_speed_est = m->m_pll_phase = st->phase = prev;
	utils_fast_sincos_better(prev, &st->phase_sin, &st->phase_cos);
	m->m_observer_state.lambda_est = s.pm;
	m->m_observer_state.x1 = s.pm * cosf(phase - .5f * step);
	m->m_observer_state.x2 = s.pm * sinf(phase - .5f * step);
	float k = fminf(1.f, .01f + fabsf(speed) * (.99f * 60.f / (2.f * M_PI * 10000.f)));
	float x = 1.f - (1.f - k) * cosf(step), y = (1.f - k) * sinf(step);
	float norm = speed * s.pm * (1.5f / s.bus) * k / (x * x + y * y);
	st->mod_alpha_filter = norm * (y * cosf(prev - step) - x * sinf(prev - step));
	st->mod_beta_filter = norm * (x * cosf(prev - step) + y * sinf(prev - step));
	st->vq_int = fitted ? 0.f : speed * s.pm;
	control_current(m, m->p_dt);
}

// Corresponds to the skipped-sample update in mcpwm_foc_adc_int_handler.
static void interpolate(controller_t *d) {
	motor_all_state_t *m = &d->motor;
	motor_state_t *st = &m->m_motor_state;
	float phase = foc_flux_interpolate(m, m->p_dt);
	utils_norm_angle_rad(&phase);
	float s, c;
	utils_fast_sincos_better(phase, &s, &c);
	st->phase_sin = s;
	st->phase_cos = c;
	st->mod_alpha_raw = c * st->mod_d - s * st->mod_q;
	st->mod_beta_raw = c * st->mod_q + s * st->mod_d;
	foc_svm(st->mod_alpha_raw, st->mod_beta_raw, m, &d->write.a, &d->write.b, &d->write.c);
}

static void request(const drive_t *u, motor_state_t *st, double t, double limit) {
	double d = 0., q = copysign(u->fraction * limit, u->speed);
	double ramp = fmin(1., fmax(0., (t - .006) / .012));
	switch (u->command) {
	case FLIP:
	case BRAKE:
		if ((t > .074) != (u->command == BRAKE)) {
			q = -q;
		}
		break;
	case WEAKEN:
		d = -.42 * fabs(q) * fmin(1., fmax(0., (t - .040) / .028));
		q *= .90;
		break;
	case SINE:
		d = -.175 * fabs(q) * (1. + cos(31. * t));
		q *= sin(38. * t);
		break;
	case CHOP:
		q *= cos(53. * t) > 0. ? 1. : -1.;
		break;
	case UNLOAD:
		q *= t < .090 ? 1. : .08;
		break;
	case RAMP:
		break;
	}
	st->id_target = d * ramp;
	st->iq_target = q * ramp;
}

static void evaluate_drive(drive_t *u, int recipe, bool trace, bool fast) {
	assembly_t *a = &u->fit;
	job_t *j = &a->job;
	controller_t d;
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	bool ripple = stress_supply(j);
	s.bus = p.inv.bus;
	s.both_zero = u->sampling == FOC_CONTROL_SAMPLE_MODE_V0_V7;
	s.max_current = a->margin;
	// Same operating point for all recipes, including the stock ones.
	double emf = hypot(s.pm, s.lq * s.max_current * u->fraction);
	double w = u->speed * fmin((fast ? .22 : .065) * s.f_zv, (fast ? .50 : .54) * s.bus / emf);
	double angle = j->angle * M_PI / 180.;
	p.driven = true;
	p.m.r *= u->heat;
	initialize(&p, angle, w);
	setup_drive(&d, s, u, recipe, angle + u->initial_angle * M_PI / 180., w * u->initial_speed);
	d.adc_step = p.inv.adc_step;

	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = &d.conf;
	double sq = 0., peak = 0., bias = 0., isq = 0., torque = 0., dmean = 0., qmean = 0., vsq = 0.;
	double last_switch = 0., prev = 0., sampled_peak = 0., current_sq = 0.;
	int samples = 0, scored = 0, wrong = 0, clamped = 0, fault = 0;
	int ms = 2 * (int)lround(s.f_zv / 2000.);
	if (trace) {
		fprintf(stderr, "time,err,cmd,id,iq,torque,omega,estimate,pm,r,vd,vq,phi_d,phi_q\n");
	}

	for (int n = 0; n < u->seconds * s.f_zv; n++) {
		bool v7 = n & 1;
		double t = n / (double)s.f_zv;
		double rate = 2. * M_PI / .113;
		p.acceleration = (fast ? .075 : .31) * w * rate * cos(rate * t);
		pwm_t preload = d.write;
		if (v7 && !s.both_zero) {
			if (u->sampling == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL) {
				interpolate(&d);
			}
		} else {
			if (ripple) sample_bus(&p, m, s.bus);
			double raw[3];
			sample_adc(&p, v7, raw);
			longest_zero(m, preload, v7, raw[0], raw[1], raw[2]);
			if (n % ms == 0) {
				float duty = NORM2_f(st->mod_d, st->mod_q) * m->p_duty_norm;
				m->m_gamma_now = 4.f * c->foc_observer_gain *
						fmaxf(c->foc_observer_gain_slow, duty * st->v_bus / 40.f);
			}
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta,
					m->p_dt, &m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_phase_now_observer += m->m_pll_speed * m->p_dt * (.5f + c->foc_observer_offset);
			utils_norm_angle_rad(&m->m_phase_now_observer);
			st->phase = m->m_phase_now_observer;
			if (recipe == ENCODED) {
				st->phase = m->m_flux.angle = remainder(p.x.theta, 2. * M_PI);
				m->m_flux.speed = p.x.speed;
			}
			utils_fast_sincos_better(st->phase, &st->phase_sin, &st->phase_cos);
			request(u, st, t, s.max_current);
			st->max_duty = c->l_max_duty;
			control_current(m, m->p_dt);
			speed_update(m, st->phase);
			double e = remainder(st->phase - p.x.theta, 2. * M_PI) * (180. / M_PI);
			double goal = st->iq_target;
			if (prev * goal < 0.) {
				last_switch = t;
			}
			prev = goal;

			if (trace) {
				fprintf(stderr, "%.8g,%.6g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n",
						t, e, goal, p.at.id, p.at.iq, p.at.torque, p.x.speed, m->m_speed_est_fast,
						m->m_observer_state.lambda_est, c->foc_motor_r * (1.f + m->m_flux.r_bias),
						st->vd, st->vq, p.x.d, p.x.q);
			}
			samples++;
			sampled_peak = fmax(sampled_peak, hypot(st->id, st->iq));
			peak = fmax(peak, fabs(e));
			if (!(isfinite(e) && isfinite(st->iq) && isfinite(m->m_observer_state.lambda_est)
					&& isfinite(p.at.torque))) {
				fault = 1;
				break;
			}
			if (fabs(e) > 90.) {
				fault = 2;
				break;
			}
			if (NORM2_f(st->mod_d, st->mod_q) * m->p_duty_norm >= .99f * st->max_duty) {
				clamped++;
			}
			// Include current steps in the RMS score. Only omit the initial
			// observer transient. A slip or current trip counts from t=0.
			if (t >= .020) {
				double dir = goal >= 0. ? 1. : -1.;
				scored++;
				sq += e * e;
				current_sq += SQ(p.at.id) + SQ(p.at.iq);
				bias += dir * e;
				isq += SQ((p.at.iq - goal) / s.max_current);
				dmean += p.at.id;
				qmean += dir * p.at.iq;
				torque += dir * p.at.torque;
				vsq += SQ((m->m_speed_est_fast - p.x.speed) / w);
				if (t > last_switch + .010 && fabs(goal) > .15 * s.max_current && dir * p.at.torque < 0.) {
					wrong++;
				}
			}
		}

		switch_half(&p, preload, m->p_svm_top, v7, 1. / s.f_zv);
		if (p.outside || p.max_current > 1.5 * s.max_current || p.inv.early || p.inv.clipped) {
			fault = p.outside ? 3 : p.max_current > 1.5 * s.max_current ? 4 : 5;
			break;
		}
	}
	double inv = 1. / fmax(1, scored);
	printf("%s,%s,%d,%s,%.7g,%d,%s,%s,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%d,"
			"%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n",
			j->motor, j->env, j->seed, SHUNTS, s.f_zv, u->sampling,
			u->setting ? u->setting->name : recipes[recipe], commands[u->command],
			u->fraction, u->speed, w, u->heat, u->initial_angle, u->initial_speed, u->seconds, fault, scored,
			sqrt(sq * inv), peak, bias * inv, s.max_current, p.max_current, p.max_current / s.max_current,
			clamped / fmax(1, samples), sqrt(isq * inv), dmean * inv, qmean * inv, torque * inv, sqrt(vsq * inv),
			wrong, s.ld, s.lq, s.pm, c->foc_motor_r * (1.f + m->m_flux.r_bias),
			sampled_peak / s.max_current, sqrt(current_sq * inv), m->m_observer_state.lambda_est);
}

// Compare the production fit to the programmed motor at standstill.
// Average +/-Iq over a slot period so neither phase offsets nor cogging
// masquerade as a change of the secant. Keep the d-axis flux shift separate.
static bool reference(const machine_t *m, double iq, vec_t *mean) {
	const int steps = 24;
	double d = 0., q = 0.;
	for (int j = 0; j < steps; j++) {
		double theta = j * M_PI / (3. * steps);
		vec_t a, b;
		if (!static_flux(*m, theta, iq, &a) || !static_flux(*m, theta, -iq, &b)) {
			return false;
		}
		d += a.x + b.x;
		q += a.y - b.y;
	}
	*mean = (vec_t){d / (2 * steps), q / (2 * steps)};
	return true;
}

static void curve(drive_t *u) {
	assembly_t *a = &u->fit;
	job_t *j = &a->job;
	// The drift case reuses the calibration made before the magnet changed.
	job_t test = *j;
	if (!strcmp(test.motor, "drift")) {
		strcpy(test.motor, "skate");
	}
	plant_t p;
	setup_t s;
	controller_t d;
	prepare(&test, &p, &s);
	setup_drive(&d, s, u, FITTED, 0.f, 0.f);
	foc_flux_state_t f = d.motor.m_flux;
	setup_drive(&d, s, u, NOMINAL, 0.f, 0.f);
	foc_flux_state_t nominal = d.motor.m_flux;
	vec_t rest;
	if (!reference(&p.m, 0., &rest)) {
		fprintf(stderr, "%s has no zero-current reference\n", j->motor);
		exit(2);
	}
	double limit = sqrt(a->loss / (1.5 * a->resistance));
	// Match both the current and the volt-second limit of the optional
	// short swing. The last two reference points always use the full range.
	if (getenv("MK3_BUS")) {
		limit = fmin(120., limit);
	}
	double swing = limit;
	if (s.lq * limit < .65 * s.pm && s.lq < 2. * s.ld) {
		float room = probe_room(d.motor.p_svm_top, p.inv.bus);
		swing = fmin(.9 * limit, 10. * room * (2. / s.f_zv) / s.lq);
	}
	double currents[] = {.03 * a->margin, .30 * swing, .70 * swing, .80 * a->margin, a->margin};
	for (int k = 0; k < 5; k++) {
		double i = currents[k];
		vec_t real;
		bool valid = reference(&p.m, i, &real);
		double t = 1. / sqrt(1. + f.knee * i * i);
		double lq = f.leak + (f.lq - f.leak) * t;
		double pd = -f.cross * f.lq * t * i * i / (1. + t);
		double generic = nominal.leak + (nominal.lq - nominal.leak) / sqrt(1. + nominal.knee * i * i);
		printf("%s,%s,%d,%s,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
				j->motor, j->env, j->seed, SHUNTS, a->measured, k, valid, i, a->margin, s.lq,
				f.lq, generic, lq, valid ? real.y / i : NAN, pd, valid ? real.x - rest.x : NAN,
				rest.x, a->peak);
	}
}

static void run(int recipe, bool trace, bool fast, const setting_t *setting) {
	if (recipe == CURVE) {
		puts("motor,env,seed,shunts,pulsed,point,valid,iq,limit,wizard,linear,nominal,fit,actual,d_fit,d_actual,pm,peak");
	} else {
		puts("motor,env,seed,shunts,hz,sampling,method,test,current,speed,w,heat,angle0,w0,duration,stop,n,"
			"rms,peak,bias,limit,amps,pu,clamp,iq_err,id,iq,torque,speed_err,wrong,ld,lq,pm,resistance,adc_pu,irms,pm_fit");
	}
	char line[512], command[32];
	while (fgets(line, sizeof(line), stdin)) {
		drive_t u = {.setting = setting, .fit.job = {.method = "encoder", .profile = "warm_hold", .gain = .3, .volts = 1.}};
		assembly_t *a = &u.fit;
		job_t *j = &a->job;
		int fields = sscanf(line, "%31s %31s %d %d %lf %lf %lf %lf %lf %lf %lf %lf %d %d %lf %lf %lf %lf %lf %lf "
				"%31s %d %lf %lf %lf %lf %lf %lf", j->motor, j->env, &j->seed, &j->board, &j->angle, &j->freq,
				&a->loss, &a->margin, &a->resistance, &a->current, &j->ld, &j->lq, &a->result, &a->measured,
				&a->r_fit, &a->dead, &a->percent, &a->drop, &a->peak, &a->elapsed, command,
				&u.sampling, &u.fraction, &u.speed, &u.initial_angle, &u.initial_speed, &u.heat, &u.seconds);
		bool valid = fields == (recipe == CURVE ? 20 : 28) && valid_rate(j->freq) && !a->result && a->resistance > 0. &&
				a->r_fit > 0. && j->ld > 0. && j->lq > 0. && a->margin > 0.;
		if (recipe == CURVE && valid) {
			curve(&u);
			continue;
		}
		if (!valid || !(u.heat > 0. && u.seconds > .02 && u.seconds <= 10. && fabs(u.speed) > 0.) ||
				u.sampling < 0 || u.sampling > 2) {
			fprintf(stderr, "Invalid input or failed identification %s", line);
			exit(2);
		}
#ifdef HFI_LAB_LOW_SIDE
		if (u.sampling == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
			fprintf(stderr, "V7 sampling needs phase shunts\n");
			exit(2);
		}
#endif
		u.command = lookup(command, commands);
		evaluate_drive(&u, recipe, trace, fast);
	}
}

int main(int argc, char **argv) {
	load_noise();
	load_map("data/lrk.bin");
	if (argc == 2 && (!strcmp(argv[1], "identify") || !strcmp(argv[1], "stock-identify") ||
			!strcmp(argv[1], "pair"))) {
		identify(!strcmp(argv[1], "stock-identify"), !strcmp(argv[1], "pair"), 1.f);
		return 0;
	}
	if (argc == 3 && !strcmp(argv[1], "probe") && !getenv("MK3_BUS")) {
		char *end;
		float scale = strtof(argv[2], &end);
		if (*end || !(scale >= .5f && scale <= 1.25f)) {
			fprintf(stderr, "Probe multiplier must be between 0.5 and 1.25\n");
			return 2;
		}
		identify(false, false, scale);
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "curve")) {
		run(CURVE, false, false, NULL);
		return 0;
	}
	if ((argc == 3 || argc == 4) && (!strcmp(argv[1], "run") || !strcmp(argv[1], "trace") || !strcmp(argv[1], "fast"))) {
		int recipe = lookup(argv[2], recipes);
		setting_t s;
		if (argc == 4) {
			char extra;
			if ((recipe != STOCK && recipe != MATCHED) ||
					sscanf(argv[3], "o%1dm%1df%3d%c", &s.observer, &s.mode, &s.percent, &extra) != 3 ||
					s.observer > FOC_OBSERVER_MXV_LAMBDA_COMP_LIN || s.mode > 15 ||
					s.percent < 0 || s.percent > 100) {
				fprintf(stderr, "Expected stock or matched with o<observer>m<mode>f<percent>\n");
				return 2;
			}
			snprintf(s.name, sizeof(s.name), "%s-o%dm%df%d", recipes[recipe], s.observer, s.mode, s.percent);
		}
		run(recipe, !strcmp(argv[1], "trace"), !strcmp(argv[1], "fast"), argc == 4 ? &s : NULL);
		return 0;
	}
	fprintf(stderr, "Expected identify, stock-identify, pair, probe <scale>, curve, fast <recipe>, run <recipe> or trace <recipe>\n");
	return 2;
}
