// SPDX-License-Identifier: GPL-3.0-or-later
// Repeatable duty, reversal and observer exercises using only saved controller data.
#define main drive_fixture_main
#include "normal.c"
#undef main
#include "mechanics.h"
#include "record.h"

static void restore_drive(controller_t *drive, const mc_configuration *saved, const setup_t *setup) {
	*drive = (controller_t){0};
	drive->algo = RESEARCH;
	drive->three = true;
	drive->conf = *saved;
	motor_all_state_t *m = &drive->motor;
	m->m_conf = &drive->conf;
	m->m_state = MC_STATE_RUNNING;
	m->m_control_mode = CONTROL_MODE_CURRENT;
	m->m_motor_state.v_bus = setup->bus;
	m->m_motor_state.max_duty = saved->l_max_duty;
	update_hfi_samples(saved->foc_hfi_samples, m);
	foc_precalc_svm(m, (uint32_t)(168000000.f / saved->foc_f_zv));
	foc_precalc_values(m);
	uint32_t mid = m->p_svm_top / 2;
	drive->applied = drive->write = (pwm_t){mid, mid, mid};
	drive->next_worker = .0005;
}

static void saved_setup(setup_t *s, plant_t *p, const mc_configuration *c) {
	s->r = c->foc_motor_r;
	s->ld = c->foc_motor_l - .5f * c->foc_motor_ld_lq_diff;
	s->lq = c->foc_motor_l + .5f * c->foc_motor_ld_lq_diff;
	s->pm = c->foc_motor_flux_linkage;
	s->max_current = c->lo_current_max;
	s->reference = c->foc_hfi_sat_current;
	s->bus = p->inv.bus;
	p->inv.dead = s->deadtime;
	assert(s->f_zv == c->foc_f_zv);
}
#ifdef HFI_LAB_LOW_SIDE
#define SHUNTS "low"
#else
#define SHUNTS "phase"
#endif

// Stress assemblies perturb the DC link independently of nominal motor
// voltage. Give all controllers the same bus reading and filter delay.
static void sample_bus(plant_t *p, motor_all_state_t *m, float voltage) {
	p->inv.bus = voltage * supply_ripple(p->time);
	ema_step(&m->m_motor_state.v_bus, p->inv.bus, m->p_alpha_v_bus);
}

enum { FLIP, WEAKEN, BRAKE, SINE, CHOP, RAMP, UNLOAD };
static const char *const commands[] = {"flip", "weaken", "brake", "sine", "chop", "ramp", "unload", NULL};

typedef struct {
	job_t job;
	int command, sampling;
	double fraction, speed, initial_angle, initial_speed, heat, seconds;
} drive_t;

static void setup_measured(controller_t *d, setup_t s, const mc_configuration *saved, float phase,
                           float speed) {
	bool fitted = saved->foc_cc_decoupling == FOC_CC_DECOUPLING_CROSS_BEMF;
	restore_drive(d, saved, &s);
	motor_all_state_t *m = &d->motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = m->m_conf;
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
	// The rotating frame needs the same PM voltage as a real coast
	// pickup. Subtract only the feed-forward term used by the drive.
	m->m_flux.angle = prev;
	m->m_flux.speed = speed;
	m->m_flux.psi_d = s.pm;
	m->m_flux.tracking = true;
	st->vq_int = speed * s.pm - (fitted ? foc_bemf(c, speed) : 0.f);
	control_current(m, m->p_dt);
}

// Corresponds to the skipped-sample update in mcpwm_foc_adc_int_handler.
static void interpolate(controller_t *d) {
	motor_all_state_t *m = &d->motor;
	motor_state_t *st = &m->m_motor_state;
	float phase =
	    st->phase + m->p_dt * (m->m_flux.tracking ? 1.25f * m->m_flux.speed : .5f * m->m_speed_est_fast);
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

static void evaluate_measured(drive_t *u, const mc_configuration *saved, bool fast) {
	job_t *j = &u->job;
	controller_t d;
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	shaft_load(&p, j->motor);
	bool ripple = stress_supply(j);
	s.bus = p.inv.bus;
	s.both_zero = u->sampling == FOC_CONTROL_SAMPLE_MODE_V0_V7;
	saved_setup(&s, &p, saved);
	double emf = hypot(s.pm, s.lq * s.max_current * u->fraction);
	double w = u->speed * fmin((fast ? .22 : .065) * s.f_zv, (fast ? .50 : .54) * s.bus / emf);
	double angle = j->angle * M_PI / 180.;
	p.driven = true;
	p.m.r *= u->heat;
	initialize(&p, angle, w);
	setup_measured(&d, s, saved, angle + u->initial_angle * M_PI / 180., w * u->initial_speed);
	d.adc_step = p.inv.adc_step;

	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = &d.conf;
	double sq = 0., peak = 0., bias = 0., isq = 0., torque = 0., dmean = 0., qmean = 0., vsq = 0.;
	double last_switch = 0., prev = 0., sampled_peak = 0., current_sq = 0.;
	int samples = 0, scored = 0, wrong = 0, clamped = 0, fault = 0;
	int ms = 2 * (int)lround(s.f_zv / 2000.);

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
			if (ripple)
				sample_bus(&p, m, s.bus);
			double raw[3];
			sample_adc(&p, v7, raw);
			longest_zero(m, preload, v7, raw[0], raw[1], raw[2]);
			if (n % ms == 0) {
				float duty = NORM2_f(st->mod_d, st->mod_q) * m->p_duty_norm;
				m->m_gamma_now = 4.f * c->foc_observer_gain *
				                 fmaxf(c->foc_observer_gain_slow, duty * st->v_bus / 40.f);
			}
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta, m->p_dt,
			                    &m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_phase_now_observer += m->m_pll_speed * m->p_dt * (.5f + c->foc_observer_offset);
			utils_norm_angle_rad(&m->m_phase_now_observer);
			st->phase = m->m_phase_now_observer;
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

			samples++;
			sampled_peak = fmax(sampled_peak, hypot(st->id, st->iq));
			peak = fmax(peak, fabs(e));
			if (!(isfinite(e) && isfinite(st->iq) && isfinite(m->m_observer_state.lambda_est) &&
			      isfinite(p.at.torque))) {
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
				if (t > last_switch + .010 && fabs(goal) > .15 * s.max_current &&
				    dir * p.at.torque < 0.) {
					wrong++;
				}
			}
		}

		switch_half(&p, preload, m->p_svm_top, v7, 1. / s.f_zv);
		if (p.outside || p.max_current > 1.5 * s.max_current || p.inv.early || p.inv.clipped) {
			fault = p.outside ? 3 : p.max_current > 1.5 * s.max_current ? 4 : p.inv.clipped ? 5 : 8;
			break;
		}
	}
	double inv = 1. / fmax(1, scored);
	printf("%s,%s,%d,%s,%.7g,%d,%s,%s,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%d,"
	       "%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,"
	       "%.7g\n",
	       j->motor, j->env, j->board, SHUNTS, s.f_zv, u->sampling, "fitted", commands[u->command],
	       u->fraction, u->speed, w, u->heat, u->initial_angle, u->initial_speed, u->seconds, fault,
	       scored, sqrt(sq * inv), peak, bias * inv, s.max_current, p.max_current,
	       p.max_current / s.max_current, clamped / fmax(1, samples), sqrt(isq * inv), dmean * inv,
	       qmean * inv, torque * inv, sqrt(vsq * inv), wrong, s.ld, s.lq, s.pm,
	       c->foc_motor_r * (1.f + m->m_flux.r_bias), sampled_peak / s.max_current,
	       sqrt(current_sq * inv), m->m_observer_state.lambda_est);
}

int main(int argc, char **argv) {
	if (argc != 2)
		return 2;
	bool fast = !strcmp(argv[1], "fast");
	if (!fast && strcmp(argv[1], "observer"))
		return 2;
	load_noise();
	load_map("data/lrk.bin");
	puts("motor,env,board,shunts,hz,sampling,method,test,current,speed,w,heat,angle0,w0,duration,stop,n,"
	     "rms,peak,bias,limit,amps,pu,clamp,iq_err,id,iq,torque,speed_err,wrong,ld,lq,pm,resistance,adc_"
	     "pu,irms,pm_fit");
	char line[1280];
	while (fgets(line, sizeof(line), stdin)) {
		mc_configuration c;
		job_t j = {.method = "new", .profile = "hold", .volts = 1.};
		int used = 0;
		if (sscanf(line, "%31s %31s %d %d %lf %n", j.motor, j.env, &j.seed, &j.board, &j.angle, &used) !=
		    5)
			return 2;
		if (!read_record(&c, line + used) || !valid_rate(c.foc_f_zv))
			return 2;
		j.freq = c.foc_f_zv;
		if (c.foc_observer_type != FOC_OBSERVER_SATURATED_FLUX)
			return 3;
		// Use the lab's published observer commands, in both directions.
		drive_t u = {.job = j, .sampling = c.foc_control_sample_mode, .seconds = .195};
		typedef struct {
			int cmd;
			double fraction, speed, error, scale, heat;
		} point_t;
		static const point_t nominal[] = {
		    {FLIP, .25, .14, 0, 1, 1},      {WEAKEN, .5, -.52, 0, 1, 1},
		    {FLIP, .8, -.14, 0, 1, 1},      {WEAKEN, 1, .14, 0, 1, 1},
		    {FLIP, 1, .52, 0, 1, 1},        {WEAKEN, 1, -.52, 0, 1, 1},
		    {RAMP, 1, .37, -9, .94, 1},     {CHOP, .8, -.37, 12, 1.04, 1},
		    {SINE, 1, -.14, -9, .94, 1.30}, {FLIP, 1, .14, 12, 1.04, 1.30},
		    {BRAKE, 1, .65, 0, 1, 1},       {UNLOAD, 1, -.65, -12, 1.04, 1.30}};
		static const point_t rapid[] = {{FLIP, .25, .93, 0, 1, 1},   {WEAKEN, 1, -.98, 0, 1, 1},
		                                {RAMP, .6, .92, -9, .94, 1}, {CHOP, .8, -.77, 12, 1.04, 1},
		                                {BRAKE, 1, .86, 0, 1, 1},    {UNLOAD, 1, -.93, -12, 1.04, 1.30}};
		const point_t *points = fast ? rapid : nominal;
		unsigned count = fast ? sizeof(rapid) / sizeof(*rapid) : sizeof(nominal) / sizeof(*nominal);
		for (unsigned k = 0; k < count; k++) {
			u.command = points[k].cmd;
			u.fraction = points[k].fraction;
			u.speed = points[k].speed * ((j.board / 1000) % 2 ? -1 : 1);
			u.initial_angle = points[k].error;
			u.initial_speed = points[k].scale;
			u.heat = points[k].heat;
			u.job.seed = j.seed + 400 + k;
			u.job.angle = fmod(j.angle + 71.68 * (k + 1), 360.);
			evaluate_measured(&u, &c, fast);
		}
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
