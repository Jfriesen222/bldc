// SPDX-License-Identifier: GPL-3.0-or-later
// Open bridges. Only the ADC sees the generated phase voltages, never the controller.
static vec_t linkage_at(plant_t *p, double theta) {
	plant_t rotor = *p;
	initialize(&rotor, theta, 0.);
	double c = cos(theta), s = sin(theta);
	return (vec_t){c * rotor.x.d - s * rotor.x.q, s * rotor.x.d + c * rotor.x.q};
}

// Emulator of the high-impedance divider on a three-phase floating star.
// The timer and DMA interrupt handlers see V0 and V7 at their normal rate.
static double coast_noise = 1.;
static void sample_terminal(run_t *r, double theta, double speed, double dt) {
	plant_t *p = &r->p;
	double step = fmax(3.3 * (getenv("HFI_BOARD") ? 70.2 : 41.2) / 2.2, 1.18 * bus) / 4095.;
	const double drop = .18;
	double h = .18 * dt;
	vec_t a = linkage_at(p, theta - .5 * speed * h);
	vec_t b = linkage_at(p, theta + .5 * speed * h);
	double v[3];
	phase_currents((vec_t){(b.x - a.x) / h, (b.y - a.y) / h}, v);
	double low = fmin(v[0], fmin(v[1], v[2]));
	for (int j = 0; j < 3; ++j) {
		double offset = coast_noise * (.5 - .5 * j + random_signed(&p->rng));
		double raw = (v[j] - fmin(0., low + drop)) / step + offset;
		double value = step * fmax(0., fmin(4095., round(raw)));
		phase[r->channel][j] = value;
		adc[r->channel][j] = r->c.foc_offsets_current[j];
	}
}

static void sample_coast(run_t *r, double angle, double speed, double duration) {
	plant_t *p = &r->p;
	double dt = 2. / r->c.foc_f_zv;
	for (int i = ceil(duration / dt); i > 0; --i) {
		double theta = angle - speed * i * dt;
		sample_terminal(r, theta, speed, dt);
		for (int half = 0; half < 2; ++half) {
			for (int j = 0; j < BRIDGES; ++j)
				timers[j].CR1 = half == j ? TIM_CR1_DIR : 0;
			mcpwm_foc_tim_sample_int_handler();
			posted = 0;
			loop_dt = 0.f;
			mcpwm_foc_adc_int_handler(NULL, 0);
			assert(!posted && !timers[0].enabled);
		}
	}
	initialize(p, angle, speed);
	p->max_current = 0.;
	p->acceleration = 0.;
}

static void setup_bridges(run_t *r, int channels) {
	memset(timers, 0, sizeof timers);
	memset(adc, 0, sizeof adc);
#ifdef HW_HAS_DUAL_MOTORS
	memset(m_sat_sub, 0, sizeof m_sat_sub);
#endif
	memset(phase, 0, sizeof phase);
	if (channels == 1 && BRIDGES == 2) {
		r[1] = r[0];
		r[1].channel = 1;
		for (int i = 0; i < 3; ++i)
			adc[1][i] = 2048.f;
	}
	for (int i = 0; i < BRIDGES; ++i)
		configure_run(r + i);
}

static void rolling(run_t *u, const run_t *in, int level, int sign) {
	static const double slow[] = {25., 95., 162.};
	*u = *in;
	u->dir = sign;
	u->load = .5f;
	setup_bridges(u, 1);
	motor_all_state_t *m = &drive[0].motor;
	hfi_foc_t *h = M_SAT(m);
	plant_t *p = &u->p;
	mc_configuration *c = &u->c;
	int hz = c->foc_f_zv;
	bool fast = level >= 3;
	double amps = u->load * c->lo_current_max;
	double lq = c->foc_motor_l + .5 * c->foc_motor_ld_lq_diff;
	double limit = bus / hypot(c->foc_motor_flux_linkage, lq * amps);
	double speed = sign * (fast ? fmin(.205 * hz, .485 * limit) * (level == 3 ? .4 : .96) : slow[level]);
	double theta = (u->j.angle + 73.427 * sign) * M_PI / 180.;
	sample_coast(u, theta, speed, .012);
	float coast_speed = m->m_speed_est_fast;
	float free_speed = m->m_speed_est_faster;
	bool caught = false, source = false;
	int valid = 0;
	double current = 0., sum = 0., worst = 0.;
	selected = 0;
	for (int k = 0; !u->code && k < .125 * hz; ++k) {
		double t = k / (double)hz;
		double ramp = fmin(1., (t + .001) / .003);
		mcpwm_foc_set_current(-sign * fmax(amps * ramp, c->cc_min_current));
		int before = u->samples;
		tick(u, 1, k, t, hz);
		if (!k)
			caught = h->observer;
		if (u->code && u->code != 2)
			break;
		if (!(k & 1) && (h->observer || h->locked)) {
			double e = fabs(remainder(m->m_motor_state.phase - (p->x.theta - speed / hz), 2. * M_PI) *
			                180. / M_PI);
			if (!source)
				u->last = t;
			source = true;
			if (t >= .004) {
				valid++;
				sum += e * e;
				current += -sign * p->at.iq / c->lo_current_max;
			}
			worst = fmax(worst, e);
			if (!isfinite(e) || e > 90.)
				u->code = 2;
		}
		if (k % 2 == 0 && u->samples > before && u->code == 2)
			worst = fmax(worst, u->worst);
		if (t >= (caught ? (fast ? .025 : .095) : (fast ? .120 : .100)))
			break;
	}
	if (!u->code && !valid)
		u->code = 6;
	printf("%s,%d,%d,%d,%d,%.4f,%.2f,%d,%d,%.5g,%.5g,%.5g,%.5g,%.5g,%u,%d,%d,%.6g,%.6g,%d,%d,%.6g\n",
	       u->j.motor, u->j.board, HFI_SAT_LOW_SIDE, hz, fast, speed, u->load, u->code, caught, worst,
	       sqrt(sum / fmax(valid, 1)), p->max_current / c->lo_current_max, current / fmax(valid, 1),
	       u->last, u->fault, u->status, u->switches, coast_speed, free_speed, u->pi, u->holds,
	       u->sample_peak / c->lo_current_max);
}

static int run_pickups(void) {
	static run_t r[2], saved;
	puts("motor,board,low,hz,fast,speed,load,stop,caught,peak,rms,current_pu,brake_iq,delay,fault,status,"
	     "transitions,speed_est,faster,pi,holds,adc_pu");
	while (parse(&saved, 0)) {
		for (int level = 0; level < 5; ++level) {
			for (int sign = -1; sign <= 1; sign += 2)
				rolling(r, &saved, level, sign);
		}
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
