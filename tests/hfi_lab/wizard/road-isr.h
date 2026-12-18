// SPDX-License-Identifier: GPL-3.0-or-later
// A moving dynamometer with a voltage-only pickup. The production control
// loop receives the complete saved configuration and no phase/speed seed.
static void road(run_t *r, const run_t *src, int level, int sign) {
	*r = *src;
	r->dir = sign;
	r->sample_road = true;
	r->j.seed += 2 * level + sign;
	bool hot = level == 2;
	bool high = level >= 3;
	r->j.angle += 31.779 * (level + 1);
	r->load = level == 0 ? .40f : level == 3 ? .65f : 1.f;
	setup_bridges(r, 1);
	motor_all_state_t *m = &drive[0].motor;
	motor_state_t *st = &m->m_motor_state;
	hfi_foc_t *h = M_SAT(m);
	plant_t *p = &r->p;
	if (hot)
		p->m.r *= 1.3;
	mc_configuration *c = &r->c;
	const int hz = c->foc_f_zv;
	const double amps = r->load * c->lo_current_max;
	const double lq = c->foc_motor_l + .5 * c->foc_motor_ld_lq_diff;
	const double max_speed = fmin(.205 * hz, .50 * bus / hypot(c->foc_motor_flux_linkage, lq * amps));
	const double w = sign * (high ? (level == 3 ? .84 : .96) * max_speed
	                              : (level == 0 ? .42 : .72) * fmin(.065 * hz, max_speed));
	const double theta = (r->j.angle + 73.427 * sign) * M_PI / 180.;
	sample_coast(r, theta, w, .012);
	float off = m->m_speed_est_fast;
	int caught = 0, n = 0, observer_count = 0, wrong = 0;
	double sum = 0., peak = 0., sample = 0., avg_cmd = 0.;
	double torque[2] = {0.};
	int count[2] = {0};
	double integral = 0.;
	selected = 0;
	const double flip = .075, duration = .155;
	for (int k = 0; !r->code && k < duration * hz; ++k) {
		double t = k / (double)hz;
		// Apply a 4 ms ramp and an 8 ms reversal. No direct PI target,
		// override of motor saturation or bypass of the bus current limit.
		double demand = fmin(1., (t + .001) / .004) * fmax(-1., fmin(1., (flip - t) / .004));
		if (level == 2 || level == 3)
			demand = -demand;
		if (!(k % (hz / 1000))) {
			m->m_gamma_now = 4.f * c->foc_observer_gain *
			                 fmaxf(c->foc_observer_gain_slow, fabsf(st->duty_now) * st->v_bus / 40.f);
		}
		mcpwm_foc_set_current(sign * demand * amps);
		double omega = 2. * M_PI / .113;
		p->acceleration = (high ? .035 : .20) * w * omega * cos(omega * t);
		double ref = p->x.theta;
		if (!(k % 2))
			integral = p->wave.torque;
		tick(r, 1, k, t, hz);
		if (!k)
			caught = h->observer;
		sample = fmax(sample, st->i_abs);
		if (r->code)
			continue;
		// Integrate both halves of the PWM period. Keep the angle error
		// on the V0 current sample, before advancing the plant.
		if (k % 2) {
			if (fabs(t - flip) < .014 || t < .015)
				continue;
			double sense = demand * sign > 0. ? 1. : -1.;
			double rated = 1.5 * p->m.pairs * p->m.pm * amps;
			double ratio = sense * .5 * hz * (p->wave.torque - integral) / rated;
			int after = t > flip;
			torque[after] += ratio;
			count[after]++;
			avg_cmd += fabs(st->iq_target) / amps;
			if (ratio < 0.)
				wrong++;
			continue;
		}
		if (c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT && !h->observer && !h->locked)
			continue;
		double e = fabs(remainder(st->phase - ref, 2. * M_PI) * 180. / M_PI);
		if (e > peak)
			peak = e;
		if (!isfinite(e) || e > 90.) {
			r->code = 2;
			break;
		}
		if (t < .008)
			continue;
		n++;
		sum += e * e;
		if (h->observer || c->foc_sensor_mode != FOC_SENSOR_MODE_HFI_SAT)
			observer_count++;
	}
	if (!r->code && (!n || !count[0] || !count[1]))
		r->code = 6;
	printf("%s,%d,%d,%d,%d,%d,%d,%.3f,%.6g,%.6g,%d,%d,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%.6g,%.6g,%d,%"
	       "d,%d,%d,%d\n",
	       r->j.motor, r->j.board, HFI_SAT_LOW_SIDE, hz, level, sign, hot, r->load, w, off, caught,
	       r->code, n, sqrt(sum / fmax(n, 1)), peak, p->max_current / c->lo_current_max,
	       sample / c->lo_current_max, torque[0] / fmax(count[0], 1),
	       avg_cmd / fmax(count[0] + count[1], 1), wrong, torque[1] / fmax(count[1], 1),
	       fmin(1., observer_count / fmax(n, 1)), r->fault, r->status, r->switches, c->foc_sensor_mode,
	       c->foc_observer_type);
}
static int roads(void) {
	static run_t r[2], saved;
	puts("motor,board,low,hz,level,dir,hot,load,speed,off,caught,stop,n,rms,peak,current_pu,adc_pu,"
	     "torque,command,wrong,reverse,observer,fault,status,transitions,sensor,estimator");
	while (parse(&saved, 0)) {
		for (int level = 0; level < 5; ++level)
			for (int sign = -1; sign <= 1; sign += 2)
				road(r, &saved, level, sign);
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
