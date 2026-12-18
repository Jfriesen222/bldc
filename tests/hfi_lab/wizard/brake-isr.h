// SPDX-License-Identifier: GPL-3.0-or-later
// Current reversal requests reverse torque. A brake request must instead
// settle the shaft. Drive the firmware brake entry point on a free rotor.
static void brake_trial(run_t *r, int dir) {
	r->dir = dir;
	r->sample_road = true;
	setup_bridges(r, 1);
	motor_all_state_t *m = &drive[0].motor;
	plant_t *p = &r->p;
	int hz = m->m_conf->foc_f_zv;
	double amps = r->load * r->c.lo_current_max;
	double theta = (r->j.angle + 73.427 * dir) * M_PI / 180.;
	selected = 0;
	sample_coast(r, theta, 0., .012);
	p->driven = false;

	int brake_at = -1;
	double start = 0., top = 0., retreat = 0., reverse_speed = 0.;
	for (int k = 0; k < hz * .65 && !r->code; k++) {
		float t = (float)k / hz;
		if (brake_at >= 0 && k - brake_at >= 3 * hz / 10)
			break;
		if (k % (hz / 1000) == 0) {
			if (!r->lock || t < r->lock + .05f) {
				mcpwm_foc_set_current(dir * amps);
			} else {
				if (brake_at < 0) {
					start = dir * p->x.speed;
					top = dir * p->x.theta;
					brake_at = k;
				}
				mcpwm_foc_set_brake_current(amps);
			}
			timer_update(m, .001f);
		}
		tick(r, 1, k, t, hz);
		if (brake_at >= 0) {
			top = fmax(top, dir * p->x.theta);
			retreat = fmax(retreat, top - dir * p->x.theta);
			reverse_speed = fmax(reverse_speed, -dir * p->x.speed);
		}
	}

	// Signed speeds in electrical rad/s, relative to the initial command.
	// The rotor's mechanical travel includes rebound from the load.
	printf("%s,%d,%d,%d,%d,%.3f,%d,%d,%d,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
	       r->j.motor, r->j.board, hz, HFI_SAT_LOW_SIDE, r->c.foc_hfi_sat_mode, r->load, dir,
	       r->code, r->fault, r->samples, sqrt(r->sum / fmax(r->samples, 1)), r->worst,
	       p->max_current / r->c.lo_current_max, r->lock, start, dir * p->x.speed, reverse_speed,
	       retreat * 180. / (M_PI * p->m.pairs));
}

static int run_brakes(void) {
	static run_t input, trial[BRIDGES];
	puts("motor,board,hz,low,mode,load,dir,stop,fault,n,rms,peak,current_pu,lock,"
	     "start_speed,end_speed,reverse_peak,retreat_deg");
	while (parse(&input, 0)) {
		for (int dir = -1; dir <= 1; dir += 2) {
			trial[0] = input;
			brake_trial(trial, dir);
		}
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
