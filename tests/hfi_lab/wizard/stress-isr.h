// SPDX-License-Identifier: GPL-3.0-or-later
// Voltage-only pickup check. Never seed the phase, integrators or speed
// with the model's state. Do not count these as completed drive tests.
static int stress_pickup(void) {
	static run_t r[2], input;
	static const double speeds[] = {0., 25., 45., 65., 95., 125., 162., 220., 320.};
	puts("motor,board,low,hz,env,offset,angle,speed,sensor,caught,wrong,error,emf,per_bus,cross,"
	     "estimated,signal_speed");
	while (parse(&input, 0)) {
		for (int env = 0; env < 3; env++) {
			coast_noise = env == 0 ? 1. : env == 1 ? 2. : 3.;
			for (int sample = 0; sample < 3; ++sample) {
				for (size_t i = 0; i < sizeof(speeds) / sizeof(*speeds); ++i) {
					for (int sign = -1; sign <= 1; sign += 2) {
						*r = input;
						r->dir = sign;
						r->j.seed += 1703 * env + 101 * sample + 5 * i;
						setup_bridges(r, 1);
						motor_all_state_t *m = &drive[0].motor;
						double theta = (r->j.angle + sample * 137.507764 + sign * 59.177) * M_PI / 180.;
						double speed = sign * speeds[i];
						sample_coast(r, theta, speed, .005);
						hfi_foc_t *h = M_SAT(m);
						motor_state_t *st = &m->m_motor_state;
						double x = st->v_alpha, y = st->v_beta;
						double emf = hypot(x, y), uv = h->coast_turn / fmax(1e-9, emf * emf);
						bool pick = h->coast_time >= HFI_COAST_TIME && hfi_foc_catch_rotor(h, m);
						double error =
						    pick ? remainder(m->m_phase_now_observer - theta, 2. * M_PI) * 180. / M_PI
						         : 0.;
						bool wrong = pick && (speed * m->m_pll_speed <= 0. || fabs(error) > 90.);
						printf("%s,%d,%d,%d,%d,%d,%.5g,%.5g,%d,%d,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
						       r->j.motor, r->j.board, HFI_SAT_LOW_SIDE, (int)r->c.foc_f_zv, env, sample,
						       theta, speed, r->c.foc_sensor_mode, pick, wrong, error, emf, emf / bus, uv,
						       m->m_pll_speed, emf * m->p_flux_linkage_inv);
					}
				}
			}
		}
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
