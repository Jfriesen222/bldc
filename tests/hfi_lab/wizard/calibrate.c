// SPDX-License-Identifier: GPL-3.0-or-later
#define main test_adapter
#include "adapter.c"
#undef main
#include "mechanics.h"
#include "record.h"

int main(int argc, char **argv) {
	if (argc != 2)
		return 2;
	if (strcmp(argv[1], "flux") && strcmp(argv[1], "hfi"))
		return 2;
	int op = !strcmp(argv[1], "flux") ? CAL_FLUX : CAL_CALIBRATE;
	load_noise();
	load_map("data/lrk.bin");
	puts("motor,env,board,hz,op,code,mode,invert,load,b,current,angle,peak,estimate1,estimate2,bias,cross1,cross2,cross3,cross4,"
	     "peak_true,ms,starts,map,adc,ret,wire");
	char line[1280];
	while (fgets(line, sizeof(line), stdin)) {
		job_t j = {.method = "new", .profile = "hold", .volts = 1.};
		mc_configuration c;
		int used;
		if (sscanf(line, "%31s %31s %d %d %lf %n", j.motor, j.env, &j.seed, &j.board, &j.angle, &used) !=
		        5 ||
		    !read_record(&c, line + used) || !valid_rate(c.foc_f_zv))
			return 2;
		j.freq = c.foc_f_zv;
		j.ld = c.foc_motor_l - .5f * c.foc_motor_ld_lq_diff;
		j.lq = c.foc_motor_l + .5f * c.foc_motor_ld_lq_diff;
		bool drift = !strcmp(j.motor, "drift");
		if (drift)
			strcpy(j.motor, "skate");
		setup_t s = {0};
		plant = (plant_t){0};
		prepare(&j, &plant, &s);
		s.bus = plant.inv.bus;
		s.r = c.foc_motor_r;
		s.pm = c.foc_motor_flux_linkage;
		s.max_current = c.l_current_max;
		plant.inv.dead = s.deadtime;
		plant.driven = false;
		shaft_load(&plant, j.motor);
		initialize(&plant, j.angle * M_PI / 180., 0.);
		thread = 1;
		setup_board(s);
		if (drift)
			strcpy(j.motor, "drift");
		seen_theta = 0.;
		board->conf = c;
		foc_precalc_values(&board->motor);
		series_step = plant.inv.adc_step;
		series_dead = s.deadtime * 1e9;
		series_tone = stress_supply(&j);
		series_bus = s.bus;
		unsigned begin = ms;
		job(op, MODEL, -1, -1);
		int32_t pos = 12;
		printf("%s,%s,%d,%.8g,%d,%u,%u,%u,", j.motor, j.env, j.board, s.f_zv, op, response[7],
		       response[8], response[9]);
		for (int i = 0; i < 12; i++)
			printf("%.9g,", buffer_get_float32_auto(response, &pos));
		printf("%.8g,%u,%u,%d,%.8g,%d,", plant.max_current, ms - begin, starts, plant.outside,
		       series_step, drive.error);
		for (unsigned i = 0; i < sizeof(response); i++)
			printf("%02x", response[i]);
		putchar('\n');
		fflush(stdout);
	}
	return ferror(stdin) ? 2 : 0;
}
