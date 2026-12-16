// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Compare a packed map with independent, current-driven finite element points.
int main(int argc, char **argv) {
	if (argc != 2 || strlen(argv[1]) >= sizeof(((job_t *)0)->motor)) {
		return 2;
	}
	job_t j = {.freq = 1, .volts = 1, .gain = .3, .method = "v4", .env = "ideal"};
	strcpy(j.motor, argv[1]);
	plant_t p;
	setup_t s;
	load_map("data/lrk.bin");
	prepare(&j, &p, &s);
	char line[512];
	if (!fgets(line, sizeof line, stdin)) {
		return 2;
	}
	puts("angle,id,iq,valid,err_i,err_d_uH,err_q_uH,err_dq_uH,err_torque,torque,ld_uH,lq_uH,ldq_uH");
	int count = 0;
	while (fgets(line, sizeof line, stdin)) {
		double a, d, q, x, y, ld, lq, ldq, torque;
		if (sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%*f,%*f,%*f,%*d,%lf", &a, &d, &q, &x, &y, &ld, &lq,
		           &ldq, &torque) != 9) {
			return 2;
		}
		const double step = 1.e-8;
		state_t point = {.d = x, .q = y, .theta = a * M_PI / 180.};
		field_t f = magnetic_field(&p.m, point);
		double g[2][2];
		for (int axis = 0; axis < 2; ++axis) {
			state_t lo = point, hi = point;
			if (axis) {
				lo.q -= step;
				hi.q += step;
			} else {
				lo.d -= step;
				hi.d += step;
			}
			field_t l = magnetic_field(&p.m, lo), h = magnetic_field(&p.m, hi);
			g[axis][0] = (h.id - l.id) / (2. * step);
			g[axis][1] = (h.iq - l.iq) / (2. * step);
		}
		double inv = 1.e6 / (g[0][0] * g[1][1] - g[1][0] * g[0][1]);
		printf("%.3f,%.3f,%.3f,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", a, d, q, !f.invalid,
		       hypot(f.id - d, f.iq - q), g[1][1] * inv - 1.e6 * ld, g[0][0] * inv - 1.e6 * lq,
		       -g[0][1] * inv - 1.e6 * ldq, f.torque - torque, torque, 1.e6 * ld, 1.e6 * lq, 1.e6 * ldq);
		count++;
	}
	return ferror(stdin) || !count;
}
