// SPDX-License-Identifier: GPL-3.0-or-later
// Compare the full small-signal complex tensor with the independent
// current-driven AC solve, including static interpolation error.
#include "cases.h"
#include "relaxation.h"
#include <complex.h>
#include <math.h>
#include <stdio.h>

static double square(double complex a) {
	return creal(a) * creal(a) + cimag(a) * cimag(a);
}

int main(void) {
	job_t j = {.motor = "superflux", .method = "v4", .env = "ideal", .freq = 1, .volts = 1, .gain = .3};
	plant_t p;
	setup_t s;
	load_map("data/lrk.bin");
	prepare(&j, &p, &s);
	const branch_t *ac = spectrum(p.m.model);
	double angle, id, iq, hz, ld, dq, lq, jd, jx, jq, pd, pq;
	puts("angle,id,iq,hz,ld_uH,ldq_uH,lq_uH,err_relative,err_split_uH,err_id");
	int count = 0;
	while (1) {
		int n = scanf("%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &angle, &id, &iq,
				&hz, &ld, &dq, &lq, &jd, &jx, &jq, &pd, &pq);
		if (n == EOF) {
			return feof(stdin) && count ? 0 : 2;
		}
		if (n != 12) {
			return 2;
		}
		state_t x = {.theta = angle * M_PI / 180., .d = pd, .q = pq};
		if (magnetic_field(&p.m, x).invalid) {
			return 2;
		}
		const double step = 1.e-8;
		double g[2][2];
		for (int axis = 0; axis < 2; axis++) {
			state_t a = x, b = x;
			if (axis) {
				a.q -= step;
				b.q += step;
			} else {
				a.d -= step;
				b.d += step;
			}
			field_t lo = magnetic_field(&p.m, a), hi = magnetic_field(&p.m, b);
			g[axis][0] = (hi.id - lo.id) / (2 * step);
			g[axis][1] = (hi.iq - lo.iq) / (2 * step);
		}
		field_t aux = {0};
		tensor_t k[RELAXATION_POLES];
		ac_energy(&p.m, &x, &aux, k);
		double complex d = g[0][0], q = g[1][1], z = g[0][1];
		for (int i = 0; i < RELAXATION_POLES; i++) {
			double complex u = I * 2 * M_PI * hz * ac[i].tau;
			d += k[i].dd * u / (1 + u);
			q += k[i].qq * u / (1 + u);
			z += k[i].dq * u / (1 + u);
		}
		double complex det = d * q - z * z;
		double norm = square(ld + I * jd) + 2 * square(dq + I * jx) + square(lq + I * jq);
		double err = square(q / det - ld - I * jd) + 2 * square(-z / det - dq - I * jx) +
				square(d / det - lq - I * jq);
		double split = creal((d - q) / det) - (lq - ld);
		if (!(norm > 0 && isfinite(err) && isfinite(split))) {
			return 2;
		}
		printf("%.3f,%g,%g,%g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g\n", angle, id, iq, hz, ld * 1.e6, dq * 1.e6,
				lq * 1.e6, sqrt(err / norm), split * 1.e6, magnetic_field(&p.m, x).id - id);
		count++;
	}
}
