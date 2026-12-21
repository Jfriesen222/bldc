// SPDX-License-Identifier: GPL-3.0-or-later
// Compare the simulated voltage-to-current transfer matrix with the
// differential field solution at held-out biases, angles and frequencies.
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

typedef double complex phasor_t;

static double square(phasor_t v) {
	return creal(v * conj(v));
}

static double norm2(const phasor_t v[4]) {
	return square(v[0]) + square(v[1]) + square(v[2]) + square(v[3]);
}

int main(int argc, char **argv) {
	if (argc != 3) return 2;
	double r = atof(argv[1]);
	FILE *y = fopen(argv[2], "r");
	if (!y || !(r > 0)) return 2;
	puts("degrees,id,iq,hz,rel_error,true_sali_uH,sim_sali_uH,true_bias_uH,sim_bias_uH");
	phasor_t minus[5][2] = {0};
	double angle, id, iq, hz, a, b, c, x, z, t, d, q;
	int count = 0;
	while (scanf("%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &angle, &id, &iq, &hz,
	             &a, &b, &c, &x, &z, &t, &d, &q) == 12) {
		if (!hz) continue;
		phasor_t s = I * 2. * M_PI * hz;
		phasor_t dd = r + s * (a + I * x), dq = s * (b + I * z), qq = r + s * (c + I * t);
		phasor_t det = dd * qq - dq * dq;
		phasor_t ref[] = {qq / det, -dq / det, -dq / det, dd / det};
		phasor_t sim[4], delta[4];
		for (int k = 0; k < 4; k += 2) {
			double u, v, w, h, m, n;
			if (fscanf(y, "%lf%lf%lf%lf%lf%lf", &u, &v, &w, &h, &m, &n) != 6 || m || n) return 2;
			sim[k] = u + I * v;
			sim[k + 1] = w + I * h;
		}
		for (int k = 0; k < 4; k++) delta[k] = sim[k] - ref[k];
		double error = sqrt(norm2(delta) / norm2(ref));
		det = sim[0] * sim[3] - sim[1] * sim[2];
		double sali = creal((sim[0] - sim[3]) / (s * det));
		phasor_t ldd = (sim[3] / det - r) / s;
		int bin = count % 5;
		if (id == -5 && iq == 0) {
			minus[bin][0] = a;
			minus[bin][1] = ldd;
		}
		double bias = 0, model = 0;
		if (id == 5 && iq == 0) {
			bias = creal(minus[bin][0]) - a;
			model = creal(minus[bin][1] - ldd);
		}
		if (!isfinite(error + sali + bias + model)) return 2;
		printf("%.6g,%.6g,%.6g,%.6g,%.9g,%.8g,%.8g,%.8g,%.8g\n", angle, id, iq, hz, error,
		       1e6 * (c - a), 1e6 * sali, 1e6 * bias, 1e6 * model);
		count++;
	}
	double extra;
	return !feof(stdin) || count != 270 || fscanf(y, "%lf", &extra) != EOF || ferror(y);
}
