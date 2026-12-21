// SPDX-License-Identifier: GPL-3.0-or-later
// Independent diffusion grid, voltage-driven plant, energy and dyno checks.
#include "../cases.h"
#include "model.h"
#include <complex.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REQUIRE(x) do { if (!(x)) { fprintf(stderr, "hairpin:%d: %s\n", __LINE__, #x); exit(1); } } while (0)

static plant_t motor(const char *name) {
	job_t j = {.freq = 1, .volts = 1, .gain = .3, .method = "v4", .env = "ideal"};
	strcpy(j.motor, name);
	plant_t p;
	setup_t s;
	prepare(&j, &p, &s);
	return p;
}

static double norm2(double complex x) {
	return creal(x * conj(x));
}

// Centered finite differences for transverse H'' = s A H with imposed
// surface fields. Integrate Joule loss and field energy separately.
static double complex slab(double complex sa, double lo) {
	enum { N = 1024 };
	double complex h[N + 1], r[N + 1];
	h[0] = lo;
	r[0] = 0;
	for (int j = 1; j < N; j++) {
		r[j] = 1. / (2. + sa / (N * N) - r[j - 1]);
		h[j] = r[j] * h[j - 1];
	}
	h[N] = lo + 1;
	for (int j = N - 1; j > 0; j--) h[j] += r[j] * h[j + 1];
	double loss = 0, energy = 0;
	for (int j = 0; j < N; j++) {
		loss += N * norm2(h[j + 1] - h[j]);
		energy += .5 * (norm2(h[j]) + norm2(h[j + 1])) / N;
	}
	return loss + sa * energy;
}

static double complex winding(int n, double complex s, double *ldc) {
	double rho = 1.724e-8, w = .0025, h = .0104 / n;
	double r = 32 * rho / (w * h * (n / 2.));
	double a = 4.e-7 * M_PI * h * h / rho, fill = w / .0031;
	double complex slot = 0;
	for (int j = 0; j < n; j++) slot += slab(s * a * fill, j) / n;
	*ldc = r * a * (.048 * fill * n * n / 3. + .059 / 12.);
	return r * (.048 * slot + .059 * slab(s * a, -.5)) + (.0048 - r * .107);
}

static double complex reduced(int n, double complex s) {
	const hairpin_mode_t *modes = n == 4 ? hairpin_4 : hairpin_8;
	double complex z = .0048;
	for (int j = 0; j < RELAXATION_POLES; j++) {
		REQUIRE(modes[j].l > 0 && modes[j].tau > 0);
		z += s * modes[j].l / (1 + s * modes[j].tau);
	}
	return z;
}

// Impose terminal voltage, estimate impedance from resulting currents.
// Start close to a periodic solution to avoid waiting for the long L/R
// transient at high frequency. Rotor is locked throughout.
static double complex drive(plant_t p, int n, int q, double hz, double complex z, double complex mag) {
	const hairpin_mode_t *modes = n == 4 ? hairpin_4 : hairpin_8;
	double complex s = 2 * M_PI * hz * I;
	double amp = .01, flux = amp * creal((z - p.m.r) / s), lag = amp * creal(mag / (1 + s * p.m.tau));
	initialize(&p, 0, 0);
	if (q) {
		p.x.q = flux;
		p.x.zq = lag;
	} else {
		p.x.d += flux;
		p.x.zd = lag;
	}
	for (int j = 0; j < RELAXATION_POLES; j++) {
		double a = amp * creal(1. / (1 + s * modes[j].tau));
		p.x.lag[j] = q ? (vec_t){0, a} : (vec_t){a, 0};
	}
	p.at = magnetic_field(&p.m, p.x);
	int steps = (int)fmax(512., ceil(1. / (hz * 1.e-6)));
	double dt = 1. / (hz * steps), du = M_PI / steps;
	double complex current = 0;
	for (int j = 0; j < 3 * steps; j++) {
		double u = du * (2 * j + 1);
		double v = amp * creal(z * cexp(I * u)) * sin(du) / du;
		apply_voltage(&p, q ? (vec_t){0, v} : (vec_t){v, 0}, dt);
		if (j >= steps) current += (q ? p.at.iq : p.at.id) * cexp(-I * (u + du)) / steps;
	}
	REQUIRE(!p.outside && p.heat >= 0);
	return amp * z / current;
}

static void ac(plant_t p, int n) {
	double freq[] = {50, 375, 1000, 3750, 7500, 10000, 15000, 20000, 30000, 40000, 100000};
	double max_r = 0, max_l = 0;
	for (int j = 0; j < 121; j++) {
		double hz = 53 * pow(35000., j / 120.);
		double complex s = I * 2 * M_PI * hz;
		double l;
		double complex target = winding(n, s, &l), z = reduced(n, s);
		max_r = fmax(max_r, fabs(creal(z) / creal(target) - 1));
		max_l = fmax(max_l, fabs(cimag(z) / cimag(target) - 1));
	}
	printf("%d layers grid vs reduction max R %.5g L %.5g\n", n, max_r, max_l);
	REQUIRE(max_r < .005 && max_l < .005);
	puts("Hz,Cu_mOhm,Cu_uH,terminal_d_mOhm,terminal_d_uH,terminal_q_mOhm,terminal_q_uH");
	double worst_r = 0, worst_l = 0;
	for (size_t j = 0; j < sizeof(freq) / sizeof(*freq); j++) {
		double hz = freq[j], omega = 2 * M_PI * hz, dc;
		double complex s = I * omega, cu = winding(n, s, &dc);
		printf("%.0f,%.5f,%.5f", hz, 1e3 * creal(cu), 1.e6 * cimag(cu) / omega);
		for (int q = 0; q < 2; q++) {
			double l = q ? p.m.lq : p.m.ld;
			double complex k = s * p.m.tau;
			double complex mag = 1. / (1. / (l - dc) + p.m.damper / l * k / (1. + k));
			double complex z = cu + s * mag;
			double complex measured = drive(p, n, q, hz, z, mag);
			printf(",%.5f,%.5f", 1e3 * creal(measured), 1e6 * cimag(measured) / omega);
			worst_r = fmax(worst_r, fabs(creal(measured) / creal(z) - 1));
			worst_l = fmax(worst_l, fabs(cimag(measured) / cimag(z) - 1));
		}
		puts("");
	}
	printf("%d layers grid vs plant max R %.6g L %.6g\n", n, worst_r, worst_l);
	REQUIRE(worst_r < .005 && worst_l < .001);
}

// Peak electromagnetic torque at the published RMS current and no more
// than the published line-line voltage, over the field-weakening quadrant.
// This is a consistency bound, not knowledge of the dyno's current angle.
static void dyno(plant_t p) {
	const double data[][5] = {
			// DC limit, rpm, Arms, Vll rms, shaft torque. See README.
			{300, 7011.9, 50.864, 53.308, .66}, {300, 198.2, 293.30, 8.6491, 65.81},
			{300, 6832, 101.76, 53.119, 10}, {300, 6811.5, 181.03, 52.207, 20},
			{300, 5971.7, 230.49, 51.468, 30}, {300, 4360.8, 238.16, 51.273, 40},
			{300, 3514.9, 271.61, 50.647, 50}, {300, 2682.2, 322.45, 41.689, 60},
			{200, 6837.2, 103.15, 53.112, 10}, {200, 6409.1, 158.44, 52.337, 20},
			{200, 4259.4, 167.36, 51.625, 30}, {200, 2952.8, 217.20, 40.149, 40},
			{200, 2103.7, 270.40, 31.588, 50}, {200, 1595.9, 319.47, 26.492, 60}};
	printf("Kt %.6g Nm/Apeak, Kv %.6g rpm/Vdc (ideal linear SVPWM), Vll@7000 %.6g Vrms\n",
			1.5 * p.m.pairs * p.m.pm, 30 / (M_PI * sqrt(3.) * p.m.pairs * p.m.pm),
			sqrt(1.5) * 7000 * M_PI / 30 * p.m.pairs * p.m.pm);
	puts("bus_A,rpm,shaft_Nm,upper_Nm,margin_Nm,min_Vll");
	for (size_t j = 0; j < sizeof(data) / sizeof(*data); j++) {
		const double *a = data[j];
		double omega = a[1] * M_PI * p.m.pairs / 30., dc, peak = -1, min_v = 1e6;
		double complex z = winding(4, I * omega, &dc) - I * omega * dc;
		for (int k = 0; k <= 9000; k++) {
			double angle = k * M_PI / 18000;
			double d = -M_SQRT2 * a[2] * sin(angle), q = M_SQRT2 * a[2] * cos(angle);
			hairpin_flux_t w = hairpin_flux(&p.m, d, q);
			double t = 1.5 * p.m.pairs * (w.d * q - w.q * d);
			double v = sqrt(1.5) * cabs(z * (d + I * q) + I * omega * (w.d + I * w.q));
			if (v <= a[3]) peak = fmax(peak, t);
			min_v = fmin(min_v, v);
		}
		printf("%.0f,%.1f,%.2f,%.3f,%.3f,%.3f\n", a[0], a[1], a[4], peak, peak - a[4], min_v);
		if (!j) REQUIRE(fabs(min_v - a[3]) < .5);
		if (j == 1) REQUIRE(fabs(peak - a[4]) < 2.);
	}
}

// Hold the bridge commands fixed and refine drive segments and dead
// intervals. Check the sensor outputs before gain and quantization.
static void switched(const char *name, bool low, unsigned hz) {
	job_t j = {.freq = hz / 30000., .volts = 1, .gain = .3, .method = "new", .env = "bench"};
	strcpy(j.motor, name);
	plant_t p;
	setup_t s;
	prepare(&j, &p, &s);
	p.inv.low_side = low;
	initialize(&p, .31, 39.);
	p.wave.running = p.wave.score = true;
	plant_t fine = p;
	fine.inv.substeps = 16;
	fine.inv.slices = 32;
	double error = 0, initial = p.at.energy, work = 0;
	const unsigned top = 168000000 / hz;
	for (int k = 0; k < 180; k++) {
		double a = .3 + .82 * (k / 4);
		double v = (k & 1 ? 1 : -1) * .33;
		pwm_t cmd = {lround(top * (.51 + v * cos(a))), lround(top * (.5 + v * cos(a - 2 * M_PI / 3))),
				lround(top * (.49 + v * cos(a + 2 * M_PI / 3)))};
		double before = p.work;
		switch_half(&p, cmd, top, k % 2, 1. / hz);
		switch_half(&fine, cmd, top, k % 2, 1. / hz);
		work += fabs(before - p.work);
		if (!low) {
			error = fmax(error, hypot(p.sensed.x - fine.sensed.x, p.sensed.y - fine.sensed.y));
		} else if (k % 2) {
			for (int n = 0; n < 3; n++) error = fmax(error, fabs(p.inv.shunt[n] - fine.inv.shunt[n]));
		}
	}
	REQUIRE(!p.outside && !fine.outside);
	double defect = (p.work - p.heat - p.shaft_work + initial - p.at.energy) / work;
	double loss = (p.wave.loss - fine.wave.loss) / p.time;
	printf("%s %s %u Hz max sensor error %.6g A, loss error %.6g W, energy defect %.6g\n",
			name, low ? "low" : "phase", hz, error, loss, defect);
	REQUIRE(error < .005 && fabs(loss) < .15 && fabs(defect) < .0002);
}

int main(void) {
	load_map("data/lrk.bin");
	plant_t p = motor("hairpin");
	dyno(p);
	ac(p, 4);
	ac(motor("hairpin_thin"), 8);
	for (int low = 0; low < 2; low++) {
		for (unsigned hz = 30000; hz <= 40000; hz += 10000) {
			switched("hairpin", low, hz);
			switched("hairpin_thin", low, hz);
		}
	}
	return 0;
}
