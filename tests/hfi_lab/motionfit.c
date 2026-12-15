// SPDX-License-Identifier: GPL-3.0-or-later
// Identify an effective shaft disturbance in equivalent q amps. Fit
// only the imposed field moves, then predict the HFI-controlled moves.
#include "fit.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

typedef struct {
	double angle, current;
	int tick, run;
	bool training;
} point_t;

static point_t sample[5000];
static int count;

static void read_motion(void) {
	char line[256], last[40] = "";
	int run = 0;
	if (!fgets(line, sizeof(line), stdin)) exit(2);
	while (fgets(line, sizeof(line), stdin)) {
		char name[40];
		double angle;
		int tick, ref, id, iq;
		if (sscanf(line, "%39[^,],%d,%lf,%*d,%d,%*d,%*d,%*d,%d,%d",
				name, &tick, &angle, &ref, &id, &iq) != 6 || count >= 5000) {
			exit(2);
		}
		if (strcmp(last, name)) {
			// The first interval after acquisition is shorter than the
			// subsequent fixed 42-trigger logging cadence.
			strcpy(last, name);
			run++;
			continue;
		}
		if (count && sample[count - 1].run == run) {
			const point_t *p = &sample[count - 1];
			if (tick - p->tick != 42) exit(2);
			angle = p->angle + remainder(angle - p->angle, 2. * M_PI);
		}
		bool field = !strncmp(name, "field_", 6);
		double delta = field ? ref * 1e-4 - angle : 0.;
		// During the 10 A field tests the PI axes follow the commanded
		// field. The 5 A torque tests already report current in HFI axes.
		double d = .001 * (id * cos(delta) - iq * sin(delta));
		double q = .001 * (iq * cos(delta) + id * sin(delta));
		sample[count++] = (point_t){angle, q * (1. - d * 5.70e-6 / .00245), tick, run, field};
	}
	if (run != 9 || count != 4764) exit(2);
}

// Integrate the equation of motion against a smooth window. Compute
// differences before averaging. A noisy angle is a poor accelerometer,
// so repeat at different window lengths and keep the full spread.
static double fit(int order, int radius) {
	equations_t e = {0};
	const double dt = 42. / 30000.;
	int terms = order ? 4 : 2;
	double error = 0, power = 0;
	int held = 0;
	for (int pass = 0; pass < 2; pass++) {
		for (int i = radius; i + radius < count; i++) {
			if (sample[i].training != (pass == 0) || sample[i - radius].run != sample[i + radius].run) {
				continue;
			}
			double x[4] = {0}, y = 0, total = 0;
			for (int j = 1 - radius; j < radius; j++) {
				const point_t *p = &sample[i + j];
				double u = (double)j / radius;
				double w = 1. - u * u;
				w *= w * w;
				double speed = (p[1].angle - p[-1].angle) / (2. * dt);
				double accel = (p[1].angle - 2. * p->angle + p[-1].angle) / (dt * dt);
				x[0] += w * accel * .001;
				x[1] += w * tanh(speed / 3.5);
				x[2] += w * sin(order * p->angle);
				x[3] += w * cos(order * p->angle);
				y += w * p->current;
				total += w;
			}
			if (!pass) {
				for (int a = 0; a < terms; a++) {
					e.y[a][0] += x[a] * y;
					for (int b = 0; b < terms; b++) e.x[a][b] += x[a] * x[b];
				}
			} else {
				double residual = y;
				for (int k = 0; k < terms; k++) residual -= e.y[k][0] * x[k];
				power += y * y / (total * total);
				error += residual * residual / (total * total);
				held++;
			}
		}
		if (!pass) solve(&e, terms, 1);
	}
	if (!held || !(power > 0. && e.y[0][0] > 0. && e.y[1][0] > 0.)) exit(2);
	printf("%.1f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", 2000. * radius * dt, order, .001 * e.y[0][0],
			e.y[1][0], e.y[2][0], e.y[3][0], sqrt(error / held), 1. - error / power);
	return error;
}

int main(void) {
	read_motion();
	puts("span_ms,harmonic,inertia_A_s2,drag_A,sine_A,cosine_A,prediction_rms_A,one_minus_normalized_mse");
	for (int radius = 7; radius <= 21; radius += 7) {
		double plain = fit(0, radius);
		double slots = fit(12, radius);
		double two = fit(2, radius);
		if (!(two < plain && two < slots)) return 1;
	}
	return 0;
}
