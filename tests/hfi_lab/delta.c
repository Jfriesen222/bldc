// Closed delta for the 12-slot, 14-pole skate model. In addition to the
// balanced alpha/beta terminal currents there is a third current inside
// the motor. No measurement of it is made available to the controller.
#include "cases.h"

#include <stdio.h>
#include <stdlib.h>

#define DEGREE 5
#define HARMONICS 4
#define TERMS ((DEGREE + 1) * (DEGREE + 2) / 2)
#define PM .00416
#define SCALE .00090

static double coeff[2][TERMS][HARMONICS];

void load_delta(void) {
	FILE *fp = fopen("data/skate_delta.txt", "r");
	for (int i = 0; i < 2; i++) {
		for (int j = 0; j < TERMS; j++) {
			for (int k = 0; k < HARMONICS; k++) {
				double value;
				if (!fp || fscanf(fp, "%lf", &value) != 1 || !isfinite(value)) {
					fprintf(stderr, "Cannot read loop-flux coefficients\n");
					exit(2);
				}
				coeff[i][j][k] = 1.e-6 * value;
			}
		}
	}
	fclose(fp);
}

typedef struct {
	double value, dx, dy, dt;
} function_t;

// Antiperiodic F under rotation by 60 electrical degrees. The incremental
// inductance D is periodic. F and D are even under (q,t) -> (-q,-t).
static function_t series(int index, double x, double y, double c, double s) {
	double a[HARMONICS], b[HARMONICS], da[HARMONICS], db[HARMONICS];
	a[0] = index ? 1. : c;
	b[0] = index ? 0. : s;
	double re = c * c - s * s, im = 2 * c * s;
	for (int k = 0; k < HARMONICS; k++) {
		double h = (index ? 0 : 3) + 6 * k;
		da[k] = -h * b[k];
		db[k] = h * a[k];
		if (k + 1 < HARMONICS) {
			a[k + 1] = re * a[k] - im * b[k];
			b[k + 1] = im * a[k] + re * b[k];
		}
	}
	// Descending Horner in x and y, with simultaneous differentiation.
	function_t p = {0};
	for (int j = DEGREE; j >= 0; j--) {
		const double *v = j % 2 ? b : a;
		const double *dv = j % 2 ? db : da;
		double u = 0., ux = 0., ut = 0.;
		for (int n = DEGREE; n >= j; n--) {
			const double *w = coeff[index][n * (n + 1) / 2 + j];
			ux = x * ux + u;
			u *= x;
			ut *= x;
			for (int k = 0; k < HARMONICS; k++) {
				u += w[k] * v[k];
				ut += w[k] * dv[k];
			}
		}
		p.dy = y * p.dy + p.value;
		p.value = y * p.value + u;
		p.dx = y * p.dx + ux;
		p.dt = y * p.dt + ut;
	}
	p.dx /= SCALE;
	p.dy /= SCALE;
	return p;
}

// H = H_balanced + (lambda_z-F)^2 / (2D). A branch carries a common
// circulating current iz/sqrt(6), so power in these coordinates is still
// 3/2 times the dot product. s.theta is the winding angle here.
double delta_energy(state_t s, field_t *f, double *dtheta) {
	double c = cos(3 * s.theta), t = sin(3 * s.theta);
	double x = (s.d - PM) / SCALE, y = s.q / SCALE;
	function_t a = series(0, x, y, c, t);
	if (!f) {
		return a.value;
	}
	function_t b = series(1, x, y, c, t);
	// See fem/skate.cpp for the independent three-current boundary sweep.
	if (b.value < 3.e-6 || hypot(x, y) > 1.30) {
		f->invalid = true;
		return a.value;
	}
	double i = (s.z - a.value) / b.value;
	if (fabs(i) > 40.) {
		f->invalid = true;
	}
	f->iz = i;
	f->id -= i * (a.dx + .5 * i * b.dx);
	f->iq -= i * (a.dy + .5 * i * b.dy);
	f->energy += .5 * i * (s.z - a.value);
	*dtheta -= i * (a.dt + .5 * i * b.dt);
	return a.value;
}

// Replay independent three-axis FE solutions without using the equilibrium
// initializer or solving for the circulating current a second time.
int delta_replay(void) {
	job_t j = {.motor = "skate_delta", .freq = 1, .volts = 1, .gain = .3, .method = "v4", .env = "ideal"};
	plant_t p;
	setup_t setup;
	prepare(&j, &p, &setup);
	state_t x = {0};
	double angle;
	while (scanf("%lf %lf %lf %lf", &angle, &x.d, &x.q, &x.z) == 4) {
		x.theta = angle - M_PI / 6.;
		field_t f = magnetic_field(&p.m, x);
		printf("%.10g %.10g %.10g %.10g %d\n", f.id, f.iq, f.iz, f.torque, f.invalid);
	}
	return feof(stdin) ? 0 : 1;
}
