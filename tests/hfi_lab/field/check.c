// SPDX-License-Identifier: GPL-3.0-or-later
// Host checks and diagnostics, independent of the estimator.
#include "cases.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static machine_t model(const char *name) {
	job_t job = {.method = "v4", .profile = "hold", .env = "ideal", .freq = 1., .gain = .3, .volts = 1.};
	assert(strlen(name) < sizeof(job.motor));
	strcpy(job.motor, name);
	plant_t p;
	setup_t s;
	prepare(&job, &p, &s);
	return p.m;
}

// Compare the assumed nonlinear coefficients to the lab's other models.
// The differential probe uses flux fractions relative to the PM linkage,
// not a fixed current. Average the even and odd parts over a slot period.
static void prior(machine_t m) {
	const int n = 24;
	const double frac = .12, h = frac * m.pm;
	double rd = 0., rq = 0., d3 = 0., q3 = 0., d4 = 0., q4 = 0., c6 = 0., s6 = 0., slot = 0.;
	m.damper = 0.;
	for (int k = 0; k < n; k++) {
		double theta = k * M_PI / (3 * n);
		vec_t zero;
		assert(static_flux(m, theta, 0., &zero));
		field_t u[2][2][2];
		for (int axis = 0; axis < 2; axis++) {
			for (int small = 0; small < 2; small++) {
				for (int neg = 0; neg < 2; neg++) {
					double delta = h * (small ? 1.e-4 : 1.) * (neg ? -1 : 1);
					state_t x = {.d = zero.x, .q = zero.y, .theta = theta};
					if (axis) {
						x.q += delta;
					} else {
						x.d += delta;
					}
					field_t f = magnetic_field(&m, x);
					assert(!f.invalid);
					u[axis][small][neg] = f;
				}
			}
		}
		const field_t *d = u[0][0], *q = u[1][0];
		double kd = (u[0][1][0].id - u[0][1][1].id) / (2.e-4 * h);
		double kq = (u[1][1][0].iq - u[1][1][1].iq) / (2.e-4 * h);
		rd += kd;
		rq += kq;
		d3 += (d[0].id + d[1].id) / (6. * h * frac);
		q3 += (q[0].id + q[1].id) / (2. * h * frac);
		d4 += ((d[0].id - d[1].id) / (2. * h) - kd) / (frac * frac);
		q4 += ((q[0].iq - q[1].iq) / (2. * h) - kq) / (frac * frac);
		c6 += 2. * (zero.x - m.pm) * cos(6. * theta) / (n * m.pm);
		s6 += 2. * zero.y * sin(6. * theta) / (n * m.pm);
		slot += 2. * kd * cos(6. * theta);
	}
	printf("%s,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n", m.name, d3 / rq, q3 / rq, d4 / rq, q4 / rq,
			c6, s6, slot / rd);
}

// Global lower bound on Lq times the Hessian, obtained by completing
// the biased radial and d-only fourth powers. See README.
static double lower_bound(machine_t m) {
	assert(m.model == ANALYTIC && m.ld > 0. && m.lq > 0. && m.pm > 0. && m.rated > 0.);
	double u = m.ld * m.rated / m.pm;
	double v = m.lq * m.rated / m.pm;
	double a = m.a30 * v / (u * u), b = m.a12 / u;
	double g = 4. * m.a40 * v / (u * u * u), t = 4. * m.a04 / (v * v);
	assert(fabs(2. * m.a22 / (u * v) - t) < 1.e-12);
	double d = (1. - fabs(m.slot)) * v / u, q = 1. - fabs(m.slot);
	if (g || t || a || b) {
		assert(g > t && t > 0.);
		d -= 3. * (b * b / t + (a - b) * (a - b) / (g - t));
		q -= b * b / t;
	}
	assert(d > 0. && q > 0. && m.damper >= 0. && m.tau > 0.);
	return fmin(d, q);
}

// At zero Id, differentiate the instantaneous current with the rotor
// state held fixed. The high-reluctance axis has a 180-degree ambiguity.
static void check(machine_t m, double margin) {
	const int n = 24;
	double bound = lower_bound(m);
	for (int load = 1; load <= 4; load++) {
		double iq = margin * load / 4.;
		double sec = 0., peak = 0., weak = 1.;
		for (int k = 0; k < n; k++) {
			double theta = k * M_PI / (3 * n);
			vec_t zero, p;
			assert(static_flux(m, theta, 0., &zero));
			assert(static_flux(m, theta, iq, &p));
			sec += (p.y - zero.y) / (n * iq);
			state_t x = {.d = p.x, .q = p.y, .theta = theta, .zd = p.x - zero.x, .zq = p.y - zero.y};
			field_t f = magnetic_field(&m, x);
			assert(hypot(f.id, f.iq - iq) < 1.e-7 * m.rated && !f.invalid);
			double h = 1.e-5 * m.pm;
			x.d += h;
			field_t a = magnetic_field(&m, x);
			x.d -= 2. * h;
			field_t b = magnetic_field(&m, x);
			x.d += h;
			x.q += h;
			field_t c = magnetic_field(&m, x);
			x.q -= 2. * h;
			field_t d = magnetic_field(&m, x);
			double dd = (a.id - b.id) / (2. * h), qq = (c.iq - d.iq) / (2. * h);
			double dq = (a.iq - b.iq) / (2. * h), qd = (c.id - d.id) / (2. * h);
			double gap = hypot(dd - qq, dq + qd);
			assert(fabs(dq - qd) * m.lq < 1.e-7 && (dd + qq - gap) * .5 * m.lq > bound - 1.e-7);
			weak = fmin(weak, gap / (dd + qq));
			peak = fmax(peak, fabs(atan2(dq + qd, dd - qq)) * 90. / M_PI);
		}
		printf("%s,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,", m.name, bound, iq, 1.e6 * m.ld, 1.e6 * m.lq,
				1.e6 * sec, weak);
		if (weak > 1.e-8) {
			printf("%.6g", peak);
		}
		putchar('\n');
	}
}

int main(int argc, char **argv) {
	load_map("data/lrk.bin");
	if (argc == 1) {
		const char *refs[] = {"mk3_6374", "ipm750", "spm1500", "magnet", "skate_dc", "short_dc", "wide_dc",
				"lrk", "ten", "superflux_dc", "qs205_4t_dc", "g30_dc", "foil", "rc", "qs138_90",
				"qs138_90_bias", "qs138_90_light", "g310"};
		puts("motor,d3,q3,d4,q4,pm_cos,pm_sin,slot");
		for (size_t i = 0; i < sizeof(refs) / sizeof(refs[0]); i++) {
			prior(model(refs[i]));
		}
		return 0;
	}
	puts("motor,hessian_bound,iq_A,ld0_uH,lq0_uH,secant_uH,min_contrast,max_axis_deg");
	for (int i = 1; i < argc; i++) {
		char name[32];
		double margin;
		assert(scanf("%31s %lf", name, &margin) == 2 && !strcmp(name, argv[i]) && margin > 0.);
		check(model(name), margin);
	}
	return 0;
}
