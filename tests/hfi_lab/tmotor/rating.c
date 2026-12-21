// SPDX-License-Identifier: GPL-3.0-or-later
// Independent dimensional checks of the packed field maps. No controller.
#include "cases.h"
#include "prop.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static field_t point(const machine_t *m, double angle, double iq, vec_t *link) {
	if (!static_flux(*m, angle, iq, link)) {
		fprintf(stderr, "%s invalid at %.5f rad, %.3f A\n", m->name, angle, iq);
		exit(1);
	}
	return magnetic_field(m, (state_t){.d = link->x, .q = link->y, .theta = angle});
}

// Sweep an A-B line current with C open. Its Clarke angle is -30 degrees,
// so differential L_ab = 2 u' L_dq u including the cross term.
static void no_load(const machine_t *m) {
	const int n = 360;
	double ld = 0, lq = 0, lo = INFINITY, hi = 0, cog = 0, pm = 0;
	for (int k = 0; k < n; k++) {
		double a = M_PI * k / n;
		vec_t phi;
		field_t f = point(m, a, 0., &phi);
		cog = fmax(cog, fabs(f.torque));
		pm += phi.x / n;
		const double step = 1.e-8;
		state_t x = {.d = phi.x, .q = phi.y, .theta = a};
		double g[2][2];
		for (int i = 0; i < 2; i++) {
			state_t p = x, q = x;
			if (i == 0) {
				p.d += step;
				q.d -= step;
			} else {
				p.q += step;
				q.q -= step;
			}
			field_t u = magnetic_field(m, p), v = magnetic_field(m, q);
			g[i][0] = (u.id - v.id) / (2. * step);
			g[i][1] = (u.iq - v.iq) / (2. * step);
		}
		double inv = 1.e6 / (g[0][0] * g[1][1] - g[1][0] * g[0][1]);
		double d = g[1][1] * inv, q = g[0][0] * inv, cross = -g[0][1] * inv;
		double x1 = cos(a + M_PI / 6.), x2 = -sin(a + M_PI / 6.);
		double line = 2 * (d * x1 * x1 + q * x2 * x2 + 2 * cross * x1 * x2);
		if (!(line > 0. && inv > 0.)) exit(1);
		lo = fmin(lo, line);
		hi = fmax(hi, line);
		ld += d / n;
		lq += q / n;
	}
	if (!(fabs(pm / m->pm - 1.) < .05 && fabs(ld * 1.e-6 / m->ld - 1.) < .05 &&
			fabs(lq * 1.e-6 / m->lq - 1.) < .05)) exit(1);
	printf("%s,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g", m->name, pm * 1000,
			30. / (M_PI * sqrt(3.) * m->pairs * pm), 1.5 * m->pairs * pm, ld, lq, lo, hi, cog);
}

// Mean torque and flux over a full 60 electrical degree period at Id = 0.
static double mean(const machine_t *m, double iq, vec_t *avg) {
	const int n = 48;
	double t = 0;
	*avg = (vec_t){0};
	for (int i = 0; i < n; i++) {
		vec_t phi;
		t += point(m, M_PI * i / (3 * n), iq, &phi).torque / n;
		avg->x += phi.x / n;
		avg->y += phi.y / n;
	}
	return t;
}

static void endpoint(plant_t *p) {
	machine_t *m = &p->m;
	const tmotor_prop_t *prop = &tmotor_props[m->model - TM_U8];
	vec_t a;
	double j = m->inertia;
	tmotor_prop(p);
	double step = .0001 * m->rated;
	vec_t lower, upper;
	mean(m, m->rated - step, &lower);
	mean(m, m->rated + step, &upper);
	printf(",%.6g,%.6g,%.6g", m->inertia - j, mean(m, m->rated, &a),
			1.e6 * (upper.y - lower.y) / (2 * step));
	if (!prop->bus) {
		puts(",,,");
		return;
	}
	double lo = 0., hi = 1.30 * m->rated;
	if (!(mean(m, hi, &a) >= prop->torque)) exit(1);
	for (int i = 0; i < 28; i++) {
		double iq = .5 * (lo + hi);
		if (mean(m, iq, &a) < prop->torque) lo = iq;
		else hi = iq;
	}
	double iq = .5 * (lo + hi);
	mean(m, iq, &a);
	double w = prop->rpm * M_PI / 30., e = w * m->pairs;
	double v = sqrt(3.) * hypot(-e * a.y, e * a.x + m->r * iq);
	double reserve = prop->bus * prop->dc_amps - w * prop->torque - 1.5 * m->r * iq * iq;
	printf(",%.6g,%.6g,%.6g\n", iq, v / prop->bus, reserve);
}

int main(int argc, char **argv) {
	load_map("data/lrk.bin");
	puts("motor,pm_mWb,kv,kt,ld_uH,lq_uH,line_min_uH,line_max_uH,cog_Nm,prop_J,base_Nm,base_lq_uH,"
			"endpoint_iq,endpoint_V_fraction,remaining_W");
	for (int i = 1; i < argc; i++) {
		job_t j = {.freq = 1, .volts = 1, .gain = .3, .method = "v4", .env = "ideal"};
		if (strlen(argv[i]) >= sizeof j.motor) return 2;
		strcpy(j.motor, argv[i]);
		plant_t p;
		setup_t s;
		prepare(&j, &p, &s);
		if (p.m.model < TM_U8 || p.m.model > TM_U15XXL) return 2;
		no_load(&p.m);
		endpoint(&p);
	}
	return argc < 2 || ferror(stdout);
}
