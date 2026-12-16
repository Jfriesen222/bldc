// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases.h"
#include "../gearbox.h"
#include <assert.h>
#include <stdio.h>

static double stored(const plant_t *p) {
	const gearbox_t *g = &p->gear;
	double v = p->x.speed / p->m.pairs, y = fmax(g->twist, 0.);
	return .5 * (p->m.inertia * v * v + g->inertia * g->speed * g->speed + g->stiffness * y * y);
}

// Input impulse, free coast, then reverse the motor under the coasting load.
static double test(const char *name, bool road, double dt) {
	plant_t p = {.m = {.name = name, .pairs = 8, .inertia = .00014}};
	g310_setup(&p);
	if (road) g310_launch(&p);
	gearbox_t *g = &p.gear;
	g->twist = -g->slack;
	p.x.speed = 8 * 20.;
	gearbox_step(&p, &p.x, dt);
	assert(!g->speed && g->twist < 0 && p.x.speed == 160.);
	int n = (int)round(.04 / dt);
	double peak = 0;
	for (int i = 0; i < 3 * n; i++) {
		if (i < n) p.x.speed += 8 * dt * 2 / p.m.inertia;
		if (i == 2 * n) p.x.speed = -160.;
		double before = stored(&p);
		gearbox_step(&p, &p.x, dt);
		assert(stored(&p) <= before + 1.e-12 && g->speed >= 0);
		if (i > 2 * n) assert(p.x.speed <= -160.);
		peak = fmax(peak, g->speed);
	}
	assert(peak > 0. && g->twist == -g->slack);
	return peak;
}

// DC line-to-line resistance from terminal voltage and current. Check
// the no-load flux fundamental, then drive the same stationary machine
// with DC q-axis voltages to compare saturated shaft torque.
static void winding(const char *name, double r, double kv) {
	job_t j = {.freq = 1, .volts = 1, .gain = .3, .method = "v4", .env = "ideal"};
	strcpy(j.motor, name);
	plant_t p;
	setup_t s;
	prepare(&j, &p, &s);
	initialize(&p, .7, 0.);
	assert(p.driven && !p.inv.ron);
	vec_t v = {.5, -.5 / sqrt(3.)};
	for (int i = 0; i < 2000; i++) apply_voltage(&p, v, 25e-6);
	double abc[3];
	phase_currents(p.at.i, abc);
	double measured = 1. / abc[0];
	assert(!p.outside && fabs(measured - r) < 1e-6 && fabs(abc[2]) < 1e-6);
	double pm = 0., torque = 0., u = .5 * r * p.m.rated;
	for (int a = 0; a < 24; a++) {
		double t = a * M_PI / 72.;
		initialize(&p, t, 0.);
		pm += p.x.d / 24.;
		for (int i = 0; i < 2000; i++) apply_voltage(&p, (vec_t){-u * sin(t), u * cos(t)}, 25e-6);
		assert(!p.outside && fabs(p.at.iq - p.m.rated) < 1e-4 && fabs(p.at.id) < 1e-4);
		torque += p.at.torque / 24.;
	}
	double rpm = 60. / (2 * M_PI * sqrt(3.) * 11 * p.m.pairs * pm);
	double wheel = (torque - .7 * p.stiction) * 11 * .94 - 11 * p.gear.drag;
	printf("%s Rll %.3f ohm, Kv %.3f wheel rpm/V, %.0f A, shaft %.3f Nm, low-speed wheel %.2f Nm\n",
	       name, measured, rpm, p.m.rated, torque, wheel);
	assert(fabs(rpm / kv - 1) < .05 && wheel > 24. && wheel < 33.);
}

int main(void) {
	load_map("data/lrk.bin");
	winding("g310", .124, 8.5);
	winding("g310_8t", .098, 10.6);
	const char *names[] = {"g310", "g310_drag", "g310_bare", "road"};
	for (int i = 0; i < 4; i++) {
		double a = test(names[i], i == 3, 1. / 60000.);
		double b = test(names[i], i == 3, 1. / 960000.);
		printf("%s peak reflected speed %.4f vs %.4f rad/s\n", names[i], a, b);
		assert(fabs(a - b) < .01 * b);
	}
}
