// SPDX-License-Identifier: GPL-3.0-or-later
#include "plant.h"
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
	plant_t p = {.m = {.name = name, .pairs = 4, .inertia = .00036}};
	bbshd_setup(&p);
	if (road) bbshd_launch(&p);
	gearbox_t *g = &p.gear;
	g->twist = -g->slack;
	p.x.speed = 4 * 20.;
	gearbox_step(&p, &p.x, dt);
	assert(!g->speed && g->twist < 0 && p.x.speed == 80.);
	int n = (int)round(.04 / dt);
	double peak = 0;
	for (int i = 0; i < 3 * n; i++) {
		if (i < n) p.x.speed += 4 * dt * 2 / p.m.inertia;
		if (i == 2 * n) p.x.speed = -80.;
		double before = stored(&p);
		gearbox_step(&p, &p.x, dt);
		assert(stored(&p) <= before + 1.e-12 && g->speed >= 0);
		if (i > 2 * n) assert(p.x.speed <= -80.);
		peak = fmax(peak, g->speed);
	}
	assert(peak > 0. && g->twist == -g->slack);
	return peak;
}

int main(void) {
	const char *names[] = {"bbshd", "bbshd_drag", "bbshd_wheel", "road"};
	for (int i = 0; i < 4; i++) {
		double a = test(names[i], i == 3, 1. / 60000.);
		double b = test(names[i], i == 3, 1. / 960000.);
		printf("%s peak reflected speed %.4f vs %.4f rad/s\n", names[i], a, b);
		assert(fabs(a - b) < .01 * b);
	}
}
