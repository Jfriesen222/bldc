// SPDX-License-Identifier: GPL-3.0-or-later
// Re-link the normal simulator with a plant setup wrapper for sensitivity
// tests only. Observe the same controller and same measurement interface.
#include "../cases.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void hairpin_prepare(const job_t *j, plant_t *p, setup_t *s);
bool hairpin_stress(const job_t *j);

static bool factor(const char *s) {
	const char *v = getenv("HAIRPIN_FACTOR");
	return v && !strcmp(v, s);
}

bool stress_supply(const job_t *j) {
	return hairpin_stress(j) && !factor("ripple");
}

void prepare(const job_t *j, plant_t *p, setup_t *s) {
	hairpin_prepare(j, p, s);
	inverter_t *v = &p->inv;
	if (factor("noise")) v->noise = 0;
	if (factor("gain")) memset(v->gain, 0, sizeof v->gain);
	if (factor("offset")) memset(v->offset, 0, sizeof v->offset);
	if (factor("pedestal")) memset(v->pedestal, 0, sizeof v->pedestal);
	if (factor("quantization")) v->continuous = true;
	if (factor("bandwidth")) v->filter = 1.2e-6;
	if (factor("dead")) v->dead = s->deadtime;
	if (factor("bus")) v->bus = s->bus;
	if (factor("cogging")) p->m.slot = 0;
	if (factor("resistance")) p->m.r = .0048;
	if (factor("substeps")) v->substeps = 8;
	if (factor("slices")) v->slices = 32;
	if (factor("report")) {
		fprintf(stderr, "board %d gain %.6g %.6g %.6g offset %.6g %.6g %.6g noise %.6g dead %.6g "
				"bus %.6g filter %.6g R %.6g J %.6g\n", j->board, v->gain[0], v->gain[1], v->gain[2],
				v->offset[0], v->offset[1], v->offset[2], v->noise, v->dead, v->bus, v->filter, p->m.r, p->m.inertia);
	}
}
