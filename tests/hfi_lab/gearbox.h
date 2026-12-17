// SPDX-License-Identifier: GPL-3.0-or-later
// Refer both sides of the mesh or clutch to the motor
// shaft. No external speed source during detection or commissioning.
#ifndef HFI_LAB_GEARBOX_H_
#define HFI_LAB_GEARBOX_H_
#include <math.h>
#include <string.h>

static inline void bbshd_setup(plant_t *p) {
	gearbox_t *g = &p->gear;
	p->stiction = .080;
	g->inertia = .0024 / (21.9 * 21.9);
	g->drag = .020;
	g->stiffness = 120.;
	g->slack = .045;
	if (!strcmp(p->m.name, "bbshd_drag")) {
		p->stiction = .18;
		g->drag = .05;
		g->slack = .10;
	}
	if (!strcmp(p->m.name, "bbshd_wheel")) {
		double r = .34 * 42 / (34 * 21.9);
		g->inertia += 2. * r * r; // lifted wheel, 2 kg equivalent rim
		g->drag += .004;
		g->stiffness = 18.;
		g->slack += .8;
	}
}

// Launch on level ground with chain taut. The rear wheel, tire inertia
// and bike + rider mass replace the lifted or disconnected wheel.
static inline void bbshd_launch(plant_t *p) {
	double r = .34 * 42 / (34 * 21.9);
	gearbox_t *g = &p->gear;
	g->inertia = .0024 / (21.9 * 21.9) + 102 * r * r;
	g->drag = (!strcmp(p->m.name, "bbshd_drag") ? .05 : .02) + .006 * 100 * 9.81 * r;
	g->stiffness = 18.;
	g->slack = .045;
	g->twist = -g->slack;
}

static inline void g310_setup(plant_t *p) {
	gearbox_t *g = &p->gear;
	// Sliding drag plus reflected freewheel/bearing drag at 94% efficiency.
	p->stiction = .080;
	g->inertia = (!strcmp(p->m.name, "g310_bare") ? .002 : .130) / (11. * 11.);
	g->drag = .94 * (.666 / 11. - .7 * p->stiction);
	g->stiffness = 100.;
	g->slack = .05;
	if (!strcmp(p->m.name, "g310_drag")) {
		p->stiction = .14;
		g->drag = .010;
		g->slack = .15;
	}
}

// Same road and tire for every launch. The bare-shell sensitivity
// is an alternate commissioning fixture only.
static inline void g310_launch(plant_t *p) {
	double r = .33 / 11.;
	gearbox_t *g = &p->gear;
	g->inertia = .130 / (11. * 11.) + 101 * r * r;
	g->drag += .006 * 100 * 9.81 * r;
	g->twist = -g->slack;
}

// The QS reduction is backdrivable. Use two tooth flanks, output oil
// drag and input seal friction, with no bicycle freewheel or road load.
static inline void qsj165_setup(plant_t *p) {
	const double ratio = 45. / 19.;
	p->stiction = .30;
	p->gear = (gearbox_t){.inertia = .0005 / (ratio * ratio), .stiffness = 3200.,
			.slack = .003, .viscous = .00085};
}

// Backward Euler on the dead-band spring. The free end position fixes
// which flank is in contact. Solve the two signed velocities together.
static inline void qsj165_step(plant_t *p, state_t *end, double dt) {
	gearbox_t *g = &p->gear;
	double h = dt / p->m.inertia;
	double mass = g->inertia + dt * g->viscous;
	double u = dt / mass, v = g->speed * g->inertia / mass;
	double free = g->twist + dt * (end->speed / p->m.pairs - v);
	double excess = free - fmax(-g->slack, fmin(g->slack, free));
	double t = g->stiffness * excess / (1. + dt * g->stiffness * (h + u));
	g->speed = v + u * t;
	g->twist = free - dt * (h + u) * t;
	double drop = p->m.pairs * h * t;
	end->speed -= drop;
	end->theta -= .5 * dt * drop;
}

// Bicycle overrunning clutches. At each accepted drive slice first
// solve with the output stuck. If breakaway occurs, eliminate both
// velocities with output sliding. The unilateral projection permits
// neither tensile tooth force nor regenerative torque from the output.
static inline void gearbox_step(plant_t *p, state_t *end, double dt) {
	if (qsj165_motor(p->m.model)) {
		qsj165_step(p, end, dt);
		return;
	}
	gearbox_t *g = &p->gear;
	double eta = .94, h = dt / p->m.inertia, u = dt / g->inertia;
	double w = end->speed / p->m.pairs;
	double b = g->stiffness * dt + (g->twist > 0 ? .015 : 0);
	double a = g->stiffness * g->twist + b * w;
	double t = fmax(0., a / (1 + b * h));
	double free = g->speed - u * g->drag;
	if (free + u * eta * t > 0.) {
		t = fmax(0., (a - b * free) / (1 + b * (h + u * eta)));
	}
	g->speed = fmax(0., free + u * eta * t);
	g->twist = fmax(-g->slack, g->twist + dt * (w - h * t - g->speed));
	double drop = p->m.pairs * h * t;
	end->speed -= drop;
	end->theta -= .5 * dt * drop;
}
#endif
