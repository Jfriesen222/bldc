// SPDX-License-Identifier: GPL-3.0-or-later
// Check the configured axes, physical DC tangents and backdrivable mesh.
#include "cases.h"
#include "gearbox.h"
#include <assert.h>
#include <stdio.h>

typedef struct {
	double pm, ld, lq, ldq, torque, peak;
} point_t;

// Difference the currents with the AC branches relaxed at each point.
// Invert the full tensor before averaging over an electrical slot period.
static point_t sample(const machine_t *m, double iq) {
	point_t mean = {0};
	const double eps = 1e-8;
	const int n = 360;
	for (int k = 0; k < n; k++) {
		state_t x = {.theta = k * M_PI / (3. * n)};
		vec_t flux;
		bool valid = static_flux(*m, x.theta, iq, &flux);
		assert(valid);
		x.d = flux.x;
		x.q = flux.y;
		field_t f = magnetic_field(m, x);
		assert(!f.invalid && hypot(f.id, f.iq - iq) < 1e-5);
		state_t a = x, b = x, c = x, d = x;
		a.d += eps;
		b.d -= eps;
		c.q += eps;
		d.q -= eps;
		field_t u = magnetic_field(m, a), v = magnetic_field(m, b);
		field_t w = magnetic_field(m, c), z = magnetic_field(m, d);
		double dd = (u.id - v.id) / (2 * eps), qq = (w.iq - z.iq) / (2 * eps);
		double dq = (u.iq - v.iq) / (2 * eps), qd = (w.id - z.id) / (2 * eps);
		double det = dd * qq - dq * qd;
		assert(det > 0 && dd > 0 && fabs(dq - qd) * m->ld < 1e-7);
		mean.ld += qq / det / n;
		mean.lq += dd / det / n;
		mean.ldq -= dq / det / n;
		mean.pm += x.d / n;
		mean.torque += f.torque / n;
		mean.peak = fmax(mean.peak, fabs(f.torque));
	}
	printf("%s %g A  d flux %.7f mWb  Ldd/Lqq/Ldq %.6f/%.6f/%.6f uH  mean/peak %.5f/%.5f Nm\n",
			m->name, iq, mean.pm * 1e3, mean.ld * 1e6, mean.lq * 1e6, mean.ldq * 1e6,
			mean.torque, mean.peak);
	return mean;
}

// The QS test sheet gives AC voltage and current, but no d/q split.
// At fixed current amplitude find a negative d component that matches
// the fundamental voltage. This is a steady-state plausibility check.
static void dyno(plant_t p) {
	const machine_t *m = &p.m;
	const double speed = 403.51 * 2. * M_PI, ratio = 45. / 19.;
	const double amps = sqrt(2.) * 202.49, volts = sqrt(2. / 3.) * 46.582;
	assert(fabs(60. * 403.51 / (m->pairs * ratio) - 2044.6) < 1.);
	double lo = 0., hi = .75, id, iq, voltage, torque, d, q;
	for (int step = 0; step < 24; step++) {
		double a = (lo + hi) * .5;
		id = -amps * sin(a);
		iq = amps * cos(a);
		const int n = 48;
		d = q = torque = 0.;
		for (int k = 0; k < n; k++) {
			state_t x = {.d = m->pm, .theta = k * M_PI / (3. * n)};
			field_t f = magnetic_field(m, x);
			for (int j = 0; j < 80 && hypot(f.id - id, f.iq - iq) > 1e-6; j++) {
				x.d += .5 * m->ld * (id - f.id);
				x.q += .5 * m->lq * (iq - f.iq);
				f = magnetic_field(m, x);
			}
			assert(!f.invalid && hypot(f.id - id, f.iq - iq) <= 1e-6);
			d += x.d / n;
			q += x.q / n;
			torque += f.torque / n;
		}
		voltage = hypot(m->r * id - speed * q, m->r * iq + speed * d);
		if (voltage > volts) lo = a;
		else hi = a;
	}
	assert(fabs(voltage - volts) < 1e-4);
	double drag = .7 * p.stiction + (.00015 + p.gear.viscous) * speed / m->pairs;
	printf("QS 403.51 Hz  Id/Iq %.2f/%.2f A  output %.2f Nm  reported 70.07 Nm\n",
			id, iq, ratio * (torque - drag));

	// Replay the fundamental under imposed speed. Start near the operating
	// point and let the slot harmonics and relaxation modes settle.
	const int n = 1024;
	const double dt = 2. * M_PI / (speed * n);
	const double vd = m->r * id - speed * q, vq = m->r * iq + speed * d;
	initialize(&p, 0., speed);
	p.x.d = d;
	p.x.q = q;
	p.at = magnetic_field(m, p.x);
	p.wave.running = true;
	double initial = 0.;
	for (int k = 0; k < 48 * n; k++) {
		if (k == 40 * n) {
			initial = p.at.energy;
			p.work = p.heat = p.shaft_work = 0.;
			p.wave.score = true;
		}
		double a = (k + .5) * speed * dt;
		vec_t v = {cos(a) * vd - sin(a) * vq, sin(a) * vd + cos(a) * vq};
		apply_voltage(&p, v, dt);
		assert(!p.outside);
	}
	double t = p.wave.duration;
	double rms = sqrt((p.wave.id2 + p.wave.iq2) / (2. * t));
	double pf = p.work / (t * sqrt(3.) * 46.582 * rms);
	double balance = (initial + p.work - p.heat - p.shaft_work - p.at.energy) / t;
	printf("Sinusoidal drive  %.3f A RMS  PF %.5f  input %.2f W  output %.3f Nm  balance %.6f W\n",
			rms, pf, p.work / t, ratio * (p.wave.torque / t - drag), balance);
	assert(fabs(balance) < .1);
	assert(fabs(rms - 202.49) < 2.);
	assert(fabs(p.wave.torque / t - torque) < .1);
}

static double energy(const plant_t *p) {
	const gearbox_t *g = &p->gear;
	double y = fmax(0., fabs(g->twist) - g->slack);
	double w = p->x.speed / p->m.pairs;
	return .5 * (p->m.inertia * w * w + g->inertia * g->speed * g->speed + g->stiffness * y * y);
}

// Start either shaft moving, with the teeth centered. Momentum on the
// input basis can change only through external viscous drag in this test.
static void mesh(plant_t p, double speed, bool backdrive, double dt) {
	initialize(&p, .2, 0.);
	gearbox_t *g = &p.gear;
	if (backdrive) {
		g->speed = speed;
	} else {
		p.x.speed = p.m.pairs * speed;
	}
	double peak = 0.;
	for (int k = 0; k * dt < .01; k++) {
		double before = energy(&p), w = p.x.speed / p.m.pairs, v = g->speed;
		gearbox_step(&p, &p.x, dt);
		double motor = p.x.speed / p.m.pairs;
		double impulse = p.m.inertia * (motor - w) + g->inertia * (g->speed - v);
		assert(fabs(impulse + dt * g->viscous * g->speed) < 1e-14);
		assert(energy(&p) + dt * g->viscous * g->speed * g->speed <= before + 1e-12);
		double driven = backdrive ? motor : g->speed;
		if (!k) assert(driven == 0.);
		peak = fmax(peak, driven / speed);
	}
	assert(peak > .01);
}

int main(void) {
	load_map("data/lrk.bin");
	job_t j = {.motor = "qsj165", .freq = 1., .volts = 1., .gain = .30, .method = "new", .env = "ideal"};
	setup_t s;
	plant_t p;
	prepare(&j, &p, &s);
	assert(s.f_zv == 30000. && s.bus == 72. && s.max_current == 50. && p.m.pairs == 5);
	assert(fabs(s.r - .0017) < 1e-9 && fabs(s.pm - .014879) < 1e-8);
	assert(fabs(.5 * (s.ld + s.lq) - 19.5e-6) < 1e-11 && fabs(s.lq - s.ld - 9.01e-6) < 1e-11);
	const char *donor[] = {"qs138_90", "qs138_90_bias", "qs138_90_light"};
	assert(qsj165_motor(p.m.model));
	strcpy(j.motor, donor[p.m.model - QSJ165]);
	plant_t source;
	prepare(&j, &source, &s);
	sample(&source.m, 0.);
	point_t zero = sample(&p.m, 0.);
	assert(fabs(zero.pm / p.m.pm - 1.) < 1e-5 && fabs(zero.torque) < 1e-6);
	assert(fabs(zero.ld / p.m.ld - 1.) < 1e-5 && fabs(zero.lq / p.m.lq - 1.) < 1e-5);
	dyno(p);
	const double current[] = {50., 60., 300., 400.};
	for (unsigned i = 0; i < sizeof(current) / sizeof(current[0]); i++) {
		point_t a = sample(&p.m, current[i]), b = sample(&p.m, -current[i]);
		assert(a.torque > 0. && fabs(a.torque + b.torque) < 1e-5);
	}
	for (int sign = -1; sign <= 1; sign += 2) {
		for (int ratio = 1; ratio <= 8; ratio *= 8) {
			mesh(p, sign * 18., false, 1. / (30000. * ratio));
			mesh(p, sign * 18., true, 1. / (30000. * ratio));
		}
	}
	puts("QSJ165 flux and gearbox checks passed");
}
