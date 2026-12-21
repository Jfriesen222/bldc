// SPDX-License-Identifier: GPL-3.0-or-later
// SIA155-48 scenario. See README.md for units, derivation and assumptions.
#ifndef HFI_LAB_HAIRPIN_MODEL_H_
#define HFI_LAB_HAIRPIN_MODEL_H_

#include "../plant.h"
#include <math.h>

typedef struct {
	double l, tau;
} hairpin_mode_t;

#include "modes.h"

typedef struct {
	double d, q, dd, dq, qq, energy;
} hairpin_flux_t;

// One convex coenergy. The saturating term represents a common iron
// path with PM bias. Subtract its value, slope and curvature at rest
// to keep the PM flux and both assumed small-signal slopes explicit.
static inline hairpin_flux_t hairpin_flux(const machine_t *m, double d, double q) {
	double scale = m->model == HAIRPIN_WEAK ? .25 : 1.;
	double u = 1. / 230., v = 1. / 220., x = 1. + u * d, y = v * q;
	double r = sqrt(1. + x * x + y * y), a = scale / r, b = a / (r * r);
	double ld = m->ld - .5 * scale * u * u * M_SQRT1_2;
	double lq = m->lq - scale * v * v * M_SQRT1_2;
	double pm = m->pm - scale * u * M_SQRT1_2;
	return (hairpin_flux_t){.d = pm + ld * d + a * u * x,
			.q = lq * q + a * v * y,
			.dd = ld + u * u * (a - b * x * x),
			.dq = -u * v * b * x * y,
			.qq = lq + v * v * (a - b * y * y),
			.energy = d * (pm + .5 * ld * d) + .5 * lq * q * q + scale * (r - M_SQRT2)};
}

// Solve the current and the winding's endpoint states together. At dt=0
// this just evaluates the field with the internal states held fixed.
// Unlike rotor diffusion, lag[] stores STATIONARY alpha,beta inductor
// currents. Each branch is a parallel RL in series with the motor.
static inline field_t hairpin_field(const machine_t *m, state_t *s, const plant_t *p, double dt) {
	const hairpin_mode_t *mode = m->model == HAIRPIN_THIN ? hairpin_8 : hairpin_4;
	const double c = cos(s->theta), t = sin(s->theta);
	double response[RELAXATION_POLES], h = 0, delta = 0, a = 0, b = 0;
	double scale = m->r / .0048;
	int n = m->model == HAIRPIN_DC ? 0 : RELAXATION_POLES;
	if (!n) {
		for (int j = 0; j < RELAXATION_POLES; j++) delta += mode[j].l;
		h = delta;
	}
	for (int j = 0; j < n; j++) {
		double u = dt * scale / mode[j].tau;
		double k = u > 0 ? -expm1(-u) : 0;
		response[j] = u > 0 ? 1. - k / u : 0;
		vec_t *z = s->lag + j;
		if (p) {
			vec_t prev = p->x.lag[j];
			z->x = prev.x * (1. - k) + (k - response[j]) * p->at.i.x;
			z->y = prev.y * (1. - k) + (k - response[j]) * p->at.i.y;
		}
		a += mode[j].l * z->x;
		b += mode[j].l * z->y;
		h += mode[j].l * response[j];
		delta += mode[j].l;
	}
	// The DC slope includes winding penetration. Remove the DC term
	// before adding the actual dynamic series flux. The rotor damper
	// acts on the magnetic flux only (not winding flux).
	double kd = m->damper / m->ld, kq = m->damper / m->lq;
	double target_d = s->d - c * a - t * b, target_q = s->q + t * a - c * b;
	double d = p ? p->at.id - kd * (p->at.static_d - m->pm - p->x.zd) : 0;
	double q = p ? p->at.iq - kq * (p->at.static_q - p->x.zq) : 0;
	field_t f = {.pd = s->d, .pq = s->q};
	for (int i = 0; i < 10; i++) {
		hairpin_flux_t w = hairpin_flux(m, d, q);
		double pd = w.d - delta * d, pq = w.q - delta * q;
		double xd = pd - m->pm - s->zd, xq = pq - s->zq;
		f.id = d + kd * xd;
		f.iq = q + kq * xq;
		double x = pd + h * f.id - target_d, y = pq + h * f.iq - target_q;
		if (fabs(x) + fabs(y) < 1.e-14) {
			f.static_d = pd;
			f.static_q = pq;
			f.i = (vec_t){c * f.id - t * f.iq, t * f.id + c * f.iq};
			double e = kd * xd * xd + kq * xq * xq;
			if (m->damper) f.loss = 1.5 * e / m->tau;
			f.energy = pd * d + pq * q - w.energy + .5 * (delta * (d * d + q * q) + e);
			if (!n) f.energy += .5 * delta * (f.id * f.id + f.iq * f.iq);
			// Pure slot cogging. Its amplitude is a sensitivity assumption.
			double ripple = m->slot / (1.5 * m->pairs * 12.);
			f.energy += ripple * cos(12. * s->theta);
			f.torque = 1.5 * m->pairs * (pd * f.iq - pq * f.id + 12. * ripple * sin(12. * s->theta));
			for (int j = 0; j < n; j++) {
				vec_t *z = s->lag + j;
				z->x += response[j] * f.i.x;
				z->y += response[j] * f.i.y;
				double u = f.i.x - z->x, v = f.i.y - z->y;
				f.energy += .5 * mode[j].l * (z->x * z->x + z->y * z->y);
				f.loss += 1.5 * mode[j].l * scale / mode[j].tau * (u * u + v * v);
			}
			f.energy *= 1.5;
			f.invalid = d * d + q * q > 500. * 500.;
			return f;
		}
		x /= 1. + h * kd;
		y /= 1. + h * kq;
		double dd = w.dd - delta + h / (1. + h * kd);
		double qq = w.qq - delta + h / (1. + h * kq);
		double inv = 1. / (dd * qq - w.dq * w.dq);
		d -= (qq * x - w.dq * y) * inv;
		q -= (dd * y - w.dq * x) * inv;
	}
	f.invalid = true;
	return f;
}
#endif
