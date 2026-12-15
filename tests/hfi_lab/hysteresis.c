// Reduced model of the change produced by adding hysteresis to the
// transient FE. State is a stator-frame flux difference r. A stop stores
// g |r|²/2 and contributes g r to current. Its dynamics are
//
//   dr = d(lambda) - (r/tau) dt - dz,   |r| <= R
//
// where dz is zero inside the ball, and an outward normal at sliding
// contact. Dissipation g (|r|²/tau dt + R |dz|) is nonnegative. The one
// finite tau is a fit to the screening of the minor loop by sheet diffusion.
// Neither the thresholds nor the gain are HFI calibration data.
#include "plant.h"
#include <math.h>

static double dot(vec_t a, vec_t b) {
	return a.x * b.x + a.y * b.y;
}

static vec_t plus(vec_t a, vec_t b, double m) {
	return (vec_t){a.x + m * b.x, a.y + m * b.y};
}

static vec_t stator(const state_t *s) {
	double c = cos(s->theta), t = sin(s->theta);
	return (vec_t){s->d * c - s->q * t, s->d * t + s->q * c};
}

static double ramp(double x) {
	return x < 1.e-5 ? 1. - x * (.5 - x / 6.) : -expm1(-x) / x;
}

// Closed form for constant stator voltage after subtracting the ohmic
// drop. Even the sliding part can be integrated analytically. There,
// tan(phi/2) decays exponentially, phi being the angle from d(lambda).
static double follow(const stop_t *cell, vec_t a, vec_t v, double dt, vec_t *end) {
	double r = cell->radius;
	double u = dt * cell->rate;
	vec_t d = plus(v, a, -u);
	double k = ramp(u);
	vec_t free = plus(a, d, k);
	bool slide = dot(free, free) > r * r && dot(d, d) > 0.;
	double t = 1.;
	if (slide) {
		// Solve |a+s*d|=r using the positive root, avoiding cancellation
		// when a is near the boundary and the velocity is outward.
		double b = dot(a, d), c = fmax(0., r * r - dot(a, a));
		double root = sqrt(b * b + dot(d, d) * c);
		k = b > 0 ? c / (b + root) : (root - b) / dot(d, d);
		t = u > 0 ? -log1p(-u * k) / u : k;
		t = fmin(1., fmax(0., t));
	}
	*end = plus(a, d, k);
	double loss = 0;
	if (u > 0.) {
		double w = u * t;
		double p = w < 1.e-4 ? .5 - w * (1. / 6. - w / 24.) : (1. - ramp(w)) / w;
		vec_t mean = plus(a, d, t * p);
		loss = t * dot(v, mean) - .5 * (dot(*end, *end) - dot(a, a));
	}
	if (slide && t < 1.) {
		double length = sqrt(dot(v, v));
		if (length > 1.e-20) {
			vec_t e = {v.x / length, v.y / length};
			double z = (e.x * end->y - e.y * end->x) / (r + dot(e, *end));
			double s = (1. - t) * length / r;
			double q = z * exp(-s);
			loss += r * r * (s + log1p(q * q) - log1p(z * z));
			double x = r * (1. - q * q) / (1. + q * q), y = r * (2. * q) / (1. + q * q);
			*end = (vec_t){x * e.x - y * e.y, x * e.y + y * e.x};
		}
	}
	return cell->gain * fmax(loss, 0.);
}

double stop_advance(const machine_t *m, const state_t *a, state_t *b, double dt) {
	vec_t v = plus(stator(b), stator(a), -1.);
	double loss = 0.;
	for (int i = 0; i < STOPS; i++) {
		loss += follow(&m->stops[i], a->memory[i], v, dt, &b->memory[i]);
	}
	return 1.5 * loss;
}

// The extra energy depends on stator linkage alone. At fixed stator
// linkage it has no explicit angle derivative and hence no direct torque.
void stop_field(const machine_t *m, const state_t *s, field_t *f) {
	vec_t i = {0};
	for (int j = 0; j < STOPS; j++) {
		double g = m->stops[j].gain;
		vec_t r = s->memory[j];
		i = plus(i, r, g);
		f->energy += .75 * g * dot(r, r);
	}
	double c = cos(s->theta), t = sin(s->theta);
	f->i = plus(f->i, i, 1.);
	f->id += c * i.x + t * i.y;
	f->iq += c * i.y - t * i.x;
}
