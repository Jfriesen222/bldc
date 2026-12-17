// Exercise the same static coenergy and inversion functions as the plant.
#include "../plant.c"
#include <assert.h>

typedef struct {
	machine_t motor;
	double bus, adc, zv, loss;
} test_spec_t;

static const test_spec_t motors[] = {
#include "cases.inc"
};

static double balance(const test_spec_t *spec) {
	const machine_t *m = &spec->motor;
	plant_t p = {.m = *m, .driven = false};
	p.inv.substeps = 3;
	double v = fmin(.12 * spec->bus, 250. * m->ld * m->rated);
	initialize(&p, .37, 41.);
	double energy = p.at.energy;
	double kinetic = .5 * m->inertia * pow(p.x.speed / m->pairs, 2.);
	for (int j = 0; j < 5000; j++) {
		apply_voltage(&p, (vec_t){v * sin(1600 * p.time), v * cos(1150 * p.time)}, 2e-6);
		assert(!p.outside);
	}
	double mech = .5 * m->inertia * pow(p.x.speed / m->pairs, 2.) - kinetic;
	double residual = p.work - (p.heat + p.shaft_work + p.at.energy - energy);
	double denom = fabs(p.work) + p.heat;
	assert(fabs(p.shaft_work - mech) < 1.e-5 * denom);
	assert(fabs(residual) < 1.e-5 * denom);
	return residual / denom;
}

static void check(const test_spec_t *spec) {
	const machine_t *m = &spec->motor;
	double limit = traction_scale[m->model - TRACTION_BEGIN].limit;
	plant_t plant = {.m = *m};
	initialize(&plant, .75, 0.);
	assert(!plant.at.invalid && hypot(plant.at.id, plant.at.iq) < 1e-8);
	assert(fabs(plant.at.pd - m->pm) < 1.e-9 && fabs(plant.at.pq) < 1.e-10);
	assert(fabs(1. / plant.at.gdd - m->ld) < 1.e-8 * m->ld);
	assert(fabs(1. / plant.at.gqq - m->lq) < 1.e-8 * m->lq);
	for (int sign = -1; sign <= 1; sign += 2) {
		vec_t f;
		assert(!static_flux(*m, 0., sign * 1.01 * limit, &f));
		assert(static_flux(*m, 0., sign * limit, &f));
		field_t edge = magnetic_field(m, (state_t){.d = f.x, .q = f.y});
		assert(!edge.invalid && hypot(edge.id, edge.iq - sign * limit) < 1.e-7);
		assert(magnetic_field(m, (state_t){.d = f.x, .q = 1.01 * f.y}).invalid);
	}
	uint32_t seed = 7165;
	double worst = 0., grad = 0., skew = 0.;
	for (int i = 0; i < 10000; i++) {
		state_t current = {.d = .999 * limit * random_signed(&seed), .q = .999 * limit * random_signed(&seed)};
		field_t f = {0};
		coenergy(m->model, current, &f);
		assert(f.gdd > 0. && f.gdd * f.gqq > f.gdq * f.gdq);
		state_t x = {.d = f.pd, .q = f.pq};
		field_t a = magnetic_field(m, x);
		assert(!a.invalid);
		double err = hypot(a.id - current.d, a.iq - current.q);
		assert(err < 1.e-7);
		worst = fmax(worst, err);
		double eps = 1.e-6 * m->ld * m->rated;
		state_t d1 = x, d2 = x, q1 = x, q2 = x;
		d1.d += eps;
		d2.d -= eps;
		q1.q += eps;
		q2.q -= eps;
		field_t u = magnetic_field(m, d1), v = magnetic_field(m, d2);
		field_t w = magnetic_field(m, q1), z = magnetic_field(m, q2);
		assert(!u.invalid && !v.invalid && !w.invalid && !z.invalid);
		double id = (u.energy - v.energy) / (3. * eps);
		double iq = (w.energy - z.energy) / (3. * eps);
		assert(isfinite(id) && isfinite(iq));
		grad = fmax(grad, hypot(id - a.id, iq - a.iq) / m->rated);
		skew = fmax(skew, fabs((u.iq - v.iq) - (w.id - z.id)) / m->rated);
	}
	assert(grad < 1.e-7 && skew < 1.e-9);
	printf("%s,%.5g,%.5g,%.5g,%.5g\n", m->name, worst, grad, skew, balance(spec));
}

int main(void) {
	load_map("data/lrk.bin");
	puts("motor,err_A,gradient_pu,reciprocity_pu,energy_rel");
	for (unsigned i = 0; i < sizeof(motors) / sizeof(motors[0]); i++) {
		check(&motors[i]);
	}
	return 0;
}
