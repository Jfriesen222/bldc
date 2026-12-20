#include "cases.h"
#include "relaxation.h"
#include "hfi_calibration.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr)                                                                                            \
	do {                                                                                                       \
		if (!(expr)) {                                                                                         \
			fprintf(stderr, "FAIL line %d  %s\n", __LINE__, #expr);                                            \
			exit(1);                                                                                           \
		}                                                                                                      \
	} while (0)

static plant_t model(const char *name) {
	job_t j = {.freq = 1, .volts = 1, .gain = .30, .method = "v4", .env = "ideal"};
	strcpy(j.motor, name);
	plant_t p;
	setup_t s;
	prepare(&j, &p, &s);
	return p;
}

static void gradient(plant_t p) {
	// Check gradient, reciprocity, passivity and the sign of torque against
	// independent central differences, including the explicit angle derivative.
	uint32_t seed = 5381;
	const machine_t *m = &p.m;
	for (int k = 0; k < 400; k++) {
		initialize(&p, 3.14 * random_signed(&seed), 0.);
		CHECK(hypot(p.at.id, p.at.iq) < 1e-7);
		state_t x = p.x;
		x.d += (p.gear.inertia ? .40 : .90) * m->rated * m->ld * random_signed(&seed);
		x.q += (p.gear.inertia ? .60 : .90) * m->rated * m->lq * random_signed(&seed);
		double eps = 5e-6 * m->ld * m->rated, a = 1e-6;
		if (spectrum(m->model)) {
			for (int j = 0; j < RELAXATION_POLES; j++) {
				double step = .1 * m->rated * m->ld;
				x.lag[j].x = step * random_signed(&seed);
				x.lag[j].y = step * random_signed(&seed);
				if (m->model == SKATE_DELTA) {
					x.lag_z[j] = step * random_signed(&seed);
				}
			}
		}
		if (hairpin_motor(m->model)) {
			for (int j = 0; j < RELAXATION_POLES; j++) {
				x.lag[j].x = .1 * m->rated * random_signed(&seed);
				x.lag[j].y = .1 * m->rated * random_signed(&seed);
			}
		}
		state_t d1 = x, d2 = x, q1 = x, q2 = x, t1 = x, t2 = x;
		// Hold stationary hairpin branch currents fixed. Other models
		// store flux minus each slow state, hence dr/dlambda = I.
		for (int j = 0; j < RELAXATION_POLES && !hairpin_motor(m->model); j++) {
			d1.lag[j].x += eps;
			d2.lag[j].x -= eps;
			q1.lag[j].y += eps;
			q2.lag[j].y -= eps;
		}
		d1.d += eps;
		d2.d -= eps;
		q1.q += eps;
		q2.q -= eps;
		t1.theta += a;
		t2.theta -= a;
		field_t f = magnetic_field(m, x), u = magnetic_field(m, d1), v = magnetic_field(m, d2);
		field_t w = magnetic_field(m, q1), z = magnetic_field(m, q2);
		CHECK(fabs(f.id - (u.energy - v.energy) / (3 * eps)) < 1e-7 * m->rated);
		CHECK(fabs(f.iq - (w.energy - z.energy) / (3 * eps)) < 1e-7 * m->rated);
		double gdd = (u.id - v.id) / (2 * eps), gqq = (w.iq - z.iq) / (2 * eps);
		double gdq = (u.iq - v.iq) / (2 * eps), gqd = (w.id - z.id) / (2 * eps);
		CHECK(fabs(gdq - gqd) * m->ld < 1e-7);
		CHECK(gdd > 0 && gqq > 0 && gdd * gqq > gdq * gqd && f.loss >= 0 && f.ac_loss >= 0);
		if (m->model == BIASED || m->model == SIXTH) {
			// A geometrically round iron path has no angular reference
			// apart from the PM source. Its principal axis must coincide
			// with the resultant MMF at every bias point.
			double im = m->pm / m->lq;
			CHECK(fabs(x.d * f.iq - x.q * (im + f.id)) < 1e-10 * im * m->pm);
			double radial_d = x.d * gdd + x.q * gdq;
			double radial_q = x.d * gqd + x.q * gqq;
			CHECK(fabs(radial_d * x.q - radial_q * x.d) < 1e-7 * im * m->pm);
			CHECK(fabs(f.torque - 1.5 * m->pairs * im * x.q) < 1e-10 * (1 + fabs(f.torque)));
		}
		if (m->model == SKATE_DELTA) {
			state_t a1 = x, a2 = x;
			a1.z += eps;
			a2.z -= eps;
			for (int j = 0; j < RELAXATION_POLES; j++) {
				a1.lag_z[j] += eps;
				a2.lag_z[j] -= eps;
			}
			field_t a3 = magnetic_field(m, a1), a4 = magnetic_field(m, a2);
			CHECK(!f.invalid);
			CHECK(fabs(f.iz - (a3.energy - a4.energy) / (3 * eps)) < 1e-7 * m->rated);
			double xz = (a3.id - a4.id) / (2 * eps), yz = (a3.iq - a4.iq) / (2 * eps);
			double zz = (a3.iz - a4.iz) / (2 * eps);
			CHECK(fabs(xz - (u.iz - v.iz) / (2 * eps)) * m->ld < 1e-7);
			CHECK(fabs(yz - (w.iz - z.iz) / (2 * eps)) * m->ld < 1e-7);
			CHECK((gdd * gqq - gdq * gqd) * zz > gqq * xz * xz + gdd * yz * yz - 2. * gdq * xz * yz);
		}
		double delta = magnetic_field(m, t1).energy - magnetic_field(m, t2).energy;
		double te = m->pairs * (1.5 * (x.d * f.iq - x.q * f.id) - delta / (2 * a));
		CHECK(fabs(f.torque - te) < 1e-6 * (1 + fabs(te)));
	}
}

static void energy(const char *name) {
	plant_t p = model(name);
	if (p.gear.inertia) {
		// Test magnetic energy separately from the gearbox.
		p.gear = (gearbox_t){0};
		p.stiction = 0.;
	}
	p.driven = false;
	p.load = .02;
	p.friction = .0003;
	// At 1 V the 2.7 uH inrunner exceeds the field map before the
	// first voltage reversal. Limit the flux swing of this test.
	double amplitude = rc_motor(p.m.model) ? fmin(1., .5 * 1150. * p.m.ld * p.m.rated) : 1.;
	p.inv.substeps = 3;
	initialize(&p, .37, 41.);
	double start = p.at.energy;
	double kinetic = .5 * p.m.inertia * pow(p.x.speed / p.m.pairs, 2);
	double external = 0;
	for (int j = 0; j < 4000; j++) {
		double t = p.time, w0 = p.x.speed / p.m.pairs;
		apply_voltage(&p, (vec_t){.75 * amplitude * sin(1600 * t), amplitude * cos(1150 * t)}, 2e-6);
		double wm = .5 * (p.x.speed / p.m.pairs + w0);
		external += (p.load + p.friction * wm) * wm * 2e-6;
	}
	double delta = p.at.energy - start;
	double residual = p.work - (p.heat + p.shaft_work + delta);
	double mech = .5 * p.m.inertia * pow(p.x.speed / p.m.pairs, 2) - kinetic;
	printf("%s energy residual %.3g J, mechanics %.3g J\n", name, residual, p.shaft_work - external - mech);
	CHECK(!p.outside);
	CHECK(fabs(residual) < 5e-6 * (fabs(p.work) + fabs(p.heat) + 1e-3));
	CHECK(fabs(p.shaft_work - external - mech) < 1e-8);
}

// Check the inverse Legendre transform where the measured data constrain it.
// The admissible region in flux coordinates is not a rectangle.
static void map_inverse(const char *name) {
	plant_t p = model(name);
	uint32_t seed = 4821;
	initialize(&p, .7, 0);
	CHECK(hypot(p.at.id, p.at.iq) < 1.e-8 && !p.at.invalid);
	for (int k = 0; k < 200; k++) {
		state_t x = p.x;
		double flux = p.m.ld * p.m.rated;
		x.d += .36 * flux * random_signed(&seed);
		x.q += .40 * flux * random_signed(&seed);
		field_t f = magnetic_field(&p.m, x);
		CHECK(!f.invalid && f.gdd * f.gqq > f.gdq * f.gdq && f.gdd > 0);
		CHECK(fabs(f.pd - x.d) < 1e-10 && fabs(f.pq - x.q) < 1e-10);
		double eps = 2e-6 * flux;
		state_t a = x, b = x, c = x, d = x;
		a.d += eps;
		b.d -= eps;
		c.q += eps;
		d.q -= eps;
		field_t u = magnetic_field(&p.m, a), v = magnetic_field(&p.m, b);
		field_t w = magnetic_field(&p.m, c), z = magnetic_field(&p.m, d);
		CHECK(!u.invalid && !v.invalid && !w.invalid && !z.invalid);
		CHECK(fabs((u.energy - v.energy) / (3 * eps) - f.id) < 1.e-5 * p.m.rated);
		CHECK(fabs((w.energy - z.energy) / (3 * eps) - f.iq) < 1.e-5 * p.m.rated);
		CHECK(fabs((u.iq - v.iq) - (w.id - z.id)) < 2.e-8 * p.m.rated);
	}
	// Very large pulses can traverse several spline cells in one step.
	p.m.r = 0;
	for (int i = 0; i < 80; i++) {
		double a = 2 * M_PI * i / 80;
		double f = .48 * p.m.ld * p.m.rated / 60e-6;
		vec_t v = {f * cos(a), f * sin(a)};
		apply_voltage(&p, v, 60e-6);
		apply_voltage(&p, (vec_t){-v.x, -v.y}, 60e-6);
		CHECK(!p.outside && hypot(p.at.id, p.at.iq) < 1e-7);
	}
}

// With the shaft fixed, PM flux drops out of d(psi)/dt. A linear
// reluctance can reveal an axis but cannot tell its two ends apart.
static double pole_contrast(const char *name) {
	plant_t a = model(name), b = a;
	a.driven = b.driven = true;
	initialize(&a, .32, 0.);
	initialize(&b, .32 + M_PI, 0.);
	double peak = 0.;
	for (int i = 0; i < 24; i++) {
		double angle = i * M_PI / 12.;
		for (int sign = -1; sign <= 1; sign += 2) {
			vec_t pulse = {sign * 5. * cos(angle), sign * 5. * sin(angle)};
			apply_voltage(&a, pulse, 20e-6);
			apply_voltage(&b, pulse, 20e-6);
			peak = fmax(peak, hypot(a.at.i.x - b.at.i.x, a.at.i.y - b.at.i.y));
		}
	}
	return peak;
}

static void closed_form(void) {
	CHECK(pole_contrast("round") < 1e-8);
	CHECK(pole_contrast("linear") < 1e-8);
	CHECK(pole_contrast("magnet_linear") < 1e-8);
	CHECK(pole_contrast("magnet") > .01);

	plant_t p = model("linear");
	initialize(&p, 0, 0);
	for (int j = 0; j < 500; j++) {
		apply_voltage(&p, (vec_t){.5, -.9}, 1e-6);
	}
	CHECK(fabs(p.at.id - .5 / p.m.r * (1 - exp(-p.time * p.m.r / p.m.ld))) < 2e-6);
	CHECK(fabs(p.at.iq + .9 / p.m.r * (1 - exp(-p.time * p.m.r / p.m.lq))) < 2e-6);

	// A rotating, open-circuit PM at constant speed generates omega * psi.
	initialize(&p, 0, 80);
	for (int j = 0; j < 4000; j++) {
		double mid = p.x.theta + .5e-6 * 80;
		vec_t v = {-80 * p.m.pm * sin(mid), 80 * p.m.pm * cos(mid)};
		apply_voltage(&p, v, 1e-6);
	}
	CHECK(hypot(p.at.id, p.at.iq) < 1e-6);

	for (int up = 0; up <= 1; up++) {
		p.m.r = 0;
		initialize(&p, .74, 0);
		double d = p.x.d;
		switch_half(&p, (pwm_t){5200, 1800, 3400}, 6000, up, 33e-6);
		double x = (p.x.d - d) / 33e-6, y = p.x.q / 33e-6;
		CHECK(fabs(x * cos(.74) - y * sin(.74) - 48 * (10400. - 1800 - 3400) / 18000) < 1e-10);
		CHECK(fabs(x * sin(.74) + y * cos(.74) - 48 * (1800. - 3400) / 6000 / sqrt(3.)) < 1e-10);
	}
}

// Exercise the time-domain poles independently of the magnetic fit. The
// measured difference from the static machine must equal K*s*tau/(1+s*tau).
static void ac_response(const char *dynamic, const char *dc) {
	const double frequency[] = {200., 3750., 8571., 15000., 60000.};
	plant_t stat = model(dc);
	double worst = 0;
	for (int axis = 0; axis < 2; axis++) {
		for (int f = 0; f < 5; f++) {
			plant_t p = model(dynamic);
			p.m.r = 0;
			double angle = .173;
			initialize(&p, angle, 0.);
			const branch_t *ac = spectrum(p.m.model);
			tensor_t k[RELAXATION_POLES];
			field_t aux = {0};
			ac_energy(&p.m, &p.x, &aux, k);
			const int n = f == 0 ? 65536 : 8192;
			const double dt = 1. / (frequency[f] * n), flux = 1e-8;
			double re[2] = {0}, im[2] = {0};
			for (int i = 0; i < RELAXATION_POLES; i++) {
				double u = 2 * M_PI * frequency[f] * ac[i].tau;
				double h = u / (1. + u * u);
				for (int j = 0; j < 2; j++) {
					double g = j != axis ? k[i].dq : j ? k[i].qq : k[i].dd;
					re[j] += g * u * h;
					im[j] += g * h;
				}
				p.x.lag[i] = (vec_t){axis ? 0. : flux * h, axis ? flux * h : 0.};
			}
			p.at = magnetic_field(&p.m, p.x);
			double x[2] = {0}, y[2] = {0};
			for (int j = 0; j < n; j++) {
				double a = 2 * M_PI * (j + 1) / n;
				double v = flux * (sin(a) - sin(2 * M_PI * j / n)) / dt;
				vec_t ab = {v * cos(angle + axis * M_PI / 2), v * sin(angle + axis * M_PI / 2)};
				apply_voltage(&p, ab, dt);
				field_t base = magnetic_field(&stat.m, p.x);
				for (int i = 0; i < 2; i++) {
					double diff = i ? p.at.iq - base.iq : p.at.id - base.id;
					x[i] += 2 * diff * sin(a) / (n * flux);
					y[i] += 2 * diff * cos(a) / (n * flux);
				}
			}
			CHECK(!p.outside && p.heat > 0);
			for (int i = 0; i < 2; i++) {
				double residual = hypot(x[i] - re[i], y[i] - im[i]) / hypot(re[axis], im[axis]);
				worst = fmax(worst, residual);
			}
		}
	}
	printf("%s maximum AC relative residual %.7g\n", dynamic, worst);
	CHECK(worst < 3.e-5);
}

// Verify the vector stop integrator at arbitrary incidence, including
// trajectories that hit the boundary part way through a segment.
static void stop_checks(const char *name) {
	plant_t p = model(name);
	const machine_t *m = &p.m;
	uint32_t seed = 92354971;
	double full = m->rated * m->ld;
	state_t a = {0};
	for (int k = 0; k < 4000; k++) {
		double dt = (1.02 + random_signed(&seed)) * 50.e-6;
		double u = random_signed(&seed);
		double v = random_signed(&seed);
		double t = .5 + .45 * random_signed(&seed);
		state_t mid = a, b = a;
		if (k % 7 == 0) {
			u = v = 0.;
		}
		b.d += full * u;
		b.q += full * v;
		mid.d += t * full * u;
		mid.q += t * full * v;
		double w = stop_advance(m, &a, &b, dt);
		state_t c = b;
		double split = stop_advance(m, &a, &mid, t * dt);
		split += stop_advance(m, &mid, &c, (1. - t) * dt);
		CHECK(isfinite(w) && w >= 0.);
		CHECK(fabs(w - split) < 1.e-10 * full * m->rated);
		for (int j = 0; j < STOPS; j++) {
			const stop_t *s = m->stops + j;
			vec_t x = b.memory[j], y = c.memory[j];
			CHECK(hypot(x.x, x.y) <= s->radius * (1. + 1.e-12));
			CHECK(hypot(x.x - y.x, x.y - y.y) < 1.e-10 * s->radius);
		}
		a = b;
	}
	// A scalar full reversal of amplitude A>R has loop area 4gR(A-R).
	// Use only the two rate-independent stops in this exact check.
	stop_t cells[STOPS];
	memcpy(cells, m->stops, sizeof(cells));
	cells[0].gain = 0.;
	p.m.stops = cells;
	double expected = 0.;
	for (int j = 1; j < STOPS; j++) {
		expected += 6. * cells[j].gain * cells[j].radius * (full - cells[j].radius);
	}
	state_t left = {.d = -full}, right = {.d = full}, start = {0};
	stop_advance(m, &start, &left, .003);
	double loss = stop_advance(m, &left, &right, .006);
	loss += stop_advance(m, &right, &left, .006);
	CHECK(fabs(loss - expected) < 1.e-10 * expected);
}

// Charge reversal, rail clamping and the area implied by a symmetric
// pair of MOSFETs. Check the integral independently by subdivision.
static void voltage_filter(void) {
	plant_t p = model("round");
	p.inv.ron = 0;
	p.voltage_tau = 208.25e-6;
	const vec_t voltage = {2., -1.};
	for (int n = 1; n <= 3; n += 2) {
		p.inv.substeps = n;
		initialize(&p, 0, 0);
		apply_voltage(&p, voltage, 35.e-6);
		apply_voltage(&p, (vec_t){0}, 8.e-6);
		double response = -expm1(-35.e-6 / p.voltage_tau) * exp(-8.e-6 / p.voltage_tau);
		CHECK(fabs(p.terminal.x - response * voltage.x) < 1.e-12);
		CHECK(fabs(p.terminal.y - response * voltage.y) < 1.e-12);
	}
}

static void charge_checks(void) {
	inverter_t inv = {.bus = 48};
	init_poles(&inv, 1.);
	const pole_curve_t *c = &inv.pole;
	CHECK(c->pair > 0. && c->slope > 0.);
	CHECK(fabs(c->area[CHARGE_BINS] - .5) < 1.e-12);
	for (int j = 0; j < CHARGE_BINS; j++) {
		CHECK(c->q[j + 1] > c->q[j]);
		CHECK(fabs(c->q[CHARGE_BINS - j] + c->q[j] - 1.) < 1.e-12);
	}
	double x = 0., drop = .015;
	CHECK(fabs(slew(c, &x, 1., drop) - .5) < 1.e-12 && x == 1.);
	CHECK(fabs(slew(c, &x, 3., drop) - 1. - drop) < 1.e-12 && x == 1.);
	CHECK(fabs(slew(c, &x, -2., drop) - (.5 - drop) / 2.) < 1.e-12 && x == 0.);
	uint32_t seed = 1311;
	for (int j = 0; j < 1000; j++) {
		double a = .5 + .5 * random_signed(&seed), u = 1. - a, b = a;
		double h = 2. * random_signed(&seed);
		double v = slew(c, &a, h, drop);
		double w = slew(c, &u, -h, drop);
		CHECK(fabs(v + w - 1.) < 1.e-10 && fabs(a + u - 1.) < 1.e-12);
		double sum = 0;
		for (int i = 0; i < 21; i++) {
			sum += slew(c, &b, h / 21., drop) / 21.;
		}
		CHECK(fabs(v - sum) < 1.e-10 && fabs(b - a) < 1.e-12);
	}
}

// Return the same high-quality axis after every commanded movement.
// Both direction votes look plausible, even when the pole is reversed.
static bool stuck(hfi_fixture_t *d, hfi_step_t step, void *pattern) {
	hfi_sat_t *s = d->state;
	for (int k = 0;; k++) {
		hfi_drive_mode_t mode = step(d, pattern, k).mode;
		if (mode == HFI_END) {
			return true;
		}
		if (mode == HFI_PROBE) {
			s->status = HFI_TRACKING;
			s->spatial.x = .18f;
			s->saliency = .30f;
			s->angle = 1.f;
		}
	}
}

static bool inconclusive(hfi_fixture_t *d, hfi_step_t step, void *pattern) {
	int *calls = d->context;
	CHECK(++*calls <= 2);
	CHECK(d->state->status == HFI_ACQUIRING && d->state->probing);
	CHECK(step(d, pattern, 0).mode == HFI_PROBE);
	d->state->status = HFI_INCONCLUSIVE;
	CHECK(step(d, pattern, 1).mode == HFI_END);
	return true;
}

static bool refuse(hfi_fixture_t *d, hfi_step_t step, void *pattern) {
	int *calls = d->context;
	(*calls)++;
	CHECK(step(d, pattern, 0).mode == HFI_PROBE);
	return false;
}

static void assert_stopped(hfi_sat_t *s, const hfi_settings_t *cfg, hfi_status_t expected) {
	hfi_vec_t a = {1.f, 1.f}, b = a;
	CHECK(s->status == expected);
	CHECK(!hfi_sat_active(s));
	hfi_sat_pulse(s, cfg, 20.f, &a, &b);
	CHECK(a.x == 0.f && a.y == 0.f && b.x == 0.f && b.y == 0.f);
	CHECK(s->status == expected);
}

static void check_interface(bool low) {
	hfi_settings_t cfg = {.dt = .00005f,
			.current = 50.f,
			.ld = 10e-6f,
			.lq = 13e-6f,
			.flux = .004f,
			.resistance = .018f,
			.deadtime = 360.e-9f,
			.low_side = low};
	hfi_cal_t cal = {.a = .03f};
	hfi_sat_defaults(&cfg, 48.f, cal);
	hfi_sat_t s;
	hfi_vec_t a, b;
	const float zero[3] = {0};
	const float duty[3] = {.5f, .5f, .5f};
	if (hfi_sat_low_side(&cfg) != low) {
		CHECK(!hfi_sat_valid(&cfg, cal));
		return;
	}
	CHECK(hfi_sat_valid(&cfg, cal));
	CHECK(hfi_sat_reference(&cfg, 4.f, 12.f) == 4.f);
	CHECK(hfi_sat_reference(&cfg, 150.f, 12.f) == 150.f);
	CHECK(fabsf(hfi_sat_reference(&cfg, 600.f, 90.f) - 400.f) < .001f);
	float ramp = .4f * cfg.ld / ((low ? 3.f : 4.f) * cfg.dt) + cfg.resistance;
	CHECK(fabsf(hfi_sat_reference(&cfg, 150.f, 1.f) * ramp - 1.f) < 1e-6f);
	hfi_settings_t ipm = cfg;
	ipm.lq = 4.f * ipm.ld;
	ramp = .035f * ipm.lq / ((low ? 2.f : 4.f) * ipm.dt) + ipm.resistance;
	CHECK(fabsf(hfi_sat_reference(&ipm, 150.f, 1.f) * ramp - 1.f) < 1e-6f);
	CHECK(!hfi_sat_reference(&cfg, 0.f, 12.f));
	CHECK(!hfi_sat_reference(&cfg, 150.f, NAN));
	CHECK(!hfi_sat_valid(NULL, cal));
	CHECK(!hfi_sat_valid(&cfg, (hfi_cal_t){.mode = 55}));
	CHECK(!hfi_sat_valid(&cfg, (hfi_cal_t){.a = NAN}));

	// A short rotating probe on a salient machine may miss the knee.
	// Limit the PI gain only when the running current crosses it.
	ipm = cfg;
	ipm.lq = ipm.ld / .3f;
	ipm.flux = ipm.lq * ipm.current / 1.7f;
	hfi_cal_t tilt = {.mode = HFI_ROTATING, .a = .03f, .b = .09f};
	hfi_sat_seed(&s, &ipm, tilt, 0.f, 0.f, false);
	CHECK(s.status == HFI_TRACKING && s.carrier.limit_kp);
	CHECK(!s.carrier.rising && s.carrier.tilt_range == 1.f);
	CHECK(hfi_sat_current_kp(&s, &ipm, .05f) == .05f);
	s.target = -1.6f * cfg.current;
	float bounded = hfi_sat_current_kp(&s, &ipm, .05f);
	CHECK(fabsf(bounded - .88f * cfg.ld / (cfg.dt * (1.f + 1.6f * 1.7f))) < 1e-6f);
	s.target = 0.f;
	s.carrier.operating.y = 1.6f;
	CHECK(fabsf(hfi_sat_current_kp(&s, &ipm, .05f) - bounded) < 1.e-6f);
	ipm.flux = ipm.lq * ipm.current / 3.f;
	hfi_sat_seed(&s, &ipm, tilt, 0.f, 0.f, false);
	CHECK(!s.carrier.rising && !s.carrier.limit_kp);
	tilt.a = -.08f;
	tilt.b = .90f;
	hfi_sat_seed(&s, &ipm, tilt, 0.f, 0.f, false);
	CHECK(s.carrier.rising && s.carrier.limit_kp && s.carrier.tilt_range > 3.f);

	// A strong axis can run quieter. A manual cut already below the
	// automatic target must not be attenuated a second time.
	hfi_settings_t test = cfg;
	test.lq = 2.f * test.ld;
	hfi_sat_seed(&s, &test, cal, .3f, -600.f, false);
	CHECK(s.status == HFI_TRACKING && s.speed == -600.f);
	CHECK(s.level.trim <= 0.f && s.level.moving > .4f && s.level.extra > 0.f);
	float automatic = 1.f - (s.level.moving + s.level.extra);

	// On re-entry at speed, V0 can already carry full torque current.
	// No other sample is available to cancel the carrier on this tick.
	const float loaded[] = {32.f, -16.f, -16.f};
	hfi_sat_adc(&s, &test, false, loaded, duty, 48.f);
	hfi_sat_sample(&s, &test);
	CHECK(s.status == HFI_TRACKING && fabsf(s.current.x - 32.f) < 1e-4f && fabsf(s.current.y) < 1e-4f);

	// Cutting below the moving target still allows a quieter hold.
	test.run_scale = .15f;
	test.run = cfg.run * test.run_scale;
	hfi_sat_seed(&s, &test, cal, .3f, 600.f, false);
	CHECK(s.status == HFI_TRACKING && !s.level.moving);
	CHECK(fabsf(test.run_scale * (1.f - s.level.extra) - fminf(automatic, test.run_scale)) < 1e-5f);
	test.run_scale = .08f;
	test.run = cfg.run * test.run_scale;
	hfi_sat_seed(&s, &test, cal, .3f, 600.f, false);
	CHECK(s.status == HFI_TRACKING && !s.level.moving && !s.level.extra);
	hfi_sat_seed(&s, &test, cal, .3f, HFI_SAT_MAX_SPEED + 1.f, false);
	assert_stopped(&s, &test, HFI_BAD_CONFIG);

	// A crossing can retain the measured gap and mixed derivatives
	// from a scan on this motor. Never carry a pending pair across it.
	s.saliency = -.08f;
	s.cross = -.012f;
	s.saturation = .108f;
	s.carrier.ready = 3;
	s.v0.bus = 43.f;
	hfi_sat_seed(&s, &test, cal, .3f, -100.f, true);
	CHECK(s.status == HFI_TRACKING && s.saliency == -.08f && s.cross == -.012f && s.saturation == .108f);
	CHECK(!s.carrier.ready && !s.v0.bus);
	hfi_sat_seed(&s, &test, cal, .3f, -100.f, false);
	CHECK(s.saliency == .5f && s.cross == cal.a && s.saturation == 0.f);
	for (int i = 0; i < 2; i++) {
		hfi_cal_t profile = {.mode = i ? HFI_CURVATURE : HFI_SLOTS};
		int samples = i ? 16 : 10;
		hfi_sat_seed(&s, &test, profile, .3f, -100.f, false);
		CHECK(s.status == HFI_SETTLING && !s.carrier.ng);
		s.status = HFI_TRACKING;
		s.carrier.ng = samples;
		s.carrier.tref = .25f;
		s.carrier.inv_tref = 4.f;
		s.carrier.ready = 1;
		hfi_sat_seed(&s, &test, profile, .5f, 100.f, true);
		CHECK(s.status == HFI_TRACKING && s.carrier.ng == samples);
		CHECK(s.carrier.tref == .25f && s.carrier.inv_tref == 4.f);
		CHECK(!s.carrier.ready && s.carrier.reduction == (i ? 0.f : .75f));
		s.carrier.ng--;
		hfi_sat_seed(&s, &test, profile, .3f, -100.f, true);
		CHECK(s.status == HFI_SETTLING && !s.carrier.ng);
	}
	hfi_sat_seed(&s, NULL, cal, .3f, 0.f, false);
	assert_stopped(&s, &test, HFI_BAD_CONFIG);

	// Use the fresh current at V0. Consume the prepared pair only
	// after a valid V7 trigger, including on V0-only hardware.
	hfi_cal_t slots = {.mode = HFI_AXIS_SIX, .a = .03f, .b = .012f};
	float probe[3] = {3.f, -1.5f, -1.5f};
	const float edge[3] = {-0.f, .5f, 1.f};
	hfi_sat_seed(&s, &cfg, slots, 0.f, 0.f, false);
	hfi_sat_adc(&s, &cfg, false, probe, edge, 48.f);
	hfi_sat_sample(&s, &cfg);
	CHECK(s.carrier.ready && s.v0.bus == 48.f && s.current.x == 3.f);
	hfi_sat_pulse(&s, &cfg, 21.f, &a, &b);
	hfi_sat_t missed = s;
	hfi_sat_adc(&missed, &cfg, false, zero, duty, 48.f);
	assert_stopped(&missed, &cfg, HFI_BAD_SAMPLE);
	hfi_sat_adc(&s, &cfg, true, low ? NULL : zero, duty, 48.f);
	CHECK(s.status == HFI_TRACKING && !s.carrier.ready && !s.v0.bus);

	// A small probe on a high-current drive must not limit normal tracking.
	hfi_settings_t high = cfg;
	high.current = 31.f;
	hfi_sat_defaults(&high, 72.f, cal);
	high.sample_limit = 225.f;
	float full[3] = {150.f, -75.f, -75.f};
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &high, false, full, duty, 72.f);
	CHECK(hfi_sat_active(&s));
	full[0] = -226.f;
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &high, false, full, duty, 72.f);
	assert_stopped(&s, &high, HFI_OVER_CURRENT);
	high.sample_limit = NAN;
	CHECK(!hfi_sat_valid(&high, cal));
	high.sample_limit = 0.f;
	CHECK(!hfi_sat_valid(&high, cal));

	// A missing trigger must not silently pair a fresh ADC with stale data.
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &cfg, true, zero, duty, 48.f);
	assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
	hfi_sat_init(&s, cal);
	hfi_sat_sample(&s, &cfg);
	assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
	hfi_sat_sample(&s, &cfg);
	hfi_sat_pulse(&s, &cfg, 21.f, &a, &b);
	CHECK(hfi_sat_active(&s) && hypotf(a.x, a.y) + hypotf(b.x, b.y) > 0);
	hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
	assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
	hfi_sat_sample(&s, &cfg);
	hfi_sat_pulse(&s, &cfg, 0.f, &a, &b);
	assert_stopped(&s, &cfg, HFI_NO_ROOM);

	// Reducing one bound must not mask an invalid value in the other.
	const float invalid[] = {0.f, -1.f, NAN, INFINITY, -INFINITY};
	for (unsigned k = 0; k < sizeof(invalid) / sizeof(invalid[0]); k++) {
		for (int change = 0; change < 2; change++) {
			hfi_sat_init(&s, cal);
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			float room = change ? 21.f : invalid[k];
			float drive = change ? invalid[k] : cfg.current * .5f;
			CHECK(!hfi_sat_pulse_mod(&s, &cfg, &a, &b, room, 1.f, 1.f, .1f, .1f, drive));
			CHECK(!a.x && !a.y && !b.x && !b.y);
			assert_stopped(&s, &cfg, HFI_NO_ROOM);
		}
	}

	// The reference stays fixed. Bound a complete excursion including
	// the wide waveforms used when the supply is low.
	for (int k = 1; k <= 4; k++) {
		float drive = cfg.current * .25f * k;
		for (int width = 0; width < 2; width++) {
			hfi_sat_init(&s, cal);
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			CHECK(hfi_sat_pulse_mod(&s, &cfg, &a, &b, width ? 1.f : 21.f, 1.f, 1.f, 0.f, 0.f, drive));
			CHECK(s.sweep.width && s.pending.volts > 0.f);
			CHECK(s.pending.volts * s.sweep.width <= 2.f * cfg.ld * drive / cfg.dt);
			CHECK(s.inv_current == 1.f / cfg.current);
			hfi_sat_adc(&s, &cfg, true, low ? NULL : zero, duty, 48.f);
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			CHECK(!hfi_sat_pulse_mod(&s, &cfg, &a, &b, 21.f, 1.f, 1.f, 0.f, 0.f, .05f));
			assert_stopped(&s, &cfg, HFI_NO_ROOM);
		}
	}

	for (int k = 0; k < 3; k++) {
		float bad[3] = {0};
		bad[k] = NAN;
		hfi_sat_init(&s, cal);
		hfi_sat_adc(&s, &cfg, false, bad, duty, 48.f);
		assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
		hfi_sat_init(&s, cal);
		hfi_sat_adc(&s, &cfg, false, zero, bad, 48.f);
		assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
	}
	hfi_sat_init(&s, cal);
	hfi_sat_adc(&s, &cfg, false, zero, duty, INFINITY);
	assert_stopped(&s, &cfg, HFI_BAD_SAMPLE);
	hfi_sat_init(&s, cal);
	hfi_settings_t corrupt = cfg;
	corrupt.resistance = NAN;
	hfi_sat_adc(&s, &corrupt, false, zero, duty, 48.f);
	assert_stopped(&s, &cfg, HFI_BAD_CONFIG);

	hfi_sat_init(&s, cal);
	s.angle = 1.e30f;
	hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
	assert_stopped(&s, &cfg, HFI_BAD_CONFIG);

	// Recompute headroom each period. An already running group must
	// survive a large decrease on its second or third pulse.
	for (int mode = 0; mode <= HFI_AXIS_SIX; mode++) {
		hfi_sat_init(&s, (hfi_cal_t){.mode = mode});
		s.status = HFI_TRACKING;
		s.target = .3f * cfg.current;
		for (int i = 0; i < 4; i++) {
			float room = i == 0 ? 20.f : .12f;
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			hfi_sat_pulse(&s, &cfg, room, &a, &b);
			CHECK(s.status == HFI_TRACKING);
			CHECK(hypotf(a.x, a.y) <= room * 1.002f && hypotf(b.x, b.y) <= room * 1.002f);
			hfi_sat_adc(&s, &cfg, true, low ? NULL : zero, duty, 48.f);
		}

		// A live ride profile can reduce the available current even
		// when the bridge has plenty of voltage headroom.
		hfi_sat_init(&s, (hfi_cal_t){.mode = mode});
		s.status = HFI_TRACKING;
		for (int i = 0; i < 6; i++) {
			float drive = cfg.current * (!i ? 1.f : i < 3 ? .5f : .25f);
			s.target = i < 4 ? drive : -drive;
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			CHECK(hfi_sat_pulse_mod(&s, &cfg, &a, &b, 21.f, .025f, 40.f, .1f, -.3f, drive));
			CHECK(s.status == HFI_TRACKING);
			float bound = .025f * 2.f * cfg.ld * drive / cfg.dt;
			CHECK(hypotf(a.x - .1f, a.y + .3f) <= bound * 1.002f);
			CHECK(hypotf(b.x - .1f, b.y + .3f) <= bound * 1.002f);
			hfi_sat_adc(&s, &cfg, true, low ? NULL : zero, duty, 48.f);
		}
	}

	// Constant readings under excitation contain no usable signal. Require
	// loss detection at startup and after a previously successful start.
	for (int mode = -1; mode <= HFI_AXIS_SIX; mode++) {
		hfi_sat_init(&s, cal);
		if (mode >= 0) {
			s.status = HFI_TRACKING;
			s.cal.mode = mode;
			if (!hfi_sat_valid(&cfg, s.cal)) {
				continue;
			}
			s.target = .25f * cfg.current;
		}
		for (int k = 0; k < 500 && hfi_sat_active(&s); k++) {
			hfi_sat_adc(&s, &cfg, false, zero, duty, 48.f);
			hfi_sat_sample(&s, &cfg);
			hfi_sat_pulse(&s, &cfg, 20.f, &a, &b);
			hfi_sat_adc(&s, &cfg, true, low ? NULL : zero, duty, 48.f);
		}
		CHECK(!hfi_sat_active(&s));
		assert_stopped(&s, &cfg, HFI_NO_RESPONSE);
	}

	// Shifting common mode must preserve both independent line voltages.
	hfi_sat_init(&s, cal);
	s.status = HFI_TRACKING;
	s.v0_only = low;
	for (int mode = 0; mode <= HFI_AXIS_SIX; mode++) {
		s.cal.mode = mode;
		for (int i = 0; i < 500; i++) {
			uint32_t x = i * 41 % 4201, y = i * 191 % 4201, z = i * 97 % 4201;
			int ab = (int)x - y, bc = (int)y - z;
			int span = fmax(abs(ab), fmax(abs(bc), abs(ab + bc)));
			bool ok = hfi_sat_window(&s, i % 2, &x, &y, &z, 4200, 960);
			CHECK(ok == (span <= 3240));
			if (ok) {
				CHECK(x <= 3240 && y <= 3240 && z <= 3240);
				CHECK((int)x - (int)y == ab && (int)y - (int)z == bc);
			}
		}
	}

	// When the extra settling time does not fit, retain the minimum
	// common mode. Unsigned subtraction used to move the last edge to
	// the opposite end of the available V0 window.
	for (int i = 0; i < 2; i++) {
		s.cal.mode = i ? HFI_CURVATURE : HFI_SLOTS;
		uint32_t x = 12, y = 300, z = 3112;
		CHECK(hfi_sat_window(&s, false, &x, &y, &z, 4200, 960));
		CHECK(x == (i && !low ? 140 : 12));
	}

	// Unknown rotor direction, both signs and an out-of-band speed.
	hfi_motion_t motion;
	hfi_vec_t z = {0};
	CHECK(hfi_sat_motion(&cfg, z, z, 0.f, .004f, &motion) == HFI_USE_SCAN);
	CHECK(hfi_sat_motion(&cfg, (hfi_vec_t){NAN, 1}, z, 0.f, .004f, &motion) == HFI_WAIT);
	// One electrical turn in each window looks like standstill to the means.
	CHECK(hfi_sat_motion(&cfg, z, z, cfg.flux * 500.f * M_PI, .004f, &motion) == HFI_WAIT);
	for (int dir = -1; dir <= 1; dir += 2) {
		float speed = dir * 275.f;
		hfi_vec_t means[2];
		for (int i = 0; i < 2; i++) {
			float th = 1.35f + speed * .004f * (i - 1.5f);
			float amp = cfg.flux * sinf(speed * .002f) / .002f;
			means[i] = (hfi_vec_t){-amp * sinf(th), amp * cosf(th)};
		}
		CHECK(hfi_sat_motion(&cfg, means[0], means[1], fabsf(speed) * cfg.flux, .004f, &motion) == HFI_USE_EMF);
		CHECK(hfi_sat_motion(&cfg, means[0], means[1], 1845.f * cfg.flux, .004f, &motion) == HFI_WAIT);
		CHECK(hfi_sat_motion(&cfg, means[0], means[1], fabsf(speed) * cfg.flux, .004f, &motion) == HFI_USE_EMF);
		CHECK(fabsf(motion.speed - speed) < 3.f && fabsf(motion.angle - 1.35f) < .02f);
		CHECK(fabsf(motion.vq - speed * cfg.flux) < .01f);
	}
	CHECK(hfi_sat_motion(&cfg, (hfi_vec_t){2, 0}, (hfi_vec_t){-1, 1.7}, 2.f, .004f, &motion) == HFI_WAIT);

	// An abort must not publish a partial result, or retain a pending pulse.
	int calls = 0;
	static uint32_t scratch[HFI_CAL_SCRATCH / 4];
	hfi_fixture_t drive = {
			.state = &s, .cfg = &cfg, .bus = 48.f, .execute = refuse, .context = &calls, .scratch = scratch};
	hfi_cal_t saved = {.mode = HFI_ECHO, .a = .03f, .b = .12f};
	CHECK(hfi_calibrate(&drive, &saved) == HFI_CAL_ABORTED && calls == 1);
	CHECK(saved.mode == HFI_ECHO && saved.a == .03f && saved.b == .12f);
	calls = 0;
	drive.execute = inconclusive;
	CHECK(hfi_calibrate(&drive, &saved) == HFI_CAL_AMBIGUOUS && calls == 2);
	CHECK(saved.mode == HFI_ECHO && saved.a == .03f && saved.b == .12f);
	drive.execute = stuck;
	CHECK(hfi_calibrate(&drive, &saved) == HFI_CAL_MOTION);
	CHECK(saved.mode == HFI_ECHO && saved.a == .03f && saved.b == .12f);
	CHECK(s.status == HFI_ACQUIRING && s.pending.volts == 0 && !s.configured);
}

static void dry_friction(void) {
	for (int k = -1; k <= 1; k += 2) {
		plant_t p = model("linear");
		initialize(&p, 0., 0.);
		p.driven = false;
		p.stiction = .02;
		p.load = k * .019;
		vec_t v = {0};
		apply_voltage(&p, v, 1.e-4);
		CHECK(p.x.speed == 0. && p.x.theta == 0.);
		p.load = k * .021;
		apply_voltage(&p, v, 1.e-5);
		CHECK(k * p.x.speed < 0.);
		p.load = 0.;
		apply_voltage(&p, v, 1.e-4);
		CHECK(p.x.speed == 0.);
	}
}

// Recover the complex impedance from the time-domain current response.
// The controller and the fitting expression are both outside this test.
static void qs_impedance(void) {
	plant_t p = model("qs138_5k");
	const machine_t *m = &p.m;
	const double hz[] = {120, 1000, 10000, 20000};
	const double inductance[][2] = {{21, 31}, {21, 30}, {19, 27}, {18, 25}};
	const double resistance[][2] = {{3, 3}, {67, 111}, {148, 210}, {390, 575}};
	for (int j = 0; j < 4; j++) {
		for (int q = 0; q < 2; q++) {
			const int n = 512;
			double omega = 2 * M_PI * hz[j], dt = 1. / (n * hz[j]), flux = 1e-7;
			state_t x = {.d = m->pm};
			double a = 0, b = 0;
			for (int i = -(int)ceil(.002 / dt); i < n; i++) {
				double t = 2 * M_PI * i / n, v = flux * cos(t);
				state_t y = {.d = m->pm + (q ? 0 : v), .q = q ? v : 0};
				relax(spectrum(m->model), &x, &y, dt, NULL, NULL, 0, 0, 0);
				x = y;
				if (i >= 0) {
					field_t f = magnetic_field(m, x);
					double current = q ? f.iq : f.id;
					a += 2 * current * cos(t) / (flux * n);
					b -= 2 * current * sin(t) / (flux * n);
				}
			}
			double l = 1e6 * a / (a * a + b * b);
			double r = 1e3 * (m->r + omega * b / (a * a + b * b));
			printf("QS138 %5.0f Hz %c  %.3f uH  %.3f mOhm\n", hz[j], q ? 'q' : 'd', l, r);
			CHECK(fabs(l - inductance[j][q]) < .55 && r > 0.);
			// The anomalous 1 kHz resistance pair is a reported fit residual.
			if (j != 1) {
				CHECK(fabs(r / resistance[j][q] - 1.) < .10);
			}
		}
	}
}

// Deliberately supply a stale profile for motors with no pole signal.
// Supply interference and edge ringing can mimic either motion or H3.
static void reject_false_poles(void) {
	job_t j = {.motor = "linear", .method = "new", .profile = "identify", .env = "ringplus",
			.seed = 835534, .angle = 335.578, .volts = 1., .gain = .3, .freq = 1.,
			.cal = {.mode = HFI_AXIS, .a = .026f}};
	CHECK(evaluate(&j).aborted);
	j.seed = 91352058;
	j.angle = 47.3206;
	j.freq = 1.33333;
	j.cal = (hfi_cal_t){.mode = HFI_AXIS_SIX, .a = .026f, .b = .045f};
	CHECK(evaluate(&j).aborted);
	strcpy(j.motor, "round");
	j.seed = 840233;
	j.angle = 338.285;
	j.freq = 4. / 3.;
	j.cal = (hfi_cal_t){.mode = HFI_AXIS, .a = .026f};
	CHECK(evaluate(&j).aborted);
}

void check_physics(void) {
	reject_false_poles();
	dry_friction();
	check_interface(false);
	check_interface(true);
	const char *names[] = {"interior", "outrunner", "hub", "ipm750", "spm1500", "linear", "round", "smooth",
			"steep", "roundpm", "lrk", "ten", "skate_dc", "skate", "magnet", "magnet_hot", "magnet_six",
			"magnet_weak", "magnet_linear", "lrk_ac", "ten_ac", "wide_dc", "wide", "short_dc", "short",
			"skate_delta", "faded", "faded_dc", "qs138_70", "qs138_90", "qs138_90_bias",
			"qs138_90_light", "qs138_v3", "qs138_5k", "qs138_5k_ll", "hairpin", "hairpin_weak",
			"hairpin_thin", "hairpin_dc", "hairpin_300"};
	for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		gradient(model(names[i]));
	}
	const char *mapped[] = {"superflux", "superflux_dc", "qs205_4t", "qs205_wide", "qs205_thin",
			"qs205_3t", "qs205_5t", "qs205_4t_dc", "qs205_wide_dc", "qsj165", "bbshd", "bbshd_7t",
			"foil", "foil_thin", "foil_high", "g310", "g310_8t", "rc", "rc_thin",
			"g30", "g30_wide", "g30_fast", "g30_dc", "g30_wide_dc", "g30_fast_dc",
			"tm_u8", "tm_u8lite", "tm_p80", "tm_mn1018", "tm_u15ii", "tm_mn1330", "tm_u15xxl",
			"sting", "hypercore", "mxus_5t", "fs6384", "pancake5010", "takuma_v1", "ro80_lite", "gl35", "ec4_30",
			"india9kw", "radium_6485"};
	for (size_t i = 0; i < sizeof(mapped) / sizeof(mapped[0]); i++) {
		gradient(model(mapped[i]));
		energy(mapped[i]);
	}
	ac_response("g30", "g30_dc");
	ac_response("g30_wide", "g30_wide_dc");
	ac_response("g30_fast", "g30_fast_dc");
	ac_response("superflux", "superflux_dc");
	ac_response("qs205_4t", "qs205_4t_dc");
	ac_response("qs205_wide", "qs205_wide_dc");
	closed_form();
	charge_checks();
	voltage_filter();
	stop_checks("lrk_hy");
	stop_checks("skate_hy");
	energy("skate_hy");
	energy("lrk_hy");
	map_inverse("baldor");
	map_inverse("brusa");
	energy("baldor");
	energy("brusa");
	energy("interior");
	energy("hairpin");
	energy("hairpin_thin");
	qs_impedance();
	energy("qs138_70");
	energy("qs138_90");
	energy("qs138_90_bias");
	energy("qs138_90_light");
	energy("qs138_v3");
	energy("qs138_5k");
	energy("qs138_5k_ll");
	energy("magnet_hot");
	energy("magnet_six");
	energy("lrk");
	energy("ten");
	ac_response("lrk_ac", "lrk");
	ac_response("ten_ac", "ten");
	ac_response("skate", "skate_dc");
	ac_response("wide", "wide_dc");
	ac_response("short", "short_dc");
	energy("lrk_ac");
	energy("ten_ac");
	energy("wide_dc");
	energy("wide");
	energy("short");
	energy("short_dc");
	energy("skate_dc");
	energy("skate");
	energy("skate_delta");
	ac_response("faded", "faded_dc");
	energy("faded");
	energy("faded_dc");
	puts("Physics checks passed");
}
