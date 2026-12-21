// Refinement study with identical switching commands. No observer, controller,
// quantization or measurement noise. Compare (i) a local half step starting
// from the reference state and (ii) an uninterrupted trajectory. Report the
// energy defect independently of the fine trajectory.
#include "cases.h"
#include "relaxation.h"
#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static pwm_t excitation(const plant_t *p, double t, double dt, unsigned top, int k) {
	static const double level[8] = {0, 1, 0, -1, 0, -1, 0, 1};
	const machine_t *m = &p->m;
	double a = .41 + 27. * t;
	double d = p->inv.bus;
	double drop = .32 * m->rated * (p->inv.ron + m->r);
	double q = 27. * m->pm + drop * sin(1230. * t);
	double v = level[k % 8] * fmin(.20 * d, .24 * fmin(m->ld, m->lq) * m->rated / dt);
	double phi = .23 + .69 * (k / 8);
	vec_t ab = {v * cos(phi) - q * sin(a), v * sin(phi) + q * cos(a)};
	double x[3];
	phase_currents(ab, x);
	double lo = fmin(x[0], fmin(x[1], x[2])), hi = fmax(x[0], fmax(x[1], x[2]));
	double off = p->inv.low_side ? .10 - lo / d : .5 - .5 * (hi + lo) / d;
	return (pwm_t){
			lround(top * (off + x[0] / d)), lround(top * (off + x[1] / d)), lround(top * (off + x[2] / d))};
}

static vec_t current(const plant_t *p) {
	if (!p->inv.low_side) {
		return p->sensed;
	}
	const double *x = p->inv.shunt;
	return (vec_t){(2 * x[0] - x[1] - x[2]) / 3., (x[1] - x[2]) / sqrt(3.)};
}

static double difference(const plant_t *p, const plant_t *r) {
	vec_t x = current(p), y = current(r);
	return hypot(x.x - y.x, x.y - y.y);
}

static void compare_steps(const char *name, int parts, int slices, bool check, bool fast) {
	job_t j = {
			.freq = fast ? 4. / 3. : 1., .volts = 1, .gain = .30, .method = "new", .env = "bench", .seed = 413};
	strcpy(j.motor, name);
	setup_t cfg;
	plant_t p;
	prepare(&j, &p, &cfg);
	initialize(&p, .41, 27.);
	p.wave.running = p.wave.score = true;
	p.inv.substeps = parts;
	p.inv.slices = slices;
	unsigned top = (unsigned)(168000000 / cfg.f_zv);
	double dt = 1. / cfg.f_zv;
	plant_t r = p;
	r.inv.substeps = check ? 16 : 8;
	r.inv.slices = check ? 64 : 32;
	double local2 = 0, global2 = 0, worst = 0, start = p.at.energy;
	double max_t = 0, magnitude = 0;
	int samples = 0;
	for (int k = 0; k < 320; k++) {
		bool up = k % 2;
		plant_t local = r;
		local.inv.substeps = parts;
		local.inv.slices = slices;
		pwm_t cmd = excitation(&p, k * dt, dt, top, k);
		double old = p.work;
		switch_half(&p, cmd, top, up, dt);
		switch_half(&local, cmd, top, up, dt);
		switch_half(&r, cmd, top, up, dt);
		magnitude += fabs(p.work - old);
		max_t = fmax(max_t, fabs(p.at.torque - r.at.torque));
		if (up || !p.inv.low_side) {
			double one = difference(&local, &r), diff = difference(&p, &r);
			local2 += one * one;
			global2 += diff * diff;
			worst = fmax(worst, diff);
			samples++;
		}
	}
	double defect = p.work - p.heat - p.shaft_work - p.at.energy + start;
	double exact = r.work - r.heat - r.shaft_work - r.at.energy + start;
	printf("%s,%.0f,%d,%d,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%d\n", name, cfg.f_zv, parts,
			slices, sqrt(local2 / samples), sqrt(global2 / samples), worst, p.max_current - r.max_current,
			p.wave.torque / p.wave.duration - r.wave.torque / r.wave.duration, max_t,
			(p.wave.loss - r.wave.loss) / p.wave.duration, defect / magnitude, exact / magnitude,
			p.max_current / p.m.rated, p.inv.early, p.outside || r.outside);
}

void convergence(void) {
	const char *names[] = {"round", "outrunner", "smooth", "ipm750", "spm1500", "baldor", "brusa", "lrk",
			"lrk_ac", "ten_ac", "skate_dc", "skate", "skate_delta", "wide", "short", "lrk_hy", "skate_hy"};
	puts("motor,zv,parts,slices,local_A,accum_A,max_A,peak_A,mean_Nm,max_Nm,loss_W,"
		 "defect,reference,peak_pu,early,outside");
	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		bool lv = strcmp(names[i], "ipm750") && strcmp(names[i], "spm1500") && strcmp(names[i], "baldor") &&
				strcmp(names[i], "brusa");
		for (int fast = 0; fast <= lv; fast++) {
			compare_steps(names[i], 1, 1, false, fast);
			compare_steps(names[i], 1, 3, false, fast);
			compare_steps(names[i], 1, 8, false, fast);
			compare_steps(names[i], 2, 8, false, fast);
			compare_steps(names[i], 4, 16, false, fast);
			compare_steps(names[i], 8, 32, true, fast);
		}
	}
}

// A current bias is applied at DC, so all diffusive states are equilibrated.
// Solve for that flux by Newton iteration using the reduced surface alone.
static double equilibrium(state_t x) {
	x.theta += M_PI / 6.;
	return delta_energy(x, NULL, NULL);
}

static void bias_flux(plant_t *p, double id, double iq) {
	double eps = 1.e-5 * p->m.ld * p->m.rated;
	for (int k = 0; k < 12; k++) {
		if (p->m.model == SKATE_DELTA) {
			p->x.z = equilibrium(p->x);
		}
		field_t f = magnetic_field(&p->m, p->x);
		double u = id - f.id, v = iq - f.iq;
		if (hypot(u, v) < 1.e-8) {
			return;
		}
		state_t d = p->x, q = p->x;
		d.d += eps;
		q.q += eps;
		if (p->m.model == SKATE_DELTA) {
			d.z = equilibrium(d);
			q.z = equilibrium(q);
		}
		field_t a = magnetic_field(&p->m, d), b = magnetic_field(&p->m, q);
		double dd = (a.id - f.id) / eps, dq = (b.id - f.id) / eps;
		double qd = (a.iq - f.iq) / eps, qq = (b.iq - f.iq) / eps;
		double det = dd * qq - dq * qd;
		p->x.d += (u * qq - v * dq) / det;
		p->x.q += (v * dd - u * qd) / det;
	}
	fprintf(stderr, "Could not set DC bias\n");
	exit(2);
}

// Replay arbitrary linkage segments. No FE currents, angles estimated by HFI,
// rotor torque or observer coefficients enter this material validation.
int material_replay(void) {
	job_t j = {.freq = 1, .volts = 1, .gain = .30, .method = "new", .env = "ideal"};
	double theta, id, iq;
	int n;
	while (scanf("%31s%lf%lf%lf%d", j.motor, &theta, &id, &iq, &n) == 5) {
		plant_t p;
		setup_t cfg;
		prepare(&j, &p, &cfg);
		const branch_t *poles = spectrum(p.m.model);
		if (!poles || n < 1 || n > 10000) {
			return 2;
		}
		initialize(&p, theta, 0.);
		bias_flux(&p, id, iq);
		for (int k = 0; k < n; k++) {
			double dt, d, q;
			if (scanf("%lf%lf%lf", &dt, &d, &q) != 3 || !(dt > 0)) {
				return 2;
			}
			state_t y = p.x;
			y.d += d;
			y.q += q;
			if (p.m.model == SKATE_DELTA) {
				// Reference integration for prescribed d/q linkage. Simpson
				// in time with fixed-point iteration on d(lambda_z)/dt.
				state_t mid = p.x;
				mid.d += .5 * d;
				mid.q += .5 * q;
				double a = magnetic_field(&p.m, p.x).iz;
				for (int i = 0; i < 6; i++) {
					relax(poles, &p.x, &mid, .5 * dt, NULL, NULL, 0, 0, 0);
					relax(poles, &p.x, &y, dt, NULL, NULL, 0, 0, 0);
					double b = magnetic_field(&p.m, mid).iz;
					double c = magnetic_field(&p.m, y).iz;
					mid.z = p.x.z - dt * p.m.r * (5 * a + 8 * b - c) / 24.;
					y.z = p.x.z - dt * p.m.r * (a + 4 * b + c) / 6.;
				}
			}
			relax(poles, &p.x, &y, dt, NULL, NULL, 0, 0, 0);
			if (p.m.stops) {
				stop_advance(&p.m, &p.x, &y, dt);
			}
			p.x = y;
			field_t f = magnetic_field(&p.m, p.x);
			memset(y.lag, 0, sizeof(y.lag));
			memset(y.lag_z, 0, sizeof(y.lag_z));
			memset(y.memory, 0, sizeof(y.memory));
			field_t dc = magnetic_field(&p.m, y);
			if (f.invalid || dc.invalid) {
				return 2;
			}
			printf("%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g\n", f.id, f.iq, f.torque, dc.id, dc.iq, dc.torque,
					f.iz);
		}
	}
	return feof(stdin) ? 0 : 2;
}

// Differential terminal response of the *time-domain simulation*. Inject
// a small sinusoidal voltage at a fixed angle on top of each DC bias.
// The zero-sequence voltage is constrained by the winding connection.
// Report complex columns of the current-to-voltage ratio, including R.
int admittance(void) {
	job_t j = {.freq = 1, .volts = 1, .gain = .3, .method = "new", .env = "ideal"};
	double theta, id, iq, hz;
	int axis, steps;
	while (scanf("%31s%lf%lf%lf%lf%d%d", j.motor, &theta, &id, &iq, &hz, &axis, &steps) == 7) {
		if (hz < 1 || hz > 1.e6 || (axis != 0 && axis != 1) || steps < 16 || steps > 8192) {
			return 2;
		}
		setup_t cfg;
		plant_t p;
		prepare(&j, &p, &cfg);
		initialize(&p, theta, 0.);
		bias_flux(&p, id, iq);
		p.at = magnetic_field(&p.m, p.x);
		const int warm = (int)ceil(.009 * hz);
		const int collect = 3;
		const double dt = 1. / (hz * steps);
		const double amplitude = .1 * hypot(p.m.r, 2 * M_PI * hz * p.m.ld);
		double c = cos(theta), s = sin(theta);
		double real[3] = {0}, imag[3] = {0};
		// Use interval average voltage, not midpoint or right endpoint.
		double half = M_PI / steps, avg = sin(half) / half;
		for (int k = -warm * steps; k < collect * steps; k++) {
			double a = 2. * half * (k % steps + 1);
			double excitation = amplitude * avg * cos(a - half);
			double d = p.m.r * id + (axis ? 0. : excitation);
			double q = p.m.r * iq + (axis ? excitation : 0.);
			apply_voltage(&p, (vec_t){c * d - s * q, s * d + c * q}, dt);
			if (p.outside) {
				return 2;
			}
			if (k >= 0) {
				double i[3] = {p.at.id - id, p.at.iq - iq, p.at.iz};
				for (int m = 0; m < 3; m++) {
					real[m] += i[m] * cos(a);
					imag[m] -= i[m] * sin(a);
				}
			}
		}
		double scale = 2. / (collect * steps * amplitude);
		for (int m = 0; m < 3; m++) {
			printf("%.12g %.12g%c", real[m] * scale, imag[m] * scale, m == 2 ? '\n' : ' ');
		}
	}
	return feof(stdin) ? 0 : 2;
}
