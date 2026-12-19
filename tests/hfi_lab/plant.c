// Nonlinear PMSM and switching inverter. This is deliberately independent of
// the float controller: no plant state (including the rotor angle) is an input
// to the estimator.
#include "plant.h"
#include "gearbox.h"
#include "hairpin/model.h"
#include "relaxation.h"
#include "traction/table.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define SQRT3 1.7320508075688772935
#define NT 24
#define NX_MAX 40
#define NY_MAX 61

typedef struct {
	const char *path;
	double pm, reference_current, reference_l, limit;
} fe_scale_t;

static const fe_scale_t fe_scale[LRK_AC - LRK] = {
	[LRK - LRK] = {"data/lrk.bin", .00113, 20, 25e-6, 26},
	[TEN - LRK] = {"data/ten.bin", .00137, 20, 25e-6, 26},
	[SKATE - LRK] = {"data/skate.bin", .00416, 75, 12.5e-6, 120},
	[WIDE - LRK] = {"data/wide.bin", .00406, 100, 12.5e-6, 120},
	[SHORT_STACK - LRK] = {"data/short.bin", .00354, 100, 12.5e-6, 120},
	[FADED - LRK] = {"data/faded.bin", .00402, 75, 12.5e-6, 120},
	[QS90 - LRK] = {"data/qs90.bin", .01145, 150, 28e-6, 550},
	[QS90_BIAS - LRK] = {"data/qs90_bias.bin", .01350, 150, 24e-6, 550},
	[QS90_LIGHT - LRK] = {"data/qs90_light.bin", .00902, 150, 31e-6, 550},
	[SUPERFLUX_DC - LRK] = {"superflux/superflux.bin", .02409, 150, 100e-6, 160},
	[QS205_4T_DC - LRK] = {"qs205/qs205_4t.bin", .03225, 150, 95e-6, 225},
	[QS205_WIDE_DC - LRK] = {"qs205/qs205_wide.bin", .0305, 150, 125e-6, 225},
	[QS205_THIN_DC - LRK] = {"qs205/qs205_thin.bin", .0335, 150, 80e-6, 225},
	[BBSHD_DC - LRK] = {"bbshd/bbshd.bin", .01935, 150, 80e-6, 145},
	[BBSHD_7T_DC - LRK] = {"bbshd/bbshd_7t.bin", .0195, 150, 70e-6, 145},
	[FOIL_DC - LRK] = {"foil/foil.bin", .0153, 150, 51e-6, 225},
	[FOIL_THIN_DC - LRK] = {"foil/foil_thin.bin", .015, 150, 55e-6, 225},
	[FOIL_HIGH_DC - LRK] = {"foil/foil_high.bin", .0153, 150, 85e-6, 225},
	[G310_DC - LRK] = {"g310/g310.bin", .00735, 150, 24e-6, 60},
	[G310_8T_DC - LRK] = {"g310/g310.bin", .00588, 187.5, 15.36e-6, 65},
	[RC_DC - LRK] = {"rc/rc.bin", .00125, 150, 2e-6, 165},
	[RC_THIN_DC - LRK] = {"rc/rc_thin.bin", .00125, 150, 2e-6, 165},
	[G30_DC - LRK] = {"g30/g30.bin", .0207, 150, 60e-6, 60},
	[G30_WIDE_DC - LRK] = {"g30/g30_wide.bin", .021, 150, 90e-6, 60},
	[G30_FAST_DC - LRK] = {"g30/g30_fast.bin", .0157, 150, 40e-6, 60},
	[TM_U8_DC - LRK] = {"tmotor/tm_u8.bin", .002751, 150, 13e-6, 48},
	[TM_U8LITE_DC - LRK] = {"tmotor/tm_u8lite.bin", .002615, 150, 10e-6, 56},
	[TM_P80_DC - LRK] = {"tmotor/tm_p80.bin", .002625, 150, 9e-6, 120},
	[TM_MN1018_DC - LRK] = {"tmotor/tm_mn1018.bin", .003645, 150, 13e-6, 180},
	[TM_U15II_DC - LRK] = {"tmotor/tm_u15ii.bin", .003282, 150, 18e-6, 340},
	[TM_MN1330_DC - LRK] = {"tmotor/tm_mn1330.bin", .006563, 150, 30e-6, 350},
	[TM_U15XXL_DC - LRK] = {"tmotor/tm_u15xxl.bin", .009053, 150, 42e-6, 430},
};
// Strongly saturated IPMs need a finer mesh in both flux coordinates.
static int q_points(model_t base) {
	if (base >= QS90 && base <= QS90_LIGHT) {
		return 61;
	}
	return base == BBSHD_DC || base == BBSHD_7T_DC ? 37 : 25;
}
static int d_points(int ny) {
	return ny == 61 ? 40 : 24;
}
static float fe[LRK_AC - LRK][NT * NX_MAX * NY_MAX];
static bool loaded;
static float baldor[23 * 29], brusa[33 * 33];
static void read_surface(const char *path, float *values, size_t size) {
	FILE *f = fopen(path, "rb");
	if (!f || fread(values, size, 1, f) != 1 || fgetc(f) != EOF) {
		fprintf(stderr, "Cannot read coenergy surface %s\n", path);
		exit(2);
	}
	fclose(f);
}

void load_map(const char *path) {
	load_spectra();
	load_delta();
	read_surface("data/baldor.bin", baldor, sizeof(baldor));
	read_surface("data/brusa.bin", brusa, sizeof(brusa));
	read_surface("traction/traction.bin", traction_data, sizeof(traction_data));
	for (int i = 0; i < (int)(sizeof(fe_scale) / sizeof(fe_scale[0])); i++) {
		int ny = q_points(i + LRK);
		read_surface(i == 0 ? path : fe_scale[i].path, fe[i], NT * d_points(ny) * ny * sizeof(float));
	}
	loaded = true;
}

static double clamp(double x, double lo, double hi) {
	return fmin(hi, fmax(x, lo));
}

static int basis(double v, double *b, double *d) {
	if (!isfinite(v)) {
		v = 1;
	}
	int i = (int)floor(v);
	double t = v - i;
	double u = 1.0 - t;
	b[0] = u * u * u / 6.0;
	b[1] = (4.0 - t * t * (6.0 - 3.0 * t)) / 6.0;
	b[2] = (4.0 - u * u * (6.0 - 3.0 * u)) / 6.0;
	b[3] = t * t * t / 6.0;
	d[0] = -0.5 * u * u;
	d[1] = t * (1.5 * t - 2.0);
	d[2] = u * (2.0 - 1.5 * u);
	d[3] = 0.5 * t * t;
	return i - 1;
}

// Cubic tensor spline of the residual after subtracting a linear machine.
// Differentiate the same potential with respect to flux and angle.
static void map_energy(model_t map, state_t s, field_t *f, double *dtheta) {
	// At equal ampere-turns an ideal rewind has the same field
	// energy. Flux scales with turns, terminal current inversely.
	double turns = 1.;
	if (map >= LRK_AC) {
		const ac_map_t *ac = &ac_maps[map - LRK_AC];
		map = ac->base;
		turns = ac->turns;
	}
	int index = map - LRK;
	const fe_scale_t *cfg = &fe_scale[index];
	const double scale = cfg->reference_l * cfg->reference_current;
	double x = (s.d / turns - cfg->pm) / scale;
	double y = (s.q / turns) / scale;
	double a = remainder(s.theta, M_PI / 3.) * (3.0 * NT / M_PI);
	double bx[4], by[4], bt[4], dx[4], dy[4], dt[4];
	int ny = q_points(map), nx = d_points(ny);
	int center = nx / 2 + 2;
	int i = basis(clamp(x / 0.15 + center, 1, nx - 2.001), bx, dx);
	int j = basis(clamp(y / 0.15 + ny / 2, 1, ny - 2.001), by, dy);
	int k = basis(a, bt, dt);
	double h = 0, hx = 0, hy = 0, ht = 0;
	for (int t = 0; t < 4; t++) {
		int plane = ((k + t) % NT + NT) % NT;
		for (int r = 0; r < 4; r++) {
			const float *row = &fe[index][(plane * nx + i + r) * ny + j];
			double v = 0, w = 0;
			for (int c = 0; c < 4; c++) {
				v += by[c] * row[c];
				w += dy[c] * row[c];
			}
			h += v * bt[t] * bx[r];
			hx += v * bt[t] * dx[r];
			hy += w * bt[t] * bx[r];
			ht += v * dt[t] * bx[r];
		}
	}
	f->id = cfg->reference_current * (x + hx / 0.15) / turns;
	f->iq = cfg->reference_current * (y + hy / 0.15) / turns;
	f->energy = scale * cfg->reference_current * (0.5 * (x * x + y * y) + h);
	*dtheta = scale * cfg->reference_current * ht * (3.0 * NT / M_PI);
	f->invalid = fabs(f->id) * turns > cfg->limit || fabs(f->iq) * turns > cfg->limit ||
			x < .15 * (1 - center) || x >= .15 * (nx - center - 2) || fabs(y) >= .15 * (ny / 2 - 1);
}

// Transfer the shape of a five-pair V-IPM surface. Match the mean
// open-circuit flux and both DC tangents without scaling torque by hand.
// The chain rule also preserves reciprocity and the slot torque. See
// qsj165/README.md for the reference averages and the volume assumption.
static void fe_energy(const machine_t *m, state_t s, field_t *f, double *dtheta) {
	if (!qsj165_motor(m->model)) {
		map_energy(m->model, s, f, dtheta);
		return;
	}
	static const struct {
		model_t map;
		double pm, ld, lq;
	} reference[] = {
			{QS90, .01146417, 32.833e-6, 39.9328e-6},
			{QS90_BIAS, .01352602, 24.7388e-6, 29.9994e-6},
			{QS90_LIGHT, .00902977, 35.2665e-6, 45.1362e-6}};
	int i = m->model - QSJ165;
	double volume = (165. * 165. * 60.) / (115. * 115. * 90.);
	double d = sqrt(reference[i].ld / (volume * m->ld));
	double q = sqrt(reference[i].lq / (volume * m->lq));
	s.d = reference[i].pm + d * (s.d - m->pm);
	s.q *= q;
	map_energy(reference[i].map, s, f, dtheta);
	f->energy *= volume;
	f->id *= volume * d;
	f->iq *= volume * q;
	*dtheta *= volume;
}

// Evaluate a scalar coenergy W(i). The gradient gives flux linkage and
// the Hessian gives differential inductance.
static void coenergy(model_t model, state_t s, field_t *f) {
	bool small = model == BALDOR;
	const float *table = small ? baldor : brusa;
	int nx = small ? 23 : 33, ny = small ? 29 : 33;
	double step = small ? 2. : 10., ref = small ? .03 : .0004;
	double xmax = nx - 2.0000001, ymax = ny - 2.0000001;
	if (traction_motor(model)) {
		int k = model - TRACTION_BEGIN;
		table = traction_data + traction_scale[k].offset;
		nx = ny = traction_scale[k].n;
		step = traction_scale[k].limit / (nx / 2 - 1);
		ref = 1. / step;
		// Allow the positive boundary without stepping into an extra cell.
		xmax = ymax = nextafter(nx - 2., 0.);
	}
	double x[4], y[4], u[4], v[4];
	double cx = clamp(s.d / step + nx / 2, 1, xmax);
	double cy = clamp(s.q / step + ny / 2, 1, ymax);
	int i = basis(cx, x, u);
	int j = basis(cy, y, v);
	double a = cx - i - 1, b = cy - j - 1;
	double uu[4] = {1 - a, 3 * a - 2, 1 - 3 * a, a};
	double vv[4] = {1 - b, 3 * b - 2, 1 - 3 * b, b};
	double w = 0, pd = 0, pq = 0, dd = 0, dq = 0, qq = 0;
	for (int r = 0; r < 4; r++) {
		const float *row = &table[(i + r) * ny + j];
		double h = 0, hy = 0, hyy = 0;
		for (int c = 0; c < 4; c++) {
			h += row[c] * y[c];
			hy += row[c] * v[c];
			hyy += row[c] * vv[c];
		}
		w += x[r] * h;
		pd += u[r] * h;
		pq += x[r] * hy;
		dd += uu[r] * h;
		dq += u[r] * hy;
		qq += x[r] * hyy;
	}
	f->id = s.d;
	f->iq = s.q;
	f->pd = ref * step * pd;
	f->pq = ref * step * pq;
	double scale = 1. / (ref * (dd * qq - dq * dq));
	f->gdd = qq * scale;
	f->gdq = -dq * scale;
	f->gqq = dd * scale;
	f->energy = s.d * f->pd + s.q * f->pq - ref * step * step * w;
}

// Solve psi = grad W(i) in the coenergy maps. Keeping psi as the
// integrator state is important. Even an isolated switching interval can
// span a large change in differential inductance. A forward step in i would
// not necessarily return to the same flux after a balanced pulse pair.
static void invert_flux(const machine_t *m, state_t s, field_t *f, const field_t *last) {
	double md = m->model == BALDOR ? 20 : 145;
	double mq = m->model == BALDOR ? 26 : 145;
	if (traction_motor(m->model)) {
		md = mq = traction_scale[m->model - TRACTION_BEGIN].limit;
	}
	double d = 0, q = 0;
	if (last) {
		double x = s.d - last->pd, y = s.q - last->pq;
		d = last->static_d + last->gdd * x + last->gdq * y;
		q = last->static_q + last->gdq * x + last->gqq * y;
	}
	double prev_d = 0, prev_q = 0, prev_cost = 0;
	for (int it = 0; it < 32; it++) {
		d = clamp(d, -md, md);
		q = clamp(q, -mq, mq);
		coenergy(m->model, (state_t){.d = d, .q = q}, f);
		double x = s.d - f->pd, y = s.q - f->pq;
		double cost = -f->energy - d * x - q * y;
		// Traction-scale i.psi reaches hundreds of joules. Account for
		// cancellation in the line search, keeping the current test strict.
		double tol = 1e-13;
		if (traction_motor(m->model)) {
			tol += 32. * DBL_EPSILON * (fabs(d * s.d) + fabs(q * s.q) + fabs(f->energy));
		}
		if (it && cost > prev_cost + tol) {
			d = .5 * (prev_d + d);
			q = .5 * (prev_q + q);
			continue;
		}
		double a = f->gdd * x + f->gdq * y;
		double b = f->gdq * x + f->gqq * y;
		if (a * a + b * b < 1e-18) {
			f->energy = -cost;
			f->static_d = d;
			f->static_q = q;
			return;
		}
		prev_d = d;
		prev_q = q;
		prev_cost = cost;
		d += a;
		q += b;
		if (clamp(d, -md, md) == prev_d && clamp(q, -mq, mq) == prev_q) {
			break;
		}
	}
	f->invalid = true;
}

// H is normalized to the amplitude-invariant Clarke transform. Stator currents
// are grad_psi(H). The explicit angle derivative accounts for slotting and PM
// harmonics; the rotating frame contributes the usual cross product.
static field_t evaluate(const machine_t *m, state_t s, const field_t *last, tensor_t *k) {
	field_t f = {.pd = s.d, .pq = s.q};
	double ct = cos(s.theta), st = sin(s.theta);
	// Delta branch vector leads the line vector by 30 degrees:
	// i_a = (w_ab-w_ca)/sqrt(3). Evaluate winding harmonics in that
	// frame, but rotate the returned balanced current by the line angle.
	if (m->model == SKATE_DELTA) {
		s.theta += M_PI / 6.;
	}
	double c6 = 0, s6 = 0;
	if (m->pm_cos || m->pm_sin || m->slot) {
		c6 = cos(6 * s.theta);
		s6 = sin(6 * s.theta);
	}
	double fd = s.d - m->pm * (1 + m->pm_cos * c6);
	double fq = s.q - m->pm * m->pm_sin * s6;
	double ht = 0;
	if (m->model >= BALDOR) {
		invert_flux(m, s, &f, last);
		fd = f.pd - m->pm;
		fq = f.pq;
	} else if (qsj165_motor(m->model) || m->model >= LRK) {
		fe_energy(m, s, &f, &ht);
		if (m->model == SKATE_DELTA) {
			delta_energy(s, &f, &ht);
		}
	} else if (m->model == BIASED || m->model == SIXTH) {
		// Isotropic steel plus a fixed magnet MMF. With total flux psi,
		// H = F(|psi|^2) - Im * psi_d + const. Write it around the
		// zero-current solution to avoid subtracting large numbers.
		// Delta L here is entirely due to PM bias. The incremental
		// tensor points along i + Im*d for either order of F.
		double magnet = m->pm / m->lq;
		double x = fd / m->pm, y = fq / m->pm;
		double strength = .5 * (m->lq / m->ld - 1.);
		double delta = 2 * x + x * x + y * y;
		double sixth = m->model == SIXTH ? delta : 0.;
		double knee = strength * delta * (1. + .5 * sixth);
		f.energy = magnet * m->pm * (.5 * (x * x + y * y) + .25 * strength * delta * delta * (1. + sixth / 3.));
		f.id = magnet * (x + knee * (1. + x));
		f.iq = magnet * y * (1. + knee);
	} else if (m->model == SMOOTH || m->model == STEEP) {
		// Another material law for an independent test. Start with a
		// radially symmetric stator biased by a permanent magnet. Remove
		// the tangent and Hessian at rest to set Ld and Lq independently.
		double base = m->ld * m->rated;
		double x = fd / base, y = fq / base;
		double bias = .9;
		double d = x + bias;
		double r = sqrt(1. + d * d + y * y);
		double r0 = sqrt(1. + bias * bias);
		bool steep = m->model == STEEP;
		double scale = steep ? .03 : .16;
		double order = steep ? 5. : 3.;
		double v = steep ? r * r * r : r;
		double v0 = steep ? r0 * r0 * r0 : r0;
		double h = (order - 2.) * v0 * bias * bias / (r0 * r0);
		double dw = (v * r * r - v0 * r0 * r0) / order - v0 * bias * x - .5 * ((v0 + h) * x * x + v0 * y * y);
		double k = m->ld / m->lq;
		f.energy = base * m->rated * (.5 * (x * x + k * y * y) + scale * dw);
		f.id = m->rated * (x + scale * (d * (v - v0) - h * x));
		f.iq = m->rated * y * (k + scale * (v - v0));
	} else {
		// Jebai et al. (2012), Table I normalization. Positive and negative
		// currents need not saturate equally due to the magnet's bias.
		double x = fd / (m->ld * m->rated);
		double y = fq / (m->lq * m->rated);
		double rho = m->lq / m->ld;
		double scale = m->rated * m->rated * m->ld;
		double kd = 1 + m->slot * c6;
		double kq = 1 - m->slot * c6;
		f.energy = scale *
				(x * x * (0.5 * kd + x * (m->a30 + m->a40 * x)) +
						rho * y * y * (0.5 * kq + m->a12 * x + m->a04 * y * y) + m->a22 * x * x * y * y);
		f.id = m->rated *
				(x * (kd + x * (3 * m->a30 + 4 * m->a40 * x)) + y * y * (rho * m->a12 + 2 * m->a22 * x));
		f.iq = m->rated * y * (kq + 2 * m->a12 * x + 4 * m->a04 * y * y + 2 * m->a22 / rho * x * x);
		if (m->model == RADIUM) {
			// Paired saturation knees in normalized flux. Each positive-part
			// cubic adds positive semidefinite curvature and preserves q symmetry.
			const double w = .95, a = .08, b = 2.6;
			for (int sign = -1; sign <= 1; sign += 2) {
				double z = w * x + sign * y;
				double u = fmax(0., z - .28), v = fmax(0., z - .72);
				double g = a * u * u + b * v * v;
				f.energy += scale * (a * u * u * u + b * v * v * v) / 3.;
				f.id += m->rated * w * g;
				f.iq += m->rated * sign * g / rho;
			}
		}
		ht = -3 * scale * m->slot * s6 * (x * x - rho * y * y);
	}
	if (m->damper > 0) {
		// A passive rotor relaxation branch. At DC z follows flux. At high
		// frequency eddy currents increase differential reluctance.
		double ed = (fd - s.zd) * m->damper / m->ld;
		double eq = (fq - s.zq) * m->damper / m->lq;
		double a = ed * (fd - s.zd) + eq * (fq - s.zq);
		f.energy += 0.5 * a;
		f.id += ed;
		f.iq += eq;
		f.loss = 1.5 * a / m->tau;
	}
	if (spectrum(m->model)) {
		ht += ac_energy(m, &s, &f, k);
	}
	ht += 6 * m->pm * (f.id * m->pm_cos * s6 - f.iq * m->pm_sin * c6);
	f.torque = 1.5 * m->pairs * (f.pd * f.iq - f.pq * f.id - ht);
	f.energy *= 1.5;
	f.i = (vec_t){ct * f.id - st * f.iq, st * f.id + ct * f.iq};
	if (m->stops) {
		stop_field(m, &s, &f);
	}
	return f;
}

static inline field_t step_field(const plant_t *p, state_t *x, double dt, const field_t *last, tensor_t *k) {
	if (hairpin_motor(p->m.model)) {
		return hairpin_field(&p->m, x, p, dt);
	}
	return evaluate(&p->m, *x, last, k);
}

field_t magnetic_field(const machine_t *m, state_t s) {
	return hairpin_motor(m->model) ? hairpin_field(m, &s, NULL, 0) : evaluate(m, s, NULL, NULL);
}

// Independent DC reference for scoring the calibration. Relax the damper
// and eddy branches. A closed delta has zero circulating current at DC.
// Invert flux-driven maps at Id = 0 with a local Newton solve. Never use
// extrapolated flux or a solution that failed to reproduce the current.
static field_t relaxed_field(const machine_t *m, state_t x) {
	if (m->model == SKATE_DELTA) {
		state_t winding = x;
		winding.theta += M_PI / 6.;
		x.z = delta_energy(winding, NULL, NULL);
	}
	return magnetic_field(m, x);
}

bool static_flux(machine_t m, double theta, double iq, vec_t *flux) {
	if (hairpin_motor(m.model)) {
		hairpin_flux_t w = hairpin_flux(&m, 0., iq);
		*flux = (vec_t){w.d, w.q};
		return fabs(iq) <= 500.;
	}
	if (m.model >= BALDOR) {
		field_t f;
		coenergy(m.model, (state_t){.q = iq}, &f);
		*flux = (vec_t){f.pd, f.pq};
		double limit = traction_motor(m.model) ? traction_scale[m.model - TRACTION_BEGIN].limit :
				(m.model == BALDOR ? 26. : 145.);
		return fabs(iq) <= limit;
	}
	m.damper = 0.;
	m.stops = NULL;
	state_t x = {.d = m.pm, .theta = theta};
	const double step = 1e-6 * m.pm;
	for (int n = 0; n < 24; n++) {
		field_t f = relaxed_field(&m, x);
		double d = f.id, q = f.iq - iq;
		if (hypot(d, q) < 1e-8 * m.rated) {
			*flux = (vec_t){x.d, x.q};
			return !f.invalid;
		}
		state_t a = x, b = x;
		a.d += step;
		b.q += step;
		field_t u = relaxed_field(&m, a), v = relaxed_field(&m, b);
		double dd = u.id - f.id, dq = v.id - f.id;
		double qd = u.iq - f.iq, qq = v.iq - f.iq;
		double det = dd * qq - dq * qd;
		if (!(det > 0. && dd > 0.)) {
			return false;
		}
		x.d -= step * (qq * d - dq * q) / det;
		x.q -= step * (dd * q - qd * d) / det;
	}
	return false;
}

void initialize(plant_t *p, double theta, double speed) {
	const machine_t *m = &p->m;
	if (m->model != ANALYTIC && m->model != RADIUM && !loaded) {
		fprintf(stderr, "Missing magnetic map\n");
		exit(2);
	}
	p->gear.twist = qsj165_motor(m->model) ? 0. : -p->gear.slack;
	p->gear.speed = qsj165_motor(m->model) ? speed / m->pairs : 0.;
	p->x = (state_t){.d = m->pm * (1 + m->pm_cos * cos(6 * theta)),
			.q = m->pm * m->pm_sin * sin(6 * theta),
			.theta = theta,
			.speed = speed};
	if (m->model >= BALDOR) {
		p->x.d = p->x.q = 0;
		field_t f;
		coenergy(m->model, p->x, &f);
		p->x.d = f.pd;
		p->x.q = f.pq;
		p->x.zd = f.pd - m->pm;
		p->x.zq = f.pq;
	} else if (qsj165_motor(m->model) || m->model >= LRK) {
		if (m->model == SKATE_DELTA) {
			p->x.theta += M_PI / 6.;
		}
		// Find the no-load PM flux, including harmonics, at this angle.
		for (int i = 0; i < (p->gear.inertia ? 20 : 12); i++) {
			field_t f;
			double ht;
			fe_energy(m, p->x, &f, &ht);
			p->x.d -= m->ld * f.id;
			p->x.q -= m->lq * f.iq;
		}
		if (m->model == SKATE_DELTA) {
			p->x.z = delta_energy(p->x, NULL, NULL);
			p->x.theta = theta;
		}
		p->x.zd = p->x.d - m->pm;
		p->x.zq = p->x.q;
	}
	p->at = magnetic_field(m, p->x);
	p->sensed = p->at.i;
	p->terminal = (vec_t){0};
}

static state_t advance(const plant_t *p, vec_t v, state_t x, field_t f, double dt) {
	double c = cos(x.theta), s = sin(x.theta);
	const machine_t *m = &p->m;
	double r = m->r + p->inv.ron;
	state_t y = p->x;
	double dd = v.x * c + v.y * s - r * f.id + x.speed * f.pq;
	double dq = v.y * c - v.x * s - r * f.iq - x.speed * f.pd;
	y.d += dt * dd;
	y.q += dt * dq;
	y.z -= dt * m->r * f.iz;
	y.theta += dt * x.speed;
	if (p->driven) {
		y.speed += dt * p->acceleration;
	} else {
		double drag = p->friction * x.speed / m->pairs;
		if (p->coulomb > 0.) {
			// Smooth the sign transition over 0.5 mechanical rad/s.
			drag += p->coulomb * tanh(2. * x.speed / m->pairs);
		}
		y.speed += dt * (f.torque - p->load - drag) * m->pairs / m->inertia;
		if (p->stiction > 0.) {
			// Project the free angular impulse onto dry sliding or sticking.
			// At rest the static reaction can cancel the entire drive torque.
			// Breakaway drops to 70% kinetic friction (sensitivity case).
			double limit = dt * p->stiction * m->pairs / m->inertia;
			if (p->x.speed == 0. && fabs(y.speed) <= limit) {
				y.speed = 0.;
			} else {
				y.speed = copysign(fmax(0., fabs(y.speed) - .7 * limit), y.speed);
			}
		}
	}
	if (m->damper > 0) {
		double d = f.pd - m->pm, q = f.pq;
		if (hairpin_motor(m->model)) {
			d = f.static_d - m->pm;
			q = f.static_q;
		}
		if (m->pm_cos || m->pm_sin) {
			d -= m->pm * m->pm_cos * cos(6 * x.theta);
			q -= m->pm * m->pm_sin * sin(6 * x.theta);
		}
		y.zd += dt * (d - x.zd) / m->tau;
		y.zq += dt * (q - x.zq) / m->tau;
	}
	return y;
}

// Evaluate time-weighted current and torque on every linear PWM segment.
// Sampling only at timer extrema can exaggerate a triangular ripple or
// miss it entirely. The 1 ms low-pass used to separate the fast component
// is stepped with two trapezoidal substeps. Integrate with Simpson weights.
static inline double integral(double a, double b, double c) {
	return a + 4 * b + c;
}

static inline double squares(double a, double b, double c) {
	return a * a + 4 * b * b + c * c;
}

static inline double high_pass(double a, double b, double c, double *mean, double k) {
	double u = a - *mean;
	*mean += k * (u + b - *mean);
	double v = b - *mean;
	*mean += k * (v + c - *mean);
	double w = c - *mean;
	return squares(u, v, w);
}

static void integrate(
		waveform_t *s, const field_t *a, const field_t *b, const field_t *c, double dt, double peak) {
	double w = dt / 6;
	double k = dt / (.004 + dt);
	double hp = high_pass(a->id, b->id, c->id, &s->d_mean, k) + high_pass(a->iq, b->iq, c->iq, &s->q_mean, k);
	double th = high_pass(a->torque, b->torque, c->torque, &s->t_mean, k);
	if (s->score) {
		s->duration += dt;
		s->id += w * integral(a->id, b->id, c->id);
		s->iq += w * integral(a->iq, b->iq, c->iq);
		s->id2 += w * squares(a->id, b->id, c->id);
		s->iq2 += w * squares(a->iq, b->iq, c->iq);
		s->iz2 += w * squares(a->iz, b->iz, c->iz);
		s->iq_err += w * squares(a->iq - s->target, b->iq - s->target, c->iq - s->target);
		s->torque += w * integral(a->torque, b->torque, c->torque);
		s->torque2 += w * squares(a->torque, b->torque, c->torque);
		s->i_hp2 += w * hp;
		s->t_hp2 += w * th;
		s->loss += w * integral(a->loss, b->loss, c->loss);
		s->max_current = fmax(s->max_current, peak);
		s->max_torque = fmax(s->max_torque, fmax(fabs(b->torque), fabs(c->torque)));
	}
}

// First-order flux prediction with exact affine relaxation, for the
// midpoint current while one or more half bridges are floating.
vec_t predict_current(const plant_t *p, vec_t v, double dt) {
	state_t x = advance(p, v, p->x, p->at, dt);
	const branch_t *branches = spectrum(p->m.model);
	if (branches) {
		relax(branches, &p->x, &x, dt, NULL, NULL, 0, 0, 0);
	}
	if (p->m.stops) {
		stop_advance(&p->m, &p->x, &x, dt);
	}
	return step_field(p, &x, dt, &p->at, NULL).i;
}

// Explicit midpoint. Split exactly on every PWM edge and every dead interval.
// Sensor pole is integrated analytically for piecewise linear input current.
void apply_voltage(plant_t *p, vec_t v, double dt) {
	if (dt <= 0) {
		return;
	}
	// Extra subdivisions are useful on long ramps. Keep the finely
	// sliced dead intervals at one midpoint step in the normal solver.
	int parts = dt < 1.e-6 && p->inv.substeps == 2 ? 1 : p->inv.substeps;
	dt /= parts;
	const double tau = p->inv.filter;
	double rc = p->voltage_tau > 0 ? -expm1(-dt / p->voltage_tau) : 0;
	const branch_t *branches = spectrum(p->m.model);
	double decay = tau > 0 ? exp(-dt / tau) : 0;
	double ramp = (1.0 - decay) * tau / dt;
	for (int j = 0; j < parts; j++) {
		field_t start = p->at;
		state_t mid = advance(p, v, p->x, start, dt * 0.5);
		if (branches) {
			relax(branches, &p->x, &mid, .5 * dt, NULL, NULL, 0, 0, 0);
		}
		if (p->m.stops) {
			stop_advance(&p->m, &p->x, &mid, .5 * dt);
		}
		if (dt > 1.e-6) {
			// Trapezoidal correction on the first half interval. Without
			// this, O(h^2) flux error would look like sensor curvature.
			field_t trial = step_field(p, &mid, .5 * dt, &start, NULL);
			state_t x = advance(p, v, mid, trial, .5 * dt);
			mid.d = .5 * (mid.d + x.d);
			mid.q = .5 * (mid.q + x.q);
			mid.z = .5 * (mid.z + x.z);
			mid.zd = .5 * (mid.zd + x.zd);
			mid.zq = .5 * (mid.zq + x.zq);
			mid.theta = .5 * (mid.theta + x.theta);
			mid.speed = .5 * (mid.speed + x.speed);
			if (branches) {
				relax(branches, &p->x, &mid, .5 * dt, NULL, NULL, 0, 0, 0);
			}
			if (p->m.stops) {
				stop_advance(&p->m, &p->x, &mid, .5 * dt);
			}
		}
		tensor_t k[RELAXATION_POLES];
		field_t f = step_field(p, &mid, .5 * dt, &start, k);
		state_t end = advance(p, v, mid, f, dt);
		quadrature_t quad = {.mid = &mid};
		double ac_heat = branches ? relax(branches, &p->x, &end, dt, k, &quad, tau, decay, ramp) : 0;
		double resistance = p->m.r + p->inv.ron;
		if (dt > 1.e-6) {
			// Correct the resistive drop with the average, including the
			// part of fast relaxation that a polynomial rule would miss.
			if (p->m.stops) {
				stop_advance(&p->m, &p->x, &end, dt);
			}
			field_t pred = step_field(p, &end, dt, &f, NULL);
			double d = -dt * resistance * ((start.id - 2 * f.id + pred.id) / 6. + quad.mean.x);
			double q = -dt * resistance * ((start.iq - 2 * f.iq + pred.iq) / 6. + quad.mean.y);
			end.d += d;
			end.q += q;
			double z = -dt * p->m.r * ((start.iz - 2 * f.iz + pred.iz) / 6. + quad.mean_z);
			end.z += z;
			if (branches) {
				for (int i = 0; i < RELAXATION_POLES; i++) {
					end.lag[i].x += quad.response[i] * d;
					end.lag[i].y += quad.response[i] * q;
					if (p->m.model == SKATE_DELTA) {
						end.lag_z[i] += quad.response[i] * z;
					}
				}
			}
		}
		if (p->m.stops) {
			ac_heat += stop_advance(&p->m, &p->x, &end, dt);
		}
		if (p->wave.score) {
			p->wave.loss += ac_heat;
		}
		if (!p->driven && p->gear.inertia) {
			gearbox_step(p, &end, dt);
		}
		p->at = step_field(p, &end, dt, &f, NULL);
		p->x = end;
		vec_t i = p->at.i;
		if (rc > 0) {
			// The winding sees the pole voltage less the bridge drop.
			p->terminal.x += rc * (v.x - p->inv.ron * f.i.x - p->terminal.x);
			p->terminal.y += rc * (v.y - p->inv.ron * f.i.y - p->terminal.y);
		}
		vec_t previous = p->sensed;
		p->sensed.x = i.x + (p->sensed.x - start.i.x) * decay - (i.x - start.i.x) * ramp;
		p->sensed.y = i.y + (p->sensed.y - start.i.y) * decay - (i.y - start.i.y) * ramp;
		double ct = cos(mid.theta), st = sin(mid.theta);
		if (tau > 0) {
			// Convolution of the parabolic remainder after removing the
			// exponential part and the chord. Series avoids cancellation.
			double u = dt / tau;
			double w = u < .001 ? u * (2. / 3. - u / 3.) : 4. * (1. + decay - 2. * ramp) / u;
			vec_t sensor = quad.sensor;
			sensor.x -= quad.curvature.x * w;
			sensor.y -= quad.curvature.y * w;
			p->sensed.x += ct * sensor.x - st * sensor.y + w * (f.i.x - .5 * (start.i.x + i.x));
			p->sensed.y += st * sensor.x + ct * sensor.y + w * (f.i.y - .5 * (start.i.y + i.y));
		}
		if (p->inv.low_side) {
			// A low-side amplifier sees its phase only while the shunt
			// conducts. Preserve memory of the missing part of the cycle.
			double increment[3];
			phase_currents(
					(vec_t){p->sensed.x - decay * previous.x, p->sensed.y - decay * previous.y}, increment);
			for (int leg = 0; leg < 3; leg++) {
				p->inv.shunt[leg] = decay * p->inv.shunt[leg] + (p->inv.conducting[leg] ? increment[leg] : 0.);
			}
		}
		double mx = integral(start.i.x, f.i.x, i.x) / 6. + ct * quad.mean.x - st * quad.mean.y;
		double my = integral(start.i.y, f.i.y, i.y) / 6. + st * quad.mean.x + ct * quad.mean.y;
		p->work += 1.5 * dt * (mx * v.x + my * v.y);
		double square = (squares(start.id, f.id, p->at.id) + squares(start.iq, f.iq, p->at.iq)) / 6.;
		square += 2. * (f.id * quad.mean.x + f.iq * quad.mean.y);
		p->heat += dt * p->m.r * (.25 * squares(start.iz, f.iz, p->at.iz) + 3. * f.iz * quad.mean_z);
		p->heat += ac_heat + dt * (integral(start.loss, f.loss, p->at.loss) / 6. + 1.5 * resistance * square);
		p->shaft_work += dt * f.torque * mid.speed / p->m.pairs;
		p->time += dt;
		double peak = sqrt(fmax(f.id * f.id + f.iq * f.iq, i.x * i.x + i.y * i.y));
		p->max_current = fmax(p->max_current, peak);
		if (p->wave.running) {
			integrate(&p->wave, &start, &f, &p->at, dt, peak);
			if (p->wave.score && p->wave.capture) {
				p->wave.capture(dt, &start, &f, &p->at);
			}
		}
		if (f.invalid || p->at.invalid || !isfinite(p->max_current) || !isfinite(i.x) || !isfinite(i.y)) {
			p->outside = true;
		}
	}
}

// The bridge is off for hundreds of milliseconds between independent scans.
// Neglect the short flyback, preserve clutch state, evolve the mechanical
// load and detent torque, and let the phase currents and ADC input relax.
void open_circuit_ms(plant_t *p) {
	const double dt = .001 / 8.;
	p->time += .001;
	for (int i = 0; i < 8; i++) {
		double angle = p->x.theta, w = p->x.speed;
		gearbox_t gear = p->gear;
		initialize(p, angle + .5 * w * dt, w);
		p->gear = gear;
		state_t q = advance(p, (vec_t){0}, p->x, p->at, dt);
		q.theta = angle + .5 * (w + q.speed) * dt;
		if (gear.inertia) gearbox_step(p, &q, dt);
		p->x.theta = q.theta;
		p->x.speed = q.speed;
	}
	gearbox_t gear = p->gear;
	initialize(p, p->x.theta, p->x.speed);
	p->gear = gear;
	p->sensed = (vec_t){0};
	for (int i = 0; i < 3; i++) {
		p->inv.shunt[i] = 0;
		p->inv.kick[i] = 0;
		p->inv.conducting[i] = false;
	}
}
