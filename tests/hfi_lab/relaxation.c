// Passive time-domain realization of the angle- and bias-dependent field
// solution. This is part of the host motor model, unavailable to HFI.
#include "relaxation.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

const ac_map_t ac_maps[BALDOR - LRK_AC] = {
	[LRK_AC - LRK_AC] = {LRK, "data/lrk_ac.txt", .00035, 1.},
	[TEN_AC - LRK_AC] = {TEN, "data/ten_ac.txt", .00030, 1.},
	[SKATE_AC - LRK_AC] = {SKATE, "data/skate_ac.txt", .00061, 1.},
	[WIDE_AC - LRK_AC] = {WIDE, "data/wide_ac.txt", .00082, 1.},
	[SHORT_STACK_AC - LRK_AC] = {SHORT_STACK, "data/short_ac.txt", .00078, 1.},
	[FADED_AC - LRK_AC] = {FADED, "data/faded_ac.txt", .00061, 1.},
	[SKATE_DELTA - LRK_AC] = {SKATE, "data/skate_delta_ac.txt", .00061, 1.},
	[SUPERFLUX_AC - LRK_AC] = {SUPERFLUX_DC, "superflux/superflux_ac.txt", .012, 1.},
	[QS205_4T - LRK_AC] = {QS205_4T_DC, "qs205/qs205_4t_ac.txt", .01425, 1.},
	[QS205_WIDE - LRK_AC] = {QS205_WIDE_DC, "qs205/qs205_wide_ac.txt", .01875, 1.},
	[QS205_THIN - LRK_AC] = {QS205_THIN_DC, "qs205/qs205_thin_ac.txt", .012, 1.},
	[QS205_3T - LRK_AC] = {QS205_4T_DC, "qs205/qs205_4t_ac.txt", .01425 * .75, .75},
	[QS205_5T - LRK_AC] = {QS205_4T_DC, "qs205/qs205_4t_ac.txt", .01425 * 1.25, 1.25},
	[BBSHD_MAP - LRK_AC] = {BBSHD_DC, "bbshd/bbshd_ac.txt", .012, 1.},
	[BBSHD_7T - LRK_AC] = {BBSHD_7T_DC, "bbshd/bbshd_7t_ac.txt", .0105, 1.},
	[FOIL - LRK_AC] = {FOIL_DC, "foil/foil_ac.txt", .00765, 1.},
	[FOIL_THIN - LRK_AC] = {FOIL_THIN_DC, "foil/foil_thin_ac.txt", .00825, 1.},
	[FOIL_HIGH - LRK_AC] = {FOIL_HIGH_DC, "foil/foil_high_ac.txt", .01275, 1.},
	[G310_MAP - LRK_AC] = {G310_DC, "g310/g310_ac.txt", .0036, 1.},
	[G310_8T - LRK_AC] = {G310_8T_DC, "g310/g310_8t_ac.txt", .00288, 1.},
	[RC_INRUNNER - LRK_AC] = {RC_DC, "rc/rc_ac.txt", .0003, 1.},
	[RC_THIN - LRK_AC] = {RC_THIN_DC, "rc/rc_thin_ac.txt", .0003, 1.},
	[G30 - LRK_AC] = {G30_DC, "g30/g30_ac.txt", .009, 1.},
	[G30_WIDE - LRK_AC] = {G30_WIDE_DC, "g30/g30_wide_ac.txt", .0135, 1.},
	[G30_FAST - LRK_AC] = {G30_FAST_DC, "g30/g30_fast_ac.txt", .006, 1.},
	[TM_U8 - LRK_AC] = {TM_U8_DC, "tmotor/tm_u8_ac.txt", .00195, 1.},
	[TM_U8LITE - LRK_AC] = {TM_U8LITE_DC, "tmotor/tm_u8lite_ac.txt", .00150, 1.},
	[TM_P80 - LRK_AC] = {TM_P80_DC, "tmotor/tm_p80_ac.txt", .00135, 1.},
	[TM_MN1018 - LRK_AC] = {TM_MN1018_DC, "tmotor/tm_mn1018_ac.txt", .00195, 1.},
	[TM_U15II - LRK_AC] = {TM_U15II_DC, "tmotor/tm_u15ii_ac.txt", .00270, 1.},
	[TM_MN1330 - LRK_AC] = {TM_MN1330_DC, "tmotor/tm_mn1330_ac.txt", .00450, 1.},
	[TM_U15XXL - LRK_AC] = {TM_U15XXL_DC, "tmotor/tm_u15xxl_ac.txt", .00630, 1.},
};
static branch_t spectra[BALDOR - LRK_AC][RELAXATION_POLES];

// Dimensionless increases in d/q reluctance, relative to DC. These
// two modes fit the QS138 LCR sweep. Unlike the FE factors they are
// diagonal, independent of bias and already squared. See QS138.md.
static const branch_t qs138[RELAXATION_POLES] = {
		{.tau = 4e-6, .d = {.495}, .q = {.517}},
		{.tau = 94e-6, .d = {.047}, .q = {.101}}};

const branch_t *spectrum(model_t model) {
	if (qs_motor(model)) {
		return qs138;
	}
	return model >= LRK_AC && model < BALDOR ? spectra[model - LRK_AC] : NULL;
}

static bool read_values(FILE *f, double *x, int n) {
	for (int i = 0; i < n; i++) {
		if (fscanf(f, "%lf", &x[i]) != 1 || !isfinite(x[i])) {
			return false;
		}
	}
	return true;
}

void load_spectra(void) {
	for (int i = 0; i < BALDOR - LRK_AC; i++) {
		FILE *f = fopen(ac_maps[i].file, "r");
		for (int j = 0; j < RELAXATION_POLES; j++) {
			branch_t *k = &spectra[i][j];
			if (!f || !read_values(f, &k->tau, 1) || k->tau <= 0 || !read_values(f, k->d, 15) ||
					!read_values(f, k->q, 15) || !read_values(f, k->cross, 13) ||
					(i == SKATE_DELTA - LRK_AC &&
							(!read_values(f, k->loop, 15) || !read_values(f, k->dz, 18) ||
									!read_values(f, k->qz, 18)))) {
				fprintf(stderr, "Cannot read AC spectrum %s\n", ac_maps[i].file);
				exit(2);
			}
			// F^T F is inverse inductance, so each factor scales as 1/N.
			double turns = ac_maps[i].turns;
			for (int h = 0; h < 15; h++) {
				k->d[h] /= turns;
				k->q[h] /= turns;
				if (h < 13) {
					k->cross[h] /= turns;
				}
			}
		}
		fclose(f);
	}
}

typedef struct {
	double x, y, c, s, u, v;
} bias_t;

typedef struct {
	double value, dx, dy, dt;
} partial_t;

// Same bounded, reflection-symmetric harmonics as acfit.c. dt is the
// derivative with respect to electrical angle at fixed rotor flux.
static inline partial_t even(const double *a, bias_t b) {
	double x = b.x, y = b.y, yy = y * y;
	double c = a[6] + a[7] * x + a[8] * yy;
	double s = a[9] + a[10] * x;
	double u = a[11] + a[12] * x + a[13] * yy;
	return (partial_t){a[0] + x * (a[1] + x * a[2]) + yy * (a[3] + x * a[4] + yy * a[5]) + b.c * c +
					b.s * y * s + b.u * u + b.v * y * a[14],
			a[1] + 2 * x * a[2] + yy * a[4] + b.c * a[7] + b.s * y * a[10] + b.u * a[12],
			2 * y * (a[3] + x * a[4] + 2 * yy * a[5] + b.c * a[8] + b.u * a[13]) + b.s * s + b.v * a[14],
			6 * (b.c * y * s - b.s * c) + 12 * (b.u * y * a[14] - b.v * u)};
}

static inline partial_t odd(const double *a, bias_t b) {
	double x = b.x, y = b.y, yy = y * y;
	double s = a[3] + a[4] * x + a[5] * yy;
	double c = a[6] + a[7] * x;
	double v = a[8] + a[9] * x + a[10] * yy;
	double u = a[11] + a[12] * x;
	return (partial_t){y * (a[0] + x * a[1] + yy * a[2] + b.c * c + b.u * u) + b.s * s + b.v * v,
			y * (a[1] + b.c * a[7] + b.u * a[12]) + b.s * a[4] + b.v * a[9],
			a[0] + x * a[1] + 3 * yy * a[2] + b.c * c + b.u * u + 2 * y * (b.s * a[5] + b.v * a[10]),
			6 * (b.c * s - b.s * y * c) + 12 * (b.u * v - b.v * y * u)};
}

// Third-harmonic family. Reflection changes sign on qz but not dz.
static partial_t coupling(const double *a, bias_t b, double c, double s, bool q) {
	partial_t p = {0};
	for (int k = 0; k < 3; k++, a += 6) {
		double u = a[0] + b.x * (a[1] + b.x * a[2]) + b.y * b.y * a[3];
		double v = b.y * (a[4] + b.x * a[5]);
		double w = q ? s : c, z = q ? c : s;
		p.value += w * u + z * v;
		p.dx += w * (a[1] + 2. * b.x * a[2]) + z * b.y * a[5];
		p.dy += w * 2. * b.y * a[3] + z * (a[4] + b.x * a[5]);
		p.dt += (q ? 1. : -1.) * (3 + 6 * k) * (z * u - w * v);
		double next = b.c * c - b.s * s;
		s = b.c * s + b.s * c;
		c = next;
	}
	return p;
}

// H_add = 1/2 |F r|^2, where r = lambda - z, dz/dt = r/tau. F is
// fitted in flux coordinates. Its variations contribute to current and
// torque even though the small-signal response about r = 0 is just F^T F.
// Dropping these derivatives introduces a spurious source of energy.
double ac_energy(const machine_t *m, const state_t *s, field_t *f, tensor_t *k) {
	const branch_t *ac = spectrum(m->model);
	if (qs_motor(m->model)) {
		for (int i = 0; i < RELAXATION_POLES && ac[i].tau; i++) {
			double dd = ac[i].d[0] / m->ld, qq = ac[i].q[0] / m->lq;
			vec_t r = s->lag[i];
			double energy = dd * r.x * r.x + qq * r.y * r.y;
			f->id += dd * r.x;
			f->iq += qq * r.y;
			f->energy += .5 * energy;
			f->ac_loss += 1.5 * energy / ac[i].tau;
			if (k) {
				k[i] = (tensor_t){.dd = dd, .qq = qq};
			}
		}
		return 0;
	}
	double scale = 1. / ac_maps[m->model - LRK_AC].scale;
	double x = (s->d - m->pm) * scale, y = s->q * scale;
	double ax = 1. / sqrt(1. + .65 * x * x), ay = 1. / sqrt(1. + .30 * y * y);
	double c = cos(6 * s->theta), v = sin(6 * s->theta);
	bias_t b = {x * ax, y * ay, c, v, c * c - v * v, 2 * c * v};
	double hx = 0, hy = 0, ht = 0;
	bool loop = m->model == SKATE_DELTA;
	double c3 = loop ? cos(3 * s->theta) : 0, s3 = loop ? sin(3 * s->theta) : 0;
	for (int i = 0; i < RELAXATION_POLES; i++) {
		partial_t d = even(ac[i].d, b), q = even(ac[i].q, b), z = odd(ac[i].cross, b);
		vec_t r = s->lag[i];
		double u = d.value * r.x + z.value * r.y, w = z.value * r.x + q.value * r.y;
		double energy = 0;
		if (k) {
			k[i].dd = d.value * d.value + z.value * z.value;
			k[i].qq = q.value * q.value + z.value * z.value;
			k[i].dq = z.value * (d.value + q.value);
		}
		if (loop) {
			partial_t l = even(ac[i].loop, b);
			partial_t a = coupling(ac[i].dz, b, c3, s3, false);
			partial_t h = coupling(ac[i].qz, b, c3, s3, true);
			double rz = s->lag_z[i];
			u += a.value * rz;
			w += h.value * rz;
			double g = a.value * r.x + h.value * r.y + l.value * rz;
			double dz = u * rz + g * r.x, qz = w * rz + g * r.y, zz = g * rz;
			f->id += a.value * g;
			f->iq += h.value * g;
			f->iz += a.value * u + h.value * w + l.value * g;
			hx += dz * a.dx + qz * h.dx + zz * l.dx;
			hy += dz * a.dy + qz * h.dy + zz * l.dy;
			ht += dz * a.dt + qz * h.dt + zz * l.dt;
			energy = g * g;
			if (k) {
				k[i].dd += a.value * a.value;
				k[i].qq += h.value * h.value;
				k[i].dq += a.value * h.value;
				k[i].dz = a.value * (d.value + l.value) + z.value * h.value;
				k[i].qz = h.value * (q.value + l.value) + z.value * a.value;
				k[i].zz = a.value * a.value + h.value * h.value + l.value * l.value;
			}
		}
		double dd = u * r.x, dq = u * r.y + w * r.x, qq = w * r.y;
		f->id += d.value * u + z.value * w;
		f->iq += z.value * u + q.value * w;
		hx += dd * d.dx + dq * z.dx + qq * q.dx;
		hy += dd * d.dy + dq * z.dy + qq * q.dy;
		ht += dd * d.dt + dq * z.dt + qq * q.dt;
		energy += u * u + w * w;
		f->energy += .5 * energy;
		f->ac_loss += 1.5 * energy / ac[i].tau;
	}
	f->id += hx * scale * ax * ax * ax;
	f->iq += hy * scale * ay * ay * ay;
	return ht;
}

// Exact lag for affine flux on a single switching interval. K is frozen
// at the midpoint only for the heat and sensor convolution quadratures.
double relax(const branch_t *ac, const state_t *start, state_t *end, double dt, const tensor_t *k,
		quadrature_t *quad, double tau, double sensor_decay, double ramp) {
	double d = end->d - start->d, q = end->q - start->q;
	bool loop = ac == spectra[SKATE_DELTA - LRK_AC];
	double z = end->z - start->z;
	double loss = 0;
	for (int i = 0; i < RELAXATION_POLES && ac[i].tau; i++) {
		double u = dt / ac[i].tau;
		double decay = exp(-u);
		double f = u < 1e-5 ? 1. - u * (.5 - u / 6.) : (1. - decay) / u;
		vec_t a = start->lag[i];
		vec_t b = {a.x * decay + d * f, a.y * decay + q * f};
		end->lag[i] = b;
		if (loop) {
			end->lag_z[i] = start->lag_z[i] * decay + z * f;
		}
		if (k) {
			if (tau > 0) {
				// Convolve the exponential remainder after removing the
				// chord already accounted for in the current filter.
				double diff = ac[i].tau - tau;
				double w =
						fabs(diff) < 1e-6 * tau ? dt / tau * sensor_decay : tau / diff * (decay - sensor_decay);
				double v = w + (decay - 1.) * ramp;
				double x = v * (a.x - d / u), y = v * (a.y - q / u);
				quad->sensor.x += k[i].dd * x + k[i].dq * y;
				quad->sensor.y += k[i].dq * x + k[i].qq * y;
				if (loop) {
					double dz = v * (start->lag_z[i] - z / u);
					quad->sensor.x += k[i].dz * dz;
					quad->sensor.y += k[i].qz * dz;
				}
			}
			// Integral of i d(lambda) minus change in stored energy.
			double h = u < 1e-5 ? .5 - u / 6. : (1. - f) / u;
			double x = a.x * f + d * h, y = a.y * f + q * h;
			quad->response[i] = f;
			vec_t m = quad->mid->lag[i];
			double dx = x - (a.x + 4. * m.x + b.x) / 6.;
			double dy = y - (a.y + 4. * m.y + b.y) / 6.;
			quad->mean.x += k[i].dd * dx + k[i].dq * dy;
			quad->mean.y += k[i].dq * dx + k[i].qq * dy;
			if (loop) {
				double az = start->lag_z[i], bz = end->lag_z[i], mz = quad->mid->lag_z[i];
				double zm = az * f + z * h;
				double dz = zm - (az + 4. * mz + bz) / 6.;
				quad->mean.x += k[i].dz * dz;
				quad->mean.y += k[i].qz * dz;
				quad->mean_z += k[i].dz * dx + k[i].qz * dy + k[i].zz * dz;
				dz = mz - .5 * (az + bz);
				quad->curvature.x += k[i].dz * dz;
				quad->curvature.y += k[i].qz * dz;
				loss += k[i].zz * (z * zm - .5 * (bz * bz - az * az)) +
						k[i].dz * (z * x + d * zm - (bz * b.x - az * a.x)) +
						k[i].qz * (z * y + q * zm - (bz * b.y - az * a.y));
			}
			dx = m.x - .5 * (a.x + b.x);
			dy = m.y - .5 * (a.y + b.y);
			quad->curvature.x += k[i].dd * dx + k[i].dq * dy;
			quad->curvature.y += k[i].dq * dx + k[i].qq * dy;
			loss += k[i].dd * (d * x - .5 * (b.x * b.x - a.x * a.x)) +
					k[i].qq * (q * y - .5 * (b.y * b.y - a.y * a.y)) +
					k[i].dq * (d * y + q * x - (b.x * b.y - a.x * a.y));
		}
	}
	return 1.5 * loss;
}
