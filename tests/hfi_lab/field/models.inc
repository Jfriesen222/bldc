// SPDX-License-Identifier: GPL-3.0-or-later
// Terminal data and engineering scenarios. See field/README.md for the
// winding conventions, energy, inferred terms and independent checks.
#ifndef FIELD_IRON
#define FIELD_IRON 1.
#endif
// Vary the d q² term alone to test cross-saturation uncertainty.
#ifndef FIELD_CROSS
#define FIELD_CROSS 1.
#endif
#ifndef FIELD_GAP
#define FIELD_GAP 1.
#endif

// Convert the dimensionless energy to the normalized ANALYTIC variables
// x = d / (Ld I), y = q / (Lq I). u = Ld I / PM, v = Lq I / PM.
#define FIELD_MODEL(key, r_m, pp, pm_m, ld_u, lq_u, amps, j, dc, lsb, watts, a, b, g, t, c6, s6, k6, ac, u, v)  \
	{{.name = key, .r = (r_m) * 1.e-3, .pairs = pp, .pm = (pm_m) * 1.e-3, .ld = (ld_u) * 1.e-6,           \
			.lq = (lq_u) * 1.e-6, .rated = amps, .inertia = j, .model = ANALYTIC,                                \
			.a30 = FIELD_IRON * (a) * (u) * (u) / (v), .a12 = FIELD_IRON * FIELD_CROSS * (b) * (u),           \
			.a40 = FIELD_IRON * .25 * (g) * (u) * (u) * (u) / (v),                                          \
			.a22 = FIELD_IRON * .5 * (t) * (u) * (v), .a04 = FIELD_IRON * .25 * (t) * (v) * (v),            \
			.pm_cos = c6, .pm_sin = s6, .slot = k6, .damper = ac, .tau = 90.e-6}, dc, lsb, 30000, watts},
#define FIELD_AXES(key, r_m, pp, pm_m, ld_u, lq_u, amps, ...)                                                \
	FIELD_MODEL(key, r_m, pp, pm_m, ld_u, lq_u, amps, __VA_ARGS__,                                          \
			(ld_u) * (amps) / (1000. * (pm_m)), (lq_u) * (amps) / (1000. * (pm_m)))
#define FIELD_ROW(key, r_m, pp, pm_m, avg, gap, scale, ...)                                                  \
	FIELD_AXES(key, r_m, pp, pm_m, ((avg) - .5 * (gap)) / (scale), ((avg) + .5 * (gap)) / (scale),         \
			__VA_ARGS__)

// Name, phase mOhm, pole pairs, mWb, mean and difference in uH, detector
// scale, A, kg m^2, bus V, A/count, loss W. Second line is all assumed:
// d^3, d q^2, d^4 and radial quartic coefficients, PM harmonics, slot, lag.
FIELD_ROW("sting", 5.1, 5, 12.685, 38.86, 2.19, .9, 400, .0037, 60, .32234, 400,
		.15, .055, 1., .45, -.0013, .0001, .009, .045)
FIELD_ROW("hypercore", 92.5, 15, 28., 210., 40., .9, 120, .035, 54, .16117, 150,
		.40, .185, 1.25, .28, -.0016, .004, .045, .12)
FIELD_ROW("mxus_5t", 76.68, 23, 28.677, 214.40, 63.91, .9, 100, .25, 72, .16117, 400,
		.335, .15, .90, .21, .0003, .0016, .030, .15)
FIELD_ROW("fs6384", 32.2, 7, 5.566, 23.87, 7.66, .9, 60, .00036, 44.4, .08058, 120,
		.345, .155, 1., .22, .0009, .0002, .008, .065)
FIELD_ROW("pancake5010", 157.2, 7, 2.294, 85.26, 36.86, .9, 10, 1.05e-5, 11.3, .04029, 20,
		.35, .17, 1.6, .53, -.0025, .002, .026, .05)
FIELD_ROW("takuma_v1", 13.5, 3, 3.49, 4.2, .252 * FIELD_GAP, .9, 170, 25e-6, 43.2, .16117, 150,
		.11, .055, .55, .15, .02, -.02, -.018, .03)

// Vendor line-to-line R and L divided by two. Encoder and Hall sensors
// are absent in these simulations. The ironless motor is a null control.
FIELD_ROW("ro80_lite", 60., 21, 2.50036, 51.5, 5.15 * FIELD_GAP, 1., 50, .00016, 48, .04029, 50,
		.26, .13, 1., .25, .001, -.001, .012, .065)
FIELD_ROW("gl35", 1800., 7, 9.54682, 1050., 105. * FIELD_GAP, 1., 4, 6.1e-6, 16, .005, 20,
		.20, .10, 1.15, .46, -.002, .001, .016, .03)
FIELD_ROW("ec4_30", 124., 2, 3.93, 14.75, 0., 1., 6.4, 1.83e-6, 24, .01007, 20,
		0., 0., 0., 0., 0., 0., 0., .015)
