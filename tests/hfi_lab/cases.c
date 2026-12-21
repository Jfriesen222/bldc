#include "cases.h"
#include "gearbox.h"
#include "recordings.h"
#include "mcconf_default.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The first two magnetic fits use measured constants from Jebai et al.
// (arXiv:1207.5743, table I). Drive settings, rotor inertias and the VESC-size
// examples are simulation assumptions. lrk uses the independent FE solution.
// Positive current limits from the minor-loop FE fits. Divide by flux
// threshold for the incremental reluctances.
static const stop_t lrk_loops[STOPS] = {{14.e-6, 1.e5, .00961518 / 14.e-6}, {42.e-6, 0., .00269542 / 42.e-6},
		{126.e-6, 0., .01159452 / 126.e-6}};
static const stop_t skate_loops[STOPS] = {{25.125e-6, 1.e5, .01326977 / 25.125e-6},
		{75.375e-6, 0., .02720257 / 75.375e-6}, {226.125e-6, 0., .08602975 / 226.125e-6}};

// The three 90H maps use nonlinear field solutions. The other
// windings use the normalized IPM curve and separate electrical
// estimates. 150 A fixes the magnetic normalization even in overload trials.
#define QS_IPM(key, r, ld, lq, pm, inertia)                                                                    \
	{{key, r, ld, lq, pm, 150., inertia, 5, .039, .053, .0051, .0171, .0060, 0, 0, 0, 0, 0, QS138, NULL},    \
			72, .16117, 30000, 400}
#define QS_MAP(key, kind, ld, lq, pm)                                                                           \
	{{key, .0025, ld, lq, pm, 150., .0016, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, kind, NULL}, 72, .16117, 30000, 400}

#define HAIRPIN_CASE(key, kind, current, adc)                                                                  \
	{{.name = key, .r = .0048, .ld = 37e-6, .lq = 109e-6, .pm = .0176, .rated = current,                     \
			.inertia = .0035, .pairs = 4, .slot = .2, .damper = .125, .tau = 90e-6, .model = kind}, 72, adc, 30000, 400}

#define MAPPED(key, kind, resistance, d, q, magnet, amps, j, pp, voltage, quantum, watts)                            \
	{{.name = key, .r = resistance, .ld = d, .lq = q, .pm = magnet, .rated = amps, .inertia = j,             \
			.pairs = pp, .model = kind}, voltage, quantum, 30000, watts}

// The last column is the selected VESC Tool motor wizard loss preset (W).
// The wizard asks the user for the motor class. It cannot infer it from R.
static const spec_t models[] = {
		// Measured terminal parameters, with the nonlinear fit from normal.c.
		{{"mk3_6374", .023315, 9.07e-6, 14.77e-6, .00245, 31, .00026, 7, .027, .0276, .007, .012,
				 .006, 0, 0, 0, .035, 90e-6, ANALYTIC, NULL},
				24.4, .08058, 30000, 120},
		MAPPED("superflux", SUPERFLUX_AC, .02975, 100.6e-6, 134.3e-6, .02409, 100., .035, 15, 74, .16117, 150),
		MAPPED("superflux_dc", SUPERFLUX_DC, .02975, 100.6e-6, 134.3e-6, .02409, 100., .035, 15, 74, .16117, 150),
		MAPPED("qs205_4t", QS205_4T, .02425, 78e-6, 92e-6, .03225, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_wide", QS205_WIDE, .02425, 120e-6, 120e-6, .0305, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_thin", QS205_THIN, .02425, 58e-6, 77e-6, .0335, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_3t", QS205_3T, .0115, 78e-6 * .5625, 92e-6 * .5625, .03225 * .75, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_5t", QS205_5T, .03245, 78e-6 * 1.5625, 92e-6 * 1.5625, .03225 * 1.25, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_4t_dc", QS205_4T_DC, .02425, 78e-6, 92e-6, .03225, 150., .25, 16, 72, .16117, 150),
		MAPPED("qs205_wide_dc", QS205_WIDE_DC, .02425, 120e-6, 120e-6, .0305, 150., .25, 16, 72, .16117, 150),
		MAPPED("bbshd", BBSHD_MAP, .043, 222e-6, 441e-6, .01935, 60., .00036, 4, 52, .08058, 400),
		MAPPED("bbshd_drag", BBSHD_MAP, .043, 222e-6, 441e-6, .01935, 60., .00036, 4, 52, .08058, 400),
		MAPPED("bbshd_wheel", BBSHD_MAP, .043, 222e-6, 441e-6, .01935, 60., .00036, 4, 52, .08058, 400),
		MAPPED("bbshd_7t", BBSHD_7T, .0326, 158e-6, 277e-6, .0195, 60., .00039, 4, 52, .08058, 400),
		MAPPED("foil", FOIL, .020, 47e-6, 55.4e-6, .01511, 120., .000056, 3, 48, .16117, 400),
		MAPPED("foil_thin", FOIL_THIN, .020, 40.1e-6, 54.7e-6, .01505, 120., .000056, 3, 48, .16117, 400),
		MAPPED("foil_high", FOIL_HIGH, .029, 76e-6, 83e-6, .01526, 120., .000049, 3, 48, .16117, 400),
		MAPPED("g310", G310_MAP, .062, 96.7e-6, 112.66e-6, .00735, 32., .00014, 8, 44.4, .08058, 120),
		MAPPED("g310_drag", G310_MAP, .062, 96.7e-6, 112.66e-6, .00735, 32., .00014, 8, 44.4, .08058, 120),
		MAPPED("g310_bare", G310_MAP, .062, 96.7e-6, 112.66e-6, .00735, 32., .00014, 8, 44.4, .08058, 120),
		MAPPED("g310_8t", G310_8T, .049, 61.89e-6, 72.10e-6, .00588, 40., .00014, 8, 44.4, .08058, 120),
		MAPPED("rc", RC_INRUNNER, .003, 2.76e-6, 2.79e-6, .00125, 60., 1.8e-6, 2, 11.1, .08058, 50),
		MAPPED("rc_6s", RC_INRUNNER, .003, 2.76e-6, 2.79e-6, .00125, 60., 1.8e-6, 2, 22.2, .08058, 50),
		MAPPED("rc_r", RC_INRUNNER, .006, 2.76e-6, 2.79e-6, .00125, 60., 1.8e-6, 2, 11.1, .08058, 50),
		MAPPED("rc_thin", RC_THIN, .003, 2.5e-6, 2.82e-6, .00125, 60., 1.8e-6, 2, 11.1, .08058, 50),
		MAPPED("g30", G30, .090, 176e-6, 229e-6, .0207, 40., .016, 15, 36, .08058, 150),
		MAPPED("g30_wide", G30_WIDE, .090, 310e-6, 310e-6, .021, 40., .016, 15, 36, .08058, 150),
		MAPPED("g30_fast", G30_FAST, .075, 130e-6, 160e-6, .0157, 40., .016, 15, 36, .08058, 150),
		MAPPED("g30_dc", G30_DC, .090, 176e-6, 229e-6, .0207, 40., .016, 15, 36, .08058, 150),
		MAPPED("g30_wide_dc", G30_WIDE_DC, .090, 310e-6, 310e-6, .021, 40., .016, 15, 36, .08058, 150),
		MAPPED("g30_fast_dc", G30_FAST_DC, .075, 130e-6, 160e-6, .0157, 40., .016, 15, 36, .08058, 150),
		HAIRPIN_CASE("hairpin", HAIRPIN, 150., .16117),
		HAIRPIN_CASE("hairpin_thin", HAIRPIN_THIN, 150., .16117),
		HAIRPIN_CASE("hairpin_weak", HAIRPIN_WEAK, 150., .16117),
		HAIRPIN_CASE("hairpin_dc", HAIRPIN_DC, 150., .16117),
		HAIRPIN_CASE("hairpin_300", HAIRPIN, 300., .252),
		QS_MAP("qs138_90", QS90, 32.75e-6, 39.88e-6, .01145),
		QS_MAP("qs138_90_bias", QS90_BIAS, 24.64e-6, 30.00e-6, .01350),
		QS_MAP("qs138_90_light", QS90_LIGHT, 35.24e-6, 45.06e-6, .00902),
		QS_IPM("qs138_70", .005, 30.07e-6, 42.93e-6, .018378, .0027),
		QS_IPM("qs138_v3", .0025, 15.80e-6, 22.56e-6, .015105, .0035),
		QS_IPM("qs138_5k", .003, 21e-6, 31e-6, .015105, .0035),
		QS_IPM("qs138_5k_ll", .0015, 10.5e-6, 15.5e-6, .015105, .0035),
		{{"ipm750", 1.52, 9.15e-3, 13.58e-3, .196, 4.51, .006, 3, .039, .053, .0051,
										 .0171, .0060, 0, 0, 0, 0, 0, ANALYTIC, NULL},
										400, .005, 8000, 400},
		{{"spm1500", 2.10, 7.86e-3, 8.18e-3, .155, 5.19, .009, 5, .056, .055, .0164, .027, .0067, 0, 0, 0, 0, 0,
				 ANALYTIC, NULL},
				400, .005, 8000, 400},
		// High-saliency low-voltage IPM for the MK3 tilt-fit test.
		{{"salient", .023, 9e-6, 33e-6, .005, 31, .0015, 7, .032, .030, .007, .016, .007, 0, 0, 0,
				 .035, 95e-6, ANALYTIC, NULL},
				24.4, .08058, 30000, 140},
		{{"interior", .025, 25e-6, 35e-6, .005, 50, .0015, 7, .039, .045, .007, .016, .007, .002, -.002, .004,
				 .035, 95e-6, ANALYTIC, NULL},
				48, .16117, 30000, 140},
		{{"outrunner", .018, 14e-6, 16.2e-6, .0038, 60, .00095, 7, .043, .032, .008, .013, .005, .0025, -.001,
				 .006, .025, 90e-6, ANALYTIC, NULL},
				48, .16117, 30000, 120},
		{{"hub", .067, 77e-6, 99e-6, .014, 40, .04, 15, .026, .022, .006, .009, .006, .003, .002, .005, .04,
				 125e-6, ANALYTIC, NULL},
				60, .08058, 25000, 150},
		{{"lrk", .075, 24.8e-6, 26.3e-6, .00113, 14, .000004, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LRK, NULL}, 24,
				.04029, 30000, 20},
		{{"lrk_ac", .075, 24.8e-6, 26.3e-6, .00113, 14, .000004, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LRK_AC, NULL},
				24, .04029, 30000, 20},
		{{"ten", .075, 15.2e-6, 22.0e-6, .00137, 14, .000004, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, TEN, NULL}, 24,
				.04029, 30000, 20},
		{{"ten_ac", .075, 15.2e-6, 22.0e-6, .00137, 14, .000004, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, TEN_AC, NULL},
				24, .04029, 30000, 20},
		{{"skate", .01335, 8.6e-6, 10.2e-6, .00416, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, SKATE_AC,
				 NULL},
				48, .08058, 30000, 120},
		{{"faded", .01335, 9.59e-6, 11.57e-6, .00402, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, FADED_AC,
				 NULL},
				48, .08058, 30000, 120},
		{{"faded_dc", .01335, 9.59e-6, 11.57e-6, .00402, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, FADED,
				 NULL},
				48, .08058, 30000, 120},
		{{"skate_delta", .01335, 8.6e-6, 10.2e-6, .00416, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
				 SKATE_DELTA, NULL},
				48, .08058, 30000, 120},
		{{"skate_dc", .01335, 8.6e-6, 10.2e-6, .00416, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, SKATE,
				 NULL},
				48, .08058, 30000, 120},
		{{"wide", .01335, 12.1e-6, 12.7e-6, .00406, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, WIDE_AC,
				 NULL},
				48, .08058, 30000, 120},
		{{"wide_dc", .01335, 12.1e-6, 12.7e-6, .00406, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, WIDE,
				 NULL},
				48, .08058, 30000, 120},
		{{"short", .0125, 11.4e-6, 12.1e-6, .00354, 67., .00023, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
				 SHORT_STACK_AC, NULL},
				48, .08058, 30000, 120},
		{{"short_dc", .0125, 11.4e-6, 12.1e-6, .00354, 67., .00023, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
				 SHORT_STACK, NULL},
				48, .08058, 30000, 120},
		{{"baldor", .63, .024465, .13843, .44521143, 12.45, .034, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BALDOR,
				 NULL},
				660, .014, 8000, 400},
		{{"brusa", .047, .00009, .001156, .04171608, 110.31, .04, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BRUSA, NULL},
				400, .16117, 16000, 400},
		{{"smooth", .02, 22e-6, 22e-6, .0041, 45, .0011, 7, 0, 0, 0, 0, 0, 0, 0, 0, .03, 80e-6, SMOOTH, NULL},
				48, .08058, 30000, 120},
		{{"steep", .02, 22e-6, 22e-6, .0041, 45, .0011, 7, 0, 0, 0, 0, 0, 0, 0, 0, .03, 80e-6, STEEP, NULL}, 48,
				.08058, 30000, 120},
		{{"roundpm", .02, 22e-6, 22e-6, .0041, 45, .0011, 7, .056, .055, .0164, .027, .0067, 0, 0, 0, .03,
				 80e-6, ANALYTIC, NULL},
				48, .08058, 30000, 120},
		// Rotor geometry is isotropic. The entire differential gap is
		// produced by magnet bias, with the same parameters in the two
		// high-armature-reaction examples but a different B-H curve.
		{{"magnet", .01335, 8.6e-6, 10.2e-6, .00416, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BIASED,
				 NULL},
				48, .08058, 30000, 120},
		{{"magnet_hot", .02, 19.64e-6, 22.e-6, .0012, 45., .0011, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BIASED,
				 NULL},
				48, .08058, 30000, 120},
		{{"magnet_six", .02, 19.64e-6, 22.e-6, .0012, 45., .0011, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, SIXTH, NULL},
				48, .08058, 30000, 120},
		{{"magnet_weak", .02, 21.1e-6, 22.e-6, .0021, 45., .0011, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BIASED,
				 NULL},
				48, .08058, 30000, 120},
		{{"magnet_linear", .01335, 8.6e-6, 10.2e-6, .00416, 67., .00026, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
				 ANALYTIC, NULL},
				48, .08058, 30000, 120},
		{{"linear", .025, 25e-6, 35e-6, .005, 50, .002, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, ANALYTIC, NULL}, 48,
				.16117, 30000, 140},
		{{"round", .025, 30e-6, 30e-6, .005, 50, .002, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, ANALYTIC, NULL}, 48,
				.16117, 30000, 140},
		// T-Motor outrunners. Phase-peak simulation currents, see tmotor/README.md.
		MAPPED("tm_u8", TM_U8, .091966667, 49e-6, 64.4e-6, .002751, 30., .000121, 21, 22.2, .08058, 50),
		MAPPED("tm_u8lite", TM_U8LITE, .085, 27.6e-6, 42.1e-6, .002615, 34., .000117, 21, 48, .08058, 50),
		MAPPED("tm_p80", TM_P80, .024, 10.8e-6, 15.6e-6, .002625, 75., .000337, 21, 48, .08058, 120),
		MAPPED("tm_mn1018", TM_MN1018, .019, 11e-6, 16.3e-6, .003645, 115., .000892, 21, 88.8, .16117, 120),
		MAPPED("tm_u15ii", TM_U15II, .0085, 8.32e-6, 10.9e-6, .003282, 180., .002343, 21, 60, .16117, 400),
		MAPPED("tm_mn1330", TM_MN1330, .00975, 13.7e-6, 19.4e-6, .006563, 230., .003905, 21, 92, .16117, 400),
		MAPPED("tm_u15xxl", TM_U15XXL, .010, 17e-6, 22e-6, .009053, 280., .007285, 21, 96, .252, 400),
#include "field/models.inc"
#include "traction/cases.inc"
		// Append to preserve assembly seeds. Use the five-pair Sting scenario's
		// magnetic and inertia assumptions with the XML data in field/india9kw.md.
		FIELD_ROW("india9kw", 4.6, 5, 17.372, 69.12, 20.06, .9, 500, .0037, 72, .40293, 400,
				.15, .055, 1., .45, -.0013, .0001, .009, .045)
		// QSJ165A-60 V3. Undo the detector's 0.9 on both configured
		// axes (19.5 +/- 9.01/2 uH). See qsj165/README.md.
		MAPPED("qsj165", QSJ165, .0017, 14.995e-6 / .9, 24.005e-6 / .9, .014879, 50., .0038, 5, 72, .252, 400),
		// Radium Performance 6485 V8.0, 138 Kv. See MODEL.md for the terminal fit.
		{{.name = "radium_6485", .r = .02074, .ld = 15.9e-6, .lq = 29.69e-6, .pm = .006078,
				 .rated = 60., .inertia = .00038, .pairs = 7, .a30 = .035, .a40 = .009,
				 .a12 = .037, .a22 = .004, .a04 = .001, .damper = .58, .tau = 35e-6, .model = RADIUM},
				48, .08058, 23000, 120},
};
#undef FIELD_ROW
#undef FIELD_AXES
#undef FIELD_MODEL

// Same phase-peak convention as measure_r_l_imax() in conf_general.c. Model
// controllers with sufficient headroom. WIZARD=1.25 adds 25% to amps.
static float wizard_current(const spec_t *cfg) {
	return sqrtf(cfg->loss / (float)cfg->motor.r / 1.5);
}

void limits(void) {
	puts("motor,r_ohm,loss_W,base_A,wizard_A,margin_A");
	for (size_t k = 0; k < sizeof(models) / sizeof(models[0]); k++) {
		const spec_t *c = &models[k];
		printf("%s,%.9g,%g,%g,%.9g,%.9g\n", c->motor.name, c->motor.r, c->loss,
				c->motor.rated, wizard_current(c), 1.25 * wizard_current(c));
	}
}

static void unknown(const char *s) {
	fprintf(stderr, "Unknown experiment parameter '%s'\n", s);
	exit(2);
}

static uint32_t hardware_id(const job_t *j) {
	return j->board ? (uint32_t)j->board : (uint32_t)j->seed;
}

static void settings(const job_t *j, setup_t *s) {
	if (getenv("MOTOR_ERR")) {
		uint32_t r = (hardware_id(j) * 2654435761u + 34897u);
		float scale = atof(getenv("MOTOR_ERR"));
		s->pm *= 1.f + scale * .12f * random_signed(&r);
		s->r *= 1.f + scale * .20f * random_signed(&r);
		float l = 1.f + scale * .09f * random_signed(&r);
		s->ld *= l * (1.f + scale * .01f * random_signed(&r));
		s->lq *= l * (1.f + scale * .01f * random_signed(&r));
	}
	// The wizard calculates PI gains for a 1 ms time constant.
	s->bandwidth = getenv("WIZARD") ? 1000.f :
			fminf(2500.f, .1f * s->f_zv) * fminf(1.f, 2.3f * fminf(s->ld, s->lq) / (s->ld + s->lq));
	hfi_settings_t cfg = {.dt = 2.f / s->f_zv, .ld = s->ld, .lq = s->lq, .flux = s->pm, .resistance = s->r};
	float span = .40f;
#ifdef HFI_LAB_LOW_SIDE
	cfg.low_side = true;
	span = .69f * fminf(.9f, .96f - 960.f / (168000000.f / s->f_zv)) / sqrtf(3.f);
#endif
	if (!s->reference) {
		s->reference = hfi_sat_reference(&cfg, s->max_current, span * s->bus);
	}
	cfg.current = s->reference;
	hfi_sat_defaults(&cfg, s->bus);
	s->ld = cfg.ld;
	s->lq = cfg.lq;
	s->v_start = cfg.startup;
	s->run_scale = j->volts;
	s->v_run = cfg.run * s->run_scale;
	s->v_max = s->v_run;
	if (j->running > 0 && s->algo <= V5) {
		s->v_start = j->startup;
		s->v_run = j->running;
		s->v_max = j->maximum;
		if (s->start_count && j->scans > 0) {
			s->start_count = j->scans;
		}
	}
	s->gain = j->gain;
}

double supply_ripple(double t) {
	return 1 + .04 * sin(2 * M_PI * 120 * t) + .009 * sin(2 * M_PI * 370 * t);
}

bool stress_supply(const job_t *j) {
	return !strcmp(j->env, "stress") || !strcmp(j->env, "mk3plus") || !strcmp(j->env, "supply") ||
			!strcmp(j->env, "ring") || !strcmp(j->env, "ringplus");
}

void prepare(const job_t *j, plant_t *p, setup_t *s) {
	const spec_t *cfg = NULL;
	bool small = !strcmp(j->motor, "lrk_hy"), large = !strcmp(j->motor, "skate_hy");
	bool drift = !strcmp(j->motor, "drift");
	const char *name = small ? "lrk_ac" : large ? "skate" : drift ? "faded" : j->motor;
	for (size_t i = 0; i < sizeof(models) / sizeof(models[0]); i++) {
		if (!strcmp(models[i].motor.name, name)) {
			cfg = &models[i];
		}
	}
	if (!cfg) {
		unknown(j->motor);
	}
	memset(p, 0, sizeof(*p));
	p->m = cfg->motor;
	machine_t *m = &p->m;
	if (m->model == BBSHD_MAP || m->model == BBSHD_7T) {
		bbshd_setup(p);
	} else if (geared_hub(m->model)) {
		g310_setup(p);
	} else if (qsj165_motor(m->model)) {
		qsj165_setup(p);
		const char *map = getenv("QSJ165_MAP");
		if (map && !strcmp(map, "bias")) {
			m->model = QSJ165_BIAS;
		} else if (map && !strcmp(map, "light")) {
			m->model = QSJ165_LIGHT;
		} else if (map && strcmp(map, "nominal")) {
			unknown("QSJ165_MAP");
		}
	}
	if (small || large) {
		m->stops = small ? lrk_loops : skate_loops;
	}
	inverter_t *inv = &p->inv;
	// A single value distorts shunt A. A triple specifies all three
	// signed gain errors at rated current, e.g. QUAD=0,-.02,.01.
	const char *quad = getenv("QUAD");
	if (quad) {
		double q[3] = {0};
		char tail;
		if (sscanf(quad, "%lf,%lf,%lf%c", &q[0], &q[1], &q[2], &tail) != 3 &&
				sscanf(quad, "%lf%c", &q[0], &tail) != 1) {
			fprintf(stderr, "Expected QUAD=a or QUAD=a,b,c\n");
			exit(1);
		}
		for (int i = 0; i < 3; i++) {
			inv->quadratic[i] = q[i] / m->rated;
		}
	}
	uint32_t seed = hardware_id(j) * 2654435761u + 1u;
	uint32_t noise = (uint32_t)j->seed * 2654435761u + 1u;
	p->rng = noise ^ 0xd1189ec5u;
	p->driven = true;
	inv->substeps = 2;
#ifdef HFI_LAB_LOW_SIDE
	inv->low_side = true;
#endif
	// The controllers are used at 50 V and above, also for small motors.
	inv->bus = fmax(cfg->bus, 50.);
	// Default settings use the same voltage scale. The pulse shape,
	// actual current ripple and dissipation differ between carriers.
	// The configured inductances follow the 0.9 multiplier in detection.
	*s = (setup_t){.r = m->r,
			.ld = .9 * m->ld,
			.lq = .9 * m->lq,
			.pm = drift ? .00416 : m->pm, // Preserve the original measurement after remanence changes.
			.max_current = m->rated,
			.bus = inv->bus,
			.f_zv = drive_rate(cfg->zv, j->freq),
			.samples = 16,
			.start_count = 0,
			.ambiguity = FOC_AMB_MODE_SIX_VECTOR};
	if (getenv("WIZARD") && strcmp(getenv("WIZARD"), "fresh")) {
		double factor = atof(getenv("WIZARD"));
		if (!(factor > 0. && factor <= 2. && cfg->loss > 0.)) {
			unknown("WIZARD");
		}
		s->max_current = factor * wizard_current(cfg);
		// Model the resistance as measured at the start of detection.
		// The wizard probes L at the last resistance step, before the
		// user increases the drive limit. Use the firmware defaults.
		float start = fmaxf(MCCONF_L_CURRENT_MAX / 50.f, 1.1f * MCCONF_CC_MIN_CURRENT);
		for (float i = start; i < MCCONF_L_CURRENT_MAX; i *= 1.5f) {
			s->detect_current = i;
			if (1.5 * i * i * m->r >= cfg->loss / 5.) {
				break;
			}
		}
	}
	s->cal = j->cal;
	if (qs_motor(m->model)) {
		if (getenv("QS_REF")) {
			s->reference = atof(getenv("QS_REF"));
			if (!(s->reference > 0 && s->reference <= s->max_current)) {
				unknown("QS_REF");
			}
		}
		if (m->model == QS138 && getenv("QS_BIAS")) {
			double bias = atof(getenv("QS_BIAS"));
			m->a30 *= bias;
			m->a12 *= bias;
		}
	}
	if (getenv("J")) {
		m->inertia *= atof(getenv("J"));
	}
	bool built_in_load = m->model == BBSHD_MAP || m->model == BBSHD_7T || geared_hub(m->model) ||
			rc_motor(m->model) || qsj165_motor(m->model);
	if (getenv("DRAG") && !(getenv("WIZARD") && built_in_load)) {
		p->coulomb = atof(getenv("DRAG")) * 1.5 * m->pairs * m->pm * m->rated;
	}
	if (getenv("STICK")) {
		p->stiction = atof(getenv("STICK")) * 1.5 * m->pairs * m->pm * m->rated;
	}
	s->deadtime = cfg->bus > 200 ? 1e-6f : 360e-9f;
	const recording_t *record = NULL;
	const char *source = !strcmp(j->env, "mk3plus") ? "mk3" : j->env;
	for (int i = 0; i < RECORDINGS; i++) {
		if (!strcmp(source, recordings[i].name)) {
			inv->recording = i;
			record = &recordings[i];
			break;
		}
	}
	// Real board gain and nominal dead time for the ARM-in-the-loop
	// comparison. Use the same scale during detection and commissioning.
	const char *board = getenv("HFI_BOARD");
	// Replay a winding on the MK3 bench supply, including motors normally
	// simulated at a higher bus voltage. This selects a host plant only.
	const char *bench = getenv("MK3_BUS");
	if (record && record->low_side) {
		board = "duet_xs60";
	}
	bool xs60 = board && !strcmp(board, "duet_xs60");
	if (xs60) {
		if (bench || cfg->bus > 100 || !inv->low_side || (record && !record->low_side)) {
			unknown(board);
		}
		const char *supply = getenv("XS60_BUS");
		s->bus = inv->bus = supply ? atof(supply) : 23.5;
		if (!(s->bus >= 12. && s->bus <= 55.)) {
			unknown(supply);
		}
		s->f_zv = j->freq > 2. ? j->freq : 23000.f;
		s->max_current = fminf(60.f, s->max_current);
	} else if (bench) {
		board = "60_mk3";
		s->bus = inv->bus = atof(bench);
		if (!(s->bus >= 22. && s->bus <= 57. && cfg->bus <= 100.)) {
			unknown(bench);
		}
		s->f_zv = drive_rate(30000., j->freq);
		s->max_current = fminf(120.f, s->max_current);
	}
	double lsb = cfg->adc;
	// A 12 bit ADC needs a wider range for the high-current controllers.
	// Never improve the original resolution when the wizard lowers Imax.
	if (getenv("WIZARD") && strcmp(getenv("WIZARD"), "fresh")) {
		lsb = fmax(lsb, 1.5 * s->max_current / 2000.);
	}
	if (board) {
		if (s->bus > 60) {
			unknown(j->motor);
		}
		if (xs60) {
			lsb = 3.3 / 4095 / .01;
			s->deadtime = 200e-9f;
		} else if (inv->low_side && !strcmp(board, "75_100")) {
			lsb = 3.3 / 4095 / .01;
			s->deadtime = 660e-9f;
		} else if (inv->low_side && !strcmp(board, "duet")) {
			lsb = 3.3 / 4095 / .005;
			s->deadtime = 300e-9f;
		} else if (inv->low_side && !strcmp(board, "hv200")) {
			lsb = 3.44 / 4095 / (.01 / 3.);
			s->deadtime = 660e-9f;
		} else if (!inv->low_side && !strcmp(board, "60_mk3")) {
			lsb = 3.3 / 4095 / .01;
		} else {
			unknown(board);
		}
		// Host-only counterfactual for the board sensitivity study.
		// Keep the gain, ADC aperture and seed fixed while changing
		// the configured blanking interval on both drive and plant.
		if (getenv("BLANK_NS")) {
			s->deadtime = atof(getenv("BLANK_NS")) * 1e-9;
		}
	}
	if (!strcmp(j->method, "fft")) {
		s->algo = CLASSIC;
	} else if (!strcmp(j->method, "v2")) {
		s->algo = V2;
	} else if (!strcmp(j->method, "v3")) {
		s->algo = V3;
	} else if (!strcmp(j->method, "v4")) {
		s->algo = V4;
	} else if (!strcmp(j->method, "v4abc") || !strcmp(j->method, "v2abc")) {
		s->algo = !strcmp(j->method, "v4abc") ? V4 : V2;
		s->three = true;
	} else if (!strcmp(j->method, "v5")) {
		s->algo = V5;
	} else if (!strcmp(j->method, "v5both")) {
		s->algo = V5;
		s->both_zero = true;
#ifdef HFI_LAB_LOW_SIDE
		unknown("V7 current is unavailable with low-side shunts");
#endif
	} else if (!strcmp(j->method, "v4double") || !strcmp(j->method, "v4single")) {
		s->algo = V4;
		s->ambiguity =
				!strcmp(j->method, "v4double") ? FOC_AMB_MODE_D_DOUBLE_PULSE : FOC_AMB_MODE_D_SINGLE_PULSE;
	} else if (!strcmp(j->method, "new")) {
		s->algo = RESEARCH;
	} else if (!strcmp(j->method, "encoder")) {
		s->algo = REFERENCE;
	} else {
		unknown(j->method);
	}
	if (j->samples > 0) {
		s->samples = j->samples;
	}
	if (j->ambiguity) {
		s->ambiguity = j->ambiguity == 1 ? FOC_AMB_MODE_D_SINGLE_PULSE : FOC_AMB_MODE_D_DOUBLE_PULSE;
	}
	if (s->algo != REFERENCE && strncmp(j->profile, "warm_", 5) && strcmp(j->profile, "acquire")) {
		s->start_count = s->ambiguity == FOC_AMB_MODE_SIX_VECTOR ? MCCONF_FOC_HFI_START_SAMPLES : 32;
	}
	// Apply the stress perturbation below to the measured inductances.
	if (j->ld > 0 && j->lq > 0) {
		s->ld = j->ld;
		s->lq = j->lq;
	}
	if (!strcmp(j->env, "average") || !strcmp(j->env, "ideal")) {
		inv->average = !strcmp(j->env, "average");
		s->deadtime = 0;
		settings(j, s);
		return;
	}
	bool replay = record != NULL;
	bool stress = stress_supply(j);
	bool quiet = !strcmp(j->env, "battery5") || !strcmp(j->env, "battery10");
	bool analog = !strcmp(j->env, "adc5") || !strcmp(j->env, "adc10");
	bool cell = !strcmp(j->env, "cell5") || !strcmp(j->env, "cell10");
	if (!stress && !replay && !quiet && !analog && !cell && strcmp(j->env, "bench") && strcmp(j->env, "fine")) {
		unknown(j->env);
	}
	bool industrial = cfg->bus > 200;
	inv->substeps = !strcmp(j->env, "fine") ? 4 : 2;
	inv->dead = board ? s->deadtime : industrial ? 1.0e-6 : 300e-9;
	inv->diode = industrial ? 1.2 : .75;
	inv->ron = industrial ? .035 : .0018;
	if (traction_motor(m->model)) {
		// Scale the bridge for traction current. Assume at most 2 V
		// resistive drop per conducting switch at the stated peak.
		inv->ron = fmin(inv->ron, 2. / m->rated);
	}
	inv->adc_step = lsb;
	inv->noise = lsb * (stress ? 1.10 : .42);
	inv->filter = industrial ? 3e-6 : 1.2e-6;
	for (int i = 0; i < 3; i++) {
		inv->gain[i] = (stress ? .012 : .003) * random_signed(&seed);
		inv->offset[i] = (stress ? 2 : .4) * lsb * random_signed(&seed);
		inv->pedestal[i] = (stress ? 1.75 : .18) * lsb * random_signed(&seed);
	}
	// Noise at the shunt, in A RMS per phase. The effective-resolution
	// scenarios retain clipping and gain mismatch. The adc scenarios put
	// the noise ahead of each board's original 12-bit quantizer.
	if (quiet || analog || cell) {
		inv->noise = strchr(j->env, '5') ? .005 : .010;
		inv->continuous = !analog;
		memset(inv->offset, 0, sizeof(inv->offset));
		memset(inv->pedestal, 0, sizeof(inv->pedestal));
	}
	if (!strcmp(j->env, "supply") || !strcmp(j->env, "ringplus")) {
		// Synthetic switching supply aggressor. This is a stress case,
		// not a measurement of a particular bench supply.
		inv->supply = true;
		inv->tone = (2.0 + .46 * random_signed(&seed)) * s->f_zv;
		inv->tone_phase = M_PI * random_signed(&seed);
		if (j->board) {
			inv->tone_phase = M_PI * random_signed(&noise);
		}
		if (getenv("TONE")) {
			inv->tone = (2. + atof(getenv("TONE"))) * s->f_zv;
		}
		if (getenv("NO_TONE")) {
			inv->supply = false;
		}
	}
	if (replay || cell) {
		if (industrial) {
			unknown("ADC recordings are for low-voltage cases");
		}
		inv->replay = replay;
		inv->dead = xs60 ? s->deadtime : 360e-9;
		uint32_t start = j->board ? noise : seed;
		inv->sample[0] = start % RECORD_SAMPLES;
		inv->sample[1] = (inv->sample[0] + 7139 + start % 9111) % RECORD_SAMPLES;
		if (!xs60) {
			s->f_zv = record ? 2 * record->sample_hz : 30000;
			s->bus = inv->bus = record ? record->bus : 26.1;
		}
		inv->adc_step = 3.3 / 4095 / .01;
		if (replay && !stress) {
			inv->noise = 0;
			memset(inv->offset, 0, sizeof(inv->offset));
			memset(inv->pedestal, 0, sizeof(inv->pedestal));
		}
	}
	if (stress) {
		double scale = 1 + .15 * random_signed(&seed);
		s->ld *= scale * (1 + .02 * random_signed(&seed));
		s->lq *= scale * (1 + .02 * random_signed(&seed));
		inv->bus *= 1 + .15 * random_signed(&seed);
		inv->filter *= 1.4 + .65 * random_signed(&seed);
		inv->dead *= 1.2 + .6 * random_signed(&seed);
		m->r *= 1.17 + .23 * random_signed(&seed);
		if (m->model != LRK && m->model != TEN && m->model != LRK_AC && m->model != TEN_AC) {
			if (m->model == ANALYTIC) {
				m->pm *= 1 - .05 * random_signed(&seed);
			}
			m->damper += .018 * (1 + random_signed(&seed));
			m->tau = 3.5 / s->f_zv;
		}
	}
	// Unmeasured switching pickup. A deliberately demanding independent
	// disturbance, specified in equivalent shunt amps at a fresh edge.
	if (!strncmp(j->env, "ring", 4) || getenv("RING")) {
		inv->ring = getenv("RING") ? atof(getenv("RING")) : .05;
		inv->ring *= m->rated;
		inv->ring_omega = 2. * M_PI * (.9 + .45 * random_signed(&seed)) * 1.e6;
		inv->decay_time = (1.35 + .70 * random_signed(&seed)) * 1.e-6;
		for (int j = 0; j < 3; j++) {
			inv->ring_phase[j] = M_PI * random_signed(&seed);
		}
	}
	if (board && getenv("EXACT_BLANK")) {
		inv->dead = s->deadtime;
	}
	inv->sample_delay = getenv("SHIFT") ? atof(getenv("SHIFT")) * 1.e-6 : .37e-6;
	inv->slices = getenv("SLICES") ? atoi(getenv("SLICES")) : 8;
	if (getenv("SUB")) {
		inv->substeps = atoi(getenv("SUB"));
	}
	if (!industrial) {
		init_poles(inv, getenv("COSS") ? atof(getenv("COSS")) : 1.);
	}
	settings(j, s);
}
