// The trial plan contains only stimuli and random seeds. Re-run inductance
// measurement and free-shaft calibration on the same simulated assembly.
// All operating points are blind starts, including the stock comparison.
#include "cases.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef HFI_LAB_LOW_SIDE
#define SHUNTS "low"
#else
#define SHUNTS "phase"
#endif

static const char *profiles[] = {"hold", "step", "reverse", "crawl", "launch", "roll", "shaft", "immediate"};

// Quantize measurements at the boundary of the recorded lab protocol.
static double measured(double value) {
	char buf[32];
	snprintf(buf, sizeof(buf), "%.8g", value);
	return strtod(buf, NULL);
}

// Stock was tuned per motor on separate assemblies. Apply a frozen
// setting from the nearest training motor for each new geometry.
static bool stock_setting(job_t *j, measurement_t d) {
	// There is no independent stock tuning set for the added families. Run
	// stock V4 with the measured L and the same nominal carrier.
	model_t m = d.model;
	if (qs_motor(m) || hairpin_motor(m) || (m > QS90_LIGHT && m < LRK_AC) ||
			(m > SKATE_DELTA && m < BALDOR)) {
		strcpy(j->method, "v4");
		return true;
	}
	const char *motor = j->motor;
	if (!strcmp(motor, "wide") || !strcmp(motor, "short") || !strcmp(motor, "faded")) {
		motor = "skate";
	} else if (!strcmp(motor, "wide_dc") || !strcmp(motor, "short_dc")) {
		motor = "skate_dc";
	} else if (!strcmp(motor, "ten_ac")) {
		motor = "ten";
	}
	FILE *f = fopen(d.zv == 40000. ? "data/stock40.csv" : "data/stock.csv", "r");
	if (!f) {
		return false;
	}
	char line[256], shunt[16], name[32], init[16];
	double drive, scale, factor, cap, start;
	while (fgets(line, sizeof(line), f)) {
		int n = sscanf(line, "%15[^,],%31[^,],%15[^,],%31[^,],%lf,%lf,%lf,%lf,%lf,%lf,%d,%d,%d", shunt, name,
				init, j->method, &drive, &j->gain, &scale, &factor, &cap, &start, &j->scans, &j->ambiguity,
				&j->samples);
		if (n != 13 || strcmp(shunt, SHUNTS) || strcmp(name, motor) || strcmp(init, "cold")) {
			continue;
		}
		fclose(f);
		double unit = j->ld * d.rated * d.zv;
		double mid = .5 * (j->ld + j->lq);
		double gap = .5 * (j->lq - j->ld);
		if (factor != 1.) {
			gap = fmax(.012 * mid, fmin(.92 * mid, factor * gap));
		}
		j->ld = (mid - gap) * scale;
		j->lq = (mid + gap) * scale;
		j->startup = fmin(.45 * d.bus, start * unit);
		j->running = fmin(.36 * d.bus, drive * unit);
		j->maximum = cap * j->running;
		return true;
	}
	fclose(f);
	return false;
}

static void trial(job_t job, int index, double angle, double amps, double erpm, int code) {
	job.seed = job.board + 10 + index;
	strcpy(job.profile, profiles[index]);
	job.angle = angle;
	job.amps = amps;
	job.erpm = erpm;
	// Count all eight planned trajectories even on refusal to commission.
	trial_t t = code ? (trial_t){.rms = 180., .ready_ms = -1.} : evaluate(&job);
	bool pass = !code && !t.aborted && t.rms <= 15. && t.peak <= 1.2;
	printf("%s,%s,%s,%s,%s,%d,%d,%d,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%d,%d\n", SHUNTS, job.motor, job.env,
			job.method, job.profile, job.seed, code, job.cal.mode, job.cal.a, job.cal.b, t.ready_ms, t.rms,
			t.peak, t.ripple, t.watts, t.aborted, pass);
}

static void margin_trial(job_t j, unsigned i, int code) {
	static const double loads[] = {.25, .5, .8, .9, 1., 1., 1., 1.};
	static const char *tasks[] = {"hold", "hold", "hold", "hold", "hold", "step", "reverse", "immediate"};
	j.amps = copysign(loads[i], j.amps);
	j.erpm = i == 6 ? copysign(445., j.amps) : 0.;
	j.seed = j.board + 10 + i;
	strcpy(j.profile, tasks[i]);
	trial_t t = code ? (trial_t){.ready_ms = -1.} : evaluate(&j);
	bool ok = !code && !t.aborted && t.rms <= 15. && t.peak <= 1.2 && !t.wrong && !t.early && !t.clipped;
	printf("%s,%s,%s,%s,%d,%.9g,%.6g,%.6g,%d,%d,%d,%.8g,%.8g,%.9g,%.9g,"
		   "%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%d,%d,%d,%d\n",
			SHUNTS, j.motor, j.env, j.profile, j.seed, j.freq, j.angle, j.amps, code, j.cal.mode,
			j.cal.invert, j.cal.a, j.cal.b, j.ld, j.lq, t.ready_ms, t.rms, t.max_error, t.peak,
			t.ripple, t.watts, t.copper, t.iq, t.iq_error, t.torque, t.request, t.reference,
			t.aborted, t.outside, t.early, t.clipped, ok);
}

int campaign(bool margin) {
	if (margin) {
		puts("shunts,motor,env,profile,seed,rate_factor,angle,load,cal_error,mode,invert,a,b,ld,lq,"
			 "ready_ms,rms_deg,peak_deg,peak_pu,ripple_pu,loss_w,copper_w,iq,iq_error,torque,request,reference,"
			 "aborted,outside,early,clipped,pass");
	} else {
		puts("shunts,motor,env,method,profile,seed,cal_error,mode,a,b,ready_ms,rms_deg,peak_pu,ripple_pu,loss_w,"
		 "aborted,pass");
	}
	int count = 0;
	for (;;) {
		job_t j = {.method = "new", .profile = "hold", .volts = 1., .gain = .3, .samples = 16};
		double angle;
		int n = scanf("%31s %31s %d %lf %lf %lf", j.motor, j.env, &j.board, &j.freq, &j.angle, &angle);
		if (n == EOF) {
			return count && feof(stdin) ? 0 : 2;
		}
		if (n != 6 || j.board < 0 || j.board > 1000000000 || !(j.freq > 0 && j.freq <= 2) ||
				!isfinite(j.angle) || !isfinite(angle)) {
			return 2;
		}
		// Compare an independent weaker-magnet field solution with both a
		// fresh calibration and the original, unchanged skateboard settings.
		bool drift = !strcmp(j.motor, "drift");
		if (drift) {
			strcpy(j.motor, "skate");
		}
		j.seed = j.board + 1;
		measurement_t d = detect(&j, false);
		j.ld = measured(d.ld);
		j.lq = measured(d.lq);
		if (!(j.ld > 0 && j.ld <= j.lq && j.lq < 1.)) {
			return 2;
		}
		job_t stock = j;
		if (!margin && !stock_setting(&stock, d)) {
			fprintf(stderr, "No stock setting for %s\n", j.motor);
			return 2;
		}
		j.seed++;
		j.angle = angle;
		int code = commission(&j, false, false);
		if (drift) {
			strcpy(j.motor, "drift");
			strcpy(stock.motor, "drift");
		}
		j.cal.a = measured(j.cal.a);
		j.cal.b = measured(j.cal.b);
		for (unsigned i = 0; i < sizeof(profiles) / sizeof(profiles[0]); i++) {
			double amps, erpm;
			if (scanf("%lf %lf %lf", &angle, &amps, &erpm) != 3 || !isfinite(angle) || !isfinite(amps) ||
					!isfinite(erpm)) {
				return 2;
			}
			if (margin) {
				if (!i) {
					j.amps = amps;
				}
				j.angle = angle;
				margin_trial(j, i, code);
			} else {
				trial(j, i, angle, amps, erpm, code);
				trial(stock, i, angle, amps, erpm, 0);
			}
		}
		fflush(stdout);
		count++;
	}
}
