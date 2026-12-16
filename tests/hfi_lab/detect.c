// Reproduce the inductance measurement on a free shaft. Use the real HFI
// injection and FFT functions, with a deterministic polling phase in place
// of the firmware's RTOS sleeps. No estimator under test sees the rotor.
#include "cases.h"
#include "mcconf_default.h"
#include <math.h>
#include <stdio.h>

typedef struct {
	double ld, lq, current, peak;
} estimate_t;

static bool sample(estimate_t *e, hfi_state_t *h) {
	float re, im, offset, current;
	h->fft_bin0_func((float *)h->buffer, &offset, &im);
	h->fft_bin0_func((float *)h->buffer_current, &current, &im);
	h->fft_bin2_func((float *)h->buffer, &re, &im);
	float amplitude = 2.f * hypotf(re, im);
	if (!(offset > amplitude) || !isfinite(offset) || !isfinite(current)) {
		return false;
	}
	e->ld += 0.9 / (offset + amplitude);
	e->lq += 0.9 / (offset - amplitude);
	e->current += current;
	return true;
}

static estimate_t measure(plant_t p, setup_t s, double duty, int n) {
	s.algo = CLASSIC;
	s.samples = 32;
	s.both_zero = false;
	s.ambiguity = FOC_AMB_MODE_SIX_VECTOR;
	s.start_count = MCCONF_FOC_HFI_START_SAMPLES;
	s.f_zv = s.detect_current > 0 ? 10000. : fmin(30000., s.f_zv);
	s.v_max = s.v_start = s.v_run = duty * s.bus / sqrt(3.);
	controller_t drive;
	configure(&drive, s, 0);
	if (s.detect_current > 0) {
		drive.motor.m_conf->foc_current_kp = .0005f;
		drive.motor.m_conf->foc_current_ki = 1.f;
	}
	unsigned top = drive.motor.p_svm_top;
	pwm_t command = {top / 2, top / 2, top / 2};
	estimate_t est = {0};
	double dt = 1. / s.f_zv;
	hfi_state_t *h = &drive.motor.m_hfi;
	double read = 0;
	int count = 0;
	while (count < n && p.time < .23) {
		for (int half = 0; half < 2; half++) {
			double abc[3];
			sample_adc(&p, half, abc);
			pwm_t next = interrupt_step(&drive, half, abc, p.inv.bus, 0, 0);
			switch_half(&p, command, top, half, dt);
			command = next;
		}
		if (!read && h->ready) {
			read = .001 * ceil(p.time * 1000) + .010;
		}
		if (read && p.time >= read) {
			if (!sample(&est, h)) {
				break;
			}
			count++;
			read += .010;
		}
	}
	if (count != n) {
		return (estimate_t){0};
	}
	est.ld /= n;
	est.lq /= n;
	est.current /= n;
	est.peak = p.max_current;
	return est;
}

measurement_t detect(const job_t *j, bool report) {
	return detect_at(j, 0., 0., report);
}

measurement_t detect_at(const job_t *j, double current, double resistance, bool report) {
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	if (current > 0.) {
		s.detect_current = current;
		s.r = resistance;
	}
	initialize(&p, j->angle * M_PI / 180., 0.);
	p.driven = false;
	p.friction = rc_motor(p.m.model) ? 4.7e-6 : .00015;
	double target = s.detect_current > 0 ? s.detect_current : .512578125 * s.max_current;
	double use = 0;
	for (double duty = .02; duty < .5; duty *= 1.5) {
		estimate_t e = measure(p, s, duty, 1);
		use = duty;
		if (e.current >= target) {
			break;
		}
	}
	estimate_t e = measure(p, s, use, 10);
	if (report) {
		printf("%s,%s,%d,%.6g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g\n", j->motor, j->env, j->seed,
				j->angle, use, e.current / s.max_current, e.peak / s.max_current, e.ld, e.lq, e.ld / p.m.ld,
				e.lq / p.m.lq, s.bus, s.max_current, s.f_zv);
	}
	return (measurement_t){e.ld, e.lq, s.bus, s.max_current, s.f_zv, p.m.model};
}
