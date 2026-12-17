// SPDX-License-Identifier: GPL-3.0-or-later
// Oversampled electrical and force proxies. The controller never reads
// these channels. Mechanical resonances and sound pressure are unknown.
#include "cases.h"
#include <assert.h>
#include <complex.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef OVERSAMPLE
#define OVERSAMPLE 16
#endif
enum { TICKS = 8192, N = OVERSAMPLE * TICKS, CHANNELS = 4 };
_Static_assert((N & (N - 1)) == 0, "Radix-2 FFT");
static struct {
	double step, left, inv_flux;
	int count;
	double samples[CHANNELS][N];
} record;

// Integrate the quadratic through start, midpoint and end. A sample
// can straddle several switch edges. Taking only its center aliases
// carrier harmonics into otherwise quiet parts of the torque spectrum.
// Over [x-h,x+h] the first two centered moments are 0 and h*h/3.
static double average(double a, double b, double c, double x, double variance, bool squared) {
	double u = .5 * (c - a), v = .5 * (c + a) - b;
	double mean = b + x * u + v * (x * x + variance);
	if (!squared) return mean;
	double slope = u + 2. * v * x;
	return mean * mean + variance * (slope * slope + .8 * v * v * variance);
}

static void capture(double dt, const field_t *a, const field_t *b, const field_t *c) {
	for (double start = 0.; start < dt && record.count < N;) {
		double length = fmin(dt - start, record.left);
		double x = (2. * start + length) / dt - 1.;
		double r = length / dt;
		double variance = r * r / 3.;
		double w = length / record.step;
		int n = record.count;
		record.samples[0][n] += w * average(a->id, b->id, c->id, x, variance, false);
		record.samples[1][n] += w * average(a->iq, b->iq, c->iq, x, variance, false);
		record.samples[2][n] += w * average(a->torque, b->torque, c->torque, x, variance, false);
		double d2 = average(a->pd, b->pd, c->pd, x, variance, true);
		double q2 = average(a->pq, b->pq, c->pq, x, variance, true);
		record.samples[3][n] += w * (d2 + q2) * record.inv_flux * record.inv_flux;
		start += length;
		record.left -= length;
		if (record.left <= 1e-9 * record.step) {
			record.left = record.step;
			record.count++;
		}
	}
}

double tones_begin(plant_t *p, double dt) {
	record.count = 0;
	record.inv_flux = 1. / p->m.pm;
	record.step = dt * TICKS / N;
	record.left = record.step;
	memset(record.samples, 0, sizeof(record.samples));
	p->wave.capture = capture;
	return (TICKS + 2.) * dt;
}

static double complex fft[N];

// The repetitive signal gets a periodic Hann window and RMS scaling.
// The complete scan gets no taper. Remove the initial static field,
// zero-pad the rest and refer its integrated energy to 10 ms.
static void power(const double *samples, double *out, bool add, bool scan) {
	for (unsigned i = 0, j = 0; i < N; i++) {
		if (scan) {
			fft[j] = i < (unsigned)record.count ? samples[i] - samples[0] : 0.;
		} else {
			fft[j] = samples[i] * (.5 - .5 * cos(2 * M_PI * i / N));
		}
		unsigned mask = N / 2;
		while (mask && (j & mask)) {
			j ^= mask;
			mask >>= 1;
		}
		j |= mask;
	}
	for (int half = 1; half < N; half *= 2) {
		double complex z = cexp(-I * M_PI / half);
		for (int k = 0; k < N; k += 2 * half) {
			double complex w = 1.;
			for (int i = k; i < k + half; i++) {
				double complex a = fft[i], b = w * fft[i + half];
				fft[i] = a + b;
				fft[i + half] = a - b;
				w *= z;
			}
		}
	}
	double factor = scan ? 2. * record.step / (N * .010) : 2. / (.375 * N * N);
	for (int k = 1; k < N / 2; k++) {
		double p = creal(fft[k] * conj(fft[k])) * factor;
		out[k] = add ? out[k] + p : p;
	}
}

typedef struct {
	double bass, band, upper, carrier;
	double line, hz, width;
} spectrum_t;

// A fixed bandwidth avoids rewarding a change in FFT resolution. A
// short scan spreads even a pure tone over hundreds of Hz.
static spectrum_t measure(const double *p, double df, bool scan) {
	spectrum_t s = {0};
	int first = (int)ceil(500 / df);
	int end = (int)ceil(16000 / df);
	int span = (int)fmax(1, round((scan ? 250. : 25.) / df));
	double line = 0., squared = 0.;
	for (int k = 1; k < N / 2; k++) {
		double hz = k * df;
		if (k < first) {
			if (hz >= 20.) s.bass += p[k];
		} else if (k < end) {
			s.band += p[k];
			squared += p[k] * p[k];
			line += p[k];
			if (k - span >= first) line -= p[k - span];
			if (line > s.line && k + 1 >= first + span) {
				s.line = line;
				s.hz = (k - .5 * (span - 1)) * df;
			}
		} else if (hz < 19000.) {
			s.upper += p[k];
		} else if (hz < 23000.) {
			s.carrier += p[k];
		}
	}
	// Width of a flat spectrum with the same power and squared power.
	s.width = squared > 0 ? df * s.band * s.band / squared : 0;
	return s;
}

// Apply the shape of the IEC 61672 A response to powers. The reference
// is a 1 kHz signal of the same electrical quantity, never 20 micropascals.
static double a_response(double hz) {
	double x = hz * hz;
	return x / (x + 20.6 * 20.6) * (12194. * 12194. / (x + 12194. * 12194.))
			* x / sqrt((x + 107.7 * 107.7) * (x + 737.9 * 737.9));
}

typedef struct {
	double total, line, erb, frequency;
} weighted_t;

// Keep the existing 500 Hz lower cutoff to separate injection from drive
// and mechanical harmonics. Include energy moved above 16 kHz. The two
// maxima distinguish a narrow whistle from a broad but concentrated band.
static weighted_t weighted(const double *p, double df, bool scan) {
	weighted_t out = {0};
	double norm = 1. / a_response(1000.);
	double narrow = 0., broad = 0.;
	int start = (int)ceil(500. / df);
	int left = start;
	int span = (int)fmax(1., round((scan ? 250. : 25.) / df));
	// 24.7 * (1 + 4.37 * f_kHz) is the Glasberg-Moore equivalent
	// rectangular bandwidth. Use the midpoint of the current interval.
	for (int k = start; k < N / 2 && k * df < 20000.; k++) {
		double a = norm * a_response(k * df);
		double power = p[k] * a * a;
		out.total += power;
		narrow += power;
		if (k - start >= span) {
			double b = norm * a_response((k - span) * df);
			narrow -= p[k - span] * b * b;
		}
		if (narrow > out.line && k - start + 1 >= span) {
			out.line = narrow;
			out.frequency = df * (k - .5 * (span - 1));
		}
		broad += power;
		while ((k - left + 1) * df > 24.7 * (1. + .00437 * .5 * (k + left) * df) && left < k) {
			double b = norm * a_response(left * df);
			broad -= p[left++] * b * b;
		}
		out.erb = fmax(out.erb, broad);
	}
	return out;
}

static double spec[3][N / 2];

void tones_check(void) {
	// A sample crossing an edge. First a unit ramp, then a flat
	// segment. The average squared flux of the ramp is 1/3.
	plant_t plant = {.m.pm = 1.};
	tones_begin(&plant, OVERSAMPLE);
	field_t initial = {0}, b = {.id = .5, .pd = .5}, c = {.id = 1., .pd = 1.};
	capture(.25, &initial, &b, &c);
	capture(.75, &c, &c, &c);
	assert(record.count == 1 && fabs(record.samples[0][0] - .875) < 1e-12);
	assert(fabs(record.samples[3][0] - 5. / 6.) < 1e-12);
	assert(fabs(average(1., 0., 1., 0., 1. / 3., true) - .2) < 1e-12);

	// A unit RMS line exactly on an FFT bin. The second channel tests
	// addition in power, independent of the relative phase.
	double *x = record.samples[0], *p = spec[0];
	record.step = 1. / (40000 * OVERSAMPLE);
	double df = 1. / (N * record.step);
	int k = (int)round(10000 / df);
	for (int i = 0; i < N; i++) x[i] = sqrt(2.) * sin(2. * M_PI * k * i / N);
	power(x, p, false, false);
	spectrum_t a = measure(p, df, false);
	assert(fabs(a.band - 1.) < 1e-9 && fabs(a.line - 1.) < 1e-9 && fabs(a.hz - 10000) < 12.5);
	weighted_t high = weighted(p, df, false);
	assert(fabs(10. * log10(high.total) + 2.49) < .02);
	assert(fabs(high.total - high.line) < 1e-9 && fabs(high.total - high.erb) < 1e-9);
	assert(fabs(high.frequency - 10000.) < 12.5);
	power(x, p, true, false);
	assert(fabs(measure(p, df, false).band - 2.) < 1e-9);
	// A 10 ms burst at the same RMS should have unit energy
	// when referred to the same 10 ms measurement time.
	record.count = 400 * OVERSAMPLE;
	power(x, p, false, true);
	double sum = 0.;
	for (int i = 1; i < N / 2; i++) sum += p[i];
	assert(fabs(sum - 1.) < 1e-9 && measure(p, df, true).line > .9);
	for (int i = 0; i < N; i++) x[i] = cos(2. * M_PI * 2 * k * i / N);
	power(x, p, false, false);
	a = measure(p, df, false);
	assert(a.band < 1e-12 && fabs(a.carrier - .5) < 1e-9);
	// Two equally strong lines 100 Hz apart are inside one auditory
	// band near 4 kHz but resolved by the 25 Hz sliding interval.
	memset(p, 0, sizeof(spec[0]));
	p[(int)round(4000. / df)] = p[(int)round(4100. / df)] = 1.;
	weighted_t pair = weighted(p, df, false);
	assert(fabs(pair.total - pair.erb) < 1e-9 && pair.line < .51 * pair.total);
	assert(fabs(20. * log10(a_response(100.) / a_response(1000.)) + 19.14) < .02);
	puts("Tone, burst energy, weighting and out-of-band checks passed");
}

void tones_report(const job_t *j, double rms, bool failed, double ready, double peak) {
	bool scan = !strcmp(j->profile, "identify");
	failed |= !record.count || (!scan && record.count != N) || (scan && record.count == N);
	printf("%s,%s,%s,%d,%d,%.4f,%.1f,%.1f,%.6g,%d", j->motor, j->method, j->env, j->seed, j->cal.mode,
			j->amps, j->erpm, 1. / (record.step * N / TICKS), rms, failed);
	if (failed) {
		for (int i = 0; i < 21; i++) printf(",nan");
	} else {
		double df = 1. / (record.step * N);
		spectrum_t out[3];
		for (int i = 0; i < 3; i++) {
			power(record.samples[i ? i + 1 : 0], spec[i], false, scan);
			if (!i) power(record.samples[1], spec[i], true, scan);
			spectrum_t a = measure(spec[i], df, scan);
			out[i] = a;
			printf(",%.7g,%.7g,%.3f,%.7g,%.7g", sqrt(a.band), sqrt(a.line), a.hz, sqrt(a.upper), sqrt(a.carrier));
		}
		for (int i = 0; i < 3; i++) printf(",%.7g,%.7g", sqrt(out[i].bass), out[i].width);
		if (getenv("TONE_RAW")) {
			for (int i = 0; i < record.count; i++) {
				fprintf(stderr, "%.10g,%.10g,%.10g,%.10g,%.10g\n", (i + .5) * record.step,
						record.samples[0][i], record.samples[1][i], record.samples[2][i], record.samples[3][i]);
			}
		} else if (getenv("TONE_BINS")) {
			for (int k = 1; k < N / 2 && k * df <= 24000.; k++) {
				fprintf(stderr, "%.7f,%.10g,%.10g,%.10g\n", k * df, spec[0][k], spec[1][k], spec[2][k]);
			}
		}
	}
	printf(",%.7g,%.7g,%d", ready * 1000, peak, scan);
	for (int i = 0; i < 3; i++) {
		if (failed) {
			printf(",nan,nan,nan,nan");
		} else {
			weighted_t a = weighted(spec[i], 1. / (record.step * N), scan);
			printf(",%.7g,%.7g,%.7g,%.3f", sqrt(a.total), sqrt(a.line), sqrt(a.erb), a.frequency);
		}
	}
	putchar('\n');
	fflush(stdout);
}
