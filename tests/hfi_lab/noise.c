// AC noise and single-sample differences on actual three-shunt V0 records.
// Each block is an independent capture. Never difference across a boundary.
#include "recordings.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

// Mean square at one positive, non-Nyquist frequency over n samples.
// Use an integral number of cycles so a constant offset cancels.
static double power(const double *x, int n, double cycles) {
	double phase = 2. * M_PI * cycles / n;
	double c = cos(phase), s = sin(phase);
	double re = 0., im = 0., a = 1., b = 0.;
	for (int i = 0; i < n; i++) {
		re += x[i] * a;
		im += x[i] * b;
		double next = a * c - b * s;
		b = b * c + a * s;
		a = next;
	}
	return 2. * (re * re + im * im) / (n * n);
}

static void audit(const recording_t *r) {
	FILE *f = fopen(r->path, "rb");
	if (!f) {
		perror(r->path);
		exit(2);
	}
	const char *label[] = {"a", "b", "c", "common", "alpha", "beta"};
	double sum[6] = {0}, square[6] = {0}, step[6] = {0};
	double tone5[6] = {0}, tone3[6] = {0}, band[6] = {0};
	double df = (double)r->sample_hz / BLOCK_SAMPLES;
	for (int block = 0; block < BLOCKS; block++) {
		double channel[6][BLOCK_SAMPLES];
		for (int k = 0; k < BLOCK_SAMPLES; k++) {
			int8_t adc[3];
			if (fread(adc, 1, 3, f) != 3) {
				exit(2);
			}
			double a = adc[0], b = adc[1], c = adc[2], common = (a + b + c) / 3;
			double x[] = {a, b, c, common, a - common, (b - c) / sqrt(3.)};
			for (int j = 0; j < 6; j++) {
				sum[j] += x[j];
				square[j] += x[j] * x[j];
				channel[j][k] = x[j];
				if (k) {
					double d = x[j] - channel[j][k - 1];
					step[j] += d * d;
				}
			}
		}
		for (int j = 0; j < 6; j++) {
			// 15 kHz has 3 samples per 5 kHz cycle. At 11.5 kHz, 23
			// samples cover 10 cycles at 5 kHz and 6 at 3 kHz.
			int n5 = r->sample_hz == 15000 ? 999 : 989;
			int n3 = r->sample_hz == 15000 ? 1000 : 989;
			tone5[j] += power(channel[j], n5, 5000. * n5 / r->sample_hz);
			tone3[j] += power(channel[j], n3, 3000. * n3 / r->sample_hz);
			// Integrate the block periodogram to a common digital cutoff.
			// Exclude DC and weight the last bin by its overlap.
			for (int k = 1; k - .5 < 5500. / df; k++) {
				band[j] += fmin(1., 5500. / df - k + .5) * power(channel[j], BLOCK_SAMPLES, k);
			}
		}
	}
	if (fgetc(f) != EOF) {
		exit(2);
	}
	fclose(f);
	const double lsb = 3300. / (4095 * .01);
	for (int j = 0; j < 6; j++) {
		double mean = sum[j] / RECORD_SAMPLES;
		printf("%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f\n", r->label, label[j],
				lsb * sqrt(square[j] / RECORD_SAMPLES - mean * mean), lsb * sqrt(tone5[j] / BLOCKS),
				lsb * sqrt(tone3[j] / BLOCKS), lsb * sqrt(step[j] / (RECORD_SAMPLES - BLOCKS)),
				lsb * sqrt(band[j] / BLOCKS));
	}
}

int main(void) {
	puts("source,channel,ac_rms_mA,tone_5khz_rms_mA,tone_3khz_rms_mA,step_rms_mA,band_5500hz_rms_mA");
	for (int i = 0; i < RECORDINGS; i++) {
		audit(&recordings[i]);
	}
	return 0;
}
