// Read the idle ADC codes only. Report AC RMS after removing one mean
// per channel. Adjacent blocks are independent recording requests.
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

static void audit(const char *name, const char *path) {
	FILE *f = fopen(path, "rb");
	if (!f) {
		exit(2);
	}
	const char *label[] = {"a", "b", "c", "common", "alpha", "beta"};
	double sum[6] = {0}, square[6] = {0}, tones[6] = {0};
	for (int block = 0; block < 24; block++) {
		double re[6] = {0}, im[6] = {0};
		for (int k = 0; k < 1000; k++) {
			int8_t adc[3];
			if (fread(adc, 1, 3, f) != 3) {
				exit(2);
			}
			double a = adc[0], b = adc[1], c = adc[2], common = (a + b + c) / 3;
			double x[] = {a, b, c, common, a - common, (b - c) / sqrt(3.)};
			// Project 999 readings to keep an integral number of 5 kHz cycles.
			for (int j = 0; j < 6; j++) {
				sum[j] += x[j];
				square[j] += x[j] * x[j];
				if (k < 999) {
					re[j] += x[j] * cos(2 * M_PI * k / 3);
					im[j] += x[j] * sin(2 * M_PI * k / 3);
				}
			}
		}
		for (int j = 0; j < 6; j++) {
			tones[j] += re[j] * re[j] + im[j] * im[j];
		}
	}
	if (fgetc(f) != EOF) {
		exit(2);
	}
	fclose(f);
	const double step = 3300. / (4095 * .01);
	for (int j = 0; j < 6; j++) {
		double mean = sum[j] / 24000;
		printf("%s,%s,%.4f,%.4f\n", name, label[j], step * sqrt(square[j] / 24000 - mean * mean),
				step * sqrt(2 * tones[j] / 24) / 999);
	}
}

int main(void) {
	puts("source,channel,ac_rms_mA,tone_5khz_rms_mA");
	audit("wall_open", "data/mk3.bin");
	audit("battery_6374", "data/battery.bin");
	audit("laptop_unplugged", "data/laptop.bin");
	return 0;
}
