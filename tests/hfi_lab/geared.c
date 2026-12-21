// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise the real acquisition state machine one timer extremum at a time.
#include "hfi_saturation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static hfi_settings_t cfg = {
	.dt = 1.f / 15000, .current = 31, .ld = 9.885e-6f, .lq = 10.255e-6f,
	.flux = .003585f, .resistance = .03852f, .deadtime = 360e-9f
};

static void sample(hfi_sat_t *s, int k, float abc[3], float duty[3], float bus) {
	hfi_sat_adc(s, &cfg, k & 1, abc, duty, bus);
	if (!(k & 1)) {
		hfi_vec_t up, down;
		hfi_sat_sample(s, &cfg);
		hfi_sat_pulse(s, &cfg, 12.f, &up, &down);
	}
}

// One pilot and four directional sweeps. The first pair was logged on
// the original grid, the next pair in a separate run offset by 45 deg.
// They share neither the pilot nor the instantaneous switching noise.
// This tests reduction of measured samples, not closed-loop performance.
static void replay(int index) {
	hfi_sat_t s;
	hfi_sat_init(&s, (hfi_cal_t){0});
	// This recording used the fixed commissioning order. Only the
	// synthesized currents below can follow a changed pulse order.
	s.probing = true;
	for (int k = 0; k <= 801; k++) {
		float abc[3] = {0}, bus = 24.f, duty[3] = {.5f, .5f, .5f};
		if (k < 801) {
			int run, tick;
			int n = scanf("%d%d%f%f%f%f%f%f%f", &run, &tick, abc, abc + 1, abc + 2,
					&bus, duty, duty + 1, duty + 2);
			assert(n == 9 && run == index && tick == k);
			for (int i = 0; i < 3; i++) {
				duty[i] /= 5600.f;
			}
		}
		// The final V7 dispatches resolve() on an already-complete V0.
		assert(s.status == HFI_ACQUIRING);
		sample(&s, k, abc, duty, bus);
		if (k == 24) {
			// The pilot measured a 61.2% excursion. A new scan would
			// scale it down to 35%. Continue feeding the recorded duties.
			assert(fabsf(s.sweep.scale - .35f / .612f) < .002f);
		}
	}
	double deg = s.angle * 180. / M_PI;
	assert(s.status == HFI_TRACKING && fabs(deg + 126.3) < 1. && s.snr >= 6.f && s.saliency > .2f);
	printf("Geared MK3 replay %d: %.2f deg, SNR %.2f after four sweeps\n", index, deg, (double)s.snr);
}

// Supply signed current peaks directly. The idealized odd response has
// a large axis even with zero PM curvature. The even part contains the
// reciprocal pole pair, a direction-dependent tail and a fourth harmonic
// outside the fit. A common-mode counterfeit also appears in the sum of
// the shunts. No simulated rotor state is passed to the estimator.
enum trial { WEAK, LINE_ONLY, REVERSED, DISAGREE, JUMP, SHUNT };

static void synthetic(enum trial test) {
	hfi_sat_t s;
	hfi_sat_init(&s, (hfi_cal_t){.invert = test == REVERSED});
	int k;
	for (k = 0; k < 26 + 8 * 194 && s.status == HFI_ACQUIRING; k++) {
		float abc[3] = {0}, duty[3] = {.5f, .5f, .5f};
		int block = k < 26 ? -1 : (k - 26) / 194;
		int h = (block < 0 ? k : (k - 26) % 194);
		if (h < (block < 0 ? 24 : 192) && h % 3 == 2) {
			double theta = -.89 + (test == JUMP && block >= 2 ? .35 : 0);
			double phi = atan2(s.pending.axis.y, s.pending.axis.x);
			double sign = h % 6 == 2 ? 1 : -1;
			double p = test == LINE_ONLY ? 0 : test == DISAGREE ? .042 : .026;
			if (test == REVERSED || (test == DISAGREE && block > 0)) {
				p = -p;
			}
			for (int i = 0; i < 3; i++) {
				double a = i * 2 * M_PI / 3;
				double odd = 17 * cos(phi - a) + 3 * cos(2 * theta - phi - a);
				double even = p * (2 * cos(theta - a) + cos(2 * phi - theta - a)) +
						.18 * cos(phi - a) + .14 * cos(4 * phi - a);
				double common = test == SHUNT ? .06 * cos(2 * phi + theta) : 0;
				abc[i] = block < 0 ? (float)(sign * 16 * cos(phi - a)) :
						(float)(sign * odd + even + common);
			}
		}
		sample(&s, k, abc, duty, 24.f);
	}
	assert(fabsf(s.sweep.scale - .38f * cfg.current / 16.f) < .001f);
	if (test == WEAK || test == REVERSED) {
		assert(s.status == HFI_TRACKING && k == 26 + 4 * 194);
		assert(s.snr >= 6.f && fabsf(s.angle + .89f) < .01f);
	} else {
		int sweeps = test == LINE_ONLY ? 8 : test == DISAGREE ? 2 : test == JUMP ? 3 : 1;
		assert(s.status == HFI_INCONCLUSIVE && k == 26 + sweeps * 194);
	}
}

int main(void) {
	hfi_sat_defaults(&cfg, 24.f, (hfi_cal_t){0});
	replay(1);
	replay(2);
	for (int t = WEAK; t <= SHUNT; t++) {
		synthetic(t);
	}
	puts("Pilot, pole transport and refusal checks passed");
	return 0;
}
