// SPDX-License-Identifier: GPL-3.0-or-later
// Bridge between the saturation estimator and normal FOC in V0 mode.
#ifndef HFI_FOC_H_
#define HFI_FOC_H_

#include "foc_math.h"
#include "hfi_saturation.h"

// Only an immediate PWM restart can need extra undriven samples.
#define HFI_COAST_TIME (2.f * HFI_SAT_SPEED_TAU)

typedef struct {
	hfi_sat_t sat;
	hfi_settings_t cfg;
	union {
		hfi_vec_t next; // V7 preload while injecting
		hfi_vec_t lag;  // Filtered terminal voltages while coasting
	};
	float coast_time;
	// At each trigger the observed half is the one written at the
	// previous trigger of the SAME kind, due to timer preload.
	float duty[2][3];
	float inv_top, ceiling, crossover;
	bool injecting, observer, locked;
	unsigned prime;
} hfi_foc_t;

void hfi_foc_reset(hfi_foc_t *h);
void hfi_foc_stop(hfi_foc_t *h, motor_all_state_t *m);
void hfi_foc_coast(hfi_foc_t *h, const motor_all_state_t *m);
bool hfi_foc_sample(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, float deadtime);
void hfi_foc_limits(hfi_foc_t *h, motor_state_t *st, float *id, float *iq);
bool hfi_foc_voltage(hfi_foc_t *h, motor_all_state_t *m, bool v7, uint32_t duty[3]);
bool hfi_foc_seven(hfi_foc_t *h, const float abc[3], float bus, const uint32_t duty[3]);

#endif
