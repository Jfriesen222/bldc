// SPDX-License-Identifier: GPL-3.0-or-later
// Single-motor MK3 lab adapter. The standalone estimator has no board state.
#ifndef HFI_LAB_H_
#define HFI_LAB_H_

#include "foc_math.h"

// The MK3's 4.5 A sum check corresponds to about 56 ADC counts.
// Keep it unchanged here. On simulated higher-range shunts allow for
// gain mismatch, common-mode pickup and quantization in the same units.
static inline float hfi_lab_sum_limit(float amps_per_count) {
	float allowance = 48.f * amps_per_count;
	return allowance > 4.5f ? allowance : 4.5f;
}

typedef void (*hfi_reply_t)(unsigned char *data, unsigned int len);

// Only a true return reserves a job on the blocking thread.
bool hfi_lab_request(const uint8_t *data, unsigned len, hfi_reply_t reply, bool busy);
void hfi_lab_alive(hfi_reply_t reply);
bool hfi_lab_allow(uint8_t id);
bool hfi_lab_config_ok(const mc_configuration *c);
void hfi_lab_execute(hfi_reply_t reply);

// ADC interrupt and its private entry points into mcpwm_foc.
extern volatile bool hfi_lab_active;
void hfi_lab_adc(bool v7, const float *sample);
motor_all_state_t *mcpwm_foc_hfi_idle(void);
void mcpwm_foc_hfi_switch(bool run);
void mcpwm_foc_hfi_pi(void);
void mcpwm_foc_hfi_duty(uint32_t a, uint32_t b, uint32_t c);

#endif
