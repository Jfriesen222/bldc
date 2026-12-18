// SPDX-License-Identifier: GPL-3.0-or-later
// Bridge between the saturation estimator and normal FOC in V0 mode.
#ifndef HFI_FOC_H_
#define HFI_FOC_H_

#include "foc_math.h"
#include "hfi_saturation.h"

// The HFI current loop and handover use the saturated flux observer.
#if defined(HFI_SAT_FOC) && !defined(FOC_FLUX_OBSERVER)
#error "HFI_SAT_FOC requires FOC_FLUX_OBSERVER"
#endif

// Only an immediate PWM restart can need extra undriven samples.
#define HFI_COAST_TIME .005f

// Electrical rad/s above which HFI always hands over to the observer.
// The margin lets the tracker lead the filtered speed on acceleration.
#define HFI_FOC_HANDOVER_LIMIT (HFI_SAT_MAX_SPEED - 25.f)
#define HFI_FOC_PRIME 4
#define HFI_FOC_STAGGER 3 // PWM periods between the scans of two motors

#if defined(HW_HAS_DUAL_MOTORS) && !defined(HW_HAS_PHASE_SHUNTS)
#define HFI_FOC_SPLIT
#endif

#ifdef HW_HAS_DUAL_MOTORS
// Above about 30 kHz (timer top below 5500 at 168 MHz) the two motors
// cannot both run HFI in every interrupt. Each motor then runs the
// estimator on alternate V0 interrupts, which gives 10 kHz samples at
// 40 kHz. The flux observer above the handover speed keeps the full rate.
static inline bool hfi_foc_is_subrate(const motor_all_state_t *m) {
	return m->p_svm_top < HFI_SUBRATE_TOP_LIM;
}
#else
static inline bool hfi_foc_is_subrate(const motor_all_state_t *m) {
	(void)m;
	return false;
}
#endif

// At 24–30 kHz a dual low-side board can still sample HFI on every
// V0. One PI update per pair cancels the carrier in the feedback current.
static inline bool hfi_foc_pair_pi(const motor_all_state_t *m) {
#if defined(HW_HAS_DUAL_MOTORS) && !defined(HW_HAS_PHASE_SHUNTS)
	return !hfi_foc_is_subrate(m) && m->p_svm_top <= 7000u;
#else
	(void)m;
	return false;
#endif
}

typedef struct {
	// Keep the adapter state at short offsets for Thumb loads and stores.
	bool injecting, observer, locked, scanned, transfer;
	uint8_t prime;
	bool emf_valid, split_pending;
	uint8_t stagger;
	bool flux_obs, temp_comp, holdoff;
	hfi_settings_t cfg;
	union {
		hfi_vec_t next; // V7 preload while injecting
		uint16_t follow[3]; // Second compare of a split pulse
		hfi_vec_t lag;  // Filtered terminal voltages while coasting
	};
	float vq_half, emf_carry, emf_speed, emf_diff;
	float coast_time, coast_turn;
	union {
		// Injection uses the PWM preload from the preceding trigger of the
		// same kind. With the bridge off, keep the last terminal samples.
		float duty[2][3];
		hfi_vec_t terminal[3];
	};
	float inv_top, sample_ceiling, ceiling_s3, crossover;
	float voltage_normalize, reserve_base, r_inv_pm, mod_mag;
	float emf_decay, emf_k2, emf_gain_k, inv_cur4, emf_dead_scale, lq_inv_pm;
	float lq_fs, r_lq_fs, emf_last_iq, emf_gain, emf_scale;
	float q_kp_extra, q_ki_max, q_inv_bw, q_inv_load;
	hfi_sat_t sat;
} hfi_foc_t;

// Bidirectional calibration needs room under both signed phase limits.
float hfi_foc_current_limit(const volatile mc_configuration *c);
// Motor type, sampling, switching frequency and detected motor
// parameters that the estimator and its current loop are qualified for.
bool hfi_foc_supported(const volatile mc_configuration *c, float rate);
// A stored profile whose reference current resolves on the shunts
// (amps per ADC count) and fits within the absolute phase limit.
bool hfi_foc_has_profile(const volatile mc_configuration *c, float amps_per_count);
// Refuse the sensor mode when it is written, not when the motor fails to start.
bool hfi_foc_config_ok(const volatile mc_configuration *c, float amps_per_count);

// After foc_precalc_values. False means the running carrier must stop.
bool hfi_foc_reconfigure(hfi_foc_t *h, const motor_all_state_t *m);
void hfi_foc_reset(hfi_foc_t *h);
void hfi_foc_stop(hfi_foc_t *h, motor_all_state_t *m);
bool hfi_foc_catch_rotor(const hfi_foc_t *h, motor_all_state_t *m);
void hfi_foc_coast(hfi_foc_t *h, const motor_all_state_t *m);
bool hfi_foc_reenter(hfi_foc_t *h, motor_all_state_t *m, float deadtime);
bool hfi_foc_sample(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, float deadtime);
void hfi_foc_limits(hfi_foc_t *h, motor_all_state_t *m, float *id, float *iq);
bool hfi_foc_voltage_v0(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]);
bool hfi_foc_voltage_v7(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]);
static inline bool hfi_foc_voltage(hfi_foc_t *h, motor_all_state_t *m, bool v7, uint32_t duty[3]) {
	return v7 ? hfi_foc_voltage_v7(h, m, duty) : hfi_foc_voltage_v0(h, m, duty);
}
bool hfi_foc_seven(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, const uint32_t duty[3]);

#endif
