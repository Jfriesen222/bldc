#ifndef HFI_LAB_CONTROLLER_H_
#define HFI_LAB_CONTROLLER_H_

#include "plant.h"
#include "hfi_saturation.h"
#include "foc_math.h"

typedef enum { CLASSIC = 1, V2, V3, V4, V5, RESEARCH, REFERENCE } algorithm_t;

typedef struct {
	algorithm_t algo;
	float r, ld, lq, pm, max_current, bus, f_zv, v_start, v_run, v_max;
	float reference; // Optional HFI calibration current, independent of the drive limit.
	float gain, bandwidth, run_scale;
	float detect_current; // Last R probe, also the target for the inductance sweep.
	int samples, start_count, ambiguity;
	bool both_zero, three;
	float deadtime;
	hfi_cal_t cal;
} setup_t;

typedef struct {
	// First member so the capture macro can recover its simulated timer.
	motor_all_state_t motor;
	mc_configuration conf;
	algorithm_t algo;
	pwm_t write, applied;
	double next_worker, time;
	bool resolved, align, damp, three;
	bool wind;
	float align_angle, align_current, q_gain, available;
	hfi_settings_t cfg;
	// Diagnostic outputs from the voltage allocator, sampled by the host.
	float room;
	hfi_vec_t up, down, queued_mod;
	hfi_sat_t sat;
	float adc_step;
} controller_t;

hfi_launch_t coast(controller_t *drive, const plant_t *plant, bool stress);
void configure(controller_t *d, setup_t setup, float angle);
pwm_t current_tick(controller_t *d, bool v7, const float abc[3], float bus, float iq, float reference);

static inline pwm_t interrupt_step(
		controller_t *d, bool v7, const double abc[3], float bus, float iq, float reference) {
	const float samples[3] = {abc[0], abc[1], abc[2]};
	return current_tick(d, v7, samples, bus, iq, reference);
}
#endif
