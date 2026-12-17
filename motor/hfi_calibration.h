// SPDX-License-Identifier: GPL-3.0-or-later
// Free-shaft commissioning. The caller owns the bridge and all protection.
// Only the drive callback may advance the estimator. It must have stopped
// updating the state when it returns, including on an abort.
#ifndef HFI_CALIBRATION_H_
#define HFI_CALIBRATION_H_

#include "hfi_saturation.h"

typedef enum {
	HFI_ALIGN,
	HFI_FORCE,
	HFI_PROBE,
	HFI_PROBE_FAST,
	HFI_FORCE_FAST,
	HFI_DAMP,
	HFI_WIND,
	HFI_END
} hfi_drive_mode_t;

typedef struct {
	hfi_drive_mode_t mode;
	float angle, id, iq;
} hfi_drive_t;

typedef struct hfi_fixture hfi_fixture_t;
// At k=0 supply the first command. After each V7 consume the preceding
// observation and return the next command, or HFI_END to end the sequence.
typedef hfi_drive_t (*hfi_step_t)(hfi_fixture_t *drive, void *pattern, int k);

// Compensate blanking during short q-axis pulses. Ramp the correction
// across zero so it cannot exceed the requested proportional voltage.
static inline float hfi_cal_probe_feed(const hfi_settings_t *cfg, float bus, float demand) {
	float limit = .68f * bus * cfg->deadtime / cfg->dt;
	return demand > limit ? limit : demand < -limit ? -limit : demand;
}

struct hfi_fixture {
	hfi_sat_t *state;
	const hfi_settings_t *cfg;
	float bus;
	// Advance exactly one current-control period. ALIGN uses the specified
	// stator angle with q integrator disabled. FORCE uses both integrators.
	// PROBE runs the HFI sample/pulse pair at its own acquired angle.
	// PROBE_FAST schedules q gain during the balanced load pulses.
	// Returning false aborts immediately.
	bool (*advance)(void *context, hfi_drive_t request);
	void *context;
	// An interrupt-driven adapter runs the entire sequence synchronously
	// instead of implementing advance(). It must quiesce the ADC before
	// returning. The sequence data belongs to the commissioning thread.
	bool (*execute)(hfi_fixture_t *drive, hfi_step_t step, void *pattern);
};

typedef enum {
	HFI_CAL_OK,
	HFI_CAL_ABORTED,
	HFI_CAL_WEAK,
	HFI_CAL_MOTION,
	HFI_CAL_AMBIGUOUS,
	HFI_CAL_FIT,
	HFI_CAL_UNSUPPORTED
} hfi_cal_result_t;

hfi_cal_result_t hfi_calibrate(hfi_fixture_t *drive, hfi_cal_t *result);

#endif
