// Free-shaft commissioning for the experimental estimator. The caller owns
// the drive and all current/voltage/timing/fault limits. This is a synchronous
// test sequence for the simulator, never an instruction to enable a bridge.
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
	HFI_WIND
} hfi_drive_mode_t;

typedef struct {
	hfi_drive_mode_t mode;
	float angle, id, iq;
} hfi_drive_t;

typedef struct {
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
} hfi_fixture_t;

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
