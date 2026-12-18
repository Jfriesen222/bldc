// SPDX-License-Identifier: GPL-3.0-or-later
#include "hfi_calibration.h"
#include <stddef.h>
#include "utils_math.h"

// Sweeps averaged in each scan of the commissioning.
#define CAL_SWEEPS 24
// The rotor is pulled to this angle from the line of the first scan,
// far from the dead point on either pole.
#define CAL_TURN 1.05f
#define CAL_ALIGN_CURRENT .30f
#define CAL_RAMP .12f
#define CAL_HOLD .30f

static hfi_drive_t scan_step(hfi_fixture_t *d, void *pattern, int k) {
	(void)pattern;
	(void)k;
	return (hfi_drive_t){.mode = d->state->status == HFI_ACQUIRING ? HFI_PROBE : HFI_END};
}

static bool scan(hfi_fixture_t *d) {
	hfi_sat_t *s = d->state;
	hfi_sat_init(s, d->cfg, (hfi_cal_t){0});
	s->raw = true;
	s->sweeps = CAL_SWEEPS;
	return d->execute(d, scan_step, NULL) && s->status == HFI_TRACKING;
}

static hfi_drive_t align_step(hfi_fixture_t *d, void *pattern, int k) {
	float t = (k + 1) * d->cfg->dt;
	float level = t < CAL_RAMP ? t : t < CAL_RAMP + CAL_HOLD ? CAL_RAMP : 2.f * CAL_RAMP + CAL_HOLD - t;
	if (level <= 0.f) {
		return (hfi_drive_t){.mode = HFI_END};
	}
	return (hfi_drive_t){.mode = HFI_ALIGN, .angle = *(float*)pattern,
			.id = level * (CAL_ALIGN_CURRENT / CAL_RAMP) * d->cfg->current};
}

// Scan, pull the rotor to a known angle and scan again. The second scan
// has a known pole. It gives the sign of the saturation, the cross
// saturation and the saliency.
hfi_cal_result_t hfi_calibrate(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	if (!scan(d)) {
		return s->status == HFI_NO_RESPONSE ? HFI_CAL_WEAK : HFI_CAL_ABORTED;
	}
	float angle = s->angle + CAL_TURN;
	utils_norm_angle_rad_call(&angle);
	if (!d->execute(d, align_step, &angle)) {
		return HFI_CAL_ABORTED;
	}
	if (!scan(d)) {
		return s->status == HFI_NO_RESPONSE ? HFI_CAL_WEAK : HFI_CAL_ABORTED;
	}
	float sn, cs;
	utils_fast_sincos_call(angle, &sn, &cs);
	float along = s->axis.x * cs + s->axis.y * sn;
	if (fabsf(along) < .92f) {
		return HFI_CAL_MOTION;
	}
	if (s->snr < 6.f) {
		return HFI_CAL_AMBIGUOUS;
	}
	if (s->saliency < .04f) {
		return HFI_CAL_WEAK;
	}
	bool flip = along < 0.f;
	if (flip) {
		// Report the pole, not the line.
		s->angle += s->angle > 0.f ? -(float)M_PI : (float)M_PI;
	}
	*result = (hfi_cal_t){.mode = HFI_AXIS, .invert = (s->pole < 0.f) != flip,
			.a = flip ? -s->cross : s->cross, .b = s->saliency};
	return HFI_CAL_OK;
}
