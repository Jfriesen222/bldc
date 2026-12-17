// SPDX-License-Identifier: GPL-3.0-or-later
// Window placement shared by the FOC bridge and standalone estimator.
#ifndef HFI_WINDOW_H_
#define HFI_WINDOW_H_

#include "hfi_saturation.h"

uint32_t hfi_sat_ax6_win_mult(const hfi_sat_t *s, bool low);

static inline bool hfi_sat_v0_only(const hfi_sat_t *s) {
#ifdef HFI_SAT_LOW_SIDE
	(void)s;
	return HFI_SAT_LOW_SIDE;
#else
	return s->v0_only;
#endif
}

// Pick the first compare within the available zero-vector time.
// The caller enforces the timer and sample-window bounds.
static inline uint32_t hfi_window_target(const hfi_sat_t *s, uint32_t top, uint32_t margin,
		uint32_t minimum, uint32_t limit, bool up) {
	// Exact floor(top * .045) for all 16-bit timer tops.
	uint32_t floor = (uint32_t)(((uint64_t)top * 193273529ULL) >> 32);
	uint32_t target = floor < minimum ? floor : minimum;
	if (HFI_PROBING(s) || s->status == HFI_ACQUIRING) {
		return target;
	}

	bool low = hfi_sat_v0_only(s);
	hfi_response_t mode = s->cal.mode;
	if (mode == HFI_AXIS || mode == HFI_AXIS_SIX) {
		if (low && s->wide_deadtime) {
			return floor;
		}
		if (low && s->level.center) {
			return minimum;
		}
		if (low && s->carrier.shape != HFI_PULSE_NORMAL) {
			// Put 23/32 of the free ticks before the first edge.
			uint32_t first = (limit * 23u) >> 5;
			return first < floor ? floor : first;
		}
		if (mode == HFI_AXIS_SIX && s->status == HFI_TRACKING) {
			uint32_t mult = s->carrier.ax6_win_mult;
			if (!mult) {
				mult = hfi_sat_ax6_win_mult(s, low);
			}
			uint32_t zero = limit + margin;
			if (mult > 1u) {
				return !low && zero < 2u * floor ? minimum : (uint32_t)(((uint64_t)zero * mult) >> 32);
			}
		} else if (low && s->status == HFI_TRACKING && s->carrier.fast && !HFI_WIND(s)) {
			return minimum;
		}
	} else if (mode == HFI_ECHO && s->status == HFI_TRACKING && target < limit) {
		float blend = 1.f - (up ? .25f : .60f) * s->carrier.reduction;
		target += (uint32_t)(blend * (float)(limit - target));
	} else if (mode == HFI_CURVATURE || mode == HFI_SLOTS) {
		uint32_t extra = margin * (mode == HFI_SLOTS ? 11u : (low ? 13u : 0u)) / 20u;
		if (target + extra < limit) {
			target = limit - extra;
		}
	}
	return target;
}

static inline bool hfi_sat_window_start(const hfi_sat_t *s, uint32_t top, uint32_t margin,
		uint32_t minimum, uint32_t span, bool up, uint32_t *start) {
	uint32_t limit = top - margin - span;
	uint32_t target = hfi_window_target(s, top, margin, minimum, limit, up);
#ifdef HW_HAS_DUAL_MOTORS
	if (hfi_sat_v0_only(s) && top < HFI_SUBRATE_TOP_LIM) {
		if (limit < HFI_SUBRATE_EDGE_TICKS) {
			return false;
		}
		if (s->status == HFI_ACQUIRING) {
			target = (limit * 23u) >> 5;
		}
		if (target < HFI_SUBRATE_EDGE_TICKS) {
			target = HFI_SUBRATE_EDGE_TICKS;
		}
	}
#endif
	if (target > limit) {
		target = limit;
	}
	*start = target;
	return true;
}

// Keep the rounded, clipped SVM differences intact. The active vectors
// use maximum - minimum ticks. After reserving the sampling margin,
// the minimum compare can move between zero and the remaining limit.
static inline bool hfi_sat_place(
		const hfi_sat_t *s, uint32_t duty[3], uint32_t top, uint32_t margin, bool up) {
	uint32_t d0 = duty[0], d1 = duty[1], d2 = duty[2];
	uint32_t maximum = d0, minimum = d0;
	if (d1 > maximum) {
		maximum = d1;
	}
	if (d1 < minimum) {
		minimum = d1;
	}
	if (d2 > maximum) {
		maximum = d2;
	}
	if (d2 < minimum) {
		minimum = d2;
	}
	uint32_t span = maximum - minimum;
	if (!hfi_sat_active(s) || top > UINT16_MAX || margin >= top || maximum > top ||
			span > top - margin) {
		return false;
	}
	uint32_t target;
	if (!hfi_sat_window_start(s, top, margin, minimum, span, up, &target)) {
		return false;
	}
	// Unsigned wrap when shifting down cancels in each sum.
	uint32_t shift = target - minimum;
	duty[0] = d0 + shift;
	duty[1] = d1 + shift;
	duty[2] = d2 + shift;
	return true;
}

#endif
