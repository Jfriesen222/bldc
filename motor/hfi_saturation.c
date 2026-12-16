// SPDX-License-Identifier: GPL-3.0-or-later
// Experimental nonlinear high-frequency injection. The derivation, timing
// diagram and closed-loop tests are in tests/hfi_lab.
#include "hfi_saturation.h"
#include "utils_math.h"
#include <string.h>

#define SCAN 32

enum { ADC_ZERO, SAMPLE, VOLTAGE, ADC_SEVEN };

// Keep small vector operations in registers even when building with -Os.
#define HFI_INLINE static inline __attribute__((always_inline))
// Configuration and the final scan reduction run only on startup.
#define HFI_COLD __attribute__((cold, noinline))

HFI_INLINE bool axis_mode(hfi_response_t mode) {
	return mode == HFI_AXIS || mode == HFI_AXIS_SIX;
}

// A negative mixed derivative uses the harmonic of the transverse
// response. It does not require the weaker longitudinal slot signal.
HFI_INLINE bool slot_axis(const hfi_sat_t *s) {
	return axis_mode(s->cal.mode) && s->cal.b != 0.f && s->cal.a >= 0.f;
}

// For a weak axis with one usable spatial harmonic, compare opposite
// V0 excursions even if V7 can be sampled. This gives a larger excursion
// at small current. Phase shunts still supply V7 to the edge correction.
HFI_INLINE bool long_pulse(const hfi_sat_t *s, const hfi_settings_t *c) {
	return hfi_sat_low_side(c) || (s->cal.mode == HFI_AXIS_SIX && s->cal.a >= 0.f);
}

HFI_INLINE hfi_vec_t add(hfi_vec_t a, hfi_vec_t b) {
	return (hfi_vec_t){a.x + b.x, a.y + b.y};
}

HFI_INLINE hfi_vec_t sub(hfi_vec_t a, hfi_vec_t b) {
	return (hfi_vec_t){a.x - b.x, a.y - b.y};
}

HFI_INLINE hfi_vec_t scale(hfi_vec_t a, float x) {
	return (hfi_vec_t){a.x * x, a.y * x};
}

HFI_INLINE hfi_vec_t conj_v(hfi_vec_t a) {
	return (hfi_vec_t){a.x, -a.y};
}

HFI_INLINE hfi_vec_t mul(hfi_vec_t a, hfi_vec_t b) {
	return (hfi_vec_t){a.x * b.x - a.y * b.y, a.y * b.x + a.x * b.y};
}

// These approximations occur throughout the scan and tracking paths.
// A single copy of each saves flash on dual-motor boards.
static __attribute__((noinline)) float argument(hfi_vec_t v) {
	return utils_fast_atan2(v.y, v.x);
}

static __attribute__((noinline)) hfi_vec_t unit(float angle) {
	hfi_vec_t v;
	utils_fast_sincos_better(angle, &v.y, &v.x);
	return v;
}

HFI_INLINE float dot(hfi_vec_t a, hfi_vec_t b) {
	return a.x * b.x + a.y * b.y;
}

HFI_INLINE float length(hfi_vec_t a) {
	return sqrtf(dot(a, a));
}

// All inputs have been checked on entry. On Cortex-M4F, calling
// newlib fminf/fmaxf for every clamp runs two FP classifications each.
HFI_INLINE float min_f(float a, float b) {
	return a < b ? a : b;
}

HFI_INLINE float max_f(float a, float b) {
	return a > b ? a : b;
}

// A single copy saves about 650 bytes on Cortex-M4F.
static __attribute__((noinline)) float clip(float x, float lo, float hi) {
	return max_f(lo, min_f(x, hi));
}

// Keep the input check effective even with finite-math optimizations.
HFI_INLINE uint32_t bits(float x) {
	union {
		float value;
		uint32_t bits;
	} u = {.value = x};
	return u.bits;
}

HFI_INLINE bool finite_f(float x) {
	return (bits(x) & 0x7f800000u) != 0x7f800000u;
}

HFI_INLINE hfi_vec_t clarke(const float abc[3]) {
	return (hfi_vec_t){(2.f * abc[0] - abc[1] - abc[2]) * (1.f / 3.f), (abc[1] - abc[2]) * ONE_BY_SQRT3};
}

HFI_COLD hfi_launch_t hfi_sat_motion(const hfi_settings_t *c, hfi_vec_t first, hfi_vec_t second,
		float rms, float width, hfi_motion_t *motion) {
	if (!motion || !c) {
		return HFI_WAIT;
	}
	*motion = (hfi_motion_t){0};
	if (!finite_f(first.x) || !finite_f(first.y) || !finite_f(second.x) || !finite_f(second.y) ||
			!finite_f(width) || width < .003f || width > .005f || !finite_f(c->flux) || !(c->flux > 0.f)) {
		return HFI_WAIT;
	}
	float e = .5f * (length(first) + length(second));
	// A rotating voltage is attenuated by sinc(w*width/2). Within
	// the speed band this is at least sin(1). Reject a large deficit,
	// including integer turns, before testing the standstill threshold.
	if (!finite_f(rms) || rms < 0.f || !finite_f(e) || rms + .001f < e ||
			rms > 1.3f * e + .08f || rms > 1.3f * HFI_SAT_SCAN_SPEED * c->flux + .08f) {
		return HFI_WAIT;
	}
	float apparent = e / c->flux;
	if (apparent < 75.f || e < .12f) {
		return HFI_USE_SCAN;
	}
	hfi_vec_t turn = mul(second, conj_v(first));
	float delta = argument(turn);
	float speed = delta / width;
	float slope = fabsf(speed);
	if (slope >= HFI_SAT_SCAN_SPEED) {
		return HFI_WAIT;
	}
	if (!(slope > .45f * apparent && slope < 1.85f * apparent && fabsf(delta) < 2.20f &&
				fabsf(length(first) - length(second)) < .55f * e)) {
		return apparent < 105.f ? HFI_USE_SCAN : HFI_WAIT;
	}
	float sign = delta < 0.f ? -1.f : 1.f;
	float gain = 1.f + delta * delta * (1.f / 24.f + (7.f / 5760.f) * delta * delta);
	motion->speed = speed;
	motion->vq = sign * e * gain;
	motion->angle = argument(second) + .5f * (delta - sign * (float)M_PI);
	utils_norm_angle_rad(&motion->angle);
	return HFI_USE_EMF;
}

// Use the detected phase-current limit as the unit for calibration.
// Even the widest scan pulse should reach 40% of that unit. Reserve
// the full IR drop and keep Ld * I below the measured PM linkage.
// This is a commissioning calculation. Keep the result with the fit.
HFI_COLD float hfi_sat_reference(const hfi_settings_t *c, float limit, float volts) {
	if (!(limit > 0.f && volts > 0.f && c->ld > 0.f && c->dt > 0.f &&
			c->flux > 0.f && c->resistance >= 0.f)) {
		return 0.f;
	}
	float width = hfi_sat_low_side(c) ? (c->ld < .45f * c->lq ? 4.f : 6.f) : 5.f;
	float slope = .40f * c->ld / (.5f * c->dt * width);
	return min_f(limit, min_f(c->flux / c->ld, volts / (c->resistance + slope)));
}

HFI_COLD void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal) {
	// Separate measurements on a round rotor can disagree in the
	// last percent. Leave the axis decision to the directional scan.
	// A resolved negative gap is unsupported and will fail validation.
	if (c->ld > c->lq && c->ld <= 1.01f * c->lq) {
		c->ld = c->lq = .5f * (c->ld + c->lq);
	}
	// Standalone probes have a conservative bound. The FOC adapter
	// supplies the configured absolute current limit for normal drive.
	c->sample_limit = 4.f * c->current;
	// Volts for one per-unit current step across a half-period. A weak
	// spatial signal gets up to 2.6 times the carrier to recover SNR.
	float base = 2.f * min_f(c->ld, c->lq) * c->current / c->dt;
	float gap = fabsf(c->lq - c->ld) / max_f(c->ld, c->lq);
	float boost = clip(.13f / max_f(gap, .05f), 1.f, 2.6f);
	c->startup = finite_f(bus) ? min_f(.40f * bus, .62f * base) : 0.f;
	c->run = min_f(.22f * bus, .145f * base * boost);
	if (cal.mode == HFI_CURVATURE) {
		c->run = min_f(.37f * bus, .36f * base);
	}
	if (cal.mode == HFI_AXIS_SIX) {
		// Above the knee of the d-axis saturation curve we can drop
		// the weak-saliency boost and keep the nominal flux step.
		c->run = min_f(.22f * bus, .145f * base);
	} else if (cal.mode == HFI_AXIS && cal.b != 0.f) {
		c->run *= .57f;
	}
	c->gain = .30f;
	c->run_scale = 1.f;
}

// In the axis measurement, d(iq / id) / d(angle) is approximately
// (Lq - Ld) / Lq. For equal angular information, the necessary pulse
// amplitude therefore falls as the inverse of the measured gap.
HFI_COLD static void start_level(hfi_sat_t *s, const hfi_settings_t *c) {
	float moving = 0.f;
	float trim = .30f;
	if ((axis_mode(s->cal.mode) && !slot_axis(s)) || s->cal.mode == HFI_ROTATING) {
		float inv = 1.f / max_f(.05f, s->saliency);
		moving = clip(1.f - .11f * inv, 0.f, s->cal.mode == HFI_ROTATING ? .30f : .70f);
		trim = clip(1.f - .038f * inv, .20f, .90f);
	} else if (axis_mode(s->cal.mode)) {
		// The sixth and twelfth harmonics can oppose the main slope.
		// Bound their contribution using the same derivatives as slot_error.
		float gap = s->saliency - (s->cal.mode == HFI_AXIS ? 6.45f : 1.5f) * fabsf(s->cal.b);
		trim = clip(.16f + 1.6f * gap, .20f, .38f);
	}
	// A lower manual ceiling already accounts for some or all of the
	// desired reduction. Never compound it with the full automatic cut.
	if (c->run_scale > 0.f && c->run_scale < 1.f) {
		float inv = 1.f / c->run_scale;
		moving = max_f(0.f, 1.f - (1.f - moving) * inv);
		trim = max_f(0.f, 1.f - (1.f - trim) * inv);
	}
	s->level.trim = -.23f;
	s->level.moving = moving;
	s->level.extra = trim - moving;
	s->level.noise = s->level.speed = s->level.target = s->level.age = 0.f;
}

static void configure_carrier(hfi_sat_t *s, const hfi_settings_t *c);

#if defined(__OPTIMIZE_SIZE__) && defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("O2")))
#endif
__attribute__((noinline)) void hfi_sat_init(hfi_sat_t *s, hfi_cal_t calibration) {
	// This also runs on the observer-to-HFI crossing. The byte loop in
	// newlib-nano memset alone takes more than a whole PWM half-period.
	_Static_assert(sizeof(*s) % 4 == 0, "word-sized HFI state");
	size_t i = 0;
	for (; i + 16 <= sizeof(*s); i += 16) {
		__builtin_memset((unsigned char *)s + i, 0, 16);
	}
	__builtin_memset((unsigned char *)s + i, 0, sizeof(*s) - i);
	s->cal = calibration;
}

void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed, bool retain) {
	float gap = retain ? s->saliency : 0.f;
	float saturation = retain ? s->saturation : 0.f;
	float cross = retain ? s->cross : cal.mode == HFI_CURVATURE ? cal.b : cal.a;
	hfi_sat_init(s, cal);
	if (!hfi_sat_valid(c, cal) || !finite_f(angle) || fabsf(angle) > 4.f * (float)M_PI ||
			!finite_f(speed) || fabsf(speed) > HFI_SAT_MAX_SPEED) {
		s->status = HFI_BAD_CONFIG;
		return;
	}
	s->angle = angle - speed * c->dt;
	utils_norm_angle_rad(&s->angle);
	s->speed = speed;
	s->saliency = retain ? gap : (c->lq - c->ld) / c->lq;
	s->saturation = saturation;
	s->cross = cross;
	s->status = cal.mode == HFI_CURVATURE || cal.mode == HFI_SLOTS ? HFI_SETTLING : HFI_TRACKING;
	configure_carrier(s, c);
	start_level(s, c);
}

// During non-overlap the sign of current at the switching instant selects
// the freewheeling diode. Interpolate between the two ADC samples and add
// the deviation of the piecewise PWM volt-seconds from a uniform ramp.
// For legs i,j the integrated error at the edge of i is
// min(di,dj) - di*dj. Reversing the ramp changes its sign. This form
// uses the symmetry between i and j and removes the zero-sequence term.
static void edge_areas(const float d[3], float areas[3]) {
	float ab = min_f(d[0], d[1]) - d[0] * d[1];
	float bc = min_f(d[1], d[2]) - d[1] * d[2];
	float ca = min_f(d[2], d[0]) - d[2] * d[0];
	areas[0] = (2.f * d[0] * (1.f - d[0]) - ab - ca) * (1.f / 3.f);
	areas[1] = (2.f * d[1] * (1.f - d[1]) - ab - bc) * (1.f / 3.f);
	areas[2] = (2.f * d[2] * (1.f - d[2]) - bc - ca) * (1.f / 3.f);
}

HFI_INLINE void edge_error(hfi_sat_t *s, bool v7, hfi_vec_t dv) {
	hfi_vec_t delta = add(s->last_dv, dv);
	s->artifact[v7] = scale(sub(s->last_delta[v7], delta), .25f);
	s->last_delta[v7] = delta;
	s->last_dv = dv;
}

// On low-side hardware only the estimate of diode conduction needs
// the hidden V7 current. Interpolate it between two actual V0 readings
// with an allowance for the unequal volt-seconds of the two halves.
static void distortion(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus) {
	// A low-side board never supplies a V7 current.
	if (hfi_sat_low_side(c)) {
		v7 = false;
	}
	float inv_l = s->inv_l;
	float step = .5f * bus * c->dt * inv_l;
	float drop = (.5f * bus + .7f) * c->deadtime * inv_l;
	if (HFI_SAT_EXTENDED && hfi_sat_low_side(c) && s->cal.mode == HFI_SLOTS) {
		drop *= .80f;
	}
	float inv_band = s->inv_band;
	float areas[3], error[3], early[3];
	edge_areas(duty, areas);
	float mean = 0.f;
	if (hfi_sat_low_side(c)) {
		for (int i = 0; i < 3; i++) {
			mean += (s->down_duty[i] - duty[i]) * (1.f / 3.f);
		}
	}
	for (int k = 0; k < 3; k++) {
		float start = s->last_i[k];
		if (hfi_sat_low_side(c)) {
			float d = s->down_duty[k];
			float mid = .5f * (start + abc[k]) + .5f * step * (d - duty[k] - mean);
			float i = start * d + mid * (1.f - d) - step * s->down_areas[k];
			early[k] = -drop * clip(i * inv_band, -1.f, 1.f);
			start = mid;
		}
		float t = v7 ? 1.f - duty[k] : duty[k];
		float i = start * (1.f - t) + abc[k] * t + (v7 ? -step : step) * areas[k];
		error[k] = -drop * clip(i * inv_band, -1.f, 1.f);
		s->last_i[k] = abc[k];
	}
	bool compensate = !HFI_SAT_EXTENDED || s->cal.mode == HFI_CURVATURE || axis_mode(s->cal.mode) ||
			s->cal.mode == HFI_ECHO;
	float dv = s->dv;
	if (slot_axis(s) && !s->wind && !s->probing) {
		dv *= .77f;
	}
	if (hfi_sat_low_side(c)) {
		hfi_vec_t e = clarke(early);
		if (compensate) {
			s->carrier.voltage[1] = add(s->carrier.voltage[1], scale(e, dv));
		} else {
			edge_error(s, true, e);
		}
	}
	hfi_vec_t e = clarke(error);
	hfi_vec_t v = scale(clarke(duty), bus);
	if (compensate) {
		v = add(v, scale(e, dv));
	} else {
		edge_error(s, v7, e);
	}
	s->carrier.voltage[v7] = v;
}

bool hfi_sat_window(
		const hfi_sat_t *s, bool up, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t top, uint32_t margin) {
	uint32_t maximum = *a > *b ? *a : *b;
	uint32_t minimum = *a < *b ? *a : *b;
	if (*c > maximum) {
		maximum = *c;
	}
	if (*c < minimum) {
		minimum = *c;
	}
	uint32_t span = maximum - minimum;
	if (!hfi_sat_active(s) || top > UINT16_MAX || margin >= top || maximum > top) {
		return false;
	}
	if (span > top - margin) {
		return false;
	}
	// Moving all compare values together leaves the ideal line voltages
	// unchanged. Shift the base pulse close to a real shunt sample. Move
	// the probe too while the limiting signal is the post-pulse decay.
	uint32_t limit = top - margin - span;
	uint32_t floor = .045f * top;
	uint32_t target = floor < minimum ? floor : minimum;
	if (hfi_sat_near_sample(s)) {
		// A strong V0-only response needs more decay before sampling.
		float position = s->v0_only && s->cal.a >= .03f ? .40f : .70f;
		target = !s->v0_only && span + 2 * floor > top ? minimum : position * (top - span);
	}
	// Center the narrow base vector to suppress the PWM fundamental
	// when the V0 signal is strong enough to tolerate the shorter dwell.
	if (s->v0_only && s->status == HFI_TRACKING && s->cal.mode == HFI_AXIS &&
			s->carrier.fast && !s->probing && !s->wind) {
		target = minimum;
	}
	if (target > limit) {
		target = limit;
	}
	if (s->status == HFI_TRACKING && !s->probing && s->cal.mode == HFI_ECHO) {
		float blend = 1.f - (up ? .25f : .60f) * s->carrier.reduction;
		target += (uint32_t)(clip(blend, 0.f, 1.f) * (limit - target));
	}
	// Put both large edges around the V0 aperture. Preserve extra
	// settling time if the current amplifier has just been disconnected.
	if (HFI_SAT_EXTENDED && s->cal.mode == HFI_CURVATURE && !s->probing && s->status != HFI_ACQUIRING) {
		uint32_t extra = s->v0_only ? (margin * 13) / 20 : 0;
		if (target + extra < limit) {
			target = limit - extra;
		}
	}
	if (HFI_SAT_EXTENDED && s->cal.mode == HFI_SLOTS && !s->probing && s->status != HFI_ACQUIRING) {
		uint32_t extra = (margin * 11) / 20;
		if (target + extra < limit) {
			target = limit - extra;
		}
	}
	*a = (*a - minimum) + target;
	*b = (*b - minimum) + target;
	*c = (*c - minimum) + target;
	return true;
}

HFI_COLD static void resolve(hfi_sat_t *s, const hfi_settings_t *c);
static float steer(const hfi_sat_t *s, const hfi_settings_t *c);

// The current scale, dead-time projection and shape of the load correction
// are constant for one acquisition. Warm starts skip the directional scan.
HFI_COLD static void prepare_axis(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	t->half_inv_current = .5f / c->current;
	t->dead_ratio = .9f * c->ld / c->lq;
	t->min_run = .25f * c->run;
	// Leave the slower loop in place if load can cancel much of the
	// measured saliency or there are too few samples per settling time.
	t->fast = c->dt <= 75e-6f && s->cal.a >= 0.f && s->saliency - s->cal.a > .17f;
	if (!s->wind && (s->cal.mode == HFI_AXIS_SIX || !s->cal.b)) {
		// Lq I / flux estimates how far load can move the iron from
		// the low-current point used to measure the mixed derivative.
		// The bounds below are fits across the lab motors.
		float a = s->cal.a;
		float r = min_f(1.35f, c->lq * c->current / c->flux);
		if (s->cal.mode == HFI_AXIS_SIX && a >= 0.f) {
			// A magnetic slot harmonic follows the loaded field. Its
			// quadrature component grows as q saturation sets in.
			t->armature = r + .10f;
			t->tilt = .70f * max_f(0.f, s->cal.b) * clip((s->saliency - .02f) * 45.f, 0.f, 1.f);
			if (a > .17f && s->saliency > .02f) {
				t->load_shape = clip(.23f * r - a, -.44f * a, .32f * a);
				return;
			}
		}
		if (a < -.005f || (a < 0.f && s->cal.b)) {
			t->load_shape = -r;
		} else if (a > .03f) {
			float g = clip(s->saliency, .02f, .6f);
			float h = s->saturation / (a * (1.f - g));
			if (a >= .299f) {
				// A clipped fit is evidence for a knee, not a slope
				// we can extrapolate to several times the probe current.
				t->load_shape = -.20f * a;
				return;
			}
			if (fabsf(a - s->saliency * r) < .28f * a) {
				float order = clip(h - 3.2f, 0.f, 1.f);
				t->load_shape = a * r * r * (.66f * order - 1.5f * g * (1.f - g));
				return;
			}
			float relief = clip(.60f * (h - 5.1f), 0.f, 1.f);
			float load = max_f(.23f * relief, clip(3.f * (.23f * r - a), 0.f, .24f));
			t->load_shape = clip(r * r * (load - .80f * a), -.50f * a, .14f);
		}
	}
}

HFI_COLD static void configure_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	// These three reciprocals are invariant until the next reset.
	s->inv_l = 2.f / (c->ld + c->lq);
	s->inv_band = 1.f / (.03f * c->current);
	s->dv = (c->ld + c->lq) / c->dt;
	s->v0_only = hfi_sat_low_side(c);
	s->configured = true;
}

HFI_INLINE float running_level(const hfi_sat_t *s) {
	return 1.f - max_f(0.f, s->level.trim);
}

// V7. Keep the saliency-based saving in motion. At a steady hold
// trade spare tracking bandwidth for a quieter carrier. Ease off
// near zero current where dead time can shift a quiet estimate.
static void regulate_level(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_level_t *l = &s->level;
	float step = s->target - l->target;
	l->target += min_f(1.f, 275.f * c->dt) * step;
	l->age += c->dt;
	float speed = fabsf(l->speed);
	float load = fabsf(s->target) * s->inv_band;
	float limit = l->moving;
	if (fabsf(step) * s->inv_band <= .5f && load > .067f) {
		float stable = clip(1.6f - speed * (1.6f / 18.f), 0.f, 1.f);
		limit += l->extra * stable * min_f(1.f, .35f + (.65f / 7.f) * load);
	}
	// A negative trim delays attenuation for the first few ms.
	// Raise amplitude quickly on noise, missed samples or a torque step.
	float quality = s->missing || l->age > .003f ? -2.f : 1.f - (l->moving + l->extra > .78f ? 16000.f : 2000.f) * l->noise;
	float v = min_f(quality, 23.f * (limit - l->trim));
	float rate = v < 0.f ? 85.f : l->trim < l->moving ? 32.f : 18.f;
	l->trim = clip(l->trim + c->dt * rate * max_f(v, -1.6f), -.23f, .90f);
}

static void reduce_sample(hfi_sat_t *s, const hfi_settings_t *c);

void hfi_sat_adc(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus) {
	if (!hfi_sat_active(s)) {
		return;
	}
	if (!s->configured) {
		if (!hfi_sat_valid(c, s->cal) || !finite_f(s->angle) || fabsf(s->angle) > 4.f * (float)M_PI ||
				!finite_f(s->speed) || fabsf(s->speed) > HFI_SAT_MAX_SPEED) {
			s->status = HFI_BAD_CONFIG;
			return;
		}
		configure_carrier(s, c);
	}
	if (!duty || s->next != (v7 ? ADC_SEVEN : ADC_ZERO) || hfi_sat_low_side(c) != s->v0_only) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	s->next = v7 ? ADC_ZERO : SAMPLE;
	bool have_current = !v7 || !hfi_sat_low_side(c);
	// Positive IEEE 754 encodings have the same order as the values.
	// Compare magnitudes to the validated ADC range, including in
	// finite-math builds. Allow either sign of zero for a PWM duty.
	if ((have_current && !abc) || !finite_f(bus) || bus <= 0.f || bus > 5000.f) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	uint32_t limit = bits(c->sample_limit);
	for (int i = 0; i < 3; i++) {
		uint32_t d = bits(duty[i]);
		if ((have_current && (bits(abc[i]) & 0x7fffffffu) > limit) ||
				(d > bits(1.f) && d != bits(-0.f))) {
			s->status = HFI_BAD_SAMPLE;
			return;
		}
	}
	// The edge correction only feeds the HFI angle estimate. V0 has
	// already used the measured current and sent both voltage commands.
	if (v7 && s->status != HFI_ACQUIRING && s->v0.bus > 0.f) {
		distortion(s, c, false, s->v0.abc, s->v0.duty, s->v0.bus);
		s->v0.bus = 0.f;
	}
	if (v7 && s->status != HFI_ACQUIRING && s->carrier.ready) {
		// V0 used the one-step prediction. Apply the correction at the
		// original sample time and advance using the corrected speed.
		s->angle = s->carrier.phase;
		reduce_sample(s, c);
		s->angle += c->dt * s->speed;
		utils_norm_angle_rad(&s->angle);
		if (!hfi_sat_active(s)) {
			return;
		}
	}
	// Wait for the opposite interrupt before reducing the final block.
	// Its input is complete at V0. No pulse is pending in this interval.
	if (v7 && s->status == HFI_ACQUIRING && s->scan.complete) {
		resolve(s, c);
		// A commissioning sweep ends on this trigger. There is no
		// carrier sample to correct until the next experiment.
		if (s->probing || (s->status != HFI_TRACKING && s->status != HFI_SETTLING)) {
			return;
		}
	}
	// At V7 the next duty is already queued. Schedule the bias here
	// using the last angle and demand, without requiring a V7 sample.
	if (v7 && s->status == HFI_TRACKING && !s->probing && !s->wind) {
		regulate_level(s, c);
		if (s->cal.mode == HFI_AXIS_SIX) {
			// With a weak differential gap, hold the measured d operating
			// point while active. Ramp both in and out to avoid an id step.
			float active =
					clip(max_f(fabsf(s->target) * 30.f / c->current, (fabsf(s->speed) - 5.f) * .2f), 0.f, 1.f);
			// Keep one quarter of the bias between bursts to preserve
			// a restoring signal for a shaft moved from standstill.
			float bias = s->cal.a < -.005f ? .14f : HFI_SAT_D_BIAS;
			if (s->saliency < .023f && s->cal.a > .024f) {
				bias = s->saliency < -.018f ? .95f : .4f;
			}
			float desired = (.25f + .75f * active) * bias * c->current;
			s->id_target += min_f(c->dt * 1000.f, 1.f) * (desired - s->id_target);
		} else if (slot_axis(s)) {
			s->id_target = steer(s, c);
		} else if (axis_mode(s->cal.mode) && c->ld > .90f * c->lq) {
			float load =
					clip(max_f(fabsf(s->target) / c->current * 12.f, (fabsf(s->speed) - 8.f) * .08f), 0, 1);
			float desired = load * .06f * c->current;
			s->id_target += min_f(c->dt * 500.f, 1.f) * (desired - s->id_target);
		}
	}
	hfi_vec_t ab = have_current ? clarke(abc) : (hfi_vec_t){0};
	if (s->status == HFI_ACQUIRING) {
		hfi_sweep_t *w = &s->scan;
		if (w->sent || w->primed) {
			w->linkage = add(w->linkage, scale(clarke(duty), bus));
		}
		if (have_current) {
			s->sample[v7].common = (abc[0] + abc[1] + abc[2]) * (1.f / 3.f);
			w->peak_squared = max_f(w->peak_squared, dot(ab, ab));
			if (!w->sent && !w->primed) {
				w->original = ab;
			} else {
				w->linkage = sub(w->linkage, scale(ab, c->resistance * (hfi_sat_low_side(c) ? 2.f : 1.f)));
			}
		}
	}
	if (!have_current) {
		if (s->status == HFI_ACQUIRING) {
			return;
		}
		for (int i = 0; i < 3; i++) {
			s->down_duty[i] = duty[i];
		}
		edge_areas(duty, s->down_areas);
		s->carrier.voltage[1] = scale(clarke(duty), bus);
		return;
	}
	s->sample[v7].ab = add(ab, mul(s->correction, conj_v(ab)));
	if ((s->status == HFI_TRACKING || s->status == HFI_SETTLING) &&
			(!axis_mode(s->cal.mode) || long_pulse(s, c))) {
		if (v7 || s->probing || s->wind) {
			distortion(s, c, v7, abc, duty, bus);
		} else {
			for (int i = 0; i < 3; ++i) {
				s->v0.abc[i] = abc[i];
				s->v0.duty[i] = duty[i];
			}
			s->v0.bus = bus;
		}
	}
}

// Kirchhoff's current law supplies a gain calibration for free. Regress
// common-mode current against the two axes of the opposite peak difference.
// Drop the intercept and shrink the result toward zero for noisy sensors.
static hfi_vec_t calibrate_gain(const hfi_sweep_t *w) {
	const float inv = 1.f / SCAN;
	float xx = w->xx - inv * w->sum.x * w->sum.x;
	float xy = w->xy - inv * w->sum.x * w->sum.y;
	float yy = w->yy - inv * w->sum.y * w->sum.y;
	float xc = w->xc - inv * w->common_sum * w->sum.x;
	float yc = w->yc - inv * w->common_sum * w->sum.y;
	float cc = w->cc - inv * w->common_sum * w->common_sum;
	float det = xx * yy - xy * xy;
	if (!(det > 1e-6f)) {
		return (hfi_vec_t){0};
	}
	float a = (xc * yy - yc * xy) / det;
	float b = (yc * xx - xc * xy) / det;
	float noise = max_f(cc - a * xc - b * yc, 0) / (SCAN - 3);
	float shrink = 1.f / (1.f + 2.f * noise / ((xx + yy) * 9e-6f));
	hfi_vec_t correction = scale((hfi_vec_t){-a, b}, shrink);
	float norm = length(correction);
	if (norm > .015f) {
		correction = scale(correction, .015f / norm);
	}
	return correction;
}

// For u=exp(j phi), the odd response contains G0*u + G2*conj(u).
// The even response contains H0 + conj(H1)*u^2 + H3*conj(u)^2.
static void accumulate(hfi_sweep_t *w, hfi_vec_t u, hfi_vec_t negative) {
	hfi_vec_t u2 = mul(u, u);
	hfi_vec_t odd = scale(sub(w->positive, negative), .5f);
	hfi_vec_t even = scale(add(w->positive, negative), .5f);
	w->mean += dot(odd, u);
	w->power += dot(even, even);
	w->forward = add(w->forward, mul(even, conj_v(u)));
	w->backward = add(w->backward, mul(even, u));
	hfi_block_t *b = &w->blocks[(w->sent - 1) / 8];
	b->dc = add(b->dc, even);
	b->second = add(b->second, mul(odd, u));
	b->first = add(b->first, mul(conj_v(even), u2));
	b->third = add(b->third, mul(even, u2));
	b->linkage = w->linkage;
}

// Leave the longer, voltage-limited sweeps and the calibration grid
// alone. The slot probe already has its own spread sequence.
static bool spread_start(const hfi_sat_t *s, const hfi_settings_t *c) {
	return !s->probing && s->cal.mode != HFI_SLOTS && s->sweep.width == (hfi_sat_low_side(c) ? 2 : 1);
}

// A quarter sweep covers eight distinct directions modulo pi. After
// sixteen pairs the extra bin fills in the unsampled half of the grid.
static int direction(const hfi_sat_t *s, const hfi_settings_t *c, int i) {
	int stride = hfi_sat_low_side(c) && c->ld < .45f * c->lq ? 2 : 6;
	// Revisit the same bins in reverse order to change the phase of
	// time-synchronous contamination relative to each Fourier sum.
	if (s->prior.count & 1) {
		stride = SCAN - stride;
	}
	// A set bit swaps the two excursions of one diameter. For short
	// starts each byte repeats so directions eight places apart stay
	// opposite. The slot probe keeps its own Rudin-Shapiro sequence.
	uint32_t code = 0;
	if (s->cal.mode == HFI_SLOTS) {
		code = 0x4748b848u;
	} else if (spread_start(s, c)) {
		code = 0x4d4d7e7eu;
	}
	int offset = 4 * (s->prior.count / 2);
	return (i * stride + offset + i / 16 + 16 * ((code >> (i & 31)) & 1u)) & 31;
}

// The saliency phases advance by 2 delta per block. Pole phases advance
// by delta, so compare poles two blocks apart. Near a round rotor,
// integrating the applied volt-seconds over all the balanced pulses gives
// a much quieter independent observation of the displacement. The q
// component of the change of PM flux is 2 psi sin(2 delta).
static float motion(hfi_sat_t *s, const hfi_settings_t *c) {
	if (s->probing && !s->follow_axis) {
		return 0.f;
	}
	hfi_sweep_t *w = &s->scan;
	hfi_vec_t h[2];
	hfi_vec_t sum = {0};
	float mag = 0;
	float low = 1e30f, high = -1e30f;
	for (int j = 0; j < 4; j++) {
		const hfi_block_t *b = &w->blocks[j];
		hfi_vec_t pole = add(b->first, scale(b->dc, 2.f));
		h[j / 2] = (j & 1) ? add(h[j / 2], pole) : pole;
		mag += length(b->second);
		if (j) {
			hfi_vec_t step = mul(b->second, conj_v(w->blocks[j - 1].second));
			low = min_f(low, step.y);
			high = max_f(high, step.y);
			sum = add(sum, step);
		}
	}
	// Prefer the line to a weak, noisy pole. All three successive
	// displacements must agree before the voltage can supply polarity.
	bool line = s->sweep.width > 1 && (axis_mode(s->cal.mode) || s->cal.mode == HFI_ROTATING) &&
			mag > .06f * w->mean &&
			length(add(h[0], h[1])) < .025f * w->mean;
	w->rotating = line && (low > .25f * high || high < .25f * low);
	bool strong = mag > .12f * w->mean || line;
	if (!strong) {
		sum = mul(h[1], conj_v(h[0]));
	}
	float delta = .5f * argument(sum);
	if (!strong && fabsf(delta) < .33f) {
		hfi_vec_t v = w->linkage;
		hfi_vec_t di = sub(s->sample[0].ab, w->original);
		hfi_vec_t flux = sub(scale(v, .5f * c->dt), scale(di, .5f * (c->lq + c->ld)));
		hfi_vec_t pole = add(h[0], h[1]);
		float a = mul(flux, conj_v(pole)).y / (c->flux * max_f(length(pole), 1e-8f));
		if (s->cal.invert) {
			a = -a;
		}
		if (fabsf(a) < 1.6f) {
			delta = .25f * a * (1.f + a * a / 24.f);
		}
	}
	return fabsf(delta) < .006f ? 0.f : delta;
}

// Transport each harmonic from the middle of its observation window to
// the same time, the final V0. Four stored Fourier coefficients per block
// suffice. No buffering or replay of the ADC stream is needed.
HFI_COLD static bool combine(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	float delta = s->sweep.delta;
	if (!finite_f(delta) || fabsf(delta) > 1.50f) {
		return false;
	}
	float period = c->dt * 8.f * (2.f * s->sweep.width + (!hfi_sat_low_side(c)));
	s->speed = delta / period;
	hfi_vec_t v = unit(.5f * delta);
	hfi_vec_t step = mul(v, v);
	for (int j = 3; j >= 0; j--) {
		const hfi_block_t *b = &w->blocks[j];
		hfi_vec_t v2 = mul(v, v);
		hfi_vec_t emf = j ? sub(b->linkage, w->blocks[j - 1].linkage) : b->linkage;
		s->sweep.emf = add(s->sweep.emf, mul(emf, v));
		w->dc = add(w->dc, mul(b->dc, v));
		w->first = add(w->first, mul(b->first, v));
		w->second = add(w->second, mul(b->second, v2));
		w->third = add(w->third, mul(b->third, mul(v2, v)));
		v = mul(v, step);
	}
	return true;
}

// The small C library clears large structs one byte at a time. At 40 kHz
// that can cost most of the V7 interrupt. Clear just the accumulators.
// visit() replaces both endpoints and peaks before subtraction, and
// accumulate() writes each block's linkage before motion() can use it.
static void restart_scan(hfi_sat_t *s) {
	hfi_sweep_t *w = &s->scan;
	hfi_vec_t zero = {0};
	for (int i = 0; i < 4; i++) {
		hfi_block_t *b = &w->blocks[i];
		b->dc = b->first = b->second = b->third = zero;
	}
	w->linkage = s->sweep.emf = w->sum = zero;
	w->dc = w->first = w->second = w->third = zero;
	w->forward = w->backward = zero;
	w->common_sum = w->xx = w->xy = w->yy = w->xc = w->yc = w->cc = 0;
	w->common_second = zero;
	w->even_sum = w->even_power = 0;
	w->mean = w->power = w->peak_squared = 0;
	s->sweep.stage = s->sweep.width = w->sent = 0;
	w->primed = w->complete = false;
}

// Only the scan workspace overlaps this state. A byte-at-a-time
// library memset here can delay the next V0 compare on a Cortex-M4.
// Word stores also reset every pair validity flag before transitioning.
static void start_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	// Echo fills the four current slots before its first average. For
	// all other probes a zero voltage marks the old pair as invalid.
	for (unsigned i = 0; i < 4; i++) {
		s->pairs[i].volts = 0.f;
	}
	for (unsigned i = 0; i < sizeof(s->words) / sizeof(s->words[0]); i++) {
		s->words[i][0] = s->words[i][1] = s->words[i][2] = s->words[i][3] = 0;
	}
	s->v0.bus = 0.f;
	s->carrier.zero[0] = s->current;
	if (!s->probing) {
		start_level(s, c);
	} else {
		s->level.trim = 0.f;
	}
}

HFI_COLD static void resolve(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	const float inv = 1.f / SCAN;
	float avg = w->mean * inv;
	if (!(avg > .015f * c->current) || !finite_f(avg)) {
		s->status = HFI_NO_RESPONSE;
		return;
	}
	if ((!s->probing || s->follow_axis) && !combine(s, c)) {
		s->status = HFI_INCONCLUSIVE;
		return;
	}
	// During a balanced calibration impulse the initial pole was
	// already observed. Only the short displacement of a strongly
	// salient axis is needed. Do not infer a pole from this line.
	if (s->probing && s->follow_axis) {
		hfi_vec_t axis = scale(w->second, 1.f / w->mean);
		if (!(length(axis) > .30f) || fabsf(s->sweep.delta) > .18f) {
			s->status = HFI_INCONCLUSIVE;
			return;
		}
		float line = .5f * argument(axis);
		if (dot(unit(line), unit(s->angle)) < 0.f) {
			line += (float)M_PI;
		}
		utils_norm_angle_rad(&line);
		s->angle = line;
		s->spatial = axis;
		s->status = HFI_TRACKING;
		s->pending = (hfi_pulse_t){0};
		start_carrier(s, c);
		return;
	}
	// Each block spans the same time. A line that moves consistently
	// predicts a signed PM flux increment j * psi * turn per block.
	// The integrated voltage then resolves which end of the line is
	// north, independently of the sign of the saturation response.
	float turn = s->sweep.delta;
	// With just one V0 per ramp, edge error can imitate a very small
	// change of angle. Require a longer arc before trusting its sign.
	float min_turn = hfi_sat_low_side(c) && s->sweep.width == 2 ? .025f : .012f;
	if (!s->probing && w->rotating && fabsf(turn) > min_turn && fabsf(s->speed) <= HFI_SAT_SCAN_SPEED &&
			length(w->second) > .06f * w->mean) {
		float line = .5f * argument(w->second);
		hfi_vec_t emf = scale(mul(s->sweep.emf, conj_v(unit(line))), .125f * c->dt / c->flux);
		float diff = fabsf(emf.y) - fabsf(turn);
		if (emf.x * emf.x + diff * diff < .36f * turn * turn) {
			if (emf.y * turn < 0.f) {
				line += (float)M_PI;
				emf = scale(emf, -1.f);
			}
			s->angle = line;
			utils_norm_angle_rad(&s->angle);
			s->saliency = (c->lq - c->ld) / c->lq;
			s->cross = s->cal.a;
			s->sweep.emf = emf;
			s->status = HFI_TRACKING;
			s->pending = (hfi_pulse_t){0};
			start_carrier(s, c);
			return;
		}
	}
	// Reciprocity implies H0=2*H1. Combine both observations and measure
	// unexplained energy in the other harmonics. This is a quality score,
	// not a probability of a correct polarity decision.
	float var = w->power * inv -
			inv * inv * (dot(w->dc, w->dc) + dot(w->first, w->first) + dot(w->third, w->third));
	// A slow current tail from the preceding direction leaks into the
	// even response at +1 and -1. These bins are orthogonal to the PM
	// terms (0 and ±2) on a stationary 32-point scan. Remove their
	// energy, charging two fit terms, without changing the pole vote.
	bool wide = s->sweep.width > 1;
	float line_amp = length(w->second);
	bool steady = fabsf(s->sweep.delta) < .05f &&
			(wide ? (axis_mode(s->cal.mode) || s->cal.mode == HFI_ROTATING) && line_amp > .06f * w->mean :
					s->cal.mode == HFI_AXIS && line_amp > .12f * w->mean);
	if (steady || fabsf(s->sweep.delta) < .01f) {
		float leak = inv * inv * (dot(w->forward, w->forward) + dot(w->backward, w->backward));
		var = max_f(.10f * var, var - leak) * ((SCAN - 3.f) / (SCAN - 5.f));
	}
	hfi_vec_t pole = scale(add(w->first, scale(w->dc, 2.f)), .2f * inv);
	// A quadratic shunt error can satisfy magnetic reciprocity exactly.
	// For a circular current scan its apparent pole is also the second
	// harmonic of C+ + C-, where C is the mean of the three currents.
	// Real PM saturation cannot create that zero-sequence current.
	hfi_vec_t artifact = scale(w->common_second, inv);
	float common = w->even_sum * inv;
	float variance = w->even_power * inv - common * common;
	hfi_vec_t h0 = scale(w->dc, inv), h1 = scale(w->first, inv);
	hfi_vec_t h3 = scale(w->third, inv);
	const hfi_evidence_t *prior = &s->prior;
	unsigned n = prior->count;
	if (n) {
		// Align the older pole using a different observable. A strong
		// saliency line can be followed modulo pi over this short gap.
		// Near a round rotor, use the measured motion of the new scan.
		float delta = 4.f * s->sweep.delta;
		if (line_amp > .025f * w->mean && s->cal.mode != HFI_SLOTS) {
			hfi_vec_t diff = mul(w->second, conj_v(prior->second));
			delta = .5f * argument(diff);
		}
		hfi_vec_t rotation = unit(delta);
		hfi_vec_t old = mul(scale(add(prior->first, scale(prior->dc, 2.f)), .2f), rotation);
		steady = steady && fabsf(delta) < .15f;
		// A noisy vector alone is a poor rotation reference. With a
		// stationary, resolved line we can transport even weak votes.
		// Never pool contradictory poles that are individually resolved.
		bool resolved = (!wide || length(old) > .001f * prior->amplitude) &&
				dot(pole, pole) * (10.f * (SCAN - 3)) > 16.f * var &&
				dot(old, old) * (10.f * (SCAN - 3)) > 16.f * prior->variance;
		if (fabsf(delta) > .86f || (n > 1 && !steady) ||
				((!steady || resolved) && dot(pole, old) < .5f * length(pole) * length(old))) {
			s->status = HFI_INCONCLUSIVE;
			return;
		}
		// The polarity signal is quadratic in flux. Fit one common
		// coefficient using the measured excursions as regressors.
		float ratio = prior->amplitude / avg;
		float x = ratio * ratio;
		float weight = n * x;
		float norm = 1.f / (1.f + weight * x);
		hfi_vec_t rotor = scale(rotation, weight);
		h0 = scale(add(h0, mul(prior->dc, rotor)), norm);
		h1 = scale(add(h1, mul(prior->first, rotor)), norm);
		h3 = scale(add(h3, mul(prior->third, mul(rotor, mul(rotation, rotation)))), norm);
		pole = scale(add(pole, scale(old, weight)), norm);
		var = norm * norm * (var + weight * weight * prior->variance);
		// A shunt error is fixed in the stator frame. Combine it over
		// the same observations as the pole, without rotating it.
		artifact = scale(add(artifact, scale(prior->artifact, weight)), norm);
		variance = norm * norm * (variance + weight * weight * prior->common_variance);
	}
	// The projected shunt term must account for a substantial part
	// of a *detectable* pole and be resolved against common-mode
	// noise. The second harmonic has 32 complex samples per sweep.
	float residual = dot(artifact, pole);
	float base = max_f(dot(pole, pole), 1e-6f * avg * avg);
	bool contaminated = residual > .40f * base &&
			residual * residual > (2.f / SCAN) * variance * base;
	s->snr = length(pole) * sqrtf(10.f * (SCAN - 3) / max_f(var, 1e-10f));
	s->confidence = length(pole) / avg;
	float snr = sqrtf(2.f * (SCAN - 3) / max_f(var, 1e-10f));
	s->axial = dot(h1, pole) * snr / max_f(length(pole), 1e-8f);
	s->lag = dot(h0, pole) * snr / max_f(length(pole), 1e-8f);

	// The trace can be small even on a motor with a strong axis.
	// Project the two independent harmonics onto that line. With
	// u = P.d and v = H3.d^3, 3u + v isolates F^2 Hddd / 2. Require
	// both to support the same pole, including both components of P.
	bool resolved = s->axial >= 2.25f && s->lag >= 4.f &&
			s->axial >= .20f * s->lag && s->axial <= 1.25f * s->lag;
	if (steady && wide && s->confidence < .002f) {
		hfi_vec_t d = unit(.5f * argument(w->second));
		if (dot(pole, d) < 0.f) {
			d = scale(d, -1.f);
		}
		float u = dot(pole, d);
		float v = dot(h3, mul(d, mul(d, d)));
		float total = 3.f * u + v;
		// Even when H3 dominates, the two projections of the pole
		// should obey H0 = 2 H1 to within noise. Under independent
		// bin noise their difference has five times the variance.
		float dc = dot(h0, d), ac = dot(h1, d);
		if (total > .004f * avg && u * snr > 1.35f && v * snr > 4.f &&
				dc > 0.f && ac > 0.f && fabsf(dc - 2.f * ac) * snr < 3.5f * sqrtf(5.f)) {
			// Relative variance of 3u + v is 9/5 + 1.
			s->snr = (1.f / sqrtf(2.8f)) * total * snr;
			s->confidence = .25f * total / avg;
			pole = scale(d, u);
			resolved = true;
		}
	}
	// Without an independent line, the pole sets the entire angle.
	float required = line_amp > .04f * w->mean ? 6.f : 8.f;
	if (contaminated || !resolved || !finite_f(s->snr) || s->confidence < .001f || s->snr < required) {
		// Allow one more long sweep, or at most eight short sweeps
		// (53 ms at 30 kHz). Keep torque off until polarity is clear.
		bool retry = !n && s->snr >= 2.5f && s->lag > 1.f && s->sweep.width <= 2 &&
				fabsf(s->sweep.delta) < .2f;
		// On a stable line a wider sweep can separate magnetic curvature
		// from common mode. The combined vote must pass the same veto.
		bool repeat = retry || (steady && n < (wide ? 1u : 7u));
		if (repeat && finite_f(s->snr) && (!contaminated || (wide && steady && !s->probing))) {
			// Low-side ADCs miss the peak at V7. Limit any increase by
			// the largest observed V0 as well as the average response.
			float boost = 1.f;
			if (steady && wide) {
				// A voltage-limited scan can use another half-period.
				// Estimate the allowable flux from the actual peak.
				float span = s->sweep.width * s->pending.volts * c->dt / (2.f * c->ld * c->current);
				float goal = hfi_sat_low_side(c) ? .71f : .78f;
				float gain = goal * c->current / sqrtf(w->peak_squared);
				boost = clip(gain * span / .60f, span / .60f, 1.17f);
			} else if (hfi_sat_low_side(c)) {
				float limit = max_f(avg / .65f, sqrtf(w->peak_squared) / .78f);
				boost = clip(c->current / limit, 1.f, 1.20f);
			}
			s->prior = (hfi_evidence_t){h0, h1, w->second, h3, max_f(var, 1e-10f), avg, boost, n + 1,
					artifact, variance};
			restart_scan(s);
			s->snr = 0;
			s->pending = (hfi_pulse_t){0};
			return;
		}
		s->status = HFI_INCONCLUSIVE;
		return;
	}

	s->correction = scale(calibrate_gain(w), (s->cal.mode == HFI_SLOTS ? .5f : 1.f));
	s->spatial = add(scale(w->second, 1.f / w->mean), s->correction);
	hfi_vec_t third = add(h3, mul(s->correction, pole));
	float theta = argument(pole);
	s->pole = theta;
	hfi_vec_t d = unit(theta);
	float projection = dot(s->spatial, mul(d, d));
	if (s->cal.mode != HFI_SLOTS && s->cal.mode != HFI_CURVATURE &&
			projection < -.08f && length(s->spatial) > .10f) {
		// The measured line would rotate the saturation pole by a
		// quadrant. Never use it as the torque axis.
		s->status = HFI_INCONCLUSIVE;
		return;
	}
	if (s->cal.mode != HFI_SLOTS && s->cal.mode != HFI_CURVATURE &&
			(projection > .045f || length(s->spatial) > .1f)) {
		float line = .5f * argument(s->spatial);
		if (dot(unit(line), d) < 0) {
			line += (float)M_PI;
		}
		float k = slot_axis(s) ? .30f : 1.f;
		theta += k * utils_angle_difference_rad(line, theta);
	}
	if (s->cal.invert) {
		theta += (float)M_PI;
	}
	utils_norm_angle_rad(&theta);
	s->angle = theta;
	d = unit(theta);
	s->sweep.emf = scale(mul(s->sweep.emf, conj_v(d)), .125f * c->dt / c->flux);
	if (!s->probing && fabsf(s->sweep.delta) > .08f && dot(s->sweep.emf, (hfi_vec_t){0, s->sweep.delta}) < 0) {
		s->status = HFI_INCONCLUSIVE;
		return;
	}
	hfi_vec_t d2 = mul(d, d);
	float gap = dot(s->spatial, d2) * avg;
	float gd = max_f(avg + gap, .25f * avg);
	float gq = max_f(avg - gap, .25f * avg);
	float u = dot(pole, d);
	float v = dot(third, mul(d2, d));
	// For flux excursion F and magnetic energy H, gd=F Hdd, gq=F Hqq,
	// 8u=F^2 (Hddd+Hdqq), 8v=F^2 (Hddd-3 Hdqq). Pulse size cancels.
	s->saliency = (gd - gq) / gd;
	s->cross = clip(2.f * (u - v) * c->current / (gd * gq), -.3f, .3f);
	s->saturation = clip((6.f * u + 2.f * v) * c->current / (gd * gd), -.8f, .8f);
	bool settle = !s->probing && (s->cal.mode == HFI_SLOTS || s->cal.mode == HFI_CURVATURE);
	s->status = settle ? HFI_SETTLING : HFI_TRACKING;
	s->pending = (hfi_pulse_t){0};
	start_carrier(s, c);
}

// A pair spans 4n+2 half periods. The two zero half periods exchange the
// V0 and V7 sampling roles so a fixed offset cannot masquerade as saturation.
static void visit(hfi_sat_t *s, hfi_sample_t a, int h) {
	hfi_sweep_t *w = &s->scan;
	int n = s->sweep.width;
	if (h == 0 || h == 2 * n + 1) {
		w->end = s->current = a.ab;
	} else if (h == n || h == 3 * n + 1) {
		w->peak = a.ab;
		if (h == n) {
			w->vector = a.ab;
			w->common = a.common;
		} else {
			hfi_vec_t v = sub(w->vector, a.ab);
			float y = w->common - a.common;
			float even = w->common + a.common;
			hfi_vec_t u = s->pending.axis;
			w->common_second = add(w->common_second, scale(conj_v(mul(u, u)), even));
			w->even_sum += even;
			w->even_power += even * even;
			w->sum = add(w->sum, v);
			w->common_sum += y;
			w->xx += v.x * v.x;
			w->xy += v.x * v.y;
			w->yy += v.y * v.y;
			w->xc += v.x * y;
			w->yc += v.y * y;
			w->cc += y * y;
		}
	} else if (h == 2 * n || h == 4 * n + 1) {
		hfi_vec_t z = sub(w->peak, scale(add(w->end, a.ab), .5f));
		s->current = a.ab;
		if (h == 2 * n) {
			w->positive = z;
		} else {
			accumulate(w, s->pending.axis, z);
			if (w->sent == SCAN) {
				w->complete = true;
			}
		}
	}
}

// Low-side shunts only conduct at the all-low extremum. Center a
// positive excursion around one V0 and a negative excursion around
// another. The two endpoint chords share a real zero-current reference.
static void low_visit(hfi_sat_t *s) {
	hfi_sweep_t *w = &s->scan;
	int n = s->sweep.width;
	int ticks = (n + 1) / 2;
	int h = s->sweep.stage;
	hfi_sample_t a = s->sample[0];
	if (!w->sent) {
		visit(s, a, 0);
	} else if (h == ticks) {
		visit(s, a, n);
	} else if (h == 2 * ticks) {
		visit(s, a, 2 * n);
		visit(s, a, 2 * n + 1);
	} else if (h == 3 * ticks) {
		visit(s, a, 3 * n + 1);
	} else if (!h) {
		visit(s, a, 4 * n + 1);
		w->end = a.ab;
	}
}

static void adjust(hfi_sat_t *s, const hfi_settings_t *c, float e, float periods) {
	if (!finite_f(e)) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	if (s->burst || s->rest) {
		e *= .65f;
	}
	e = clip(e, -.35f, .35f);
	float dt = c->dt * periods;
	float limit = 1100.f;
	if (s->cal.mode == HFI_CURVATURE) {
		limit = 800.f;
	} else if (s->cal.mode == HFI_ECHO) {
		limit = 530.f;
	} else if (slot_axis(s)) {
		limit = 820.f;
	}
	// A rotating probe reports one observation over seven periods.
	// Keep the delay of that block inside the PLL's phase margin.
	float wn = min_f(limit * c->gain, (s->cal.mode == HFI_ROTATING ? .28f : .6f) / dt);
	// Variance of the tracker output scales as input variance times
	// bandwidth / sample rate. Use the actual demodulation interval,
	// from one pulse pair to a complete multi-direction measurement.
	hfi_level_t *l = &s->level;
	float w = min_f(.6f, 170.f * dt);
	l->noise += w * (wn * dt * e * e - l->noise);
	l->speed += w * (s->speed - l->speed);
	l->age = 0.f;
	float quiet = 1.f - .5f * max_f(0.f, l->trim - .025f * fabsf(l->speed));
	wn *= quiet;
	// At constant acceleration the PI tracker trails by roughly a/wn².
	// A sustained signed error on the plain axis is evidence of lag.
	// Average the residual to reject pulse jitter. Leave
	// spatial carriers alone because they have angle-periodic errors.
	if (axis_mode(s->cal.mode) && !slot_axis(s) && !s->probing) {
		hfi_carrier_t *t = &s->carrier;
		// A strong d-axis signal can reveal a load release sooner.
		// Require a larger residual before widening its bandwidth.
		float ceiling = (t->fast ? 1320.f : 825.f) * quiet;
		float rate = t->fast ? ceiling : wn;
		t->mean_error += rate * dt * (e - t->mean_error);
		float lag = fabsf(t->mean_error) - (t->fast ? .055f : .02f);
		wn += clip(lag * (1.f / .075f), 0.f, 1.f) * (ceiling - wn);
		// Bound the phase lag of the sampled current loop, including
		// a full pulse-pair delay at low switching frequencies.
		if (!t->fast) {
			wn = min_f(wn, .067f / dt);
		}
	}
	if (axis_mode(s->cal.mode) && s->cal.a < -.005f && s->saliency < .29f) {
		wn = min_f(wn, 290.f);
	}
	s->speed = clip(s->speed + wn * wn * dt * e, -HFI_SAT_MAX_SPEED, HFI_SAT_MAX_SPEED);
	s->clipped_time = fabsf(s->speed) >= HFI_SAT_MAX_SPEED ? s->clipped_time + dt : 0.f;
	if (s->clipped_time > .012f) {
		s->status = HFI_OUT_OF_RANGE;
		return;
	}
	s->angle += 1.7f * wn * dt * e;
}

// Four V0-to-V0 current increments. Three mutually orthogonal
// contrasts reject a constant slope. In-phase measures differential
// response, quadrature measures relaxation and the alternating term
// measures the asymmetry of positive and negative excursions.
static void echo_axis(hfi_sat_t *s, hfi_vec_t v0) {
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (!s->pending.volts) {
		s->current = v0;
		s->end = v0;
		return;
	}
	// One observation per V0, including with phase shunts.
	int i = (s->stage + 3) & 3;
	s->pairs[i].current = v0;
	if (t->samples >= 3) {
		hfi_vec_t avg = {0};
		for (int j = 0; j < 4; j++) {
			avg = add(avg, s->pairs[j].current);
		}
		s->current = scale(avg, .25f);
	} else {
		// The first three points do not yet form a balanced group.
		// Keep feeding back the measured current after every wakeup.
		s->current = v0;
	}
	if (t->samples < 160) {
		t->samples++;
	}
	t->ready = i + 1;
	if (i == 3) {
		t->last_direction = t->direction;
		t->last_reduction = t->reduction;
		t->fresh = t->count == 3;
	}
}

static void reduce_echo(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	int i = t->ready - 1;
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t delta = sub(v0, s->end);
	hfi_vec_t voltage = add(t->voltage[0], t->voltage[1]);
	// Three orthogonal contrasts (+--+, ++--, +-+-). Spread the sums
	// over the group to keep the peak work at a V0 trigger bounded.
	float weight[3] = {(i == 0 || i == 3) ? .25f : -.25f, i < 2 ? .25f : -.25f, i & 1 ? -.25f : .25f};
	for (int j = 0; j < 3; j++) {
		hfi_vec_t a = scale(delta, weight[j]);
		hfi_vec_t b = scale(voltage, weight[j]);
		t->walsh_i[j] = i ? add(t->walsh_i[j], a) : a;
		t->walsh_v[j] = i ? add(t->walsh_v[j], b) : b;
	}
	s->end = v0;
	if (i != 3) {
		return;
	}
	hfi_vec_t axis = conj_v(s->prev.axis);
	hfi_vec_t cur = mul(axis, s->current);
	hfi_vec_t direction = t->last_direction;
	hfi_vec_t a = mul(t->walsh_i[0], axis);
	hfi_vec_t b = mul(t->walsh_i[1], axis);
	hfi_vec_t e = mul(t->walsh_i[2], axis);
	hfi_vec_t x = mul(t->walsh_v[0], axis);
	hfi_vec_t y = mul(t->walsh_v[1], axis);
	hfi_vec_t z = mul(t->walsh_v[2], axis);
	if (x.x < .2f * c->run || a.x < .04f * c->current) {
		if (++s->missing >= 8) {
			s->status = HFI_NO_RESPONSE;
		}
		return;
	}
	s->missing = 0;
	float ratio = c->ld / c->lq * .97f;
	float inv_i = 1.f / a.x;
	float inv_v = 1.f / x.x;
	float transverse = ratio * inv_v;
	float U = a.y * inv_i - transverse * x.y;
	float V = b.y * inv_i - transverse * y.y;
	float W = e.y * inv_i - transverse * z.y;
	float G = a.x * inv_v;
	float F = e.x * inv_i - z.x * inv_v;
	float H = b.x * inv_i - y.x * inv_v;
	hfi_vec_t d2 = mul(direction, direction);
	hfi_vec_t v1 = {G, G * U};
	hfi_vec_t v2 = {H, V};
	hfi_vec_t v3 = scale((hfi_vec_t){F, W}, c->current * inv_i);
	// Normalize by the applied flux in each direction, not peak
	// current, to retain the longitudinal term of the tensor.
	t->positive = add(t->positive, mul(v1, d2));
	t->negative = add(t->negative, mul(scale(v2, G), d2));
	t->sum = add(t->sum, mul(v3, direction));
	t->dc = add(t->dc, mul(conj_v(v3), direction));
	t->base = add(t->base, mul(cur, direction));
	t->volt_sum += G;
	t->mid += H;
	if (++t->count == 4) {
		t->count = 0;
		float r = .25f;
		float inv = 1.f / t->volt_sum;
		hfi_vec_t aa = scale(t->positive, inv);
		hfi_vec_t bb = scale(t->negative, inv);
		hfi_vec_t cc = scale(t->sum, r);
		hfi_vec_t dd = scale(t->dc, r);
		float q = t->base.y * r / c->current;
		float a0 = t->volt_sum * r;
		float mix = t->last_reduction;
		// Blend the transverse relaxation and both odd spatial components
		// of the alternating contrast as the probe fans in toward d.
		// Gains are common to the entire family, fixed on development data.
		float pu = -16.f * bb.y + (4.f + mix) * cc.y + (5.f - 5.f * mix) * dd.y;
		float pk = 1.25f * clip(32.f * s->cal.a * s->cal.b, .16f, .52f);
		t->rho = aa;
		t->operating = (hfi_vec_t){bb.y, q};
		s->axial = bb.x;
		s->lag = t->mid * r;
		t->mid = 0;
		t->g = a0;
		t->fresh = true;
		if (t->samples >= 8 && !s->probing) {
			adjust(s, c, pu - q * pk, 16.f);
		}
		t->positive = t->negative = t->sum = t->dc = t->base = (hfi_vec_t){0};
		t->volt_sum = 0;
	}
}

// The conventional negative sequence rotates at 2*theta. The slot terms
// at -4 and -10 appear at -6 and -12 after rotating into the estimated
// frame. Their slopes can locally cancel the 2*theta restoring slope.
// Subtract the predicted transverse ripple. With low-side shunts the
// longitudinal response supplies a second constraint near those folds.
static float slot_error(hfi_sat_t *s, const hfi_settings_t *c, float d, float q, hfi_vec_t volts, float peak,
		float y, float gap) {
	hfi_carrier_t *t = &s->carrier;
	float delay = (long_pulse(s, c) ? 1.5f : 3.f) * s->speed * c->dt;
	bool inverted = s->cal.mode == HFI_AXIS_SIX && s->saliency < -.018f && s->cal.a > .024f;
	float phase = 6.f * (s->angle - delay) + (inverted ? .43f : .7f) * q;
	float b1 = (inverted ? 1.65f : .95f) * s->cal.b;
	float b2 = s->cal.mode == HFI_AXIS_SIX ? 0.f : 1.65f * fabsf(b1);
	hfi_vec_t u = unit(phase);
	float c2 = 2.f * u.x * u.x - 1.f;
	float ey;
	if (s->cal.mode == HFI_AXIS_SIX && !inverted) {
		// Approximate the loaded sixth harmonic by rotating and scaling
		// the zero-load phasor by (1 + j x)^2. x is q flux in PM units.
		float x = clip(q * t->armature, -1.2f, 1.2f);
		hfi_vec_t z = unit(6.f * (s->angle - delay));
		ey = y + b1 * ((1.f - x * x) * z.y + 2.f * x * z.x);
	} else {
		ey = y + b1 * unit(phase + .23f * q).y + b2 * 2.f * u.y * u.x;
	}
	float dy = gap - .25f * (6.f * b1 * u.x + 12.f * b2 * c2);
	float g = peak / max_f(volts.x, t->min_run);
	float dx = 0.f, ex = 0.f;
	if (long_pulse(s, c) && !inverted) {
		hfi_vec_t v = unit(phase - .43f * q);
		float tr = .83f * (b1 * v.x + b2 * (2.f * v.x * v.x - 1.f));
		g /= max_f(.5f, 1.f + .24f * d);
		if (t->ng < 32 && fabsf(q) < .075f && ++t->ng > 6) {
			t->tref += (g / (1.f + tr) - t->tref) / (t->ng - 6);
		}
		if (t->ng > 12 && t->tref > 0.f) {
			ex = clip(g / t->tref - 1.f - tr + .006f * q * q, -.016f, .016f);
			dx = .17f * q - 5.f * b1 * v.y - 22.f * b2 * v.x * v.y;
		}
	}
	t->rho = (hfi_vec_t){ex, ey};
	t->operating = (hfi_vec_t){g, q};
	t->fresh = true;
	float x = .18f;
	return (dy * ey + x * dx * ex) / max_f(dy * dy + x * dx * dx, .015f);
}

static void track_axis(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t v0, hfi_vec_t v7) {
	bool low = long_pulse(s, c);
	if (low) {
		// Average across opposite peaks. At a repeated sign the previous
		// midpoint is valid for one more tick. Every doublet has both signs.
		if (!s->pending.volts || (s->wind && !s->prev.volts)) {
			s->current = v0;
		} else if (s->prev.volts * s->pending.volts < 0.f) {
			s->current = scale(add(v0, s->peak), .5f);
		}
	} else if (!s->pending.volts && !s->stage) {
		// On a running handoff there is no preceding V7 or peak yet.
		// A zero current here causes the PI to reapply the entire step.
		s->current = v0;
	} else {
		s->current = scale(add(v7, s->pending.volts ? v0 : s->peak), .5f);
	}
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (s->prev.volts) {
		hfi_vec_t mid = scale(add(s->end, low ? v0 : v7), .5f);
		int slot = low ? 0 : s->stage & 3;
		hfi_vec_t raw = sub(s->peak, mid);
		if (low) {
			mid = s->wind ? scale(add(mid, s->peak), .5f) : s->current;
		}
		t->input.raw = raw;
		t->input.current = mid;
		t->input.axis = s->prev.axis;
		t->ready = slot + 1;
		t->settling = t->index != 0;
	} else {
		t->ready = 1;
	}
	t->input.volts = s->prev.volts;
	s->end = low ? s->peak : v7;
	s->peak = v0;
}

static void reduce_axis(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	bool low = long_pulse(s, c);
	hfi_vec_t voltage = low ? add(t->voltage[0], t->voltage[1]) : t->voltage[1];
	t->input.duty = scale(sub(t->base, voltage), .5f);
	t->base = low ? voltage : t->voltage[0];
	if (!t->input.volts) {
		// The first pair has no earlier pulse. Use this otherwise
		// idle reduction to prepare the coefficients after a scan
		// or a running handover, before any angle update can use them.
		if (t->half_inv_current == 0.f) {
			prepare_axis(s, c);
		}
		return;
	}
	int slot = t->ready - 1;
	hfi_pair_t old = s->pairs[slot];
	s->pairs[slot] = t->input;
	// Pair only opposite pulses at the same point of the waveform.
	// This rejects the V0/V7 pedestal as well as linear current slew.
	if (old.volts * t->input.volts < 0.f) {
		float sign = t->input.volts > 0.f ? 1.f : -1.f;
		hfi_vec_t ax = conj_v(scale(add(t->input.axis, old.axis), .5f));
		hfi_vec_t z = mul(ax, scale(sub(t->input.raw, old.raw), .5f * sign));
		hfi_vec_t v = mul(ax, scale(sub(t->input.duty, old.duty), .5f * sign));
		hfi_vec_t i = mul(ax, scale(add(t->input.current, old.current), t->half_inv_current));
		float expected = .5f * c->dt * fabsf(t->input.volts) / c->ld;
		if (z.x > .08f * expected) {
			s->missing = 0;
			// The odd-in-load term is the mixed energy derivative.
			float k = s->cal.a ? s->cal.a : s->cross;
			bool slots = slot_axis(s);
			// Bound the extrapolation beyond the fitted current. On
			// strongly salient motors the tilt can change sign as
			// the q axis saturates. Keep the correction finite.
			float q2 = min_f(i.y * i.y, 1.f);
			float harmonic = 0.f;
			if (s->cal.mode == HFI_AXIS_SIX || !slots) {
				k *= 1.04f - .08f * q2;
				if (s->cal.a < -.005f && s->saliency < .29f) {
					float r = -t->load_shape;
					float chi = fabsf(i.y * r);
					k += .062f * r * max_f(0.f, min_f(2.1f, chi) - .44f) + .42f * i.x;
				} else if (s->cal.a < 0.f) {
					// As q saturates, the mixed slope can change sign.
					// Normalize load by the PM flux and roll off before
					// the predicted correction overwhelms the signal.
					float r = -t->load_shape;
					float x = clip(i.y * r, -2.1f, 2.1f);
					float x2 = x * x;
					float high = (low ? .19f : .17f) + .20f * max_f(0.f, t->dead_ratio - .495f)
							- .03f * max_f(0.f, fabsf(x) - 1.05f);
					k *= .58f;
					k += (high * r - k) * x2 / (x2 + .78f);
					if (s->cal.b != 0.f) {
						float phase = s->angle - (low ? 1.5f : 3.f) * s->speed * c->dt;
						hfi_vec_t u = unit(6.f * phase);
						float si = 1.15f * (3.f * x2 / (x2 + .36f) - 1.f);
						float co = .88f * x * (2.f - .61f * x2);
						harmonic = s->cal.b * (si * u.y - co * u.x);
					}
				} else {
					k += t->load_shape * (q2 - .17f);
					// Limit the slot correction to one reference current,
					// as for q2. A voltage-limited probe can be much
					// smaller than the torque command.
					k += t->tilt * clip(fabsf(i.y) - .55f, 0.f, .45f);
				}
			} else {
				k *= 1.f + .18f * q2;
			}
			float gap = max_f(s->saliency, .075f);
			float y = z.y / z.x - k * i.y - harmonic;
			if (low) {
				float dead = v.y / max_f(t->min_run * running_level(s), v.x);
				y -= t->dead_ratio * dead;
			}
			if (s->wind) {
				// The rotating field supplies the angle. The calibration
				// needs only the transverse response and the q current.
				t->rho.y = y;
				t->operating.y = i.y;
				t->fresh = true;
				return;
			}
			float err = slots ? slot_error(s, c, i.x, i.y, v, z.x, y, max_f(.06f, gap + .15f * i.x)) : y / gap;
			if (t->settling) {
				err *= .65f;
			}
			// One opposite edge per doublet, plus half the boundaries.
			adjust(s, c, err, low ? 4.f / 3.f : 1.75f);
		} else if (++s->missing >= 12) {
			s->status = HFI_NO_RESPONSE;
		}
	}
}

// Two turns in seven half periods. The prime period interchanges zero
// vectors on the next turn and avoids a permanently phase-locked rectangle.
static const hfi_vec_t polygon[7] = {{1.f, 0.f}, {-.222520934f, .974927912f}, {-.900968868f, -.433883739f},
		{.623489802f, -.781831482f}, {.623489802f, .781831482f}, {-.900968868f, .433883739f},
		{-.222520934f, -.974927912f}};

HFI_INLINE void demodulate(hfi_carrier_t *t, hfi_vec_t u, hfi_vec_t y) {
	t->positive = add(t->positive, mul(y, conj_v(u)));
	t->negative = add(t->negative, mul(y, u));
}

static void track_spatial(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t d) {
	hfi_carrier_t *t = &s->carrier;
	float q = clip(t->operating.y, -1.f, 1.f);
	float e;
	if (s->cal.mode == HFI_SLOTS) {
		// In the stator the winding/slot term rotates at -4 theta. In
		// the rotor frame it becomes -6 theta. Remove the load-dependent
		// center of the locus before observing its phase.
		hfi_vec_t d3 = mul(d, mul(d, d));
		hfi_vec_t d6 = mul(d3, d3);
		hfi_vec_t center = {-s->cal.b * .333333f * q * q, s->cal.a * q};
		float tr = t->g * (1.f - .5f * t->rho.x);
		if (t->ng < 10 && fabsf(q) < .1f) {
			t->tref += (tr - t->tref) / (++t->ng);
		}
		float q2 = s->cal.b;
		float td = t->ng < 3 ? 0 : tr / t->tref - 1.f - q2 * q * q;
		td = clip(td, -.14f, .14f);
		hfi_vec_t v = mul(d6, sub(t->rho, center));
		float angle = 1.35f * c->lq * c->current * q / c->flux;
		e = (-(v.y + angle * v.x) / .10f + 8.f * q * td) / (1.f + 1.6f * q * q);
	} else {
		// Preserve the observed tilt near the upper calibration knot.
		// A reversed slope can cross through zero and continue beyond
		// the reference current. A small cubic on a short probe range
		// needs a later knee. Bound the result past the axial crossing.
		float b = s->cal.b;
		float k = 2.f;
		if (s->cal.a < 0.f && b > 0.f) {
			q = clip(t->operating.y, -3.5f, 3.5f);
			k = min_f(2.f, .18f + .75f * b);
			b *= (1.f + .35f * k) * (1.f / 1.7f);
		}
		float tilt = q * (s->cal.a + b * q * q / (1.f + k * q * q));
		tilt = clip(tilt, -.83f, .83f);
		hfi_vec_t err = mul(t->rho, unit(-2.f * tilt));
		e = .5f * err.y / max_f(length(err), .05f);
	}
	adjust(s, c, e, 7.f);
}

HFI_INLINE hfi_vec_t ripple(hfi_vec_t *history, hfi_vec_t sample, hfi_vec_t error) {
	return sub(scale(sub(scale(history[0], 2.f), add(history[1], sample)), .25f), error);
}

static void code_term(hfi_carrier_t *t, hfi_vec_t x, hfi_vec_t y) {
	demodulate(t, x, y);
	t->gain2 += dot(x, x);
	t->mix = add(t->mix, mul(x, x));
}

static uint32_t scramble(hfi_carrier_t *t) {
	uint32_t x = t->rand ? t->rand : 0x9e3779b9u;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	t->rand = x;
	return x;
}

static void track_carrier(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t v0, hfi_vec_t v7) {
	hfi_carrier_t *t = &s->carrier;
	// Unit DC gain and a zero at the carrier, with equal total weight
	// on the two shunt sampling instants.
	float c1 = polygon[1].x;
	float m = 1.f - 2.f * c1;
	hfi_vec_t outer = add(v0, t->seven[0]);
	hfi_vec_t inner = add(v7, t->zero[0]);
	if (hfi_sat_low_side(c)) {
		outer = add(v0, t->zero[1]);
		inner = scale(t->zero[0], -2.f * c1);
		s->current = t->samples > 1 ? scale(add(outer, inner), .5f / (1.f - c1)) : v0;
	} else {
		s->current = t->samples ? scale(add(outer, scale(inner, m)), .25f / (1.f - c1)) : v0;
	}
	t->fresh = false;
	// Use the actual voltage even for the regular polygon during
	// commissioning. A coded step need not visit every vertex once.
	if (t->samples > 1) {
		hfi_vec_t a = s->prev.axis;
		hfi_vec_t b = s->pending.axis;
		hfi_vec_t z;
		if (hfi_sat_low_side(c)) {
			z = scale(sub(add(t->edge, b), scale(a, 2.f * c1)), .5f / (1.f - c1));
		} else {
			z = scale(add(add(mul(b, polygon[1]), a), scale(add(mul(a, polygon[1]), b), m)),
					.25f / (1.f - c1));
		}
		float k = .639524004f * s->prev.volts * (t->g > 0 ? t->g : c->dt / (c->ld + c->lq));
		s->current = sub(s->current, scale(z, k));
	}
	t->edge = s->prev.axis;
	t->ready = 1;
	t->fresh = t->samples >= 3 && t->count == 6;
}

static void reduce_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t reg0, reg7 = {0};
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t v7 = s->sample[1].ab;
	t->fresh = false;
	hfi_vec_t x = add(t->voltage[0], t->voltage[1]);
	reg0 = scale(sub(t->div[0], x), .25f);
	t->div[0] = x;
	if (!hfi_sat_low_side(c)) {
		hfi_vec_t z = add(t->lag0, t->voltage[1]);
		reg7 = scale(sub(t->div[1], z), .25f);
		t->div[1] = z;
		t->lag0 = t->voltage[0];
	}
	if (t->samples >= 3) {
		hfi_vec_t a = ripple(t->zero, v0, s->artifact[0]);
		code_term(t, reg0, a);
		if (!hfi_sat_low_side(c)) {
			code_term(t, reg7, ripple(t->seven, v7, s->artifact[1]));
		}
		t->base = add(t->base, s->current);
		if (++t->count == 7) {
			float inv = 1.f / max_f(1.e-8f, t->gain2);
			hfi_vec_t h = scale(t->mix, inv);
			hfi_vec_t y = sub(t->positive, mul(conj_v(h), t->negative));
			t->negative = sub(t->negative, mul(h, t->positive));
			t->positive = y;
			// The two regressors coincide if all voltages lie on one line.
			float diversity = 1.f - dot(h, h);
			float k = t->gain2 * diversity;
			float expected = k * .5f * c->dt / c->ld;
			t->mix = (hfi_vec_t){0};
			t->gain2 = 0;
			float mag = length(t->positive);
			if (diversity > .05f && mag > .20f * expected && mag > 1e-6f) {
				s->missing = 0;
				hfi_vec_t d = unit(s->angle - (hfi_sat_low_side(c) ? 4.f : 4.5f) * s->speed * c->dt);
				hfi_vec_t axis = conj_v(d);
				// Divide by conj(positive) to remove isotropic gain and
				// common temporal phase lag before rotating into dq.
				hfi_vec_t rho = scale(mul(t->positive, t->negative), 1.f / (mag * mag));
				t->rho = mul(mul(axis, axis), rho);
				t->g = mag / max_f(k, 1.e-8f);
				t->operating = mul(axis, scale(t->base, 1.f / (7.f * c->current)));
				t->fresh = true;
				if (!s->probing) {
					track_spatial(s, c, d);
				}
			} else if (++s->missing >= 3) {
				s->status = HFI_NO_RESPONSE;
			}
			t->positive = t->negative = t->base = (hfi_vec_t){0};
			t->count = 0;
		}
	} else {
		t->samples++;
	}
	t->zero[1] = t->zero[0];
	t->seven[1] = t->seven[0];
	t->zero[0] = v0;
	t->seven[0] = v7;
}

// Two opposite excursions in the estimated q direction. Each measures
// the incremental q reluctance at a different current. Together they
// measure both the slope and curvature of the magnetization law.
static void track_curvature(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t v0, hfi_vec_t v7) {
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (hfi_sat_low_side(c) || !s->probing) {
		v7 = t->zero[0];
		t->zero[0] = v0;
	}
	if (!s->pending.volts) {
		s->current = v0;
		return;
	}
	int stage = s->stage - (s->probing ? 0 : 1);
	if (!s->probing && (stage < 1 || stage > 4)) {
		s->current = v0;
		return;
	}
	if (s->probing && hfi_sat_low_side(c)) {
		if (stage == 0) {
			s->current = v0;
		}
		if (stage < 3) {
			return;
		}
		stage -= 2;
	} else if (s->probing) {
		if (stage == 0 || stage == 1) {
			s->current = v7;
			return;
		}
		if (stage == 6) {
			return;
		}
		stage--;
	}
	if (!s->probing) {
		s->current = (stage & 1) ? v7 : v0;
	}
	t->seven[0] = v7;
	t->ready = stage;
}

static void reduce_curvature(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t u = s->prev.axis;
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t v7 = t->seven[0];
	hfi_vec_t v = t->voltage[0];
	if (hfi_sat_low_side(c) || !s->probing) {
		v = add(v, t->voltage[1]);
	}
	int gap = s->probing ? 0 : t->index;
	int stage = t->ready;
	if (stage & 1) {
		t->mid = dot(u, v7);

		s->peak = sub(v0, v7);
		t->base = v;
	} else {
		t->mid = (t->mid + dot(u, v0)) * .5f;
		hfi_vec_t excursion = scale(add(s->peak, sub(v7, v0)), .5f);
		hfi_vec_t excite = scale(mul(sub(t->base, v), conj_v(u)), .5f);
		float flux = excite.x;
		if (stage == 2) {
			t->positive = mul(excursion, conj_v(u));
			t->volt_sum = flux;
			s->end = scale(u, t->mid);
			return;
		}
		t->negative = mul(excursion, conj_v(u));
		float sign = t->flip ? -1.f : 1.f;
		float va = t->volt_sum;
		float vb = -flux;
		float volts = sign * .5f * (va + vb);
		float peak = sign * .5f * (t->positive.x - t->negative.x);
		float q = .5f * (t->mid + dot(u, s->end)) / c->current;
		float center = .5f * (t->positive.x + t->negative.x);
		float shift = .5f * (va - vb);
		if (volts < .3f * s->prev.volts || peak < .02f * c->current) {
			if (++s->missing >= 10) {
				s->status = HFI_NO_RESPONSE;
			}
			return;
		}
		s->missing = 0;
		float m = peak / volts;
		t->g = m;
		float e = 2.f * (center - shift * m) * c->current / (peak * peak);
		if (t->ng < 16 && fabsf(q) < .06f) {
			t->tref += (m - t->tref) / (++t->ng);
		}
		t->operating.x = dot(u, (hfi_vec_t){-s->current.y, s->current.x}) / c->current;
		t->operating.y = q;
		t->rho = (hfi_vec_t){m, e};
		t->fresh = true;
		if (!s->probing && t->ng >= 3 && s->status == HFI_TRACKING) {
			float a = s->cal.a, q2 = q * q;
			float h = s->saturation - 3.f * s->cross;
			float b = clip(.25f * h, -.03f, .03f) - .40f * a * a;
			float g0 = hfi_sat_low_side(c) ? .075f : .24f;
			a -= b * g0;
			float slope = max_f(.08f, 3.f * (s->cal.b ? s->cal.b : s->cross));
			float r1 = (m / t->tref - 1.f) - q2 * (a + b * q2);
			float response = 1.f + a * q2;
			if (!(response > .05f)) {
				s->status = HFI_OUT_OF_RANGE;
				return;
			}
			float r2 = e - 2.f * q * (a + 2.f * b * q2) / response;
			float wt = .06f;
			adjust(s, c, (q * r1 + wt * r2) / (slope * (q2 + wt)), 4.f + gap);
		}
	}
}

// Positive d current increases the incremental saliency. A fixed value
// can place a phase right on a zero crossing, so also consider the PWM
// ripple seen by each leg. Search four feasible currents on the same iq
// line. Penalize lost sign margin in proportion to how much that phase
// contributes to transverse current, and penalize motion of the bias.
static float steer(const hfi_sat_t *s, const hfi_settings_t *c) {
	float id = s->id_target / c->current;
	float iq = clip(s->target / c->current, -1.f, 1.f);
	float p = c->run * c->dt / (2.f * c->ld * c->current);
	float peak = (hfi_sat_low_side(c) ? 1.65f : 1.f) * p;
	float room = sqrtf(max_f(0.f, .90f * .90f - iq * iq));
	float limit = clip(room - (hfi_sat_low_side(c) ? 2.15f : 1.28f) * p - .035f, 0.f, .38f);
	float high = .24f;
	float active = clip(max_f(fabsf(iq) * 30.f, (fabsf(s->speed) - 5.f) * .2f), 0.f, 1.f);
	limit = min_f(limit, high) * active;
	float k = min_f(c->dt * 1000.f, 1.f);
	// With no available bias all four candidates are zero.
	if (limit == 0.f) {
		return c->current * (id - k * id);
	}
	// At some angles the slot ripple cancels the positive slope of
	// the longitudinal saliency. Spend bias current near these folds.
	hfi_vec_t e = unit(s->angle);
	float c3 = e.x * (4.f * e.x * e.x - 3.f);
	float c6 = 2.f * c3 * c3 - 1.f;
	float stress = s->cal.b < 0.f ? -c6 : c6;
	float low = .13f;
	float urgency = clip((fabsf(s->speed) - 5.f) * .12f, 0.f, 1.f);
	float desired = low + (high - low) * max_f(urgency, clip((stress + .25f) * 1.5f, 0.f, 1.f));
	desired = min_f(desired, limit);
	float d[3] = {e.x, -.5f * e.x + SQRT3_BY_2 * e.y, -.5f * e.x - SQRT3_BY_2 * e.y};
	float q[3] = {-e.y, .5f * e.y + SQRT3_BY_2 * e.x, .5f * e.y - SQRT3_BY_2 * e.x};
	float inv[3];
	for (int i = 0; i < 3; i++) {
		inv[i] = 1.f / (peak * fabsf(d[i]) + .022f);
	}
	float best = 1.e6f, pick = 0.f;
	float dweight = hfi_sat_low_side(c) ? clip((fabsf(iq) - .105f) * 7.f, 0, 1) : 1.f;
	float weight = .016f + (.19f - .016f) * dweight;
	const float candidates[] = {0.f, .5f * limit, limit, desired};
	int count = desired == limit ? 3 : 4;
	for (int j = 0; j < count; j++) {
		float candidate = candidates[j];
		float a = desired - candidate, b = id - candidate;
		float cost = a * a + .25f * b * b;
		for (int i = 0; i < 3; i++) {
			float center = candidate * d[i] + iq * q[i];
			float exposure = q[i] * clip(1.25f - fabsf(center) * inv[i], 0.f, 1.f);
			cost += weight * exposure * exposure;
		}
		if (cost < best) {
			best = cost;
			pick = candidate;
		}
	}
	return c->current * (id + k * (pick - id));
}

// Keep the carrier-free current in the PI interrupt. Fit the angle at
// the opposite edge once the second PWM compare is already committed.
// Both reductions use the same pair of raw ADC values.
static void reduce_sample(hfi_sat_t *s, const hfi_settings_t *c) {
	if (axis_mode(s->cal.mode)) {
		reduce_axis(s, c);
	} else if (s->cal.mode == HFI_ECHO) {
		reduce_echo(s, c);
	} else if (HFI_SAT_EXTENDED && s->cal.mode == HFI_CURVATURE) {
		reduce_curvature(s, c);
	} else if (HFI_SAT_EXTENDED) {
		reduce_carrier(s, c);
	}
	s->carrier.ready = 0;
}

void hfi_sat_sample(hfi_sat_t *s, const hfi_settings_t *c) {
	if (!hfi_sat_active(s)) {
		return;
	}
	if (s->next != SAMPLE) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	s->next = VOLTAGE;
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t v7 = s->sample[1].ab;
	if (s->status == HFI_ACQUIRING) {
		hfi_sweep_t *w = &s->scan;
		if (hfi_sat_low_side(c)) {
			low_visit(s);
		} else if (!w->sent) {
			s->current = v0;
		} else {
			int h = s->sweep.stage ? 2 * s->sweep.stage - 2 : 4 * s->sweep.width;
			visit(s, s->sample[1], h);
			visit(s, s->sample[0], h + 1);
		}
		if (w->complete) {
			// A stationary probe skips the motion fit. Combine its four
			// blocks here to leave time for bridge shutdown at V7.
			s->sweep.delta = motion(s, c);
			if (s->probing && !s->follow_axis && !combine(s, c)) {
				s->status = HFI_INCONCLUSIVE;
			}
		}
		return;
	}
	if (HFI_SAT_EXTENDED && !s->pending.volts && (s->cal.mode == HFI_SLOTS || s->cal.mode == HFI_ROTATING) &&
			!s->probing && s->status == HFI_TRACKING) {
		s->carrier.fresh = false;
		s->carrier.samples = 0;
		s->current = v0;
	} else if (s->cal.mode == HFI_ECHO) {
		echo_axis(s, v0);
	} else if (axis_mode(s->cal.mode)) {
		if (s->probing) {
			s->current = v0;
		} else {
			track_axis(s, c, v0, v7);
		}
	} else if (HFI_SAT_EXTENDED && s->cal.mode == HFI_CURVATURE) {
		track_curvature(s, c, v0, v7);
	} else if (HFI_SAT_EXTENDED) {
		track_carrier(s, c, v0, v7);
	} else {
		s->current = v0;
	}
	s->prev = s->pending;
	if (s->carrier.ready) {
		s->carrier.phase = s->angle;
	}
	s->angle += c->dt * s->speed;
	utils_norm_angle_rad(&s->angle);
	if (HFI_SAT_EXTENDED && s->status == HFI_SETTLING) {
		if (s->carrier.ng >= (s->cal.mode == HFI_SLOTS ? 10 : 16)) {
			s->status = HFI_TRACKING;
		} else if (++s->sweep.stage > 520) {
			s->status = HFI_NO_RESPONSE;
		}
	}
}

static float level(int h, int n) {
	if (h < 2 * n) {
		return h < n ? 1.f : -1.f;
	}
	if (h == 2 * n || h == 4 * n + 1) {
		return 0;
	}
	return h <= 3 * n ? -1.f : 1.f;
}

HFI_COLD bool hfi_sat_valid(const hfi_settings_t *c, hfi_cal_t cal) {
	return c && c->low_side == hfi_sat_low_side(c) && finite_f(c->resistance) && c->resistance >= 0.f &&
			finite_f(c->dt) && c->dt >= 1e-6f && c->dt <= .01f && c->dt * .5f > c->deadtime &&
			finite_f(c->current) && c->current >= .01f && c->current <= 1e5f &&
			finite_f(c->sample_limit) && c->sample_limit > 0.f &&
			finite_f(c->ld) && c->ld >= 1e-9f && c->ld <= c->lq && finite_f(c->lq) && c->lq <= 10.f &&
			finite_f(c->flux) && c->flux >= 1e-8f && c->flux <= 100.f && finite_f(c->deadtime) && c->deadtime >= 0 &&
			finite_f(c->gain) && c->gain > 0 && finite_f(c->startup) && c->startup > 0 && finite_f(c->run) &&
			c->run > 0 && finite_f(cal.a) && finite_f(cal.b) && fabsf(cal.a) < 100.f && fabsf(cal.b) < 100.f &&
			(HFI_SAT_EXTENDED ? (unsigned)cal.mode <= HFI_AXIS_SIX
							  : axis_mode(cal.mode) || cal.mode == HFI_ECHO);
}

// In a long torque-free pause monitor the rotor with complete, flux-
// balanced groups. A torque request resumes continuous injection at once.
static bool idle_group(hfi_sat_t *s, const hfi_settings_t *c) {
	if (axis_mode(s->cal.mode) || s->probing || s->wind || s->status != HFI_TRACKING) {
		return false;
	}
	s->pace += min_f(1.f, 80.f * c->dt) * (s->speed - s->pace);
	if (fabsf(s->target) > .002f * c->current || fabsf(s->pace) > 5.f || fabsf(s->speed) > 38.f) {
		s->idle = s->burst = s->rest = 0;
		return false;
	}
	if (s->idle * c->dt < .015f) {
		s->idle++;
		return false;
	}
	hfi_carrier_t *t = &s->carrier;
	if (!s->rest) {
		bool end = s->cal.mode == HFI_CURVATURE ? s->stage == 0 : t->fresh;
		int span = s->cal.mode == HFI_CURVATURE ? 8 : 16;
		if (s->burst < span || !end) {
			s->burst++;
			return false;
		}
		s->rest = (int)min_f(.004f / c->dt, 3.f * s->burst);
		s->rest -= (s->rest * (int)(scramble(t) >> 29)) / 32;
		if (s->rest < 1) {
			s->rest = 1;
		}
		s->burst = 0;
		if (s->cal.mode == HFI_ECHO) {
			t->samples = 0;
		}
	}
	s->pending.volts = 0;
	s->speed *= 1.f - min_f(20.f * c->dt, 1.f);
	s->rest--;
	return true;
}

HFI_COLD static void pulse_scan(
		hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	hfi_sweep_t *w = &s->scan;
	if (w->complete) {
		return;
	}
	// Inductance measured during detection can exceed the one seen by
	// a single half-period pulse. Range four diameters at half voltage
	// first. Leave a quiet cycle and discard the pilot before the DFT.
	if (w->sent == 4 && !s->sweep.stage && !s->sweep.scale) {
		float peak = sqrtf(w->peak_squared);
		float target = (hfi_sat_low_side(c) ? .32f : .38f) * c->current;
		s->sweep.scale = peak > target ? target / peak : 1.f;
		restart_scan(s);
		*p = (hfi_pulse_t){0};
		return;
	}
	if (!w->sent && !w->primed) {
		float max_v = min_f(c->startup, (hfi_sat_low_side(c) ? .69f : .805f) * room);
		float base = 2.f * min_f(c->ld, c->lq) * c->current / c->dt;
		if (hfi_sat_low_side(c)) {
			if (c->ld < .45f * c->lq) {
				s->sweep.width = max_v > .16f * base ? 2 : 4;
			} else {
				s->sweep.width = max_v > .22f * base ? 2 : max_v > .105f * base ? 4 : 6;
			}
		} else {
			s->sweep.width = max_v > .40f * base ? 1
					: max_v > .20f * base        ? 2
					: max_v > .13f * base        ? 3
					: max_v > .10f * base        ? 4
												 : 5;
		}
		float loss = c->resistance * c->dt / c->ld;
		float span = .60f - (c->ld > .87f * c->lq ? .07f * clip((loss - .235f) * 9.f, 0, 1) : 0.f);
		if (s->prior.count) {
			span *= s->prior.boost;
			if (s->sweep.width > 1 && s->prior.boost != 1.f &&
					length(s->prior.second) > .06f * SCAN * s->prior.amplitude) {
				// Both peaks must land on V0 with low-side shunts.
				int max_width = hfi_sat_low_side(c) ? (c->ld < .45f * c->lq ? 4 : 6) : 5;
				while (s->sweep.width < max_width && s->sweep.width * max_v < span * base) {
					s->sweep.width += hfi_sat_low_side(c) ? 2 : 1;
				}
			}
		}
		if (s->sweep.width != (hfi_sat_low_side(c) ? 2 : 1)) {
			s->sweep.scale = 1.f;
		}
		p->volts = min_f(max_v, span * base / s->sweep.width) *
				(s->sweep.scale ? s->sweep.scale : .5f);
		// The new order can put consecutive excursions close together.
		// Leave room for the current tail of the preceding diameter.
		if (spread_start(s, c)) {
			p->volts *= .92f;
		}
	}
	if (!(p->volts > 0 && p->volts <= room)) {
		s->status = HFI_NO_ROOM;
		return;
	}
	if (hfi_sat_low_side(c)) {
		int width = s->sweep.width / 2;
		float peak = p->volts;
		int k = s->sweep.stage;
		if (!w->primed) {
			*down = (hfi_vec_t){peak, 0.f};
			w->primed = true;
			return;
		}
		if (!k) {
			int i = s->sweep.scale ? direction(s, c, w->sent) : 4 * w->sent;
			w->sent++;
			p->axis = (hfi_vec_t){utils_tab_cos_32_1[i], utils_tab_sin_32_1[i]};
		}
		*up = scale(p->axis, (k < width || k >= 3 * width) ? peak : -peak);
		if (++k == 4 * width) {
			if (w->sent < (s->sweep.scale ? SCAN : 4)) {
				int i = s->sweep.scale ? direction(s, c, w->sent) : 4 * w->sent;
				*down = scale((hfi_vec_t){utils_tab_cos_32_1[i], utils_tab_sin_32_1[i]}, peak);
			}
			k = 0;
		} else {
			*down = scale(p->axis, (k < width || k >= 3 * width) ? peak : -peak);
		}
		s->sweep.stage = k;
		return;
	}
	if (!s->sweep.stage) {
		int i = s->sweep.scale ? direction(s, c, w->sent) : 4 * w->sent;
		w->sent++;
		p->axis = (hfi_vec_t){utils_tab_cos_32_1[i], utils_tab_sin_32_1[i]};
	}
	int h = 2 * s->sweep.stage;
	*up = scale(p->axis, p->volts * level(h, s->sweep.width));
	*down = scale(p->axis, p->volts * level(h + 1, s->sweep.width));
	if (++s->sweep.stage > 2 * s->sweep.width) {
		s->sweep.stage = 0;
	}
}

static void pulse_axis(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	float v = min_f(c->run * (s->sweep.scale ? s->sweep.scale : 1.f), room);
	if (s->wind) {
		v = min_f(room, max_f(v, s->wind_voltage));
	}
	if (!s->wind && !s->probing) {
		float q = min_f(fabsf(s->target) / c->current, 1.f);
		float q2 = q * q;
		if (slot_axis(s)) {
			v *= 1.f - .40f * q2 * q2;
			if (long_pulse(s, c)) {
				float move = clip((fabsf(s->speed) - 6.f) * .075f, 0, 1);
				float load = clip((.195f - q) * 11.f, 0, 1);
				float factor = 1.f + .59f * load * move;
				v = min_f(v * factor, room);
			}
		} else if (long_pulse(s, c)) {
			float base = 2.f * c->ld * c->current / c->dt;
			v = min_f(v, base * .198f);
			v *= 1.f - .38f * q2 * q2;
		}
	}
	int k = s->stage;
	hfi_carrier_t *t = &s->carrier;
	if (!s->wind && !s->probing) {
		v *= running_level(s);
		const int active = 8;
		if (fabsf(s->target) > .002f * c->current || fabsf(s->speed) > 5.f) {
			t->samples = 0;
		} else if (t->samples * c->dt < .015f) {
			t->samples++;
		}
		if (t->samples * c->dt < .015f) {
			t->index = 0;
		} else if (t->index || k == 0) {
			t->index++;
			if (t->index > active && k == 0) {
				p->volts = 0;
				if (s->prev.volts) {
					// Return to the center of the ripple before coasting.
					float residual = (long_pulse(s, c) ? -.85f : .5f) * s->prev.volts;
					*up = scale(s->prev.axis, clip(residual, -room, room));
					for (int i = 0; i < 4; i++) {
						s->pairs[i].volts = 0.f;
					}
				}
				int quiet = (int)clip(.002f / c->dt, 1.f, 32.f);
				quiet -= (quiet * (int)(t->rand >> 29)) / 32;
				if (t->index >= active + quiet) {
					t->index = 0;
				}
				s->speed *= 1.f - min_f(8.f * c->dt, 1.f);
				return;
			}
		}
	}
	s->stage = (k + 1) & 7;
	p->axis = unit(s->angle + c->dt * s->speed);
	if (long_pulse(s, c)) {
		// Flux at V0 is the commanded peak. The down half leaves
		// 85% of it, even when two consecutive signs are equal.
		if ((k & 1) || s->wind || (scramble(t) & 1u)) {
			t->flip = !t->flip;
		}
		float a = min_f(s->wind ? v : .85f * v, room / 1.85f);
		p->volts = t->flip ? a : -a;
		float prev = clip(s->prev.volts, -a, a);
		*up = sub(scale(p->axis, p->volts), scale(s->prev.axis, .85f * prev));
		*down = scale(p->axis, -.15f * p->volts);
	} else {
		// Swap V0 and V7 on a zero step. Use a fixed four-cycle
		// cadence during the synchronous calibration measurement.
		if (!k) {
			t->count = s->wind ? 4 : 3 + ((scramble(t) >> 16) & 3);
			t->flip = !t->flip;
		}
		s->stage = k + 1 == t->count ? 0 : k + 1;
		if (!s->wind) {
			v *= .82f;
		}
		float signed_v = t->flip ? v : -v;
		p->volts = k ? signed_v : 0.f;
		*up = scale(p->axis, !k && !s->prev.volts && !s->wind ? .5f * signed_v : p->volts);
		*down = scale(p->axis, -signed_v);
	}
}

static void pulse_echo(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up) {
	hfi_pulse_t *p = &s->pending;
	int k = s->stage;
	if (s->probing && s->carrier.samples >= 160) {
		return;
	}
	if (k == 0) {
		hfi_carrier_t *t = &s->carrier;
		t->index = (t->index & 7) + 1;
		float q = max_f(fabsf(s->target) / c->current, min_f(length(s->current) / c->current, .96f));
		float h = 4.f;
		// The final chip of the previous group may still await V7.
		int group = (t->count + (t->ready == 4)) & 3;
		if (!group) {
			t->reduction = clip((q - .24f) / .39f, 0.f, 1.f);
			t->reduction = t->reduction * t->reduction * (3.f - 2.f * t->reduction);
		}
		unsigned index = (t->index - 1) / 4;
		float x = group - .5f * (h - 1);
		float rotation = (1.f - t->reduction) * x * (float)M_PI / h;
		if ((s->probing ? index : scramble(t) >> 16) & 1u) {
			rotation += (float)M_PI;
		}
		p->axis = unit(s->angle + 2.5f * c->dt * s->speed + rotation);
		hfi_vec_t tilt = unit(rotation);
		t->direction = tilt;
		float cq = q * tilt.x;
		float sq = q * fabsf(tilt.y);
		float roomi = 1.f;
		float maxr = sqrtf(max_f(0.f, roomi * roomi - cq * cq)) - sq;
		float scale = .56f + (.4f - .56f) * t->reduction;
		float pick = max_f(.155f, min_f(scale * maxr, .75f * (1.f - q)));
		p->volts = min_f(min_f(1.06f * c->run, room), pick * 2.f * c->ld * c->current / c->dt) * running_level(s);
	}
	// Headroom can shrink mid-group after a current step. The
	// demodulator regresses on actual applied volt-seconds.
	float volts = min_f(p->volts, room);
	*up = scale(p->axis, (k == 0 || k == 3) ? volts : -volts);
	s->stage = (k + 1) & 3;
}

static void pulse_curvature(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	int k = s->stage;
	if (s->probing) {
		hfi_carrier_t *t = &s->carrier;
		p->axis = unit(s->angle + .5f * (float)M_PI);
		p->volts = min_f(c->run, .265f * 2.f * c->lq * c->current / c->dt);
		float hold = c->resistance * c->current * t->bias;
		if (fabsf(hold) >= room) {
			s->status = HFI_NO_ROOM;
			return;
		}
		float step = t->bias * c->lq * c->current / c->dt;
		if (hfi_sat_low_side(c)) {
			float p0 = clip(step + .5f * hold, -room, room);
			float p1 = clip(-step + .5f * hold, -room, room);
			float pulse = min_f(p->volts, room - fabsf(hold));
			// Keep the first excursion clear of the ramp that
			// establishes the q operating point on long dead times.
			float a = hfi_sat_long_deadtime(c) ? .10f : .50f;
			float u = k == 2 ? a : k == 3 ? -1.f : k == 4 ? -a : k == 5 ? 1.f : 0.f;
			float y = k == 1 ? 1.f - a : k == 3 ? a - 1.f : 0.f;
			*up = scale(p->axis, k == 0 ? p0 : k == 6 ? p1 : hold + u * pulse);
			*down = scale(p->axis, k == 0 ? p0 : k == 5 ? p1 : k == 6 ? 0.f : hold + y * pulse);
		} else if (k == 0 || k == 5) {
			*up = *down = scale(p->axis, clip((k == 0 ? step : -step) + .5f * hold, -room, room));
		} else if (k != 6) {
			float v = min_f(p->volts, room - fabsf(hold));
			*up = scale(p->axis, hold + (k == 1 || k == 4 ? v : -v));
			*down = scale(p->axis, hold);
		}
		s->stage = k == 6 ? 0 : k + 1;
		return;
	}
	hfi_carrier_t *t = &s->carrier;
	// Redistribute equal volt-seconds between halves. With a long
	// blanking interval put the larger part before the hidden sample.
	float fraction = hfi_sat_long_deadtime(c) ? .80f : .20f;
	if (!k) {
		p->axis = unit(s->angle + 3.f * c->dt * s->speed + .5f * (float)M_PI);
		float load = max_f(fabsf(t->operating.y), fabsf(s->target) / c->current * .985f);
		float limit = max_f(.105f, .72f * (1.f - load));
		float norm = max_f(t->g, .5f * c->dt / c->lq);
		float cap = limit * c->current / norm;
		float req = clip(1.f - cap / c->run, 0.f, .70f);
		t->reduction += .82f * (req - t->reduction);
		p->volts = min_f(room, c->run * (1.f - t->reduction)) * running_level(s);
		t->flip = scramble(t) & 1;
		t->index = load > .43f ? 2 : 4;
	}
	float volts = min_f(p->volts, room / max_f(fraction, 1.f - fraction));
	float z = t->flip ? -volts : volts;
	float a = k == 1 ? 1.f - fraction : k == 2 ? -fraction : k == 3 ? fraction - 1.f : k == 4 ? fraction : 0.f;
	float b = k == 0 ? fraction : k == 1 ? fraction - 1.f : k == 2 ? -fraction : k == 3 ? 1.f - fraction : 0.f;
	*up = scale(p->axis, a * z);
	*down = scale(p->axis, b * z);
	s->stage = k + 1 >= 4 + t->index ? 0 : k + 1;
}

static void pulse_carrier(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	float v = min_f(c->run, room);
	int i = s->carrier.index;
	int j = i == 6 ? 0 : i + 1;
	int k = j == 6 ? 0 : j + 1;
	if (!s->probing && ++s->carrier.chip == 2) {
		s->carrier.chip = 0;
		uint32_t x = scramble(&s->carrier) >> 16;
		int step = (x & 1) ? 1 : -1;
		if (hfi_sat_low_side(c)) {
			j = (j + step + 7) % 7;
		} else {
			k = (k + step + 7) % 7;
		}
	}
	s->carrier.index = hfi_sat_low_side(c) ? j : k;
	if (HFI_SAT_EXTENDED && s->cal.mode == HFI_SLOTS && !s->probing) {
		hfi_carrier_t *t = &s->carrier;
		float load = max_f(fabsf(t->operating.y), fabsf(s->target) / c->current);
		float drive = c->run;
		if (hfi_sat_low_side(c)) {
			drive *= 1.f + .68f * clip((.55f - load) * 3.f, 0.f, 1.f);
		}
		float vmax = (2.f * c->ld * c->current / c->dt) *
				max_f(.13f, (hfi_sat_low_side(c) ? .86f : .74f) * (1.f - load));
		float factor = clip(1.f - vmax / drive, 0.f, .75f);
		t->reduction += .32f * (factor - t->reduction);
		v = min_f(room, drive * (1.f - t->reduction));
	}
	v *= running_level(s);
	p->axis = polygon[i];
	p->volts = v;
	float mag = v * .639524004f; // 1 / (2 sin(2 pi / 7))
	if (hfi_sat_low_side(c)) {
		*up = scale(polygon[i], mag);
		*down = scale(polygon[i], -mag);
	} else {
		*up = scale(sub(polygon[j], polygon[i]), mag);
		hfi_vec_t dx = sub(polygon[k], polygon[j]);
		if (dot(dx, dx) > 2.6f && mag * 1.95f > room) {
			mag = room / 1.95f;
		}
		*down = scale(dx, mag);
	}
}

void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	*up = *down = (hfi_vec_t){0};
	if (!hfi_sat_active(s)) {
		return;
	}
	if (s->next != VOLTAGE || !finite_f(s->target)) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	s->next = ADC_SEVEN;
	if (!finite_f(room) || room <= 0) {
		s->status = HFI_NO_ROOM;
		return;
	}
	if (s->status == HFI_ACQUIRING) {
		pulse_scan(s, c, room, up, down);
		return;
	}
	// During commissioning the next experiment selects its own probe.
	// Do not leave a half-applied spatial carrier between experiments.
	if (s->probing && axis_mode(s->cal.mode)) {
		return;
	}
	if (idle_group(s, c)) {
		return;
	}
	if (axis_mode(s->cal.mode)) {
		pulse_axis(s, c, room, up, down);
	} else if (s->cal.mode == HFI_ECHO) {
		pulse_echo(s, c, room, up);
	} else if (HFI_SAT_EXTENDED && s->cal.mode == HFI_CURVATURE) {
		pulse_curvature(s, c, room, up, down);
	} else if (HFI_SAT_EXTENDED) {
		pulse_carrier(s, c, room, up, down);
	} else {
		s->status = HFI_BAD_CONFIG;
	}
}
