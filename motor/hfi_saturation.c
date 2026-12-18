// SPDX-License-Identifier: GPL-3.0-or-later
// Nonlinear high-frequency injection.
#ifdef USE_STDPERIPH_DRIVER
#include "conf_general.h"
#endif
#include "hfi_saturation.h"
#include "hfi_window.h"
#include "utils_math.h"
#include "hfi_math.h"
#include <stddef.h>
#include <string.h>

#define TRACK_LIMIT .35f
#define SCAN 32
#define SCAN_RESET 0xffu
#define SCAN_SIGN_TURN .08f

enum { ADC_ZERO, SAMPLE, VOLTAGE, ADC_SEVEN };
enum { SLOT_ZERO_SAMPLES = 10, AXIAL_ZERO_SAMPLES = 16 };

// Keep small vector operations in registers even when building with -Os.
#define HFI_INLINE static inline __attribute__((always_inline))
// Configuration, scan, and startup helpers stay compact in Flash.
#if defined(__GNUC__) && !defined(__clang__)
#define HFI_COLD __attribute__((cold, noinline, optimize("Os", "fp-contract=off", "no-align-functions")))
#define HFI_HOT __attribute__((noinline, optimize("O2", "fp-contract=off")))
#define HFI_FAST __attribute__((noinline, optimize("O2", "fp-contract=off", \
		"no-align-functions", "no-reorder-blocks", "no-thread-jumps")))
#else
#define HFI_COLD __attribute__((cold, noinline))
#define HFI_HOT __attribute__((noinline))
#define HFI_FAST __attribute__((noinline))
#endif
#define HFI_NOINLINE __attribute__((noinline))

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

HFI_INLINE hfi_vec_t sq_v(hfi_vec_t a) {
	return (hfi_vec_t){a.x * a.x - a.y * a.y, 2.f * a.x * a.y};
}

// Shared fast atan2 from utils_math avoids duplicating the polynomial here.
HFI_INLINE float argument(hfi_vec_t v) {
	return utils_fast_atan2_call(v.y, v.x);
}

static HFI_NOINLINE hfi_vec_t unit(float angle) {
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

// Out-of-line copies of the hfi_math.h helpers for setup paths, where size
// matters more than a call. With -fipa-ra a call to a static function
// here only clobbers the registers that the function uses.
static HFI_NOINLINE float min_c(float a, float b) {
	return a < b ? a : b;
}

static HFI_NOINLINE float max_c(float a, float b) {
	return a > b ? a : b;
}

static HFI_NOINLINE float clip(float x, float lo, float hi) {
	if (x < lo) {
		x = lo;
	}
	if (x > hi) {
		x = hi;
	}
	return x;
}

static HFI_NOINLINE float clip01(float x) {
	return clip(x, 0.f, 1.f);
}

static HFI_NOINLINE hfi_vec_t align_half(hfi_vec_t v, hfi_vec_t ref, float *angle) {
	float a = .5f * argument(v);
	hfi_vec_t u = unit(a);
	if (dot(u, ref) < 0.f) {
		a += (float)M_PI;
		u = scale(u, -1.f);
	}
	if (angle) {
		*angle = a;
	}
	return u;
}

// 2-term Taylor rotation (< 6.5e-5 error for |a| <= 0.60, < 1e-6 for |a| <= 0.30).
HFI_INLINE hfi_vec_t tiny_rot2(float a) {
	float a2 = a * a;
	return (hfi_vec_t){
		1.f + a2 * (-.5f + a2 * (1.f / 24.f)),
		a * (1.f + a2 * (-1.f / 6.f + a2 * (1.f / 120.f)))
	};
}

// 3-term Taylor rotation (< 9.2e-5 error for |a| <= 1.2, < 2e-6 for |a| <= 0.75).
HFI_INLINE hfi_vec_t tiny_rot3(float a) {
	float a2 = a * a;
	return (hfi_vec_t){
		1.f + a2 * (-.5f + a2 * (1.f / 24.f - a2 * (1.f / 720.f))),
		a * (1.f + a2 * (-1.f / 6.f + a2 * (1.f / 120.f - a2 * (1.f / 5040.f))))
	};
}

// 3-term Taylor rotation accurate to < 9.2e-5 for |a| <= 1.2 rad (better than
// utils_fast_sincos_better), falling back to unit() for larger angles.
static HFI_NOINLINE hfi_vec_t small_rot(float a) {
	if (UTILS_UNLIKELY(fabsf(a) > 1.2f)) {
		return unit(a);
	}
	return tiny_rot3(a);
}

// 2-term Taylor rotation for small slot/harmonic phase offsets, falling back to small_rot.
static HFI_NOINLINE hfi_vec_t rot2_near(float a) {
	if (UTILS_UNLIKELY(fabsf(a) > .55f)) {
		return small_rot(a);
	}
	return tiny_rot2(a);
}

// Compute unit(6 * angle) from the cached unit(s->angle_unit_ref)^6 when nearby.
static HFI_NOINLINE hfi_vec_t unit6_near(const hfi_sat_t *s, float angle) {
	float da = angle - s->angle_unit_ref;
	// Keep the sixth harmonic within the .55 radian limit of tiny_rot2.
	if (UTILS_LIKELY(s->angle_unit_valid && fabsf(da) <= .09f)) {
		hfi_vec_t e = s->angle_unit;
		hfi_vec_t e2 = sq_v(e);
		hfi_vec_t e3 = mul(e2, e);
		hfi_vec_t e6 = sq_v(e3);
		return mul(e6, tiny_rot2(6.f * da));
	}
	return unit(6.f * angle);
}

// Compute unit(phase + delta) using the cached unit vector when nearby.
HFI_INLINE hfi_vec_t unit_offset_inline(const hfi_sat_t *s, float phase, float delta) {
	float da = (phase - s->angle_unit_ref) + delta;
	if (UTILS_LIKELY(s->angle_unit_valid && fabsf(da) <= .9f)) {
		return mul(s->angle_unit, tiny_rot2(da));
	}
	return unit(phase + delta);
}

// Only axis synthesis inlines this rotation. The other paths share a
// single copy, evaluated at the sample or the predicted phase.
HFI_ICODE static HFI_FAST hfi_vec_t unit_offset(const hfi_sat_t *s, float phase, float delta) {
	return unit_offset_inline(s, phase, delta);
}

HFI_INLINE hfi_vec_t angle_offset(const hfi_sat_t *s, float delta) {
	return unit_offset(s, s->angle, delta);
}

// Word-wide zeroing in 0-wait-state RAM that avoids newlib-nano's byte memset in ISR.
FOC_ICODERAM static HFI_NOINLINE void clear_words(void *data, size_t bytes) {
#if defined(__arm__) && !defined(__clang__)
	unsigned char *p = data;
	unsigned char *end = p + bytes;
	if (bytes >= 32) {
		unsigned char *limit = end - 32;
		__asm__ volatile(
			"movs r2, #0\n\t"
			"movs r3, #0\n\t"
			"movs r4, #0\n\t"
			"movs r5, #0\n\t"
			"movs r6, #0\n\t"
			"movs r7, #0\n\t"
			"mov r8, r2\n\t"
			"mov r12, r2\n\t"
			"1:\n\t"
			"stmia.w %0!, {r2, r3, r4, r5, r6, r7, r8, r12}\n\t"
			"cmp %0, %1\n\t"
			"bls 1b\n\t"
			: "+&r"(p)
			: "r"(limit)
			: "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r12", "cc", "memory");
	}
	while (p < end) {
		__builtin_memset(p, 0, 4);
		p += 4;
	}
#else
	memset(data, 0, bytes);
#endif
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

// Positive finite encodings run from 1 to 0x7f7fffff. Bias the upper
// endpoint to INT32_MAX for a single signed range check.
HFI_INLINE bool positive_f(float x) {
	return (int32_t)(bits(x) + 0x00800000u) > 0x00800000;
}

// With positive constant bounds, binary32 encodings preserve order.
// Unsigned subtraction puts values below the lower bound outside
// the interval as well, so one comparison includes both endpoints.
HFI_INLINE bool positive_range(float x, float low, float high) {
	return bits(x) - bits(low) <= bits(high) - bits(low);
}

HFI_INLINE hfi_vec_t clarke(const float abc[3]) {
	return (hfi_vec_t){(2.f * abc[0] - abc[1] - abc[2]) * (1.f / 3.f), (abc[1] - abc[2]) * ONE_BY_SQRT3};
}

// Fold the gain imbalance into the two rows of the Clarke transform.
HFI_COLD static void prepare_clarke(hfi_sat_t *s) {
	float x = s->correction.x;
	float y = s->correction.y;
	s->clarke_m[0] = (1.f + x) * (1.f / 3.f);
	s->clarke_m[1] = y * ONE_BY_SQRT3;
	s->clarke_m[2] = y * (1.f / 3.f);
	s->clarke_m[3] = (1.f - x) * ONE_BY_SQRT3;
}

HFI_INLINE hfi_vec_t corrected_current(const hfi_sat_t *s, const float abc[3]) {
	const float *m = s->clarke_m;
	float a = 2.f * abc[0] - abc[1] - abc[2];
	float b = abc[1] - abc[2];
	return (hfi_vec_t){m[0] * a + m[1] * b, m[2] * a + m[3] * b};
}

HFI_COLD hfi_launch_t hfi_sat_motion(const hfi_settings_t *c, hfi_vec_t first, hfi_vec_t second,
		float rms, float width, hfi_motion_t *motion) {
	if (!motion || !c) {
		return HFI_WAIT;
	}
	*motion = (hfi_motion_t){0};
	if (!finite_f(width) || width < .003f || width > .005f || !finite_f(c->flux) || !(c->flux > 0.f)) {
		return HFI_WAIT;
	}
	float l1 = length(first), l2 = length(second);
	float e = .5f * (l1 + l2);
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
				fabsf(l1 - l2) < .55f * e)) {
		return apparent < 105.f ? HFI_USE_SCAN : HFI_WAIT;
	}
	float sign = delta < 0.f ? -1.f : 1.f;
	float gain = 1.f + delta * delta * (1.f / 24.f + (7.f / 5760.f) * delta * delta);
	motion->speed = speed;
	motion->vq = sign * e * gain;
	motion->angle = argument(second) + .5f * (delta - sign * (float)M_PI);
	utils_norm_angle_rad_call(&motion->angle);
	return HFI_USE_EMF;
}

// Use the detected phase-current limit as the unit for calibration.
// Reserve the full IR drop and keep Ld * I below the PM linkage.
// This is a commissioning calculation. Keep the result with the fit.
HFI_COLD float hfi_sat_reference(const hfi_settings_t *c, float limit, float volts) {
	if (!(limit > 0.f && volts > 0.f && c->ld > 0.f && c->dt > 0.f &&
			c->flux > 0.f && c->resistance >= 0.f)) {
		return 0.f;
	}
	// On highly salient machines a smaller excursion resolves the
	// axis. Keep enough current range to measure the tilt under load.
	bool salient = c->ld < .45f * c->lq;
	// In a voltage-limited scan use the width available on a retry.
	float width = hfi_sat_low_side(c) ? (salient ? 4.f : 6.f) : 8.f;
	float step = .40f * c->ld;
	if (salient) {
		step = min_c(step, max_c(.10f * c->ld, .035f * c->lq));
	}
	float slope = step / (.5f * c->dt * width);
	return min_c(limit, min_c(c->flux / c->ld, volts / (c->resistance + slope)));
}

HFI_COLD void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal) {
	hfi_sat_normalize_axes(&c->ld, &c->lq);
	// Standalone probes have a conservative bound. The FOC adapter
	// supplies the configured absolute current limit for normal drive.
	c->sample_limit = 4.f * c->current;
	// Volts for one per-unit current step across a half-period. A weak
	// spatial signal gets up to 2.6 times the carrier to recover SNR.
	float base = 2.f * min_c(c->ld, c->lq) * c->current / c->dt;
	float gap = fabsf(c->lq - c->ld) / max_c(c->ld, c->lq);
	// Above the knee of the d-axis saturation curve (HFI_AXIS_SIX), drop the
	// weak-saliency boost and keep the nominal flux step.
	float boost = cal.mode == HFI_AXIS_SIX ? 1.f : clip(.13f / max_c(gap, .05f), 1.f, 2.6f);
	c->startup = finite_f(bus) ? min_c(.40f * bus, .62f * base) : 0.f;
	c->run = cal.mode == HFI_CURVATURE ? min_c(.37f * bus, .36f * base)
			: min_c(.22f * bus, .145f * base * boost);
	if (cal.mode == HFI_AXIS && cal.b != 0.f) {
		c->run *= .57f;
	}
	c->gain = HFI_SAT_GAIN;
	c->run_scale = 1.f;
}

// In the axis measurement, d(iq / id) / d(angle) is approximately
// (Lq - Ld) / Lq. For equal angular information, the necessary pulse
// amplitude therefore falls as the inverse of the measured gap.
HFI_COLD static void start_level(hfi_sat_t *s, const hfi_settings_t *c) {
	float moving = 0.f;
	float trim = .30f;
	float gap = s->saliency;
	float inv_sal = 1.f / max_c(.05f, s->saliency);
	if ((axis_mode(s->cal.mode) && !slot_axis(s)) || s->cal.mode == HFI_ROTATING) {
		moving = clip(1.f - .11f * inv_sal, 0.f, s->cal.mode == HFI_ROTATING ? .30f : .70f);
		trim = clip(1.f - .038f * inv_sal, .20f, .90f);
	} else if (axis_mode(s->cal.mode)) {
		// The sixth and twelfth harmonics can oppose the main slope.
		// Bound their contribution using the same derivatives as slot_error.
		gap -= (s->cal.mode == HFI_AXIS ? 6.45f : 1.5f) * fabsf(s->cal.b);
		trim = clip(.16f + 1.6f * gap, .20f, .38f);
	}
	if (hfi_sat_low_side(c) && s->carrier.shape == HFI_PULSE_PAIR) {
		// Paired V0 samples cancel the common current. At a steady
		// hold we can average longer and use a quarter of the signal.
		float reserve = .06f / max_c(.02f, gap);
		moving = max_c(moving, clip(1.f - reserve, 0.f, .8f));
		trim = max_c(trim, clip(1.f - .25f * reserve, 0.f, .9f));
	}
	// A lower manual ceiling already accounts for some or all of the
	// desired reduction. Never compound it with the full automatic cut.
	if (c->run_scale > 0.f && c->run_scale < 1.f) {
		float inv = 1.f / c->run_scale;
		moving = max_c(0.f, 1.f - (1.f - moving) * inv);
		trim = max_c(0.f, 1.f - (1.f - trim) * inv);
	}
	s->level.elapsed = 0.f;
	s->level.trim = -.23f;
	s->level.moving = moving;
	s->level.extra = trim - moving;
	// This threshold depends only on the two limits set at startup.
	s->level.precise = moving + s->level.extra > .78f;
	s->level.inv_sal = inv_sal;
	s->level.noise = s->level.speed = s->level.target = s->level.age = 0.f;
	s->level.spread = 0.f;
	s->level.center = false;
	s->level.releasing = false;
}

static void configure_carrier(hfi_sat_t *s, const hfi_settings_t *c);
static bool adc_configure(hfi_sat_t *s, const hfi_settings_t *c);

// During the first zero-voltage pair the controller needs only the
// command, angle and pulse state. The penultimate priming V7 resets the full state.
HFI_COLD void hfi_sat_prime(hfi_sat_t *s, hfi_cal_t calibration) {
	clear_words(s, offsetof(hfi_sat_t, inv_l));
	s->carrier.shape = 0;
	s->cal = calibration;
}

HFI_COLD void hfi_sat_init(hfi_sat_t *s, hfi_cal_t calibration) {
	// This also runs on the observer-to-HFI crossing. The byte loop in
	// newlib-nano memset alone takes more than a whole PWM half-period.
	_Static_assert(sizeof(*s) % 4 == 0, "word-sized HFI state");
	clear_words(s, sizeof(*s));
	s->cal = calibration;
}

// The window multipliers are fractions in units of 2^-32: .40 and .70.
HFI_COLD uint32_t hfi_sat_ax6_win_mult(const hfi_sat_t *s, bool low) {
	if (s->cal.mode == HFI_AXIS_SIX && !HFI_WIND(s) && s->cal.a >= 0.f &&
			(s->cal.a < .03f || (low && s->saliency > .20f && s->cal.a < .10f))) {
		return low && s->cal.a >= .03f ? 1717986919u : 3006477108u;
	}
	return 1u;
}

// The PLL and noise estimator use the full interval between observations.
// Bandwidth is capped before adapting to lag, and again after adaptation.
HFI_COLD static void pll_interval(hfi_pll_t *p, float dt, float wn) {
	p->dt = dt;
	p->wn = wn;
	p->weight = min_c(.6f, 170.f * dt);
}

// Preserve the fit at q^2 = .35. Past this upper probe the reflected
// saliency can change sign. The linear term delays the knee when it
// opposes the cubic. With a rising fit, a + 5b/9 > 0 ensures k > 0.
HFI_COLD static void prepare_tilt(hfi_sat_t *s) {
	hfi_carrier_t *t = &s->carrier;
	float b = s->cal.b;
	// q * (a + b*q^2 / (1 + 2*q^2)) has slope a + 5b/9 at q=1.
	// A shallow positive slope can be noise. Keep the PI guard for
	// salient machines but never extend a shallow fit out to q=3.5.
	float slope = s->cal.a + (5.f / 9.f) * b;
	float x = s->lq_i_over_flux;
	t->rising = b > 0.f && slope > .35f;
	t->limit_kp = t->rising || (b > 0.f && slope > 0.f && x <= 2.5f && s->saliency * x > 1.f);
	t->tilt_range = 1.f;
	t->tilt_k = 2.f;
	if (t->rising) {
		t->tilt_range = 3.5f;
		t->tilt_k = min_c(2.f, s->cal.a + .75f * b);
		b *= (1.f + .35f * t->tilt_k) * (1.f / 1.7f);
	}
	t->tilt_b = b;
}

HFI_COLD static void prepare_window(hfi_sat_t *s, const hfi_settings_t *c) {
	if (!axis_mode(s->cal.mode)) {
		hfi_pll_t *p = &s->pll;
		p->adaptive = false;
		p->gap = 0;
		p->limit = INFINITY;
		if (s->cal.mode == HFI_ECHO) {
			pll_interval(p, 16.f * c->dt, min_c(530.f * c->gain, (.6f / 16.f) * s->inv_dt));
		} else if (s->cal.mode != HFI_CURVATURE) {
			// A rotating probe needs a tighter phase margin over the seven pulses.
			float inv_dt = s->inv_dt * (1.f / 7.f);
			float limit = s->cal.mode == HFI_ROTATING ? .28f : .6f;
			pll_interval(p, 7.f * c->dt, min_c(1100.f * c->gain, limit * inv_dt));
		}
	}
	// Overlaps the first carrier field of the slot, rotating and echo modes.
	if (s->cal.mode == HFI_AXIS_SIX) {
		s->carrier.ax6_win_mult = hfi_sat_ax6_win_mult(s, hfi_sat_low_side(c));
		// Low saliency needs a larger d bias to resolve the axis when
		// the sweep measured enough cross saturation. A weak mixed
		// response needs less bias to see the voltage on a reversal.
		if (s->saliency < .023f && s->cal.a >= HFI_SAT_WEAK_SLOPE) {
			s->carrier.slot_inv = s->saliency < -.018f;
			s->carrier.bias = s->carrier.slot_inv ? .95f : .4f;
		} else {
			s->carrier.bias = hfi_sat_weak_axis(s) ? .05f : (s->cal.a < -.005f ? .14f : HFI_SAT_D_BIAS);
		}
	} else if (s->cal.mode == HFI_ROTATING) {
		prepare_tilt(s);
	}
	// Keep the pair rate above 6 kHz. A slower carrier needs the
	// overlapping differences to preserve the angle loop bandwidth.
	if (hfi_sat_low_side(c) && axis_mode(s->cal.mode) && !HFI_PROBING(s) && !HFI_WIND(s)) {
		if (c->spare_v7) {
			s->carrier.shape = HFI_PULSE_SPLIT;
		} else if (c->dt <= 1.f / 12000.f) {
			s->carrier.shape = HFI_PULSE_PAIR;
		}
	}
}

HFI_COLD void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed, bool retain) {
	// A reversal can cross the handover speed at full torque. Reuse a
	// completed zero-current measurement instead of dropping torque
	// for another measurement. Never carry a partial pulse train over.
	bool tracked = retain && s->status == HFI_TRACKING && s->cal.mode == cal.mode;
	bool axial = tracked && cal.mode == HFI_AXIS && s->carrier.longitudinal;
	int samples = cal.mode == HFI_SLOTS ? SLOT_ZERO_SAMPLES :
			(cal.mode == HFI_CURVATURE || axial) ? AXIAL_ZERO_SAMPLES : 0;
	float reference = 0.f;
	if (tracked && samples && s->carrier.ng >= samples && s->carrier.inv_tref > 0.f) {
		reference = s->carrier.tref;
	}
	float gap = retain ? s->saliency : 0.f;
	float saturation = retain ? s->saturation : 0.f;
	float cross = retain ? s->cross : cal.mode == HFI_CURVATURE ? cal.b : cal.a;
	hfi_sat_init(s, cal);
	s->angle = angle;
	s->speed = speed;
	if (!adc_configure(s, c)) {
		return;
	}
	s->angle = angle - speed * c->dt;
	utils_norm_angle_rad_call(&s->angle);
	s->saliency = retain ? gap : (c->lq - c->ld) / c->lq;
	s->saturation = saturation;
	s->cross = cross;
	s->status = samples && !axial ? HFI_SETTLING : HFI_TRACKING;
	if (reference > 0.f && finite_f(reference)) {
		s->carrier.tref = reference;
		s->carrier.inv_tref = 1.f / reference;
		s->carrier.ng = samples;
		s->carrier.longitudinal = axial;
		s->status = HFI_TRACKING;
		// The first slot pulse may already be sitting on rated current.
		if (cal.mode == HFI_SLOTS) {
			s->carrier.reduction = .75f;
		}
	}
	prepare_window(s, c);
	start_level(s, c);
}

HFI_INLINE hfi_vec_t edge_areas(float d0, float d1, float d2, float *a0, float *a1, float *a2) {
	// Three times an edge area is d*(2 - e) - min(d, j) - min(d, k),
	// with e = 2*d - j - k. Use phase differences for both the areas
	// and the unscaled Clarke voltage, avoiding cancellation at equal duty.
	float u = d0 - d1;
	float v = d1 - d2;
	float w = d2 - d0;
	float e0 = u - w;
	float e1 = v - u;
	float e2 = w - v;
	float hu = .5f * fabsf(u);
	float hv = .5f * fabsf(v);
	float hw = .5f * fabsf(w);
	*a0 = e0 * (.5f - d0) + (hu + hw);
	*a1 = e1 * (.5f - d1) + (hu + hv);
	*a2 = e2 * (.5f - d2) + (hv + hw);
	return (hfi_vec_t){e0, v};
}

// On low-side shunts each voltage observation spans two half-periods.
// The current at V7 cancels when the edge equations are expanded. For
// one leg, e = 3 * duty - sum(duty), w = sum of its two absolute duty
// differences. The two edge currents share one slope and one midpoint.
// Clamp each diode transition separately before summing in phase space.
HFI_INLINE float edge_pair(float old, float now, float d, float down,
		float e, float f, float span, float down_span, float step, float gain) {
	float gradient = now - old - step * (e + f);
	float sum = old + now;
	float up = sum + gradient * d + step * (f + span);
	float dn = sum - gradient * down - step * (e + down_span);
	return clip_f(up * gain, -1.f, 1.f) + clip_f(dn * gain, -1.f, 1.f);
}

HFI_INLINE hfi_vec_t phase_vector(float a, float b, float c) {
	return (hfi_vec_t){(2.f * a - b - c) * (1.f / 3.f), (b - c) * (float)ONE_BY_SQRT3};
}

HFI_INLINE hfi_vec_t pulse_voltage(const hfi_carrier_t *t, const hfi_settings_t *c) {
	return hfi_sat_low_side(c) ? t->voltage[0] : add(t->voltage[0], t->voltage[1]);
}

HFI_INLINE void measured_pair(hfi_sat_t *s, const float abc[3], const float duty[3], float bus) {
	float step = bus * (s->half_dt_inv_l * (1.f / 3.f));
	float gain = .5f * s->inv_band;
	float a = duty[0], b = duty[1], c = duty[2];
	float d = s->down_duty[0], e = s->down_duty[1], f = s->down_duty[2];
	float u = a - b, v = b - c, w = c - a;
	float x = d - e, y = e - f, z = f - d;
	float k0 = edge_pair(s->last_i[0], abc[0], a, d, u-w, x-z,
			fabsf(u) + fabsf(w), fabsf(x) + fabsf(z), step, gain);
	float k1 = edge_pair(s->last_i[1], abc[1], b, e, v-u, y-x,
			fabsf(v) + fabsf(u), fabsf(y) + fabsf(x), step, gain);
	float k2 = edge_pair(s->last_i[2], abc[2], c, f, w-v, z-y,
			fabsf(w) + fabsf(v), fabsf(z) + fabsf(y), step, gain);
	s->last_i[0] = abc[0];
	s->last_i[1] = abc[1];
	s->last_i[2] = abc[2];

	float p = s->down_bus;
	float a0 = a * bus + d * p;
	float a1 = b * bus + e * p;
	float a2 = c * bus + f * p;
	float h = .5f * bus + .7f;
	if (UTILS_UNLIKELY(s->cal.mode == HFI_ROTATING || s->cal.mode == HFI_SLOTS)) {
		float factor = -h * s->dead_inv_l;
		if (s->cal.mode == HFI_SLOTS) {
			factor *= .80f;
		}
		hfi_vec_t dv = scale(phase_vector(k0, k1, k2), factor);
		s->artifact[0] = scale(sub(s->last_delta[0], dv), .25f);
		s->last_delta[0] = dv;
		s->carrier.voltage[0] = phase_vector(a0, a1, a2);
	} else {
		float nd = h * s->dv;
		s->carrier.voltage[0] = phase_vector(a0 + nd*k0, a1 + nd*k1, a2 + nd*k2);
	}
}

HFI_ICODE static HFI_FAST void distortion(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus) {
	if (hfi_sat_low_side(c)) {
		measured_pair(s, abc, duty, bus);
		return;
	}
	float step = bus * s->half_dt_inv_l;
	hfi_response_t mode = s->cal.mode;
	bool compensate = mode != HFI_ROTATING && mode != HFI_SLOTS;
	float nd = (.5f * bus + .7f) * (UTILS_LIKELY(compensate) ? s->dv : -s->dead_inv_l);
	float inv_band = s->inv_band;
	float step3 = (v7 ? (-1.f / 3.f) : (1.f / 3.f)) * step;

	float d0 = duty[0], d1 = duty[1], d2 = duty[2];
	float s0 = s->last_i[0], s1 = s->last_i[1], s2 = s->last_i[2];
	float c0 = abc[0], c1 = abc[1], c2 = abc[2];
	s->last_i[0] = c0;
	s->last_i[1] = c1;
	s->last_i[2] = c2;

	float nd_third = nd * (1.f / 3.f);
	float nd_s3 = nd * (float)ONE_BY_SQRT3;
	hfi_vec_t previous = s->last_dv;

	float a0, a1, a2;
	hfi_vec_t u = edge_areas(d0, d1, d2, &a0, &a1, &a2);

	if (v7) {
		float tmp;
		tmp = s0; s0 = c0; c0 = tmp;
		tmp = s1; s1 = c1; c1 = tmp;
		tmp = s2; s2 = c2; c2 = tmp;
	}
	float k0 = clip_f((s0 + (c0 - s0) * d0 + step3 * a0) * inv_band, -1.f, 1.f);
	float k1 = clip_f((s1 + (c1 - s1) * d1 + step3 * a1) * inv_band, -1.f, 1.f);
	float k2 = clip_f((s2 + (c2 - s2) * d2 + step3 * a2) * inv_band, -1.f, 1.f);

	if (UTILS_LIKELY(compensate)) {
		// Apply the diode drop in phase coordinates before taking differences.
		float f0 = bus * d0 + nd * k0;
		float f1 = bus * d1 + nd * k1;
		float f2 = bus * d2 + nd * k2;
		s->carrier.voltage[v7] = phase_vector(f0, f1, f2);
	} else {
		float ex = (2.f * k0 - k1 - k2) * nd_third;
		float ey = (k1 - k2) * nd_s3;
		hfi_vec_t edge = {ex, ey};
		s->last_dv = edge;
		hfi_vec_t delta = add(previous, edge);
		s->artifact[v7] = scale(sub(s->last_delta[v7], delta), .25f);
		s->last_delta[v7] = delta;
		s->carrier.voltage[v7] = (hfi_vec_t){
			bus * (u.x * (1.f / 3.f)),
			bus * (u.y * (float)ONE_BY_SQRT3)
		};
	}
}

bool hfi_sat_window3(const hfi_sat_t *s, uint32_t duty[3], uint32_t top_up, uint32_t margin) {
	return hfi_sat_place(s, duty, top_up & ~HFI_SAT_WINDOW_UP, margin, (top_up & HFI_SAT_WINDOW_UP) != 0u);
}

HFI_COLD bool hfi_sat_window(
		const hfi_sat_t *s, bool up, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t top, uint32_t margin) {
	if (top > UINT16_MAX) {
		return false;
	}
	uint32_t duty[3] = {*a, *b, *c};
	if (!hfi_sat_window3(s, duty, top | (up ? HFI_SAT_WINDOW_UP : 0u), margin)) {
		return false;
	}
	*a = duty[0];
	*b = duty[1];
	*c = duty[2];
	return true;
}

HFI_COLD static bool combine(hfi_sat_t *s, const hfi_settings_t *c);
HFI_COLD static void resolve(hfi_sat_t *s, const hfi_settings_t *c);
HFI_COLD static void restart_scan(hfi_sat_t *s);
static HFI_NOINLINE void accumulate(hfi_sat_t *s, hfi_vec_t u, hfi_vec_t negative, int sent);
static HFI_NOINLINE float steer(const hfi_sat_t *s, const hfi_settings_t *c, uint8_t ticks);

// The current scale, dead-time projection and shape of the load correction
// are constant for one acquisition. Warm starts skip the directional scan.
HFI_COLD static void prepare_axis(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	hfi_response_t mode = s->cal.mode;
	float a = s->cal.a, b = s->cal.b, sal = s->saliency;
	t->axis_slope = a ? a : s->cross;
	t->half_inv_current = .5f * s->inv_current;
	t->dead_ratio = .9f * s->ld_over_lq;
	t->min_run = .25f * c->run;
	// Leave the slower loop in place if load can cancel much of the
	// measured saliency or there are too few samples per settling time.
	t->fast = !s->wide_deadtime && c->dt <= 75e-6f && a >= 0.f && sal - a > .17f;
	// This is the first empty pair after scanning or reseeding.
	hfi_pll_t *p = &s->pll;
	bool pair = hfi_sat_low_side(c) && t->shape == HFI_PULSE_PAIR;
	bool low = long_pulse(s, c);
	float dt = c->dt * (pair ? 2.f : low ? 4.f / 3.f : 1.75f);
	float inv_dt = s->inv_dt * (pair ? .5f : low ? .75f : 4.f / 7.f);
	float rate = s->slot_mode ? 820.f : 1100.f;
	// On an inverted axis the slot ripple can pull the PLL onto the
	// next tooth. Once the sweep gives a direction checked against
	// back EMF, rely more on that speed during pickup.
	if (t->slot_inv && fabsf(s->sweep.delta) > SCAN_SIGN_TURN) {
		rate = 290.f;
	}
	pll_interval(p, dt, min_c(rate * c->gain, .6f * inv_dt));
	p->adaptive = !s->slot_mode && !HFI_PROBING(s);
	p->ceiling = t->fast ? 1320.f : 825.f;
	p->threshold = t->fast ? .055f : .02f;
	p->rate = t->fast ? p->ceiling : p->wn;
	// At low rates bound the full pair delay. A long dead interval
	// can also mimic sustained lag when the load reverses.
	p->limit = p->adaptive && !t->fast ? .067f * inv_dt : INFINITY;
	if (s->wide_deadtime || (a < -.005f && sal < .29f)) {
		p->limit = min_c(p->limit, 290.f);
	}
	t->slot_b1 = (t->slot_inv ? 1.65f : .95f) * b;
	t->slot_b2 = mode == HFI_AXIS_SIX ? 0.f : 1.65f * fabsf(t->slot_b1);
	t->slot_uk = t->slot_inv ? .43f : .7f;
	if (t->longitudinal) {
		// A biased winding sweep can resolve a larger cross derivative
		// than the stationary scan. Reciprocity gives the quadratic
		// change in d response from this slope and the zero-bias term.
		float x = s->cross;
		t->armature = clip((a - x) * (1.f / HFI_SAT_D_BIAS), 0.f, .5f);
		t->load_shape = .5f * (x * x + t->armature) / s->ld_over_lq;
		// An unresolved change need not mean zero curvature. Bound
		// the allowance for a dominant d-axis knee by the cross term.
		float lower = clip(s->saturation - 6.f * x, 0.f, x);
		t->load_shape = max_c(t->load_shape, lower);
		return;
	}
	if (!HFI_WIND(s) && (mode == HFI_AXIS_SIX || !b)) {
		// Lq I / flux estimates how far load can move the iron from
		// the low-current point used to measure the mixed derivative.
		// The bounds below are fits across the lab motors.
		float r = min_c(1.35f, s->lq_i_over_flux);
		if (mode == HFI_AXIS_SIX && a >= 0.f) {
			// A magnetic slot harmonic follows the loaded field. Its
			// quadrature component grows as q saturation sets in.
			t->armature = r + .10f;
			t->tilt = .70f * max_c(0.f, b) * clip01((sal - .02f) * 45.f);
			if (a > .17f && sal > .02f) {
				t->load_shape = clip(.23f * r - a, -.44f * a, .32f * a);
				return;
			}
		}
		// Compare the mixed response with the component expected from
		// the unloaded saliency at the reference current. A weak mixed
		// response can roll off under load. A dominant d-axis knee can
		// produce the opposite curvature, so keep the existing fit there.
		float axial = sal * r;
		bool shallow = axial > 1.4f * a && s->saturation < 9.f * a;
		bool knee = axial < .65f * a && s->saturation > 3.2f * a;
		if (mode == HFI_AXIS && a > .02f && a < .18f * r && (shallow || knee)) {
			float local = clip(s->cross, .5f * a, 1.6f * a);
			t->axis_slope = shallow ? local : .5f * (local + a);
			float bend = shallow ? (s->saturation < axial ? 2.5f : .5f) : .7f;
			t->load_shape = -bend * r * r * t->axis_slope;
			t->armature = bend * r * r;
			// Bias in this residual is not evidence of acceleration.
			p->adaptive = false;
			return;
		}
		if (a < (b ? 0.f : -.005f)) {
			t->load_shape = -r;
		} else if (a > .03f) {
			// A steep transverse slope at low q flux indicates that
			// the mixed response can flatten beyond the probe range.
			if (s->cal.mode == HFI_AXIS && a * a > .035f * s->lq_i_over_flux) {
				t->armature = 9.f * a * a * s->ld_over_lq;
			}
			float g = clip(s->saliency, .02f, .6f);
			float h = s->saturation / (a * (1.f - g));
			if (a >= .299f) {
				// A clipped fit is evidence for a knee, not a slope
				// we can extrapolate to several times the probe current.
				t->load_shape = -.20f * a;
				return;
			}
			if (fabsf(a - sal * r) < .28f * a) {
				float order = clip01(h - 3.2f);
				t->load_shape = a * r * r * (.66f * order - 1.5f * g * (1.f - g));
				return;
			}
			float relief = clip01(.60f * (h - 5.1f));
			float load = max_c(.23f * relief, clip(3.f * (.23f * r - a), 0.f, .24f));
			t->load_shape = clip(r * r * (load - .80f * a), -.50f * a, .14f);
		}
	}
}

HFI_COLD static void configure_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	// These reciprocals and ratios are invariant until the next reset.
	float sum_l = c->ld + c->lq;
	prepare_clarke(s);
	s->inv_l = 2.f / sum_l;
	s->inv_current = 1.f / c->current;
	s->inv_dt = 1.f / c->dt;
	s->inv_run = 1.f / c->run;
	s->inv_band = s->inv_current * (1.f / .03f);
	s->base_v = 2.f * c->ld * c->current * s->inv_dt;
	s->dt_over_ld = .5f * c->dt / c->ld;
	s->ld_over_lq = c->ld / c->lq;
	s->lq_i_over_flux = c->lq * c->current / c->flux;
	s->steer_p = c->run * s->dt_over_ld * s->inv_current;
	s->half_dt_inv_l = .5f * c->dt * s->inv_l;
	s->dead_inv_l = c->deadtime * s->inv_l;
	s->lq_inv_dt = c->lq * s->inv_dt;
	s->half_dt_over_lq = .5f * c->dt / c->lq;
	float ticks = .015f * s->inv_dt;
	s->idle_ticks = ticks > 65000.f ? 65000u : (uint16_t)ticks + (ticks > (float)(uint16_t)ticks ? 1u : 0u);
	s->v0_only = hfi_sat_low_side(c);
	s->slot_mode = slot_axis(s);
	s->need_bias = s->cal.mode == HFI_AXIS_SIX || s->slot_mode ||
			(axis_mode(s->cal.mode) && c->ld > .90f * c->lq);
	s->wide_deadtime = hfi_sat_wide_deadtime(c);
	float dv = sum_l * s->inv_dt;
	if (s->slot_mode && !HFI_WIND(s) && !HFI_PROBING(s)) {
		dv *= .77f;
	}
	s->dv = -s->dead_inv_l * dv;
	s->configured = true;
}

HFI_INLINE float running_level(const hfi_sat_t *s) {
	return 1.f - max_f(0.f, s->level.trim);
}

// V7. Keep the saliency-based saving in motion. At a steady hold
// trade spare tracking bandwidth for a quieter carrier. Ease off
// near zero current where dead time can shift a quiet estimate.
HFI_ICODE_SINGLE static HFI_FAST void regulate_level(hfi_sat_t *s, float dt) {
	hfi_level_t *l = &s->level;
	float step = s->target - l->target;
	bool pair = hfi_sat_v0_only(s) && s->carrier.shape == HFI_PULSE_PAIR;
	// Restore the paired probe as soon as the current command changes
	// sharply. Waiting for the polarity to reverse leaves a weak probe
	// just as the phase currents cross zero.
	l->releasing = false;
	if (pair && fabsf(step) * s->inv_current > .25f) {
		l->releasing = step * l->target < 0.f;
		l->trim = min_f(l->trim, 0.f);
	}
	l->target += min_f(1.f, 275.f * dt) * step;
	float speed = fabsf(l->speed);
	float limit = l->moving;
	// The hold allowance vanishes at 18 rad/s. It can only raise
	// the limit, so ignore it while the noise bound is tighter.
	float quality = s->missing || l->age > .003f ? -2.f :
			1.f - (!pair && l->precise ? 16000.f : 2000.f) * l->noise;
	if (speed < 18.f && 23.f * (limit - l->trim) < quality &&
			fabsf(step) * s->inv_band <= .5f) {
		float load = fabsf(s->target) * s->inv_band;
		if (load > .067f) {
			float stable = clip_f(1.6f - speed * (1.6f / 18.f), 0.f, 1.f);
			limit += l->extra * stable * min_f(1.f, .35f + (.65f / 7.f) * load);
		}
	}
	// As the predicted cross response approaches the saliency, the
	// load consumes the angle signal. Give back some of the reduction.
	float cross = 0.f;
	if (pair) {
		cross = s->cal.a * fabsf(s->target * s->inv_current);
		float fraction = cross * l->inv_sal;
		limit = min_f(limit, clip_f(1.9f - 1.5f * fraction, .40f, .80f));
	}
	float v = min_f(quality, 23.f * (limit - l->trim));
	if (v < 0.f) {
		l->trim = max_f(-.23f, l->trim + dt * 85.f * max_f(v, -1.6f));
	} else {
		float rate = l->trim < l->moving ? 32.f : 18.f;
		l->trim = min_f(.90f, l->trim + dt * rate * v);
	}
	l->center = pair && l->moving > 0.f && l->trim > .03f && cross < .8f * s->saliency;
}

static bool reduce_sample(hfi_sat_t *s, const hfi_settings_t *c);

HFI_COLD static bool adc_v7_acquiring(hfi_sat_t *s, const hfi_settings_t *c) {
	if (s->scan.sent == SCAN_RESET) {
		// Deferred pilot-ranging reset executed on the idle quiet-cycle V7.
		restart_scan(s);
		return true;
	}
	if (s->scan.complete) {
		// On a dual drive the other motor may be closing its current
		// loop on every V7. Leave one unmodulated pair after the DFT
		// so its heaviest update cannot coincide with both fits.
		bool spaced = hfi_sat_low_side(c) && !c->spare_v7 && !HFI_PROBING(s);
		if (spaced && !s->scan.wait) {
			// V0 captured the last current and measured its displacement.
			// Rotate the four block sums here before fitting the pole.
			s->scan.combined = combine(s, c);
			s->scan.wait = true;
			return true;
		}
		resolve(s, c);
		if (spaced && (s->status == HFI_TRACKING || s->status == HFI_SETTLING)) {
			s->angle += c->dt * s->speed;
			utils_norm_angle_rad_call(&s->angle);
		}
		return !HFI_PROBING(s) && (s->status == HFI_TRACKING || s->status == HFI_SETTLING);
	}
	if (s->scan.acc_sent) {
		// Deferred scan-pair DFT accumulation offloaded from V0 to idle V7.
		accumulate(s, s->scan.acc_axis, s->scan.acc_neg, s->scan.acc_sent);
		s->scan.acc_sent = 0;
	}
	return true;
}

static HFI_NOINLINE void adc_v7_bias(
		hfi_sat_t *s, const hfi_settings_t *c, float dt, bool pair, bool reduced) {
	bool ax6 = s->cal.mode == HFI_AXIS_SIX;
	if (!ax6 && s->slot_mode) {
		// steer() updates a 1 ms EMA; schedule it on non-reduction ticks when
		// sample rate is >= 8 kHz so it never collides with slot_error + adjust.
		uint8_t ticks = s->steer_ticks + (pair ? 2 : 1);
		if (ticks > 16) {
			ticks = 16;
		}
		if (!reduced || c->dt > 125e-6f || ticks >= 12) {
			s->id_target = steer(s, c, ticks);
			s->steer_ticks = 0;
		} else {
			s->steer_ticks = ticks;
		}
		return;
	}
	float active = clip_f(max_f(
			fabsf(s->target) * ((ax6 ? 30.f : 12.f) * s->inv_current),
			(fabsf(s->speed) - (ax6 ? 5.f : 8.f)) * (ax6 ? .2f : .08f)), 0.f, 1.f);
	float bias = ax6 ? s->carrier.bias : .06f;
	if (ax6) {
		active = .25f + .75f * active;
	}
	float desired = active * bias * c->current;
	s->id_target += min_f(dt * (ax6 ? 1000.f : 500.f), 1.f) * (desired - s->id_target);
}

// Finish the previous V0 after the V7 input checks and before storing the new edge.
HFI_INLINE bool adc_v7_work(hfi_sat_t *s, const hfi_settings_t *c) {
	bool reduced = false;
	if (s->v0.bus > 0.f) {
		distortion(s, c, false, s->v0.abc, s->v0.duty, s->v0.bus);
		s->v0.bus = 0.f;
	}
	if (s->carrier.ready) {
		reduced = reduce_sample(s, c);
		if (UTILS_UNLIKELY(!hfi_sat_active(s))) {
			return false;
		}
	}
	if (UTILS_LIKELY(s->status == HFI_TRACKING && !HFI_PROBING(s) && !HFI_WIND(s))) {
		bool pair = hfi_sat_low_side(c) && s->carrier.shape == HFI_PULSE_PAIR && s->pending.volts;
		// Hold the amplitude and bias through both halves of a pair.
		if (pair && !(s->stage & 1)) {
			return true;
		}
		float dt = pair ? 2.f * c->dt : c->dt;
		hfi_level_t *l = &s->level;
		l->age += dt;
		float step = s->target - l->target;
		// Amplitude adapts over milliseconds. Keep the angle, current and
		// fault checks at full rate and restore the probe at a load step.
		float elapsed = l->elapsed + dt;
		// A seven-sample block finishes the angle and speed update here.
		// Delay only a routine level update by one sample, never a recovery.
		bool busy = s->carrier.fresh && (s->cal.mode == HFI_ROTATING || s->cal.mode == HFI_SLOTS);
		if ((elapsed >= 196e-6f && !busy) || s->missing ||
				fabsf(step) * s->inv_current > .25f) {
			l->elapsed = 0.f;
			regulate_level(s, elapsed);
		} else {
			l->elapsed = elapsed;
		}
		if (s->need_bias) {
			adc_v7_bias(s, c, dt, pair, reduced);
		}
	}
	return true;
}

HFI_COLD static bool adc_configure(hfi_sat_t *s, const hfi_settings_t *c) {
	if (!hfi_sat_valid(c, s->cal) || !finite_f(s->angle) || fabsf(s->angle) > 4.f * (float)M_PI ||
			!finite_f(s->speed) || fabsf(s->speed) > HFI_SAT_MAX_SPEED) {
		s->status = HFI_BAD_CONFIG;
		return false;
	}
	configure_carrier(s, c);
	return true;
}

HFI_COLD static void adc_acquiring(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus) {
	// Only V7 advances the state to ADC_ZERO.
	bool v7 = s->next == ADC_ZERO;
	// The gain correction is zero throughout acquisition, including retries.
	// resolve() installs it after the final scan.
	hfi_vec_t ab = {0};
	if (abc) {
		ab = clarke(abc);
		s->sample[v7].ab = ab;
	}
	hfi_sweep_t *w = &s->scan;
	if (w->complete) {
		if (!v7) {
			s->current = s->sample[0].ab;
		}
		return;
	}
	if (w->sent || w->primed) {
		w->linkage = add(w->linkage, scale(clarke(duty), bus));
	}
	if (abc) {
		s->sample[v7].common = (abc[0] + abc[1] + abc[2]) * (1.f / 3.f);
		w->peak_squared = max_c(w->peak_squared, dot(ab, ab));
		if (!w->sent && !w->primed) {
			w->original = ab;
		} else {
			w->linkage = sub(w->linkage, scale(ab, c->resistance * (hfi_sat_low_side(c) ? 2.f : 1.f)));
		}
	}
}

HFI_COLD static bool adc_duty_bad_slow(const float duty[3]) {
	for (int i = 0; i < 3; i++) {
		uint32_t d = bits(duty[i]);
		if (d > bits(1.f) && d != 0x80000000u) {
			return true;
		}
	}
	return false;
}

HFI_COLD static void adc_current_fault(hfi_sat_t *s, const float abc[3]) {
	s->status = finite_f(abc[0]) && finite_f(abc[1]) && finite_f(abc[2]) ?
			HFI_OVER_CURRENT : HFI_BAD_SAMPLE;
}

HFI_INLINE bool adc_valid(hfi_sat_t *s, const hfi_settings_t *c,
		const float *abc, const float duty[3], float bus) {
	if (abc) {
		// Shift away the sign. NaN and infinity exceed every valid limit.
		uint32_t limit = bits(c->sample_limit) << 1;
		if (UTILS_UNLIKELY((bits(abc[0]) << 1) > limit ||
				(bits(abc[1]) << 1) > limit || (bits(abc[2]) << 1) > limit)) {
			adc_current_fault(s, abc);
			return false;
		}
	}
	// Positive IEEE-754 numbers sort as unsigned words. Accept either
	// sign of zero on a duty, but require strictly positive bus voltage.
	uint32_t a = bits(duty[0]), b = bits(duty[1]), d = bits(duty[2]);
	if (UTILS_UNLIKELY(bits(bus) - 1u >= bits(5000.f) ||
			((a > bits(1.f) || b > bits(1.f) || d > bits(1.f)) && adc_duty_bad_slow(duty)))) {
		s->status = HFI_BAD_SAMPLE;
		return false;
	}
	return true;
}

HFI_COLD static bool adc_prepare(hfi_sat_t *s, const hfi_settings_t *c) {
	return hfi_sat_active(s) && adc_configure(s, c);
}

HFI_INLINE bool adc_enter(hfi_sat_t *s, const hfi_settings_t *c, bool v7,
		const float abc[3], const float duty[3], float bus) {
	if (UTILS_UNLIKELY(!s->configured || !hfi_sat_active(s))) {
		if (!adc_prepare(s, c)) {
			return false;
		}
	}
	bool current = !v7 || !hfi_sat_low_side(c);
	if (UTILS_UNLIKELY(!duty || (current && !abc) || s->next != (v7 ? ADC_SEVEN : ADC_ZERO) ||
			hfi_sat_low_side(c) != s->v0_only)) {
		s->status = HFI_BAD_SAMPLE;
		return false;
	}
	s->next = v7 ? ADC_ZERO : SAMPLE;
	return adc_valid(s, c, current ? abc : NULL, duty, bus);
}

HFI_INLINE hfi_vec_t adc_v0_tracking(hfi_sat_t *s, const hfi_settings_t *c,
		const float abc[3], const float duty[3], float bus) {
	if (!axis_mode(s->cal.mode) || long_pulse(s, c)) {
		if (UTILS_UNLIKELY(HFI_PROBING(s) || HFI_WIND(s) || (hfi_sat_low_side(c) && s->hold_pi))) {
			distortion(s, c, false, abc, duty, bus);
		} else {
			s->v0.abc[0] = abc[0];
			s->v0.abc[1] = abc[1];
			s->v0.abc[2] = abc[2];
			s->v0.duty[0] = duty[0];
			s->v0.duty[1] = duty[1];
			s->v0.duty[2] = duty[2];
			s->v0.bus = bus;
		}
	}
	return corrected_current(s, abc);
}

HFI_INLINE void low_side_v7_voltage(hfi_sat_t *s, const float duty[3], float bus) {
	s->down_duty[0] = duty[0];
	s->down_duty[1] = duty[1];
	s->down_duty[2] = duty[2];
	s->down_bus = bus;
}

HFI_ICODE HFI_HOT bool hfi_sat_v7(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus) {
	if (UTILS_UNLIKELY(!adc_enter(s, c, true, abc, duty, bus))) {
		return false;
	}
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING)) {
		if (!adc_v7_acquiring(s, c)) {
			return hfi_sat_active(s);
		}
		// A completed fit can start tracking on this same edge.
		if (s->status == HFI_ACQUIRING) {
			adc_acquiring(s, c, hfi_sat_low_side(c) ? NULL : abc, duty, bus);
			return true;
		}
	} else if (UTILS_UNLIKELY(!adc_v7_work(s, c))) {
		return false;
	}
	if (hfi_sat_low_side(c)) {
		low_side_v7_voltage(s, duty, bus);
	} else {
		s->sample[1].ab = corrected_current(s, abc);
		if (!axis_mode(s->cal.mode) || long_pulse(s, c)) {
			distortion(s, c, true, abc, duty, bus);
		}
	}
	return true;
}

HFI_COLD void hfi_sat_adc_v7(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus) {
	hfi_sat_v7(s, c, abc, duty, bus);
}

HFI_COLD void hfi_sat_adc(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus) {
	if (v7) {
		hfi_sat_adc_v7(s, c, abc, duty, bus);
	} else {
		hfi_sat_adc_v0(s, c, abc, duty, bus);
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
	float ax = xc * yy - yc * xy;
	float bx = yc * xx - xc * xy;
	// Batch 1/det and 1/(sig + 2*noise) into 1 VDIV by scaling both by det.
	float num_cc = cc * det - (ax * xc + bx * yc);
	float noise_det = max_c(num_cc, 0.f) * (1.f / (float)(SCAN - 3));
	float sig_det = (xx + yy) * 9e-6f * det;
	float denom = sig_det + 2.f * noise_det;
	if (!(denom > 0.f)) {
		return (hfi_vec_t){0};
	}
	float scale_k = sig_det / (det * denom);
	hfi_vec_t correction = {-ax * scale_k, bx * scale_k};
	float norm_sq = dot(correction, correction);
	if (norm_sq > .015f * .015f) {
		correction = scale(correction, .015f / sqrtf(norm_sq));
	}
	return correction;
}

// For u=exp(j phi), the odd response contains G0*u + G2*conj(u).
// The even response contains H0 + conj(H1)*u^2 + H3*conj(u)^2.
// Update block-level motion statistics for blocks 0..2 on idle V7 ticks;
// block 3 finishes inside motion() on V7 to keep the final scan V0 tick lean.
static HFI_NOINLINE void accumulate(hfi_sat_t *s, hfi_vec_t u, hfi_vec_t negative, int sent) {
	hfi_sweep_t *w = &s->scan;
	hfi_vec_t u2 = sq_v(u);
	// The gain-balance regression runs here rather than in the scan's V0
	// visit, and reuses u2 from the second and third harmonic DFT.
	hfi_vec_t gv = sub(w->vector, w->peak);
	float gy = w->common - w->neg_common;
	float geven = w->common + w->neg_common;
	w->common_second = add(w->common_second, scale(conj_v(u2), geven));
	w->even_sum += geven;
	w->even_power += geven * geven;
	w->sum = add(w->sum, gv);
	w->common_sum += gy;
	w->xx += gv.x * gv.x;
	w->xy += gv.x * gv.y;
	w->yy += gv.y * gv.y;
	w->xc += gv.x * gy;
	w->yc += gv.y * gy;
	w->cc += gy * gy;
	hfi_vec_t odd = scale(sub(w->positive, negative), .5f);
	hfi_vec_t even = scale(add(w->positive, negative), .5f);
	// A flat first excursion has no information about its axis. A
	// ranging pilot is discarded, so measure this again on pair one.
	if (sent == 1 && !s->sweep.resampled) {
		s->missing = dot(w->positive, w->positive) == 0.f;
	}
	w->mean += dot(odd, u);
	w->power += dot(even, even);
	w->forward = add(w->forward, mul(even, conj_v(u)));
	w->backward = add(w->backward, mul(even, u));
	int j = (sent - 1) >> 3;
	hfi_block_t *b = &w->blocks[j];
	b->dc = add(b->dc, even);
	b->second = add(b->second, mul(odd, u));
	b->first = add(b->first, mul(conj_v(even), u2));
	b->third = add(b->third, mul(even, u2));
	b->linkage = w->linkage;
	if ((sent & 7) == 0 && j < 3 && (!HFI_PROBING(s) || HFI_FOLLOW_AXIS(s))) {
		hfi_vec_t pole = add(b->first, scale(b->dc, 2.f));
		if (j < 2) {
			w->m_h0 = add(w->m_h0, pole);
		} else {
			w->m_h1 = add(w->m_h1, pole);
		}
		hfi_vec_t sec = b->second;
		w->m_mag += length(sec);
		if (j > 0) {
			hfi_vec_t step = mul(sec, conj_v(w->blocks[j - 1].second));
			w->m_low = j == 1 ? step.y : min_c(w->m_low, step.y);
			w->m_high = j == 1 ? step.y : max_c(w->m_high, step.y);
			w->m_sum = add(w->m_sum, step);
		}
	}
}

// Leave the longer, voltage-limited sweeps and the calibration grid
// alone. The slot probe already has its own spread sequence.
static bool spread_start(const hfi_sat_t *s, const hfi_settings_t *c) {
	return !HFI_PROBING(s) && s->cal.mode != HFI_SLOTS && s->sweep.width == (hfi_sat_low_side(c) ? 2 : 1);
}

// A quarter sweep covers eight distinct directions modulo pi. After
// sixteen pairs the extra bin fills in the unsampled half of the grid.
HFI_COLD static int direction(const hfi_sat_t *s, const hfi_settings_t *c, int i) {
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
HFI_COLD static float motion(hfi_sat_t *s, const hfi_settings_t *c) {
	if (HFI_PROBING(s) && !HFI_FOLLOW_AXIS(s)) {
		return 0.f;
	}
	hfi_sweep_t *w = &s->scan;
	const hfi_block_t *b3 = &w->blocks[3];
	hfi_vec_t h0 = w->m_h0;
	hfi_vec_t h1 = add(w->m_h1, add(b3->first, scale(b3->dc, 2.f)));
	hfi_vec_t sec3 = b3->second;
	float m_mag = w->m_mag + length(sec3);
	hfi_vec_t step3 = mul(sec3, conj_v(w->blocks[2].second));
	float m_low = min_c(w->m_low, step3.y);
	float m_high = max_c(w->m_high, step3.y);
	hfi_vec_t m_sum = add(w->m_sum, step3);
	hfi_vec_t h_sum = add(h0, h1);
	bool line = s->sweep.width > 1 && (axis_mode(s->cal.mode) || s->cal.mode == HFI_ROTATING) &&
			m_mag > .06f * w->mean &&
			dot(h_sum, h_sum) < (.025f * w->mean) * (.025f * w->mean);
	w->rotating = line && (m_low > .25f * m_high || m_high < .25f * m_low);
	bool strong = m_mag > .12f * w->mean || line;
	hfi_vec_t sum = strong ? m_sum : mul(h1, conj_v(h0));
	float delta = .5f * argument(sum);
	// With a weak pole the two half-scan estimates can disagree even at
	// rest. Check the flux change before accepting the apparent speed.
	if (!strong && fabsf(delta) < .5f) {
		hfi_vec_t di = sub(s->sample[0].ab, w->original);
		hfi_vec_t flux = sub(scale(w->linkage, .5f * c->dt), scale(di, .5f * (c->lq + c->ld)));
		float a = mul(flux, conj_v(h_sum)).y / (c->flux * max_c(length(h_sum), 1e-8f));
		if (s->cal.invert) {
			a = -a;
		}
		if (fabsf(a) < 1.6f && (fabsf(delta) < .33f || fabsf(a) < .024f)) {
			delta = .25f * a * (1.f + a * a * (1.f / 24.f));
		}
	}
	return fabsf(delta) < .006f ? 0.f : delta;
}

HFI_COLD static bool combine(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	float delta = s->sweep.delta;
	if (!finite_f(delta) || fabsf(delta) > 1.50f) {
		return false;
	}
	const hfi_block_t *b = w->blocks;
	hfi_vec_t *dst = w->result;
	if (delta == 0.f) {
		s->speed = 0.f;
		s->sweep.emf = b[3].linkage;
		for (int k = 0; k < 4; k++) {
			dst[k] = add(add(b[0].harmonic[k], b[1].harmonic[k]),
					add(b[2].harmonic[k], b[3].harmonic[k]));
		}
		return true;
	}
	float period = c->dt * 8.f * (2.f * s->sweep.width + (!hfi_sat_low_side(c)));
	s->speed = delta / period;
	hfi_vec_t v = small_rot(.5f * delta);
	hfi_vec_t s1 = sq_v(v);
	hfi_vec_t emf = add(mul(add(mul(b[0].linkage, s1), b[1].linkage), s1), b[2].linkage);
	s->sweep.emf = mul(add(b[3].linkage, mul(sub(s1, (hfi_vec_t){1.f, 0.f}), emf)), v);

	// DC and the first harmonic use the same rotation. Advance the full
	// and half steps for the higher orders without two tables on the stack.
	hfi_vec_t step = s1, half = v;
	for (int k = 0; k < 4; k++) {
		if (k == 2) {
			step = sq_v(s1);
			half = s1;
		} else if (k == 3) {
			step = mul(step, s1);
			half = mul(s1, v);
		}
		hfi_vec_t acc = b[0].harmonic[k];
		for (int j = 1; j < 4; j++) {
			acc = add(mul(acc, step), b[j].harmonic[k]);
		}
		dst[k] = mul(acc, half);
	}
	return true;
}

// The small C library clears large structs one byte at a time. At 40 kHz
// that can cost most of the V7 interrupt. Clear just the accumulators.
// visit() replaces both endpoints and peaks before subtraction, and
// accumulate() writes each block's linkage before motion() can use it.
HFI_COLD static void restart_scan(hfi_sat_t *s) {
	hfi_sweep_t *w = &s->scan;
	_Static_assert(sizeof(*w) % 4 == 0, "word-sized sweep");
	if (w->sent <= 8 || w->sent == SCAN_RESET) {
		// Pilot reset only touched blocks[0] and the scalar tail after blocks[3].
		_Static_assert(sizeof(w->blocks[0]) % 4 == 0, "word-sized block");
		_Static_assert(offsetof(hfi_sweep_t, linkage) % 4 == 0, "word-aligned sweep tail");
		clear_words(w, offsetof(hfi_sweep_t, blocks[1]));
		size_t start = offsetof(hfi_sweep_t, linkage);
		clear_words((unsigned char *)w + start, sizeof(*w) - start);
	} else {
		clear_words(w, sizeof(*w));
	}
	s->sweep.emf = (hfi_vec_t){0};
	s->sweep.stage = 0;
	s->sweep.width = 0;
}

// Only the scan workspace overlaps this state. A byte-at-a-time
// library memset here can delay the next V0 compare on a Cortex-M4.
// Word stores also reset every pair validity flag before transitioning.
HFI_COLD static void start_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	_Static_assert(sizeof(s->carrier) % 4 == 0, "word-sized carrier");
	clear_words(&s->carrier, sizeof(s->carrier));
	s->v0.bus = 0.f;
	s->carrier.zero[0] = s->current;
	prepare_window(s, c);
	if (!HFI_PROBING(s)) {
		start_level(s, c);
	} else {
		s->level.trim = 0.f;
		s->level.spread = 0.f;
	}
}

HFI_COLD static void enter_carrier(hfi_sat_t *s, const hfi_settings_t *c, hfi_status_t status) {
	s->status = status;
	s->pending = (hfi_pulse_t){0};
	start_carrier(s, c);
}

// On a weakly salient motor, a frame error e changes the true d current
// by -e*q. Rotation of the response contributes another 2*cross*e*q.
// Use the in-phase response if at least half its slope survives this
// cancellation and the loaded field can tilt past the saliency gap.
static bool use_longitudinal(const hfi_sat_t *s, const hfi_settings_t *c) {
	if (HFI_PROBING(s) || s->cal.mode != HFI_AXIS || s->cal.b || c->ld <= .90f * c->lq ||
			s->saturation <= 4.f * s->cross || s->cross <= 0.f) {
		return false;
	}

	float ratio = 1.f - max_c(.075f, s->saliency);
	float r = s->lq_i_over_flux;
	// Compare the biased winding sweep with the stationary mixed derivative.
	float rise = HFI_SAT_D_BIAS * (s->saturation - 2.f * s->cross);
	// The probe limit is set by d-axis flux. Lq includes the very
	// saliency we are measuring and can put a valid fit over the limit.
	return s->cal.a >= (1.f - rise) * s->cross && s->cal.a <= 3.f * s->cross &&
			c->ld * c->current <= c->flux && ratio * ratio * (1.f + r * r) > 1.f;
}

enum {
	FIT_PENDING,
	FIT_WEAK,
	FIT_INCONCLUSIVE,
	FIT_REPEAT,
	FIT_LINE,
	FIT_POLE
};

// Compute the evidence without changing the live angle or enabling torque.
// The final V7 commits the fit or restarts the sweep.
HFI_COLD static int fit_scan(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	hfi_response_t mode = s->cal.mode;
	const float inv = 1.f / SCAN;
	float w_mean = w->mean;
	float avg = w_mean * inv;
	if (!(avg > .015f * c->current) || !finite_f(avg)) {
		return FIT_WEAK;
	}
	// With a late signal the missing axes bias all four harmonics.
	// Repeat once at the same voltage, without averaging in the
	// incomplete sweep. A silent sweep still takes the weak path above.
	if (s->missing) {
		s->missing = 0;
		if (!HFI_PROBING(s)) {
			s->sweep.resampled = true;
			return FIT_REPEAT;
		}
	}
	if ((!HFI_PROBING(s) || HFI_FOLLOW_AXIS(s)) && !w->combined) {
		s->sweep.delta = motion(s, c);
		if (!combine(s, c)) {
			return FIT_INCONCLUSIVE;
		}
	}
	float turn = s->sweep.delta;
	float abs_turn = fabsf(turn);
	if (HFI_PROBING(s) && HFI_FOLLOW_AXIS(s)) {
		hfi_vec_t axis = scale(w->second, 1.f / w_mean);
		if (!(length(axis) > .30f) || abs_turn > .18f) {
			return FIT_INCONCLUSIVE;
		}
		float line;
		align_half(axis, unit(s->angle), &line);
		utils_norm_angle_rad_call(&line);
		w->fit.theta = line;
		s->spatial = axis;
		return FIT_LINE;
	}
	float min_turn = hfi_sat_low_side(c) && s->sweep.width == 2 ? .025f : .012f;
	float line_amp = length(w->second);
	if (!HFI_PROBING(s) && w->rotating && abs_turn > min_turn && fabsf(s->speed) <= HFI_SAT_SCAN_SPEED &&
			line_amp > .06f * w_mean) {
		float line = .5f * argument(w->second);
		hfi_vec_t emf = scale(mul(s->sweep.emf, conj_v(unit(line))), .125f * c->dt / c->flux);
		float diff = fabsf(emf.y) - abs_turn;
		if (emf.x * emf.x + diff * diff < .36f * turn * turn) {
			if (emf.y * turn < 0.f) {
				line += (float)M_PI;
				emf = scale(emf, -1.f);
			}
			utils_norm_angle_rad_call(&line);
			w->fit.theta = line;
			s->saliency = 1.f - s->ld_over_lq;
			s->cross = s->cal.a;
			s->sweep.emf = emf;
			return FIT_LINE;
		}
	}
	hfi_vec_t h0 = scale(w->dc, inv), h1 = scale(w->first, inv);
	hfi_vec_t h3 = scale(w->third, inv);
	float var = w->power * inv - (dot(h0, h0) + dot(h1, h1) + dot(h3, h3));
	bool wide = s->sweep.width > 1;
	bool steady = abs_turn < .05f &&
			(wide ? (axis_mode(mode) || mode == HFI_ROTATING) && line_amp > .06f * w_mean :
					(mode == HFI_AXIS || mode == HFI_ROTATING) && line_amp > .12f * w_mean);
	if (steady || abs_turn < .01f) {
		float leak = inv * inv * (dot(w->forward, w->forward) + dot(w->backward, w->backward));
		var = max_c(.10f * var, var - leak) * ((SCAN - 3.f) / (SCAN - 5.f));
	}
	hfi_vec_t pole = scale(add(h1, scale(h0, 2.f)), .2f);
	hfi_vec_t artifact = scale(w->common_second, inv);
	float common = w->even_sum * inv;
	float variance = w->even_power * inv - common * common;
	const hfi_evidence_t *prior = &s->prior;
	unsigned n = prior->count;
	if (n) {
		float delta = 4.f * turn;
		if (line_amp > .025f * w_mean && mode != HFI_SLOTS) {
			delta = .5f * argument(mul(w->second, conj_v(prior->second)));
		}
		hfi_vec_t rotation = unit(delta);
		hfi_vec_t old = mul(scale(add(prior->first, scale(prior->dc, 2.f)), .2f), rotation);
		steady = steady && fabsf(delta) < .15f;
		float len_old = length(old);
		// 10 * (SCAN - 3) / 16 = 290 / 16 = 18.125 exact.
		bool resolved = (!wide || len_old > .001f * prior->amplitude) &&
				dot(pole, pole) * 18.125f > var &&
				len_old * len_old * 18.125f > prior->variance;
		if (fabsf(delta) > .86f || (n > 1 && !steady) ||
				((!steady || resolved) && dot(pole, old) < .5f * length(pole) * len_old)) {
			return FIT_INCONCLUSIVE;
		}
		float ratio = prior->amplitude / avg;
		float x = ratio * ratio;
		float weight = n * x;
		float norm = 1.f / (1.f + weight * x);
		hfi_vec_t rotor = scale(rotation, weight);
		h0 = scale(add(h0, mul(prior->dc, rotor)), norm);
		h1 = scale(add(h1, mul(prior->first, rotor)), norm);
		h3 = scale(add(h3, mul(prior->third, mul(rotor, sq_v(rotation)))), norm);
		pole = scale(add(pole, scale(old, weight)), norm);
		float n2 = norm * norm, w2 = weight * weight;
		var = n2 * (var + w2 * prior->variance);
		artifact = scale(add(artifact, scale(prior->artifact, weight)), norm);
		variance = n2 * (variance + w2 * prior->common_variance);
	}
	float pole_sq = dot(pole, pole);
	float len_pole = sqrtf(pole_sq);
	float residual = dot(artifact, pole);
	float base = max_c(pole_sq, 1e-6f * avg * avg);
	bool contaminated = residual > .40f * base &&
			residual * residual > (2.f / SCAN) * variance * base;
	// Batch 1/var, 1/avg and 1/len_pole into a single VDIV.
	float var_d = max_c(var, 1e-10f);
	float p_d = max_c(len_pole, 1e-8f);
	float vp = var_d * p_d;
	float inv_vap = 1.f / (vp * avg);
	float inv_avg = inv_vap * vp;
	float inv_vp = inv_vap * avg;
	float snr = sqrtf((2.f * (SCAN - 3)) * (inv_vp * p_d));
	s->snr = len_pole * snr * 2.23606798f;
	s->confidence = len_pole * inv_avg;
	float inv_p = inv_vp * var_d;
	float inv_pole = snr * inv_p;
	s->axial = dot(h1, pole) * inv_pole;
	s->lag = dot(h0, pole) * inv_pole;

	bool resolved = s->axial >= 2.25f && s->lag >= 4.f &&
			s->axial >= .20f * s->lag && s->axial <= 1.25f * s->lag;
	if (steady && wide && s->confidence < .002f) {
		hfi_vec_t ld = align_half(w->second, pole, NULL);
		float u = dot(pole, ld);
		float v = dot(h3, mul(ld, sq_v(ld)));
		float total = 3.f * u + v;
		float dc = dot(h0, ld), ac = dot(h1, ld);
		if (total > .004f * avg && u * snr > 1.35f && v * snr > 4.f &&
				dc > 0.f && ac > 0.f && fabsf(dc - 2.f * ac) * snr < 3.5f * 2.23606798f) {
			s->snr = 0.597614305f * total * snr;
			s->confidence = .25f * total * inv_avg;
			pole = scale(ld, u);
			resolved = true;
		}
	}
	float required = line_amp > .04f * w_mean ? 6.f : 8.f;
	if (contaminated || !resolved || !finite_f(s->snr) || s->confidence < .001f || s->snr < required) {
		// A stationary line can align repeated scans. On highly salient
		// machines the pole signal can be much weaker than the line.
		// Keep commissioning to one wide repeat and retain both pole checks.
		bool still = abs_turn < .01f && line_amp > .025f * w_mean;
		bool retry = !n && s->snr >= 2.5f && s->lag > 1.f && (s->sweep.width <= 2 || still) &&
				abs_turn < .2f;
		bool rotating = !HFI_PROBING(s) && s->cal.mode == HFI_ROTATING;
		unsigned repeats = wide ? (rotating ? 3u : 1u) : 7u;
		bool repeat = retry || (steady && n < repeats);
		if (repeat && finite_f(s->snr) && (!contaminated || (wide && steady && !HFI_PROBING(s)))) {
			float boost = 1.f;
			float peak_amp = sqrtf(w->peak_squared);
			if (steady && wide) {
				float span = s->sweep.width * s->pending.volts / s->base_v;
				float goal = hfi_sat_low_side(c) ? .71f : .78f;
				float gain = goal * c->current / peak_amp;
				boost = clip(gain * span * (1.f / .60f), span * (1.f / .60f), 1.17f);
				// A strong pole with a collapsed axial component may be
				// overdriven. Retry once at the .40 reference span.
				if (hfi_sat_low_side(c) && !contaminated && s->snr >= required &&
						s->lag >= 4.f && s->axial < .20f * s->lag && span > .40f) {
					boost = .40f / .60f;
					// Keep the prior for direction agreement. Give it
					// zero weight in the harmonic combination above.
					avg = 0.f;
				}
			} else if (hfi_sat_low_side(c)) {
				float limit = max_c(avg * (1.f / .65f), peak_amp * (1.f / .78f));
				boost = clip(c->current / limit, 1.f, 1.20f);
			}
			s->prior = (hfi_evidence_t){h0, h1, w->second, h3, var_d, avg, boost, n + 1,
					artifact, variance};
			return FIT_REPEAT;
		}
		return FIT_INCONCLUSIVE;
	}

	s->correction = scale(calibrate_gain(w), (mode == HFI_SLOTS ? .5f : 1.f));
	prepare_clarke(s);
	s->spatial = add(scale(w->second, inv * inv_avg), s->correction);
	w->fit.third = add(h3, mul(s->correction, pole));
	w->fit.pole = pole;
	w->fit.mean = avg;
	w->fit.variance = var;
	w->fit.theta = argument(pole);
	w->fit.d = unit(w->fit.theta);
	return FIT_POLE;
}

HFI_COLD static void resolve(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	if (w->fit_result == FIT_PENDING) {
		w->fit_result = fit_scan(s, c);
	}

	switch (w->fit_result) {
	case FIT_WEAK:
		s->status = HFI_NO_RESPONSE;
		return;
	case FIT_REPEAT:
		restart_scan(s);
		s->snr = 0;
		s->pending = (hfi_pulse_t){0};
		return;
	case FIT_LINE:
		s->angle = w->fit.theta;
		enter_carrier(s, c, HFI_TRACKING);
		return;
	case FIT_POLE:
		break;
	default:
		goto inconclusive;
	}

	hfi_response_t mode = s->cal.mode;
	float turn = s->sweep.delta;
	float abs_turn = fabsf(turn);
	float avg = w->fit.mean;
	float var = w->fit.variance;
	hfi_vec_t pole = w->fit.pole;
	hfi_vec_t third = w->fit.third;
	float theta = w->fit.theta;
	s->pole = theta;
	hfi_vec_t d = w->fit.d;
	float projection = dot(s->spatial, sq_v(d));
	float sp_len = length(s->spatial);
	bool use_line = mode != HFI_SLOTS && mode != HFI_CURVATURE;
	if (use_line && projection < -.08f && sp_len > .10f) {
		goto inconclusive;
	}
	if (use_line && (projection > .045f || sp_len > .1f)) {
		float line;
		hfi_vec_t line_u = align_half(s->spatial, d, &line);
		if (slot_axis(s)) {
			theta += .30f * utils_angle_difference_rad_call(line, theta);
			d = unit(theta);
		} else {
			theta = line;
			d = line_u;
		}
	}
	if (s->cal.invert) {
		theta += (float)M_PI;
		d = scale(d, -1.f);
	}
	utils_norm_angle_rad_call(&theta);
	s->angle = theta;
	s->angle_unit = d;
	s->angle_unit_ref = theta;
	s->angle_unit_valid = true;
	hfi_vec_t d2 = sq_v(d);
	float gap = dot(s->spatial, d2) * avg;
	float gd = max_c(avg + gap, .25f * avg);
	float gq = max_c(avg - gap, .25f * avg);
	// Batch 1/(gd*gq) and 1/c->flux into a single VDIV.
	float gdgq = gd * gq;
	float inv_gdgq_f = 1.f / (gdgq * c->flux);
	float inv_flux = inv_gdgq_f * gdgq;
	float inv_gdgq = inv_gdgq_f * c->flux;
	s->sweep.emf = scale(mul(s->sweep.emf, conj_v(d)), .125f * c->dt * inv_flux);
	if (!HFI_PROBING(s) && abs_turn > SCAN_SIGN_TURN && s->sweep.emf.y * turn < 0.f) {
		goto inconclusive;
	}
	float inv_gd = inv_gdgq * gq;
	float u = dot(pole, d);
	float v = dot(third, mul(d2, d));
	s->saliency = (gd - gq) * inv_gd;
	s->cross = clip(2.f * (u - v) * c->current * inv_gdgq, -.3f, .3f);
	s->saturation = clip((6.f * u + 2.f * v) * c->current * (inv_gd * inv_gd), -.8f, .8f);
	bool axial = use_longitudinal(s, c);
	bool settle = axial || (!HFI_PROBING(s) && (mode == HFI_SLOTS || mode == HFI_CURVATURE));
	enter_carrier(s, c, settle ? HFI_SETTLING : HFI_TRACKING);
	s->carrier.longitudinal = axial;
	// Compare residual current from the scan with the transverse
	// response of one running half-pulse at the tracker limit. Keep
	// a clear restoring slope even with a sixth harmonic of size b.
	float signal = c->current * s->steer_p * max_c(.075f, s->saliency) * TRACK_LIMIT;
	if (!HFI_PROBING(s) && s->saliency > 6.f * fabsf(s->cal.b) && var > signal * signal) {
		s->level.spread = TRACK_LIMIT * TRACK_LIMIT;
	}
	return;
inconclusive:
	s->status = HFI_INCONCLUSIVE;
}

// A pair spans 4n+2 half periods. The two zero half periods exchange the
// V0 and V7 sampling roles so a fixed offset cannot masquerade as saturation.
HFI_COLD static void visit(hfi_sat_t *s, const hfi_sample_t *a, int h) {
	hfi_sweep_t *w = &s->scan;
	int n = s->sweep.width;
	hfi_vec_t ab = a->ab;
	if (h == 0 || h == 2 * n + 1) {
		w->end = s->current = ab;
	} else if (h == n || h == 3 * n + 1) {
		w->peak = ab;
		if (h == n) {
			w->vector = ab;
			w->common = a->common;
		} else {
			w->neg_common = a->common;
		}
	} else if (h == 2 * n || h == 4 * n + 1) {
		hfi_vec_t z = sub(w->peak, scale(add(w->end, ab), .5f));
		s->current = ab;
		if (h == 2 * n) {
			w->positive = z;
		} else if (w->sent == SCAN) {
			// Final pair DFT runs on V0 (where pulse_scan returns immediately);
			// block 3 motion sqrtf runs inside motion() on V7.
			accumulate(s, s->pending.axis, z, SCAN);
			w->complete = true;
		} else {
			// Offload intermediate pair accumulation to the idle V7 interrupt.
			w->acc_axis = s->pending.axis;
			w->acc_neg = z;
			w->acc_sent = w->sent;
		}
	}
}

// Low-side shunts only conduct at the all-low extremum. Center a
// positive excursion around one V0 and a negative excursion around
// another. The two endpoint chords share a real zero-current reference.
HFI_COLD static void low_visit(hfi_sat_t *s) {
	hfi_sweep_t *w = &s->scan;
	int n = s->sweep.width;
	int ticks = (n + 1) / 2;
	int h = s->sweep.stage;
	const hfi_sample_t *a = &s->sample[0];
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
		w->end = a->ab;
	}
}

HFI_ICODE static HFI_HOT void adjust(hfi_sat_t *s, const hfi_settings_t *c, float e) {
	if (UTILS_UNLIKELY(s->burst | s->rest)) {
		e *= .65f;
	}
	// Non-finite magnitudes sort above the positive tracking limit.
	if (UTILS_UNLIKELY((bits(e) & 0x7fffffffu) > bits(TRACK_LIMIT))) {
		if (!finite_f(e)) {
			s->status = HFI_BAD_SAMPLE;
			return;
		}
		e = e > 0.f ? TRACK_LIMIT : -TRACK_LIMIT;
	}
	const hfi_pll_t *p = &s->pll;
	float wn = p->wn;
	float dt = p->dt;
	// Variance of the tracker output scales as input variance times
	// bandwidth / sample rate. Use the actual demodulation interval,
	// from one pulse pair to a complete multi-direction measurement.
	hfi_level_t *l = &s->level;
	float w = p->weight;
	l->noise += w * (wn * dt * e * e - l->noise);
	l->speed += w * (s->speed - l->speed);
	l->age = 0.f;
	float trim = l->trim - .025f * fabsf(l->speed);
	float quiet = 1.f;
	if (UTILS_UNLIKELY(trim > 0.f)) {
		quiet -= .5f * trim;
		wn *= quiet;
	}
	float base_wn = wn;
	// At constant acceleration the PI tracker trails by roughly a/wn².
	// A sustained signed error on the plain axis is evidence of lag.
	// Average the residual to reject pulse jitter. Leave
	// spatial carriers alone because they have angle-periodic errors.
	if (p->adaptive) {
		hfi_carrier_t *t = &s->carrier;
		// A strong d-axis signal can reveal a load release sooner.
		// Require a larger residual before widening its bandwidth.
		// During a fast release the current slew leaks into the
		// demodulated signal. Keep the normal gain until it settles.
		float rate = l->releasing ? wn : p->rate * quiet;
		t->mean_error += rate * dt * (e - t->mean_error);
		float lag = fabsf(t->mean_error) - p->threshold;
		if (UTILS_UNLIKELY(lag > 0.f && !l->releasing)) {
			wn += min_f(lag * (1.f / .075f), 1.f) * (p->ceiling * quiet - wn);
		}
	}
	wn = min_f(wn, p->limit);
	// Frequent clipping reduces the slope of the phase detector. A
	// random sign must not increase the bandwidth or wind up speed.
	float speed_gain = wn;
	// Spread is nonnegative, with +0 denoting a disabled estimate.
	if (UTILS_UNLIKELY(bits(l->spread) != 0u)) {
		l->spread += w * (e * e - l->spread);
		float r = l->spread * (1.f / (TRACK_LIMIT * TRACK_LIMIT));
		if (r > .5f) {
			wn = min_f(wn, base_wn);
			// Use the midpoint of linear and squared gain
			// and bleed off speed while the sign is noisy.
			float k = 1.f - .875f * (2.f * r - 1.f);
			s->speed -= .5f * wn * dt * (1.f - k) * k * s->speed;
			speed_gain = k * (.5f + .5f * k) * wn;
		}
	}
	float wn_dt_e = wn * dt * e;
	s->speed += speed_gain * wn_dt_e;
	if (UTILS_UNLIKELY(fabsf(s->speed) >= HFI_SAT_MAX_SPEED)) {
		s->speed = s->speed > 0.f ? HFI_SAT_MAX_SPEED : -HFI_SAT_MAX_SPEED;
		s->clipped_time += dt;
		if (s->clipped_time > .012f) {
			s->status = HFI_OUT_OF_RANGE;
			return;
		}
	} else {
		s->clipped_time = 0.f;
	}
	// V0 has already predicted the phase for the current PI. Replace
	// that prediction only when there is an actual observation.
	s->angle = (s->carrier.phase + 1.7f * wn_dt_e) + c->dt * s->speed;
	if (UTILS_UNLIKELY(fabsf(s->angle) > (float)M_PI)) {
		utils_norm_angle_rad_call(&s->angle);
	}
}

// Four V0-to-V0 current increments. Three mutually orthogonal
// contrasts reject a constant slope. In-phase measures differential
// response, quadrature measures relaxation and the alternating term
// measures the asymmetry of positive and negative excursions.
HFI_ICODE_SINGLE static HFI_NOINLINE void echo_axis(hfi_sat_t *s, float vx, float vy) {
	hfi_vec_t v0 = {vx, vy};
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (!s->pending.volts) {
		s->current = v0;
		s->end = v0;
		return;
	}
	// One observation per V0, including with phase shunts.
	int i = (s->stage + 3) & 3;
	t->echo_cur[i] = v0;
	// Recompute one pair each tick. A running total would accumulate drift.
	int half = i >> 1;
	hfi_vec_t pair = add(v0, t->echo_cur[i ^ 1]);
	t->zero[half] = pair;
	if (t->samples >= 3) {
		s->current = scale(add(pair, t->zero[half ^ 1]), .25f);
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

// A-B is common to the in-phase and alternating contrasts. Keep
// each contrast in sample order so cancellation rounds as before.
HFI_INLINE void echo_contrasts(hfi_vec_t *w, hfi_vec_t a, hfi_vec_t b, hfi_vec_t c, hfi_vec_t d) {
	hfi_vec_t diff = sub(a, b);
	w[0] = add(sub(diff, c), d);        // +--+
	w[1] = sub(sub(add(a, b), c), d);   // ++--
	w[2] = sub(add(diff, c), d);        // +-+-
}

static HFI_NOINLINE void echo_group(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t voltage) {
	hfi_carrier_t *t = &s->carrier;
	const hfi_vec_t *samples = t->echo_cur;
	hfi_vec_t wi[3], wv[3];
	// All four currents are already available from the PI filter.
	echo_contrasts(wi, scale(sub(samples[0], s->end), .25f), scale(sub(samples[1], samples[0]), .25f),
			scale(sub(samples[2], samples[1]), .25f), scale(sub(samples[3], samples[2]), .25f));
	echo_contrasts(wv, t->echo_v[0], t->echo_v[1], t->echo_v[2], voltage);
	// Advance even when this group fails the response test.
	s->end = samples[3];
	hfi_vec_t axis = conj_v(s->prev.axis);
	hfi_vec_t wi0 = mul(wi[0], axis);
	hfi_vec_t wv0 = mul(wv[0], axis);
	if (wv0.x < .2f * c->run || wi0.x < .04f * c->current) {
		if (++s->missing >= 8) {
			s->status = HFI_NO_RESPONSE;
		}
		return;
	}
	s->missing = 0;
	hfi_vec_t cur = mul(axis, s->current);
	hfi_vec_t direction = t->last_direction;
	hfi_vec_t wi1 = mul(wi[1], axis);
	hfi_vec_t wv1 = mul(wv[1], axis);
	hfi_vec_t wi2 = mul(wi[2], axis);
	hfi_vec_t wv2 = mul(wv[2], axis);
	float ratio = s->ld_over_lq * .97f;
	float inv_ax = 1.f / (wi0.x * wv0.x);
	float inv_i = inv_ax * wv0.x;
	float inv_v = inv_ax * wi0.x;
	float transverse = ratio * inv_v;
	float G = wi0.x * inv_v;
	float F = wi2.x * inv_i - wv2.x * inv_v;
	float H = wi1.x * inv_i - wv1.x * inv_v;
	hfi_vec_t d2 = sq_v(direction);
	hfi_vec_t v1 = {G, G * (wi0.y * inv_i - transverse * wv0.y)};
	hfi_vec_t v2 = {H, wi1.y * inv_i - transverse * wv1.y};
	hfi_vec_t v3 = scale((hfi_vec_t){F, wi2.y * inv_i - transverse * wv2.y}, c->current * inv_i);
	t->positive = add(t->positive, mul(v1, d2));
	t->negative = add(t->negative, mul(scale(v2, G), d2));
	// Only the quadrature components enter the polarity and load estimates.
	float x = v3.x * direction.y;
	float y = v3.y * direction.x;
	t->sum.y += y + x;
	t->dc.y += x - y;
	t->base.y += cur.y * direction.x + cur.x * direction.y;
	t->volt_sum += G;
	t->mid += H;
	if (++t->count == 4) {
		t->count = 0;
		float r = .25f;
		float inv = 1.f / t->volt_sum;
		hfi_vec_t aa = scale(t->positive, inv);
		hfi_vec_t bb = scale(t->negative, inv);
		float cy = t->sum.y * r;
		float dy = t->dc.y * r;
		float q = t->base.y * (r * s->inv_current);
		float a0 = t->volt_sum * r;
		float mix = t->last_reduction;
		float pu = -16.f * bb.y + (4.f + mix) * cy + (5.f - 5.f * mix) * dy;
		float pk = 1.25f * clip(32.f * s->cal.a * s->cal.b, .16f, .52f);
		t->rho = aa;
		t->operating = (hfi_vec_t){bb.y, q};
		s->axial = bb.x;
		s->lag = t->mid * r;
		t->mid = 0;
		t->g = a0;
		t->fresh = true;
		if (t->samples >= 8 && !HFI_PROBING(s)) {
			adjust(s, c, pu - q * pk);
		}
		t->positive = t->negative = (hfi_vec_t){0};
		t->sum.y = t->dc.y = t->base.y = 0.f;
		t->volt_sum = 0;
	}
}

static HFI_NOINLINE void reduce_echo(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	int i = t->ready - 1;
	hfi_vec_t voltage = scale(pulse_voltage(t, c), .25f);
	if (i < 3) {
		t->echo_v[i] = voltage;
	} else {
		echo_group(s, c, voltage);
	}
}

HFI_COLD static void update_tref(hfi_carrier_t *t, float val, float tr, int skip) {
	if (++t->ng > skip) {
		float target = tr != 0.f ? val / (1.f + tr) : val;
		t->tref += (target - t->tref) / (float)(t->ng - skip);
		t->inv_tref = t->tref > 0.f ? 1.f / t->tref : 0.f;
	}
}

// The conventional negative sequence rotates at 2*theta. The slot terms
// at -4 and -10 appear at -6 and -12 after rotating into the estimated
// frame. Their slopes can locally cancel the 2*theta restoring slope.
// Subtract the predicted transverse ripple. With low-side shunts the
// longitudinal response supplies a second constraint near those folds.
static HFI_NOINLINE float slot_error(hfi_sat_t *s, const hfi_settings_t *c, bool low, float d, float q, hfi_vec_t volts,
		hfi_vec_t z_raw, float dv_den, float y_sub, float gap) {
	hfi_carrier_t *t = &s->carrier;
	float delay = (low ? 1.5f : 3.f) * s->speed * c->dt;
	bool inverted = t->slot_inv;
	float b1 = t->slot_b1;
	float b2 = t->slot_b2;
	hfi_vec_t z = unit6_near(s, t->phase - delay);
	hfi_vec_t u = mul(z, rot2_near(t->slot_uk * q));
	float dy = gap - 1.5f * b1 * u.x;
	if (b2 != 0.f) {
		dy -= 3.f * b2 * (2.f * u.x * u.x - 1.f);
	}
	float d1 = max_f(volts.x, t->min_run);
	float dx = 0.f, dx_val = 0.f, ex = 0.f, tr = 0.f;
	bool use_long = low && !inverted;
	float d2 = use_long ? max_f(.5f, 1.f + .24f * d) : 1.f;
	// Before the reference is usable, only a learning sample needs
	// the longitudinal harmonic. Keep the gain measurement either way.
	use_long = use_long && (t->ng > 12 || fabsf(q) < .075f);
	if (use_long) {
		hfi_vec_t v = mul(z, rot2_near(.27f * q));
		tr = .83f * (b1 * v.x + (b2 != 0.f ? b2 * (2.f * v.x * v.x - 1.f) : 0.f));
		dx_val = .17f * q - 5.f * b1 * v.y;
		if (b2 != 0.f) {
			dx_val -= 22.f * b2 * v.x * v.y;
		}
		if (t->ng > 12 && t->tref > 0.f) {
			dx = dx_val;
		}
	}
	const float xw = .18f;
	float d12 = d1 * d2;
	float d3 = max_f(dy * dy + xw * dx * dx, .015f);
	// Batch 1/z_raw.x, 1/dv_den, 1/(d1*d2), and 1/d3 into a single VDIV.
	float p_zd = z_raw.x * dv_den;
	float p_d = d12 * d3;
	float inv_all = 1.f / (p_zd * p_d);
	float inv_zd = inv_all * p_d;
	float inv_d = inv_all * p_zd;
	float y = z_raw.y * (inv_zd * dv_den) - y_sub;
	if (low) {
		y -= t->dead_ratio * (volts.y * (inv_zd * z_raw.x));
	}
	float ey;
	if (s->cal.mode == HFI_AXIS_SIX && !inverted) {
		float x = clip_f(q * t->armature, -1.2f, 1.2f);
		ey = y + b1 * ((1.f - x * x) * z.y + 2.f * x * z.x);
	} else {
		hfi_vec_t u_shift = mul(u, rot2_near(.23f * q));
		ey = y + b1 * u_shift.y + b2 * (2.f * u.y * u.x);
	}
	float g = z_raw.x * (inv_d * d3);
	float inv_d3 = inv_d * d12;
	if (use_long) {
		if (UTILS_UNLIKELY(t->ng < 32 && fabsf(q) < .075f)) {
			update_tref(t, g, tr, 6);
			if (UTILS_UNLIKELY(t->ng == 13 && t->tref > 0.f)) {
				dx = dx_val;
				d3 = max_f(dy * dy + xw * dx * dx, .015f);
				inv_d3 = 1.f / d3;
			}
		}
		if (t->ng > 12 && t->tref > 0.f) {
			ex = clip_f(g * t->inv_tref - 1.f - tr + .006f * q * q, -.016f, .016f);
		}
	}
	t->rho = (hfi_vec_t){ex, ey};
	t->operating = (hfi_vec_t){g, q};
	t->fresh = true;
	return (dy * ey + xw * dx * ex) * inv_d3;
}

HFI_INLINE void track_axis(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t v0, hfi_vec_t v7) {
	bool low = long_pulse(s, c);
	hfi_vec_t peak = s->peak;
	hfi_vec_t current = s->current;
	float prev = s->prev.volts;
	float volts = s->pending.volts;
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (low) {
		// Average across opposite peaks. A repeated sign keeps the previous
		// midpoint for one more tick. Every doublet has both signs.
		if (prev * volts < 0.f) {
			current = scale(add(v0, peak), .5f);
		} else if (!volts || (HFI_WIND(s) && !prev)) {
			current = v0;
		}
	} else if (!volts && !s->stage) {
		// On a running handoff there is no preceding V7 or peak yet.
		// A zero current here causes the PI to reapply the entire step.
		current = v0;
	} else {
		current = scale(add(v7, volts ? v0 : peak), .5f);
	}
	s->current = current;
	if (UTILS_LIKELY(prev)) {
		hfi_vec_t mid = scale(add(s->end, low ? v0 : v7), .5f);
		t->input.raw = sub(peak, mid);
		if (low) {
			mid = HFI_WIND(s) ? scale(add(mid, peak), .5f) : current;
		}
		t->input.current = mid;
		t->input.axis = s->prev.axis;
		t->ready = low ? 1 : (s->stage & 3) + 1;
		t->settling = t->index != 0;
	} else {
		t->ready = 1;
	}
	t->input.volts = prev;
	s->end = low ? peak : v7;
	s->peak = v0;
}

static float reduce_axis_neg(
		const hfi_sat_t *s, const hfi_settings_t *c, bool low, float iq, float *k_io) {
	const hfi_carrier_t *t = &s->carrier;
	float r = -t->load_shape;
	float x = clip_f(iq * r, -2.1f, 2.1f);
	float x2 = x * x;
	float high = (low ? .19f : .17f) + .20f * max_f(0.f, t->dead_ratio - .495f)
			- .03f * max_f(0.f, fabsf(x) - 1.05f);
	float k = *k_io * .58f;
	float d_a = x2 + .78f;
	float harmonic = 0.f;
	if (s->cal.b != 0.f) {
		float d_b = x2 + .36f;
		float inv_ab = 1.f / (d_a * d_b);
		k += (high * r - k) * x2 * (inv_ab * d_b);
		float phase = t->phase - (low ? 1.5f : 3.f) * s->speed * c->dt;
		hfi_vec_t u = unit6_near(s, phase);
		float si = 1.15f * (3.f * x2 * (inv_ab * d_a) - 1.f);
		float co = .88f * x * (2.f - .61f * x2);
		harmonic = s->cal.b * (si * u.y - co * u.x);
	} else {
		k += (high * r - k) * x2 / d_a;
	}
	*k_io = k;
	return harmonic;
}

// Expected transverse response at the measured load, relative to the
// in-phase response. A slot harmonic adds to the smooth mixed derivative.
HFI_INLINE float axis_cross(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t i) {
	hfi_carrier_t *t = &s->carrier;
	float k = t->axis_slope;
	bool slots = s->slot_mode;
	float q2 = min_f(i.y * i.y, 1.f);
	float harmonic = 0.f;
	if (s->cal.mode == HFI_AXIS_SIX || !slots) {
		k *= 1.04f - .08f * q2;
		if (s->cal.a < -.005f && s->saliency < .29f) {
			float r = -t->load_shape;
			float chi = fabsf(i.y * r);
			k += .062f * r * max_f(0.f, min_f(2.1f, chi) - .44f) + .42f * i.x;
		} else if (s->cal.a < 0.f) {
			harmonic = reduce_axis_neg(s, c, long_pulse(s, c), i.y, &k);
		} else {
			k += t->load_shape * (q2 - .17f);
			if (s->cal.mode == HFI_AXIS_SIX) {
				k += t->tilt * clip_f(fabsf(i.y) - .55f, 0.f, .45f);
			} else if (t->armature > 0.f && fabsf(i.y) > 1.f) {
				// Match the calibrated slope at the reference current.
				k /= 1.f + t->armature * (i.y * i.y - 1.f);
			}
		}
	} else {
		k *= 1.f + .18f * q2;
	}
	return k * i.y + harmonic;
}

// The transverse response can lose its restoring slope under load.
// Project the two residuals onto their joint angle sensitivity. Keep
// the voltage and current factors through both terms for one division.
static HFI_NOINLINE float longitudinal_error(
		hfi_sat_t *s, hfi_vec_t i, hfi_vec_t z, float volts, float dvq, float gap) {
	hfi_carrier_t *t = &s->carrier;
	float d = clip(i.x, -1.f, 1.f);
	float q = clip(i.y, -2.f, 2.f);
	float sat = s->saturation;
	float x = s->cross;
	if (UTILS_UNLIKELY(t->ng < AXIAL_ZERO_SAMPLES && fabsf(d) < .1f && fabsf(q) < .1f)) {
		update_tref(t, z.x / volts, sat * d, 6);
	}
	float dx = t->ng >= AXIAL_ZERO_SAMPLES ? (sat - 2.f * x) * q : 0.f;
	float dy = gap + (sat - x) * max_c(d, 0.f);
	float k = x + t->armature * clip(d, 0.f, HFI_SAT_D_BIAS);
	float ex = z.x * t->inv_tref - volts * (1.f + sat * d + t->load_shape * q * q);
	float ey = (z.y - z.x * k * i.y) * volts - z.x * t->dead_ratio * dvq;
	return (dy * ey + dx * z.x * ex) / (z.x * volts * (dy * dy + dx * dx));
}

static HFI_FAST bool reduce_axis_pair(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_pair_t *p, float in_volts, bool low, bool paired) {
	hfi_carrier_t *t = &s->carrier;
	float sign = in_volts > 0.f ? 1.f : -1.f;
	hfi_vec_t ax = conj_v(scale(add(t->input.axis, p->axis), .5f));
	hfi_vec_t z = mul(ax, scale(sub(t->input.raw, p->raw), .5f * sign));
	hfi_vec_t v = mul(ax, scale(sub(t->input.duty, p->duty), .5f * sign));
	hfi_vec_t i = mul(ax, scale(add(t->input.current, p->current), t->half_inv_current));
	if (!paired) {
		*p = t->input;
	}
	float expected = s->dt_over_ld * fabsf(in_volts);
	if (UTILS_LIKELY(z.x > .08f * expected)) {
		s->missing = 0;
		float gap = max_f(s->saliency, .075f);
		float dv_den = low ? max_f(t->min_run * running_level(s), v.x) : 1.f;
		float err;
		if (UTILS_UNLIKELY(t->longitudinal)) {
			err = longitudinal_error(s, i, z, low ? dv_den : fabsf(in_volts), low ? v.y : 0.f, gap);
		} else {
			float y_cross = axis_cross(s, c, i);
			if (s->slot_mode && !HFI_WIND(s)) {
				err = slot_error(s, c, low, i.x, i.y, v, z, dv_den,
						y_cross, max_f(.06f, gap + .15f * i.x));
			} else {
				float gap_den = !HFI_WIND(s) ? gap : 1.f;
				float p_zd = z.x * dv_den;
				float inv_all = 1.f / (p_zd * gap_den);
				float y = z.y * (inv_all * (dv_den * gap_den)) - y_cross;
				if (low) {
					y -= t->dead_ratio * (v.y * (inv_all * (z.x * gap_den)));
				}
				if (UTILS_UNLIKELY(HFI_WIND(s))) {
					t->rho.y = y;
					t->operating.y = i.y;
					t->fresh = true;
					return true;
				}
				err = y * (inv_all * p_zd);
			}
		}
		if (UTILS_UNLIKELY(t->settling)) {
			err *= .65f;
		}
		adjust(s, c, err);
	} else if (++s->missing >= 12) {
		s->status = HFI_NO_RESPONSE;
	}
	return true;
}

HFI_ICODE static HFI_FAST bool reduce_axis(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	bool low = long_pulse(s, c);
	hfi_vec_t voltage = low ? pulse_voltage(t, c) : t->voltage[1];
	t->input.duty = scale(sub(t->base, voltage), .5f);
	t->base = low ? voltage : t->voltage[0];
	float in_volts = t->input.volts;
	if (UTILS_UNLIKELY(!in_volts)) {
		if (t->half_inv_current == 0.f) {
			prepare_axis(s, c);
		}
		return false;
	}
	int slot = t->ready - 1;
	hfi_pair_t *p = &t->pairs[slot];
	bool paired = hfi_sat_low_side(c) && t->shape == HFI_PULSE_PAIR;
	if (p->volts * in_volts < 0.f && (!paired || !(s->stage & 1))) {
		return reduce_axis_pair(s, c, p, in_volts, low, paired);
	}
	*p = t->input;
	return false;
}

// Two turns in seven half periods. The prime period interchanges zero
// vectors on the next turn and avoids a permanently phase-locked rectangle.
static const hfi_vec_t polygon[7] = {{1.f, 0.f}, {-.222520934f, .974927912f}, {-.900968868f, -.433883739f},
		{.623489802f, -.781831482f}, {.623489802f, .781831482f}, {-.900968868f, .433883739f},
		{-.222520934f, -.974927912f}};

static void track_spatial(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t d) {
	hfi_carrier_t *t = &s->carrier;
	float e;
	if (s->cal.mode == HFI_SLOTS) {
		// In the stator the winding/slot term rotates at -4 theta. In
		// the rotor frame it becomes -6 theta. Remove the load-dependent
		// center of the locus before observing its phase.
		float q = clip(t->operating.y, -1.f, 1.f);
		hfi_vec_t d6 = sq_v(mul(d, sq_v(d)));
		float q2 = q * q;
		hfi_vec_t center = {-s->cal.b * .333333f * q2, s->cal.a * q};
		float tr = t->g * (1.f - .5f * t->rho.x);
		if (t->ng < SLOT_ZERO_SAMPLES && fabsf(q) < .1f) {
			update_tref(t, tr, 0.f, 0);
		}
		float td = t->ng < 3 ? 0.f : tr * t->inv_tref - 1.f - s->cal.b * q2;
		td = clip(td, -.14f, .14f);
		hfi_vec_t v = mul(d6, sub(t->rho, center));
		float angle = 1.35f * s->lq_i_over_flux * q;
		e = (-(v.y + angle * v.x) * 10.f + 8.f * q * td) / (1.f + 1.6f * q2);
	} else {
		bool rising = t->rising;
		float q = clip(t->operating.y, -t->tilt_range, t->tilt_range);
		float q2 = q * q;
		float tilt = q * (s->cal.a + t->tilt_b * q2 / (1.f + t->tilt_k * q2));
		float limit = .83f;
		if (rising) {
			// Some IPMs rotate beyond 60 degrees under load. Let the
			// measured response pass the original cap gradually.
			float x = fabsf(t->operating.y) * s->lq_i_over_flux;
			float excess = max_f(0.f, x * s->ld_over_lq - 1.f);
			limit = clip(1.5f * x / (2.1f + x) + .2f * excess, limit, 1.45f);
		} else if (s->cal.a < 0.f && tilt * q < 0.f) {
			// Beyond the last measurement the axes can exchange.
			// Fade the negative tilt through zero, bounding its
			// magnitude by the fit at the reference current.
			float excess = max_f(0.f, fabsf(t->operating.y) - 1.f);
			tilt *= clip(1.f - 1.5f * excess, -1.f, 1.f);
		}
		tilt = clip_f(tilt, -limit, limit);
		hfi_vec_t r1 = small_rot(-tilt);
		hfi_vec_t err = mul(t->rho, mul(r1, r1));
		float mag = length(err);
		// The saliency ratio |Ld - Lq| / (Ld + Lq) cannot exceed one.
		// A torque step can contaminate a carrier block. Coast through
		// that block, but stop on persistent distortion.
		if (mag > 1.f) {
			if (++t->ng >= 15) {
				s->status = HFI_NO_RESPONSE;
			}
			return;
		}
		t->ng = 0;
		float line = max_f(mag, .05f);
		// A strong negative tilt can carry the incremental line
		// across quadrature. If the observed line is now more than
		// 45 degrees from the fit, steer toward negative d current
		// to restore saliency. Keep the original norm and PLL bound.
		if (!HFI_PROBING(s) && q * tilt < 0.f && fabsf(tilt) > .35f && err.x < 0.f) {
			// Blend over the same uncertainty floor as the PLL.
			float w = min_c(1.f, -err.x * (1.f / .05f));
			float y = q > 0.f ? -err.x : err.x;
			err.y += w * (y - err.y);
		}
		e = .5f * err.y / line;

		// A shallow negative fit can approach an exchange of the
		// incremental d and q axes. Only use the small-angle model
		// within the tracker's projected doubled-angle limit.
		float projected = s->cal.a + s->cal.b * (1.f / 3.f);
		if (!rising && projected < 0.f && fabsf(t->operating.y * projected) < .5f * TRACK_LIMIT) {
			if (s->lq_i_over_flux > 2.5f) {
				// At high q flux the signed slope can reverse. Blend
				// back to ordinary tracking on a strong line.
				float rest = s->saliency / (2.f - s->saliency);
				float floor = max_f(.05f, .25f * rest);
				if (line < 2.f * floor) {
					float w = min_f(1.f, 2.f - line / floor);
					float norm = max_f(line, floor);
					e += w * (.5f * err.x * err.y / (norm * norm) - e);
				}
			} else if (s->saliency <= .55f) {
				// On a modest line, the PLL floor also attenuates
				// the fitted tilt. Restore it at half the floor and
				// taper to zero as the measurement vanishes.
				float r = min_f(1.f, mag * (1.f / .05f));
				e -= 4.f * tilt * r * (1.f - r);
			}
		}
		// The seven samples straddle a changing operating point. Reduce
		// their weight in proportion to the unsettled q flux.
		float change = fabsf(t->operating.y - s->target * s->inv_current) * s->lq_i_over_flux;
		e *= clip(1.2f - 1.4f * change, .025f, 1.f);
	}
	adjust(s, c, e);
}

HFI_INLINE hfi_vec_t ripple(hfi_vec_t *history, hfi_vec_t sample, hfi_vec_t error) {
	return sub(scale(sub(scale(history[0], 2.f), add(history[1], sample)), .25f), error);
}

// The same four products give both complex sequences. Keep the
// per-sample sums and differences ahead of the block accumulation.
HFI_INLINE void code_term(hfi_carrier_t *t, hfi_vec_t x, hfi_vec_t y) {
	float xx = x.x * x.x, xy = x.x * x.y, yy = x.y * x.y;
	float ax = y.x * x.x, ay = y.x * x.y;
	float bx = y.y * x.x, by = y.y * x.y;
	t->positive.x += ax + by;
	t->positive.y += bx - ay;
	t->negative.x += ax - by;
	t->negative.y += bx + ay;
	t->gain2 += xx + yy;
	t->mix.x += xx - yy;
	t->mix.y += xy + xy;
}

HFI_INLINE uint32_t scramble(hfi_carrier_t *t) {
	uint32_t x = t->rand ? t->rand : 0x9e3779b9u;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	t->rand = x;
	return x;
}

static HFI_NOINLINE void track_carrier(hfi_sat_t *s, const hfi_settings_t *c, float vx, float vy) {
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t v0 = {vx, vy};
	// Unit DC gain and a zero at the carrier, with equal total weight
	// on the two shunt sampling instants.
	const float c1 = -.222520934f; // polygon[1].x
	const float m2c1 = -2.f * c1;
	const float m = 1.f + m2c1;
	const float inv_low = .5f / (1.f - c1);
	const float inv_phase = .25f / (1.f - c1);
	hfi_vec_t cur;
	if (hfi_sat_low_side(c)) {
		if (t->samples > 1) {
			cur = add(add(v0, t->zero[1]), scale(t->zero[0], m2c1));
			hfi_vec_t a = s->prev.axis;
			hfi_vec_t b = s->pending.axis;
			// Apply the common notch normalization after subtracting leakage.
			hfi_vec_t z = add(add(t->edge, b), scale(a, m2c1));
			float k = .639524004f * s->prev.volts * (t->g > 0.f ? t->g : s->half_dt_inv_l);
			cur = scale(sub(cur, scale(z, k)), inv_low);
		} else {
			cur = v0;
		}
		t->edge = s->prev.axis;
	} else {
		if (t->samples) {
			hfi_vec_t v7 = s->sample[1].ab;
			hfi_vec_t outer = add(v0, t->seven[0]);
			hfi_vec_t inner = add(v7, t->zero[0]);
			cur = scale(add(outer, scale(inner, m)), inv_phase);
			// The regular two-step advance cancels in the notch filter.
			// For steps 1, 2, 3 the dot products are -.223, -.901 and +.623.
			// With p = polygon[1], the remaining terms are b/2 for step 1
			// and -b*conj(p)/2 for step 3.
			if (t->samples > 1) {
				hfi_vec_t b = s->pending.axis;
				float d = dot(s->prev.axis, b);
				if (d > -.5f) {
					float k = (.5f * .639524004f) * s->prev.volts * (t->g > 0.f ? t->g : s->half_dt_inv_l);
					if (d < 0.f) {
						cur = sub(cur, scale(b, k));
					} else {
						cur = add(cur, scale(mul(b, conj_v(polygon[1])), k));
					}
				}
			}
		} else {
			cur = v0;
		}
	}
	s->current = cur;
	t->ready = 1;
	t->fresh = t->samples >= 3 && t->count == 6;
}

static HFI_NOINLINE void reduce_carrier_block(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	float inv = 1.f / max_f(1.e-8f, t->gain2);
	hfi_vec_t h = scale(t->mix, inv);
	hfi_vec_t y = sub(t->positive, mul(conj_v(h), t->negative));
	t->negative = sub(t->negative, mul(h, t->positive));
	t->positive = y;
	// The two regressors coincide if all voltages lie on one line.
	float diversity = 1.f - dot(h, h);
	float k = t->gain2 * diversity;
	float expected = k * s->dt_over_ld;
	t->mix = (hfi_vec_t){0};
	t->gain2 = 0.f;
	float mag_sq = dot(t->positive, t->positive);
	float mag = sqrtf(mag_sq);
	if (diversity > .05f && mag > .20f * expected && mag > 1e-6f) {
		s->missing = 0;
		float delay = (hfi_sat_low_side(c) ? 4.f : 4.5f) * s->speed * c->dt;
		hfi_vec_t d = unit_offset(s, t->phase, -delay);
		hfi_vec_t axis = conj_v(d);
		float kd = max_f(k, 1.e-8f);
		float inv_mk = 1.f / (mag_sq * kd);
		hfi_vec_t rho = scale(mul(t->positive, t->negative), inv_mk * kd);
		t->rho = mul(sq_v(axis), rho);
		t->g = mag * (inv_mk * mag_sq);
		t->operating = mul(axis, scale(t->base, (1.f / 7.f) * s->inv_current));
		t->fresh = true;
		if (!HFI_PROBING(s)) {
			track_spatial(s, c, d);
		}
	} else if (++s->missing >= 6) {
		// A torque step can hide the response of a few blocks.
		s->status = HFI_NO_RESPONSE;
	}
	t->positive = t->negative = t->base = (hfi_vec_t){0};
	t->count = 0;
}

static HFI_FAST void reduce_carrier(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t reg0, reg7 = {0};
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t v7 = s->sample[1].ab;
	t->fresh = false;
	hfi_vec_t x = pulse_voltage(t, c);
	reg0 = scale(sub(t->div[0], x), .25f);
	t->div[0] = x;
	if (!hfi_sat_low_side(c)) {
		hfi_vec_t z = add(t->lag0, t->voltage[1]);
		reg7 = scale(sub(t->div[1], z), .25f);
		t->div[1] = z;
		t->lag0 = t->voltage[0];
	}
	if (UTILS_LIKELY(t->samples >= 3)) {
		hfi_vec_t a = ripple(t->zero, v0, s->artifact[0]);
		code_term(t, reg0, a);
		if (!hfi_sat_low_side(c)) {
			code_term(t, reg7, ripple(t->seven, v7, s->artifact[1]));
		}
		t->base = add(t->base, s->current);
		if (++t->count == 7) {
			reduce_carrier_block(s, c);
		}
	} else {
		t->samples++;
	}
	t->zero[1] = t->zero[0];
	t->zero[0] = v0;
	if (!hfi_sat_low_side(c)) {
		t->seven[1] = t->seven[0];
		t->seven[0] = v7;
	}
}

// Two opposite excursions in the estimated q direction. Each measures
// the incremental q reluctance at a different current. Together they
// measure both the slope and curvature of the magnetization law.
static HFI_NOINLINE void track_curvature(hfi_sat_t *s, const hfi_settings_t *c, float vx, float vy) {
	hfi_vec_t v0 = {vx, vy};
	hfi_carrier_t *t = &s->carrier;
	t->fresh = false;
	if (!HFI_PROBING(s)) {
		// At the peak the PI still uses the preceding baseline. Keep
		// the peak until the return edge replaces that baseline.
		int stage = (int)s->stage - 1;
		if (s->pending.volts && stage >= 1 && stage <= 4) {
			t->ready = stage;
			if (stage & 1) {
				t->seven[0] = v0;
				return;
			}
		}
		s->current = v0;
		return;
	}
	hfi_vec_t v7;
	if (hfi_sat_low_side(c)) {
		v7 = t->zero[0];
		t->zero[0] = v0;
	} else {
		v7 = s->sample[1].ab;
	}
	if (!s->pending.volts) {
		s->current = v0;
		return;
	}
	int stage = s->stage;
	if (hfi_sat_low_side(c)) {
		if (stage == 0) {
			s->current = v0;
		}
		if (stage < 3) {
			return;
		}
		stage -= 2;
	} else {
		if (stage == 0 || stage == 1) {
			s->current = v7;
			return;
		}
		if (stage == 6) {
			return;
		}
		stage--;
	}
	t->seven[0] = v7;
	t->ready = stage;
}

static HFI_NOINLINE void reduce_curvature(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t u = s->prev.axis;
	hfi_vec_t v0 = s->sample[0].ab;
	hfi_vec_t v7 = t->seven[0];
	hfi_vec_t v = t->voltage[0];
	if (hfi_sat_low_side(c) || !HFI_PROBING(s)) {
		v = pulse_voltage(t, c);
	}
	int gap = HFI_PROBING(s) ? 0 : t->index;
	int stage = t->ready;
	if (stage & 1) {
		if (!HFI_PROBING(s)) {
			v7 = s->current;
		}
		t->mid = dot(u, v7);
		s->peak = sub(v0, v7);
		t->base = v;
	} else {
		t->mid = (t->mid + dot(u, v0)) * .5f;
		hfi_vec_t excursion = scale(add(s->peak, sub(v7, v0)), .5f);
		// Only the component along the pulse enters the slope and curvature.
		float flux = .5f * dot(sub(t->base, v), u);
		float along = dot(excursion, u);
		if (stage == 2) {
			// Curvature chooses a new gap per block. Use the first return
			// edge for setup, before the second one fits the response.
			if (UTILS_UNLIKELY(gap != s->pll.gap && !HFI_PROBING(s))) {
				s->pll.gap = gap;
				float periods = 4.f + (float)gap;
				float inv_dt = s->inv_dt * (1.f / periods);
				pll_interval(&s->pll, c->dt * periods, min_c(800.f * c->gain, .6f * inv_dt));
			}
			t->positive.x = along;
			t->volt_sum = flux;
			s->end = scale(u, t->mid);
			return;
		}
		float sign = t->flip ? -1.f : 1.f;
		float va = t->volt_sum;
		float vb = -flux;
		float volts = sign * .5f * (va + vb);
		float peak = sign * .5f * (t->positive.x - along);
		float q = .5f * (t->mid + dot(u, s->end)) * s->inv_current;
		float center = .5f * (t->positive.x + along);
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
		t->inv_g = m > s->half_dt_over_lq ? volts / peak : (2.f * s->lq_inv_dt);
		float e = 2.f * (center - shift * m) * c->current / (peak * peak);
		if (t->ng < AXIAL_ZERO_SAMPLES && fabsf(q) < .06f) {
			update_tref(t, m, 0.f, 0);
		}
		t->operating.x = dot(u, (hfi_vec_t){-s->current.y, s->current.x}) * s->inv_current;
		t->operating.y = q;
		t->rho = (hfi_vec_t){m, e};
		t->fresh = true;
		if (!HFI_PROBING(s) && t->ng >= 3 && s->status == HFI_TRACKING) {
			float a = s->cal.a, q2 = q * q;
			float h = s->saturation - 3.f * s->cross;
			float b = clip(.25f * h, -.03f, .03f) - .40f * a * a;
			float g0 = hfi_sat_low_side(c) ? .075f : .24f;
			a -= b * g0;
			float slope = max_c(.08f, 3.f * (s->cal.b ? s->cal.b : s->cross));
			float r1 = (m * t->inv_tref - 1.f) - q2 * (a + b * q2);
			float response = 1.f + a * q2;
			if (UTILS_UNLIKELY(!(response > .05f))) {
				s->status = HFI_OUT_OF_RANGE;
				return;
			}
			float wt = .06f;
			float r2 = e - 2.f * q * (a + 2.f * b * q2) / response;
			adjust(s, c, (q * r1 + wt * r2) / (slope * (q2 + wt)));
		}
	}
}

// Positive d current increases incremental saliency. Apply it where the
// slot harmonic opposes the pole and taper it to zero at rest.
static HFI_NOINLINE float steer(const hfi_sat_t *s, const hfi_settings_t *c, uint8_t ticks) {
	float inv_cur = s->inv_current;
	float id = s->id_target * inv_cur;
	float iq = clip_f(s->target * inv_cur, -1.f, 1.f);
	const float high = .24f;
	float off = (hfi_sat_low_side(c) ? 2.15f : 1.28f) * s->steer_p + .035f;
	float rem = .90f * .90f - iq * iq, need = high + off;
	float limit = UTILS_LIKELY(rem >= need * need) ? high
			: (rem <= off * off ? 0.f : sqrtf(rem) - off);
	float spd_abs = fabsf(s->speed);
	float active = clip_f(max_f(fabsf(iq) * 30.f, (spd_abs - 5.f) * .2f), 0.f, 1.f);
	limit *= active;
	float k = min_f(c->dt * (float)ticks * 1000.f, 1.f);
	const float low = .13f;
	float urgency = (spd_abs - 5.f) * .12f;
	float desired = high;
	// The request is in [low, high]. At full urgency or with at most
	// low available, the angle cannot affect the clipped result.
	if (limit > low && urgency < 1.f) {
		float x = s->angle_unit_valid && s->angle == s->angle_unit_ref ?
				s->angle_unit.x : angle_offset(s, 0.f).x;
		float c3 = x * (4.f * x * x - 3.f);
		float c6 = 2.f * c3 * c3 - 1.f;
		float stress = s->cal.b < 0.f ? -c6 : c6;
		float weight = max_f(urgency, clip_f((stress + .25f) * 1.5f, 0.f, 1.f));
		desired = low + (high - low) * weight;
	}
	desired = min_f(desired, limit);

	return c->current * (id + k * (desired - id));
}

static HFI_NOINLINE void reduce_other(hfi_sat_t *s, const hfi_settings_t *c) {
	if (s->cal.mode == HFI_ECHO) {
		reduce_echo(s, c);
	} else if (s->cal.mode == HFI_CURVATURE) {
		reduce_curvature(s, c);
	} else {
		reduce_carrier(s, c);
	}
}

// Keep the carrier-free current in the PI interrupt. Fit the angle at
// the opposite edge once the second PWM compare is already committed.
// Both reductions use the same pair of raw ADC values.
HFI_INLINE bool reduce_sample(hfi_sat_t *s, const hfi_settings_t *c) {
	bool reduced = false;
	if (axis_mode(s->cal.mode)) {
		reduced = reduce_axis(s, c);
	} else {
		reduce_other(s, c);
	}
	s->carrier.ready = 0;
	return reduced;
}

HFI_COLD static bool sample_acquiring(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_sweep_t *w = &s->scan;
	if (w->complete) {
		// On dual low-side drives the quiet pair already separates the two
		// fits. Use its V0 for the pole estimate and its V7 for tracker setup.
		if (w->wait) {
			w->fit_result = fit_scan(s, c);
		}
		return true;
	}
	if (hfi_sat_low_side(c)) {
		low_visit(s);
	} else if (!w->sent) {
		s->current = s->sample[0].ab;
	} else {
		int h = s->sweep.stage ? 2 * s->sweep.stage - 2 : 4 * s->sweep.width;
		visit(s, &s->sample[1], h);
		visit(s, &s->sample[0], h + 1);
	}
	if (w->complete) {
		if (HFI_PROBING(s) && !HFI_FOLLOW_AXIS(s)) {
			// A stationary probe skips the motion fit. Combine its four
			// blocks here to leave time for bridge shutdown at V7.
			s->sweep.delta = 0.f;
			if (!combine(s, c)) {
				s->status = HFI_INCONCLUSIVE;
			}
			w->combined = true;
			return hfi_sat_active(s);
		} else if (hfi_sat_low_side(c) && !c->spare_v7) {
			// On a two-motor controller V7 is the V0 of the other motor.
			// Fit here, unless the carrier runs at half rate, which
			// leaves every other interrupt to V7 alone.
			float avg = w->mean * (1.f / SCAN);
			if (avg > .015f * c->current && finite_f(avg)) {
				s->sweep.delta = motion(s, c);
				if (HFI_PROBING(s)) {
					w->combined = combine(s, c);
				}
			}
		}
	}
	return true;
}

HFI_INLINE bool read_v0(hfi_sat_t *s, const hfi_settings_t *c,
		const float abc[3], const float duty[3], float bus) {
	if (UTILS_UNLIKELY(!adc_enter(s, c, false, abc, duty, bus))) {
		return false;
	}
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING)) {
		adc_acquiring(s, c, abc, duty, bus);
	} else {
		s->sample[0].ab = adc_v0_tracking(s, c, abc, duty, bus);
	}
	return true;
}

HFI_COLD static bool check_settled(hfi_sat_t *s) {
	int required = s->cal.mode == HFI_SLOTS ? SLOT_ZERO_SAMPLES : AXIAL_ZERO_SAMPLES;
	if (s->carrier.ng >= required) {
		s->status = HFI_TRACKING;
	} else if (++s->sweep.stage > 520) {
		s->status = HFI_NO_RESPONSE;
		return false;
	}
	return true;
}

HFI_INLINE bool filter_tracking(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t ab) {
	hfi_response_t mode = s->cal.mode;
	if (UTILS_LIKELY(axis_mode(mode))) {
		if (UTILS_UNLIKELY(HFI_PROBING(s))) {
			s->sample[0].ab = ab;
			s->current = ab;
		} else {
			track_axis(s, c, ab, hfi_sat_low_side(c) ? (hfi_vec_t){0} : s->sample[1].ab);
		}
	} else if (mode == HFI_ECHO) {
		echo_axis(s, ab.x, ab.y);
	} else if (mode == HFI_CURVATURE) {
		s->sample[0].ab = ab;
		track_curvature(s, c, ab.x, ab.y);
	} else if (!s->pending.volts && !HFI_PROBING(s) && s->status == HFI_TRACKING) {
		s->carrier.fresh = false;
		s->carrier.samples = 0;
		s->current = ab;
	} else {
		s->sample[0].ab = ab;
		track_carrier(s, c, ab.x, ab.y);
	}
	s->prev = s->pending;
	// V7 uses the pre-prediction phase only when a sample is ready.
	s->carrier.phase = s->angle;
	float a = s->angle + c->dt * s->speed;
	if (UTILS_UNLIKELY(fabsf(a) > (float)M_PI)) {
		a += a > 0.f ? -2.f * (float)M_PI : 2.f * (float)M_PI;
	}
	s->angle = a;
	return UTILS_LIKELY(s->status != HFI_SETTLING) || check_settled(s);
}

HFI_ICODE HFI_HOT bool hfi_sat_v0(hfi_sat_t *s, const hfi_settings_t *c,
		const float abc[3], const float duty[3], float bus) {
	if (UTILS_UNLIKELY(!adc_enter(s, c, false, abc, duty, bus))) {
		return false;
	}
	s->next = VOLTAGE;
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING)) {
		adc_acquiring(s, c, abc, duty, bus);
		return sample_acquiring(s, c);
	}
	return filter_tracking(s, c, adc_v0_tracking(s, c, abc, duty, bus));
}

HFI_COLD void hfi_sat_adc_v0(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus) {
	read_v0(s, c, abc, duty, bus);
}

HFI_COLD void hfi_sat_sample(hfi_sat_t *s, const hfi_settings_t *c) {
	if (!hfi_sat_active(s)) {
		return;
	}
	if (s->next != SAMPLE) {
		s->status = HFI_BAD_SAMPLE;
		return;
	}
	s->next = VOLTAGE;
	if (s->status == HFI_ACQUIRING) {
		sample_acquiring(s, c);
	} else {
		filter_tracking(s, c, s->sample[0].ab);
	}
}

HFI_COLD static float level(int h, int n) {
	if (h < 2 * n) {
		return h < n ? 1.f : -1.f;
	}
	if (h == 2 * n || h == 4 * n + 1) {
		return 0;
	}
	return h <= 3 * n ? -1.f : 1.f;
}

HFI_COLD bool hfi_sat_valid(const hfi_settings_t *c, hfi_cal_t cal) {
	if (!c || c->low_side != hfi_sat_low_side(c)) {
		return false;
	}
	// The lower bound on Ld and the order check also bound Lq.
	return positive_range(c->dt, 1e-6f, .01f) &&
			positive_range(c->current, .01f, 1e5f) &&
			c->ld >= 1e-9f && c->ld <= c->lq && c->lq <= 10.f &&
			positive_range(c->flux, 1e-8f, 100.f) &&
			c->resistance >= 0.f && c->resistance <= 1e30f &&
			c->deadtime >= 0.f && c->deadtime < .5f * c->dt &&
			positive_range(c->sample_limit, 1e-9f, 1e30f) &&
			positive_range(c->startup, 1e-9f, 1e30f) &&
			positive_range(c->run, 1e-9f, 1e30f) &&
			positive_range(c->gain, 1e-9f, 1e30f) &&
			fabsf(cal.a) < 100.f && fabsf(cal.b) < 100.f &&
			(unsigned)cal.mode <= HFI_AXIS_SIX;
}

// Idle damping also changes the speed between V0 and a pending V7.
HFI_COLD static void damp_speed(hfi_sat_t *s, const hfi_settings_t *c, float rate) {
	s->speed *= 1.f - min_c(rate * c->dt, 1.f);
	if (s->carrier.ready) {
		s->angle = s->carrier.phase + c->dt * s->speed;
		utils_norm_angle_rad_call(&s->angle);
	}
}

HFI_COLD static HFI_NOINLINE bool idle_trigger(hfi_sat_t *s, const hfi_settings_t *c) {
	hfi_carrier_t *t = &s->carrier;
	if (!s->rest) {
		bool end = s->cal.mode == HFI_CURVATURE ? s->stage == 0 : t->fresh;
		int span = s->cal.mode == HFI_CURVATURE ? 8 : 16;
		if (s->burst < span || !end) {
			s->burst++;
			return false;
		}
		int rest = (int)min_c(.004f * s->inv_dt, 3.f * (float)s->burst);
		rest -= (rest * (int)(scramble(t) >> 29)) / 32;
		s->rest = (uint8_t)(rest < 1 ? 1 : rest);
		s->burst = 0;
		if (s->cal.mode == HFI_ECHO) {
			t->samples = 0;
		}
	}
	s->pending.volts = 0;
	damp_speed(s, c, 20.f);
	s->rest--;
	return true;
}

HFI_COLD static hfi_vec_t scan_dir(const hfi_sat_t *s, const hfi_settings_t *c) {
	int i = s->sweep.scale ? direction(s, c, s->scan.sent) : 4 * s->scan.sent;
	return (hfi_vec_t){utils_tab_cos_32_1[i], utils_tab_sin_32_1[i]};
}

HFI_INLINE void pulse_scan(
		hfi_sat_t *s, const hfi_settings_t *c, float room, float drive, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	hfi_sweep_t *w = &s->scan;
	if (w->complete) {
		return;
	}
	// The nominal scan covers .60 of the fitted reference. At lower
	// drive limits let it reach .72 of the available current, leaving
	// room for the retry boost without changing the calibration unit.
	float scan_current = min_c(c->current, 1.20f * drive);
	// Inductance measured during detection can exceed the one seen by
	// a single half-period pulse. Range four diameters at half voltage
	// first. Leave a quiet cycle and discard the pilot before the DFT.
	if (w->sent == 4 && !s->sweep.stage && !s->sweep.scale) {
		float peak = sqrtf(w->peak_squared);
		float target = (hfi_sat_low_side(c) ? .32f : HFI_PROBING(s) ? .35f : .38f) * scan_current;
		s->sweep.scale = peak > target ? target / peak : 1.f;
		// Defer the accumulator zeroing to the idle V7 of this quiet cycle.
		w->sent = SCAN_RESET;
		*p = (hfi_pulse_t){0};
		return;
	}
	if (!w->sent && !w->primed) {
		float max_v = min_c(c->startup, (hfi_sat_low_side(c) ? .69f : .805f) * room);
		float base = 2.f * c->ld * scan_current * s->inv_dt;
		float ratio = s->ld_over_lq;
		bool deep = ratio < .45f;
		if (hfi_sat_low_side(c)) {
			s->sweep.width = max_v > (deep ? .16f : .22f) * base ? 2
					: (deep || max_v > .105f * base) ? 4 : 6;
		} else {
			static const float thr[4] = {.40f, .20f, .13f, .10f};
			int wd = 5;
			for (int j = 0; j < 4; j++) {
				if (max_v > thr[j] * base) {
					wd = j + 1;
					break;
				}
			}
			s->sweep.width = wd;
		}
		float loss = 2.f * c->resistance * s->dt_over_ld;
		float span = .60f - (ratio > .87f ? .07f * clip01((loss - .235f) * 9.f) : 0.f);
		// Wide low-side pulses round up to a full V0 pair. In the
		// moderate saliency range, use the .40 reference span first
		// if q flux can reach the PM flux. A larger pulse can drive
		// the first harmonic through zero before the pole is fitted.
		if (hfi_sat_low_side(c) && !s->prior.count && s->sweep.width > 2 &&
				!deep && ratio < .75f && s->lq_i_over_flux > 1.f) {
			span = .40f;
		}
		if (s->prior.count) {
			span *= s->prior.boost;
			float line = s->sweep.width > 2 && (!HFI_PROBING(s) || !hfi_sat_low_side(c)) ? .025f : .06f;
			if (s->sweep.width > 1 && s->prior.boost != 1.f &&
					length(s->prior.second) > line * SCAN * s->prior.amplitude) {
				// Both peaks must land on V0 with low-side shunts.
				// Use available current, not just the first width, for
				// a second polarity estimate on voltage-limited drives.
				int max_width = hfi_sat_low_side(c) ? (deep ? 4 : 6) : 8;
				while (s->sweep.width < max_width && s->sweep.width * max_v < span * base) {
					s->sweep.width += hfi_sat_low_side(c) ? 2 : 1;
				}
			}
		}
		if (s->sweep.width != (hfi_sat_low_side(c) ? 2 : 1)) {
			s->sweep.scale = 1.f;
		}
		p->volts = min_c(max_v, span * base / s->sweep.width) *
				(s->sweep.scale ? s->sweep.scale : .5f);
		// The new order can put consecutive excursions close together.
		// Leave room for the current tail of the preceding diameter.
		if (spread_start(s, c)) {
			p->volts *= .92f;
		}
	}
	// A temporary limit can drop partway through a multi-period scan.
	// Changing amplitude in the middle of a sweep would bias the DFT.
	if (!(p->volts > 0 && p->volts <= room) || (drive < c->current &&
			p->volts * s->sweep.width > 2.f * c->ld * drive * s->inv_dt)) {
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
			p->axis = scan_dir(s, c);
			w->sent++;
		}
		*up = scale(p->axis, (k < width || k >= 3 * width) ? peak : -peak);
		if (++k == 4 * width) {
			if (w->sent < (s->sweep.scale ? SCAN : 4)) {
				*down = scale(scan_dir(s, c), peak);
			}
			k = 0;
		} else {
			*down = scale(p->axis, (k < width || k >= 3 * width) ? peak : -peak);
		}
		s->sweep.stage = k;
		return;
	}
	if (!s->sweep.stage) {
		p->axis = scan_dir(s, c);
		w->sent++;
	}
	int h = 2 * s->sweep.stage;
	*up = scale(p->axis, p->volts * level(h, s->sweep.width));
	*down = scale(p->axis, p->volts * level(h + 1, s->sweep.width));
	if (++s->sweep.stage > 2 * s->sweep.width) {
		s->sweep.stage = 0;
	}
}

#ifndef HFI_SAT_NO_PROBING
HFI_COLD static HFI_NOINLINE void pulse_curvature_probe(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	int k = s->stage;
	p->axis = unit(s->angle + .5f * (float)M_PI);
	p->volts = min_c(c->run, .265f * 2.f * s->lq_inv_dt * c->current);
	float hold = c->resistance * c->current * t->bias;
	if (fabsf(hold) >= room) {
		s->status = HFI_NO_ROOM;
		return;
	}
	float step = t->bias * s->lq_inv_dt * c->current;
	if (hfi_sat_low_side(c)) {
		float p0 = clip(step + .5f * hold, -room, room);
		float p1 = clip(-step + .5f * hold, -room, room);
		float pulse = min_c(p->volts, room - fabsf(hold));
		float a = hfi_sat_long_deadtime(c) ? .10f : .50f;
		float u = k == 2 ? a : k == 3 ? -1.f : k == 4 ? -a : k == 5 ? 1.f : 0.f;
		float y = k == 1 ? 1.f - a : k == 3 ? a - 1.f : 0.f;
		*up = scale(p->axis, k == 0 ? p0 : k == 6 ? p1 : hold + u * pulse);
		*down = scale(p->axis, k == 0 ? p0 : k == 5 ? p1 : k == 6 ? 0.f : hold + y * pulse);
	} else if (k == 0 || k == 5) {
		*up = *down = scale(p->axis, clip((k == 0 ? step : -step) + .5f * hold, -room, room));
	} else if (k != 6) {
		float v = min_c(p->volts, room - fabsf(hold));
		*up = scale(p->axis, hold + (k == 1 || k == 4 ? v : -v));
		*down = scale(p->axis, hold);
	}
	s->stage = k == 6 ? 0 : k + 1;
}
#endif

HFI_COLD static void pulse_axis_idle(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up) {
	hfi_carrier_t *t = &s->carrier;
	s->pending.volts = 0.f;
	if (s->prev.volts) {
		float last = s->prev.volts;
		float residual = (long_pulse(s, c) ? -.85f : .5f) * last;
		if (hfi_sat_low_side(c) && t->shape == HFI_PULSE_SPLIT) {
			residual = 0.f;
		} else if (hfi_sat_low_side(c) && t->shape == HFI_PULSE_PAIR) {
			residual = ((last > 0.f) == t->flip ? .7f : -.3f) * last;
		}
		*up = scale(s->prev.axis, clip(residual, -room, room));
		for (unsigned i = 0; i < sizeof(t->pairs) / sizeof(t->pairs[0]); i++) {
			t->pairs[i].volts = 0.f;
		}
	}
	int quiet = (int)clip(.002f * s->inv_dt, 1.f, 32.f);
	quiet -= (quiet * (int)(t->rand >> 29)) / 32;
	if (t->index >= 8 + quiet) {
		t->index = 0;
	}
	damp_speed(s, c, 8.f);
}

// A scan, curvature probe or idle tail can write only one half.
// Start both at zero volts and apply the common modulation once.
HFI_COLD static bool pulse_low_rate(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by, float drive) {
	hfi_vec_t pu = {0}, pd = {0};
	if (s->status == HFI_ACQUIRING) {
		pulse_scan(s, c, room, drive, &pu, &pd);
#ifndef HFI_SAT_NO_PROBING
	} else if (HFI_PROBING(s)) {
		pulse_curvature_probe(s, c, room, &pu, &pd);
#endif
	} else {
		pulse_axis_idle(s, c, room, &pu);
	}
	if (!hfi_sat_active(s)) {
		*up = *down = (hfi_vec_t){0};
		return false;
	}
	*up = (hfi_vec_t){bx + pu.x * norm, by + pu.y * norm};
	*down = (hfi_vec_t){bx + pd.x * norm, by + pd.y * norm};
	return true;
}

HFI_INLINE float pulse_level(const hfi_sat_t *s, float v) {
	float trim = s->level.trim;
	return trim <= 0.f ? v : v * (1.f - trim);
}

// The short phase-shunt pulse without a slot term has no load taper.
HFI_INLINE float axis_level(const hfi_sat_t *s, bool use_long, float v, float room) {
	if (!s->slot_mode && !use_long) {
		return v;
	}
	float q = min_f(fabsf(s->target) * s->inv_current, 1.f);
	float q2 = q * q;
	if (!s->slot_mode) {
		return min_f(v, s->base_v * .198f) * (1.f - .38f * q2 * q2);
	}
	v *= 1.f - .40f * q2 * q2;
	// Outside the boost range at least one factor is zero. The
	// taper above can only decrease the already limited voltage.
	if (use_long && q < .195f && fabsf(s->speed) > 6.f) {
		float move = min_f((fabsf(s->speed) - 6.f) * .075f, 1.f);
		float load = min_f((.195f - q) * 11.f, 1.f);
		v = min_f(v * (1.f + .59f * load * move), room);
	}
	return v;
}

static HFI_FAST bool pulse_axis(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by) {
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	int k = s->stage;
	bool use_long = long_pulse(s, c);
	float scale_v = s->sweep.scale;
	float v = min_f(UTILS_UNLIKELY(scale_v != 0.f) ? (c->run * scale_v) : c->run, room);
#ifndef HFI_SAT_NO_PROBING
	if (UTILS_UNLIKELY(HFI_WIND(s))) {
		v = min_f(room, max_f(v, s->wind_voltage));
	} else
#endif
	{
		v = pulse_level(s, axis_level(s, use_long, v, room));
		if (UTILS_LIKELY(fabsf(s->speed) > 5.f || fabsf(s->target) > .002f * c->current)) {
			// The idle index only advances after the sample timeout.
			if (UTILS_UNLIKELY(t->samples)) {
				t->samples = 0;
				t->index = 0;
			}
		} else if (t->samples < s->idle_ticks && ++t->samples < s->idle_ticks) {
			t->index = 0;
		} else if (t->index || k == 0) {
			t->index++;
			if (t->index > 8 && k == 0) {
				return pulse_low_rate(s, c, up, down, room, norm, bx, by, c->current);
			}
		}
	}
	bool low_pair = hfi_sat_low_side(c) && t->shape == HFI_PULSE_PAIR;
	hfi_vec_t ax = unit_offset_inline(s, s->angle, (low_pair ? 1.5f : 1.f) * c->dt * s->speed);
	p->axis = ax;
	if (use_long) {
		s->stage = (k + 1) & 7;
		if (!low_pair && (HFI_WIND(s) || ((k != 0 || !s->slot_mode || c->dt > 125e-6f) && ((k & 1) || (scramble(t) & 1u))))) {
			t->flip = !t->flip;
		}
		float a = min_f((!low_pair && HFI_WIND(s)) ? v : .85f * v, room * (1.f / 1.85f));
		float pv = t->flip ? a : -a;
		p->volts = pv;
		if (hfi_sat_low_side(c) && t->shape == HFI_PULSE_SPLIT) {
			float dx = ax.x * pv * norm, dy = ax.y * pv * norm;
			*up = (hfi_vec_t){bx + dx, by + dy};
			*down = (hfi_vec_t){bx - dx, by - dy};
			return true;
		}
		float prev = clip_f(s->prev.volts, -a, a);
		float carry = low_pair ? ((prev > 0.f) == t->flip ? -.7f : .3f) : .85f;
		hfi_vec_t u = sub(scale(ax, pv), scale(s->prev.axis, carry * prev));
		hfi_vec_t d = scale(ax, (low_pair ? -.7f : -.15f) * pv);
		*up = add((hfi_vec_t){bx, by}, scale(u, norm));
		*down = add((hfi_vec_t){bx, by}, scale(d, norm));
		return true;
	}
	if (!k) {
		t->count = HFI_WIND(s) ? 4 : 3 + ((scramble(t) >> 16) & 3);
		t->flip = !t->flip;
	}
	s->stage = k + 1 == t->count ? 0 : k + 1;
	if (!HFI_WIND(s)) {
		v *= .82f;
	}
	float signed_v = t->flip ? v : -v;
	p->volts = k ? signed_v : 0.f;
	float dx = ax.x * signed_v * norm, dy = ax.y * signed_v * norm;
	*down = (hfi_vec_t){bx - dx, by - dy};
	if (UTILS_LIKELY(k != 0)) {
		*up = (hfi_vec_t){bx + dx, by + dy};
	} else if (!s->prev.volts && !HFI_WIND(s)) {
		*up = add((hfi_vec_t){bx, by}, scale(scale(ax, .5f * signed_v), norm));
	} else {
		*up = (hfi_vec_t){bx, by};
	}
	return true;
}

static HFI_NOINLINE float pulse_echo_start(hfi_sat_t *s, const hfi_settings_t *c, float room) {
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	t->index = (t->index & 7) + 1;
	float inv_cur = s->inv_current;
	float q = fabsf(s->target) * inv_cur;
	float cur_sq = dot(s->current, s->current) * (inv_cur * inv_cur);
	if (cur_sq > q * q) {
		q = cur_sq >= .96f * .96f ? .96f : sqrtf(cur_sq);
	}
	// The final chip of the previous group may still await V7.
	int group = (t->count + (t->ready == 4)) & 3;
	if (!group) {
		float r = clip_f((q - .24f) * (1.f / .39f), 0.f, 1.f);
		t->reduction = r * r * (3.f - 2.f * r);
	}
	unsigned index = (unsigned)(t->index - 1) >> 2;
	float x = (float)group - 1.5f;
	float rb = (1.f - t->reduction) * x * ((float)M_PI * .25f);
	// The largest tilt is 3*pi/8. Recompute from the current group
	// and reduction, including after a missed response.
	hfi_vec_t tilt = tiny_rot3(rb);
	if ((HFI_PROBING(s) ? index : scramble(t) >> 16) & 1u) {
		tilt = scale(tilt, -1.f);
	}
	p->axis = mul(angle_offset(s, 2.5f * c->dt * s->speed), tilt);
	t->direction = tilt;
	// If the load cap already reaches the floor, the radial limit
	// cannot change the selected amplitude.
	float cap_q = .75f * (1.f - q);
	float pick;
	if (cap_q <= .155f) {
		pick = .155f;
	} else {
		float cq = q * tilt.x;
		float sq = q * fabsf(tilt.y);
		float maxr = sqrtf(max_f(0.f, 1.f - cq * cq)) - sq;
		float sc = .56f + (.4f - .56f) * t->reduction;
		pick = max_f(.155f, min_f(sc * maxr, cap_q));
	}
	float v = pulse_level(s, min_f(min_f(1.06f * c->run, room), pick * s->base_v));
	p->volts = v;
	return v;
}

static HFI_NOINLINE float pulse_curvature_start(hfi_sat_t *s, const hfi_settings_t *c, float room) {
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	hfi_vec_t u = angle_offset(s, 3.f * c->dt * s->speed);
	p->axis = (hfi_vec_t){-u.y, u.x};
	float load = max_f(fabsf(t->operating.y), fabsf(s->target) * (.985f * s->inv_current));
	float limit = max_f(.105f, .72f * (1.f - load));
	float inv_norm = t->inv_g > 0.f ? t->inv_g : (2.f * s->lq_inv_dt);
	float cap = limit * c->current * inv_norm;
	float req = clip_f(1.f - cap * s->inv_run, 0.f, .70f);
	t->reduction += .82f * (req - t->reduction);
	float v = pulse_level(s, min_f(room, c->run * (1.f - t->reduction)));
	p->volts = v;
	t->flip = scramble(t) & 1;
	t->index = load > .43f ? 2 : 4;
	return v;
}

static bool pulse_curvature(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by) {
#ifndef HFI_SAT_NO_PROBING
	if (UTILS_UNLIKELY(HFI_PROBING(s))) {
		return pulse_low_rate(s, c, up, down, room, norm, bx, by, c->current);
	}
#endif
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	int k = s->stage;
	if (k >= 5) {
		s->stage = k + 1 >= 4 + t->index ? 0 : k + 1;
		*up = *down = (hfi_vec_t){bx, by};
		return true;
	}
	// The larger half holds .8 of the excursion. Setup already caps
	// the voltage at room, and later halves must respect fresh room.
	float volts = k ? min_f(p->volts, room * 1.25f) : pulse_curvature_start(s, c, room);
	float fraction = hfi_sat_low_side(c) && s->wide_deadtime ? .80f : .20f;
	float z = t->flip ? -volts : volts;
	float a = (k & 1 ? 1.f - fraction : fraction) * z;
	if (k & 2) {
		a = -a;
	}
	hfi_vec_t pulse = scale(scale(p->axis, a), norm);
	hfi_vec_t base = {bx, by};
	hfi_vec_t high = add(base, pulse);
	*up = k == 0 ? base : high;
	*down = k == 4 ? base : (k & 1 ? sub(base, pulse) : high);
	s->stage = k + 1;
	return true;
}

static bool pulse_carrier(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by) {
	hfi_pulse_t *p = &s->pending;
	hfi_carrier_t *t = &s->carrier;
	int i = t->index;
	// The coded edge advances by one vertex, or by zero or two
	// every other chip. Use the same xorshift bit as the +/-1 jitter.
	int step = 1;
	if (UTILS_LIKELY(!HFI_PROBING(s))) {
		uint8_t chip = t->chip ^ 1u;
		t->chip = chip;
		if (!chip) {
			step = (scramble(t) >> 15) & 2u;
		}
	}
	int k = i + step + (hfi_sat_low_side(c) ? 0 : 1);
	if (k >= 7) {
		k -= 7;
	}
	t->index = k;
	float v;
	if (s->cal.mode == HFI_SLOTS && !HFI_PROBING(s)) {
		float load = max_f(fabsf(t->operating.y), fabsf(s->target) * s->inv_current);
		// The drive and taper depend on load and fixed settings.
		// Filter the reduction and clip to the live room every tick.
		float drive = t->slot_drive;
		float factor = t->slot_factor;
		if (UTILS_UNLIKELY(drive == 0.f || load != t->slot_load)) {
			drive = c->run;
			float vmax = s->base_v *
					max_f(.13f, (hfi_sat_low_side(c) ? .86f : .74f) * (1.f - load));
			float ratio = vmax * s->inv_run;
			if (hfi_sat_low_side(c) && load < .55f) {
				float boost = 1.f + .68f * min_f((.55f - load) * 3.f, 1.f);
				drive *= boost;
				// Only the interior of the taper needs a division.
				factor = ratio >= boost ? 0.f : (ratio <= .25f * boost ? .75f : 1.f - ratio / boost);
			} else {
				factor = clip_f(1.f - ratio, 0.f, .75f);
			}
			t->slot_load = load;
			t->slot_drive = drive;
			t->slot_factor = factor;
		}
		t->reduction += .32f * (factor - t->reduction);
		v = min_f(room, drive * (1.f - t->reduction));
	} else {
		v = min_f(c->run, room);
	}
	v = pulse_level(s, v);
	hfi_vec_t pi = polygon[i];
	p->axis = pi;
	p->volts = v;
	float mag = v * .639524004f; // 1 / (2 sin(2 pi / 7))
	if (hfi_sat_low_side(c)) {
		float dx = pi.x * mag * norm, dy = pi.y * mag * norm;
		*up = (hfi_vec_t){bx + dx, by + dy};
		*down = (hfi_vec_t){bx - dx, by - dy};
		return true;
	}
	int j = i == 6 ? 0 : i + 1;
	hfi_vec_t pj = polygon[j];
	*up = (hfi_vec_t){bx + (pj.x - pi.x) * mag * norm, by + (pj.y - pi.y) * mag * norm};
	if (step == 0) {
		*down = (hfi_vec_t){bx, by};
	} else {
		// Squared chord length is 0, 2.445 or 3.802. Only the
		// two-step advance exceeds the 2.6 headroom threshold.
		if (step == 2 && mag * 1.95f > room) {
			mag = room * (1.f / 1.95f);
		}
		hfi_vec_t pk = polygon[k];
		*down = (hfi_vec_t){bx + (pk.x - pj.x) * mag * norm, by + (pk.y - pj.y) * mag * norm};
	}
	return true;
}

static HFI_NOINLINE bool pulse_non_axis(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by) {
	if (UTILS_LIKELY(s->status == HFI_TRACKING && !HFI_PROBING(s) && !HFI_WIND(s))) {
		s->pace += (80.f * c->dt) * (s->speed - s->pace);
		if (UTILS_LIKELY(fabsf(s->target) > .002f * c->current || fabsf(s->pace) > 5.f ||
				fabsf(s->speed) > 38.f)) {
			// A burst or rest can only start after idle reaches its timeout.
			if (UTILS_UNLIKELY(s->idle)) {
				s->idle = s->burst = s->rest = 0;
			}
		} else if (s->idle < s->idle_ticks) {
			s->idle++;
		} else if (idle_trigger(s, c)) {
			*up = *down = (hfi_vec_t){bx, by};
			return true;
		}
	}
	hfi_response_t mode = s->cal.mode;
	if (mode == HFI_ECHO) {
		if (UTILS_UNLIKELY(HFI_PROBING(s) && s->carrier.samples >= 160)) {
			*up = *down = (hfi_vec_t){bx, by};
			return true;
		}
		int k = s->stage;
		// Headroom can shrink mid-group after a current step. The
		// demodulator regresses on actual applied volt-seconds.
		float volts = UTILS_UNLIKELY(k == 0) ? pulse_echo_start(s, c, room)
				: min_f(s->pending.volts, room);
		float sv = (k == 0 || k == 3) ? volts : -volts;
		s->stage = (k + 1) & 3;
		*up = (hfi_vec_t){bx + s->pending.axis.x * sv * norm, by + s->pending.axis.y * sv * norm};
		*down = (hfi_vec_t){bx, by};
		return true;
	}
	if (mode == HFI_CURVATURE) {
		return pulse_curvature(s, c, up, down, room, norm, bx, by);
	}
	return pulse_carrier(s, c, up, down, room, norm, bx, by);
}

HFI_ICODE bool hfi_sat_pulse_mod(
		hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by, float drive) {
	if (UTILS_UNLIKELY(!hfi_sat_active(s))) {
		goto error;
	}
	if (UTILS_UNLIKELY(s->next != VOLTAGE || !finite_f(s->target))) {
		s->status = HFI_BAD_SAMPLE;
		goto error;
	}
	s->next = ADC_SEVEN;
	if (UTILS_UNLIKELY(!positive_f(room) || !positive_f(drive))) {
		s->status = HFI_NO_ROOM;
		goto error;
	}
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING)) {
		return pulse_low_rate(s, c, up, down, room, norm, bx, by, drive);
	}
	if (UTILS_UNLIKELY(drive < c->current)) {
		// Taper the allowed half-period step as torque takes up the
		// available current. Retain a signal at full load. The ADC
		// still checks the actual samples against sample_limit.
		float step = max_f(.18f * drive, .50f * drive - .4f * fabsf(s->target));
		float volts = 2.f * c->ld * step * s->inv_dt;
		room = min_f(room, volts);
	}
	if (axis_mode(s->cal.mode)) {
		if (UTILS_UNLIKELY(HFI_PROBING(s))) {
			*up = *down = (hfi_vec_t){bx, by};
			return true;
		}
		int k = s->stage;
		if (hfi_sat_low_side(c) && (k & 1) && s->carrier.shape == HFI_PULSE_PAIR) {
			hfi_carrier_t *t = &s->carrier;
			hfi_pulse_t *p = &s->pending;
			s->stage = (k + 1) & 7;
			hfi_vec_t ax = s->prev.axis;
			p->axis = ax;
			float limit = room * (1.f / 1.7f);
			float v = clip_f(-s->prev.volts, -limit, limit);
			p->volts = v;
			bool change = (s->stage || !s->slot_mode) && (scramble(t) & 1u);
			t->flip = (v > 0.f) != change;
			hfi_vec_t u = scale(ax, 1.3f * v);
			hfi_vec_t d = scale(ax, (change ? -.7f : -1.7f) * v);
			*up = add((hfi_vec_t){bx, by}, scale(u, norm));
			*down = add((hfi_vec_t){bx, by}, scale(d, norm));
			return true;
		}
		return pulse_axis(s, c, up, down, room, norm, bx, by);
	}
	return pulse_non_axis(s, c, up, down, room, norm, bx, by);

error:
	*up = *down = (hfi_vec_t){0};
	return false;
}

HFI_COLD void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_sat_pulse_mod(s, c, up, down, room, 1.f, 0.f, 0.f, c->current);
}

float hfi_sat_rotating_kp(const hfi_sat_t *s, const hfi_settings_t *c, float kp) {
	float ld_inv_dt = c->ld * s->inv_dt;
	float limit = .38f * ld_inv_dt;
	if (s->carrier.limit_kp) {
		// Use the larger of measured and commanded q. A step can
		// outrun the seven-sample carrier update in either direction.
		float load = max_c(fabsf(s->target) * s->inv_current, fabsf(s->carrier.operating.y));
		float x = load * s->lq_i_over_flux;
		if (x > 2.5f) {
			limit = min_c(limit, max_c(.88f / (1.f + x), .065f) * ld_inv_dt);
		}
	}
	return min_c(kp, limit);
}
