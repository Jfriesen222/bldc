// SPDX-License-Identifier: GPL-3.0-or-later
// High-frequency injection that tracks the saturation saliency of the rotor.
// No static state or allocation. All
// angles are electrical radians, currents are phase peaks, units otherwise SI.
// Three shunts. Supply V0 and V7 on phase hardware, only V0 on low-side.
#ifndef HFI_SATURATION_H_
#define HFI_SATURATION_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#if defined(USE_STDPERIPH_DRIVER) && !defined(HFI_SAT_LOW_SIDE)
// The shunt type changes the size of the pulse history in hfi_sat_t.
// This can be the first header included by a calibration or drive file.
#include "hw.h"
#ifdef HW_HAS_PHASE_SHUNTS
#define HFI_SAT_LOW_SIDE 0
#else
#define HFI_SAT_LOW_SIDE 1
#endif
#endif

// Controller settings. Standalone callers may instead supply their own
// absolute injection voltage in hfi_settings_t.
static inline bool hfi_sat_tuning_valid(float gain, float scale) {
	return gain >= .15f && gain <= .60f && scale >= .01f && scale <= 1.20f;
}

// Tracking gain of a new profile.
#define HFI_SAT_GAIN .30f

// Timer counts at 168 MHz that the shunt amplifiers need to settle after
// a switching edge. Pulses keep this far from both ends of a half period.
#define HFI_SAT_SETTLE_TICKS 960U

#ifdef HW_HAS_DUAL_MOTORS
#define HFI_SUBRATE_TOP_LIM 5500u
// At the V7 end the other motor is sampling V0. Keep both bridges
// quiet for 2 us from the extremum at a 168 MHz timer clock.
#define HFI_SUBRATE_EDGE_TICKS 336u
#endif

// Electrical rad/s. The acquisition limit comes from the back-EMF
// sampling interval. A locked tracker can follow faster reversals.
#define HFI_SAT_SCAN_SPEED 400.f
#define HFI_SAT_MAX_SPEED 900.f
#define HFI_SAT_SPEED_TAU .0015f

// Rotate at this fraction of the configured phase-current limit when
// identifying the axis under load. The single-harmonic tracker retains
// this operating point because its saliency at zero bias can vanish.
#define HFI_SAT_D_BIAS .20f

typedef struct {
	float x, y;
} hfi_vec_t;

typedef enum {
	HFI_AXIS,     // Positive saliency, local cross-saturation compensation
	HFI_ROTATING, // Large, current-dependent rotation of the saliency axis
	HFI_CURVATURE,
	HFI_SLOTS, // Dominant negative fourth spatial harmonic
	HFI_ECHO,
	HFI_AXIS_SIX // Axis tracker with a resolved sixth harmonic only
} hfi_response_t;

// A stored profile number is the response plus one. Zero is no profile.
#define HFI_SAT_PROFILE_MAX (HFI_AXIS_SIX + 1)

// Automatic result of the free-shaft test. The two coefficients are specific
// to the calibration current. Keep that reference with the coefficients.
typedef struct {
	hfi_response_t mode;
	bool invert;
	float a, b;
} hfi_cal_t;

typedef struct {
	// Current-loop interval (two half periods), motor and board measurements.
	float dt, current, ld, lq, flux, resistance, deadtime;
	float sample_limit; // Absolute phase current bound, independent of the probe level.
	// Computed levels and tracking gain. See hfi_sat_defaults.
	float startup, run, gain;
	float run_scale; // Manual multiplier already included in run.
	bool low_side;
	// V7 has time to fit a scan. Without it low-side shunts, which
	// sample nothing at V7, fit at the last V0 of the scan.
	bool spare_v7;
} hfi_settings_t;

// A controller board has one shunt topology. Compile for that wiring
// when it is known, while the general library can simulate both.
static inline bool hfi_sat_low_side(const hfi_settings_t *c) {
#ifdef HFI_SAT_LOW_SIDE
	(void)c;
	return HFI_SAT_LOW_SIDE;
#else
	return c->low_side;
#endif
}

static inline bool hfi_sat_wide_deadtime(const hfi_settings_t *c) {
	return c->deadtime > .01f * c->dt;
}

// When the dead interval spans more than 2% of a half-period,
// small pulses on either side of the unobserved V7 are unreliable.
// Use the same test in calibration and tracking, independent of board ID.
static inline bool hfi_sat_long_deadtime(const hfi_settings_t *c) {
	return hfi_sat_low_side(c) && hfi_sat_wide_deadtime(c);
}

// Keep the three live states together for hfi_sat_active().
typedef enum {
	HFI_ACQUIRING,
	HFI_TRACKING,
	HFI_SETTLING,
	HFI_INCONCLUSIVE,
	HFI_NO_ROOM,
	HFI_BAD_SAMPLE,
	HFI_NO_RESPONSE,
	HFI_BAD_CONFIG,
	HFI_OUT_OF_RANGE,
	HFI_OVER_CURRENT
} hfi_status_t;

typedef struct {
	hfi_vec_t ab;
	float common;
} hfi_sample_t;

typedef struct {
	hfi_vec_t axis;
	float volts;
} hfi_pulse_t;

typedef struct {
	union {
		struct {
			hfi_vec_t dc, first, second, third;
		};
		hfi_vec_t harmonic[4];
	};
	hfi_vec_t linkage;
} hfi_block_t;

typedef struct {
	hfi_vec_t raw, duty, current, axis;
	float volts;
} hfi_pair_t;

typedef struct {
	// Keep flags and counters at offsets 0..7 for 16-bit Thumb-2 ldrb/strb.
	uint8_t sent, acc_sent;
	bool primed, complete, rotating, combined, wait;
	uint8_t fit_result;
	// The fit starts after the last four-block motion estimate.
	union {
		hfi_block_t blocks[4];
		struct {
			hfi_vec_t pole, third, d;
			float mean, variance, theta;
		} fit;
	};
	hfi_vec_t linkage, original;
	hfi_vec_t peak, end, positive, vector, sum;
	// m_* and acc_* are only live while scanning; combine() overwrites dc..third.
	union {
		struct {
			hfi_vec_t dc, first, second, third;
		};
		struct {
			hfi_vec_t m_h0, m_h1, m_sum, acc_axis;
		};
		hfi_vec_t result[4];
	};
	hfi_vec_t forward, backward;
	float common, common_sum, xx, xy, yy, xc, yc, cc;
	hfi_vec_t common_second;
	float even_sum, even_power;
	float mean, power, peak_squared;
	hfi_vec_t acc_neg;
	float m_mag, m_low, m_high, neg_common;
} hfi_sweep_t;

// A weak pole can take more than one sweep. Store sufficient statistics
// for the joint fit without keeping any ADC history.
typedef struct {
	hfi_vec_t dc, first, second, third;
	float variance, amplitude, boost;
	unsigned count;
	hfi_vec_t artifact;
	float common_variance;
} hfi_evidence_t;

// The scan and the running controller never need this memory together.
typedef struct {
	float trim, moving, extra, inv_sal;
	float noise, speed, target, age;
	float spread, elapsed;
	bool center, releasing, precise;
} hfi_level_t;

enum {
	HFI_PULSE_NORMAL,
	HFI_PULSE_PAIR,  // Match opposite V0 samples on one axis
	HFI_PULSE_SPLIT  // Divide each voltage step between two physical halves
};

// Prepared after the sweep, once the tracking interval and saliency are known.
typedef struct {
	float dt, wn, weight, limit, ceiling, threshold, rate;
	bool adaptive;
	uint8_t gap;
} hfi_pll_t;

typedef struct {
	// Keep small fields at offsets 0..23 for 16-bit Thumb-2 addressing.
	uint8_t ready; // One-based index of the sample to finish at V7.
	uint8_t shape, ng, index, count, chip;
	bool fresh, flip, settling, fast, slot_inv, longitudinal;
	uint16_t samples;
	uint32_t rand;
	float phase;
	hfi_vec_t zero[2], seven[2], positive, negative, base;
	hfi_vec_t rho, operating, voltage[2], sum, dc;
	float volt_sum, g, inv_g, tref, inv_tref, reduction, bias, mid;
	// Axis, coded slot carrier and echo fields belong to different response
	// types. Calibration clears the carrier whenever it changes probe.
	union {
		struct {
			uint32_t ax6_win_mult;
			float axis_slope, half_inv_current, dead_ratio, min_run, load_shape, mean_error;
			float armature, tilt, slot_b1, slot_b2, slot_uk;
			hfi_pair_t input;
#if defined(HFI_SAT_LOW_SIDE) && HFI_SAT_LOW_SIDE
			hfi_pair_t pairs[1];
#else
			hfi_pair_t pairs[4];
#endif
		};
		struct {
			float gain2;
			hfi_vec_t edge, lag0, div[2], mix;
			float slot_load, slot_drive, slot_factor;
			float tilt_k, tilt_b, tilt_range;
			bool rising;
		};
		struct {
			hfi_vec_t direction, echo_v[3], echo_cur[4];
			hfi_vec_t last_direction;
			float last_reduction;
		};
	};
} hfi_carrier_t;

typedef struct {
	// Keep byte flags/counters at offsets 0..31 and uint16_t at <= 62 for 16-bit Thumb-2 ldrb/ldrh.
	uint8_t next, stage, missing, burst, rest, steer_ticks;
	bool v0_only, configured, angle_unit_valid, wide_deadtime;
	bool hold_pi; // V0 still samples and injects, with the previous PI voltage.
	bool slot_mode, need_bias;
#ifndef HFI_SAT_NO_PROBING
	bool probing, wind, follow_axis;
#endif
	hfi_status_t status;
	hfi_cal_t cal;
	// Keep only the motion estimate and pulse geometry after startup.
	struct {
		uint8_t width;
		uint16_t stage;
		hfi_vec_t emf;
		float delta, scale;
	} sweep;
	uint16_t idle_ticks, idle;

	// Hot fields accessed every V0/V7 kept at low offsets (<256 B).
	float angle, speed, target, id_target;
	float lag, axial, pace, clipped_time;
#ifndef HFI_SAT_NO_PROBING
	float wind_voltage;
#endif
	hfi_vec_t current;
	hfi_pulse_t prev, pending;
	// Precomputed settings invariants (initialized once in configure_carrier).
	float inv_l, inv_band, dv;
	float inv_current, inv_dt, inv_run, base_v;
	float dt_over_ld, ld_over_lq, lq_i_over_flux, steer_p;
	float half_dt_inv_l, dead_inv_l, lq_inv_dt, half_dt_over_lq;
	hfi_vec_t angle_unit;
	float angle_unit_ref;

	// Diagnostic and calibration outputs.
	float pole, saliency, cross, saturation, confidence, snr;
	hfi_vec_t spatial, correction;
	float clarke_m[4];

	hfi_sample_t sample[2];
	hfi_vec_t artifact[2], last_delta[2], last_dv;
	float last_i[3], down_duty[3], down_bus;
	hfi_vec_t peak, end;
	union {
		hfi_evidence_t prior;
		struct {
			hfi_level_t level;
			struct {
				float abc[3], duty[3], bus;
			} v0;
		};
	};
	union {
		hfi_sweep_t scan;
		struct {
			hfi_carrier_t carrier;
			hfi_pll_t pll;
		};
	};
} hfi_sat_t;

// A terminal status latches until reset. The application must leave HFI
// immediately and discard queued duties when this returns false.
static inline __attribute__((always_inline)) bool hfi_sat_active(const hfi_sat_t *s) {
	return (unsigned)s->status <= HFI_SETTLING;
}

bool hfi_sat_valid(const hfi_settings_t *cfg, hfi_cal_t cal);

// Optional undriven phase-voltage check. Form two consecutive means
// (Clarke volts, 4 ms each) before enabling PWM. Also supply the RMS
// magnitude of all individual voltage vectors before averaging. Means
// alone cannot distinguish a stopped rotor from one turn per window.
typedef struct {
	float angle, speed, vq;
} hfi_motion_t;

typedef enum { HFI_USE_SCAN, HFI_USE_EMF, HFI_WAIT } hfi_launch_t;

hfi_launch_t hfi_sat_motion(const hfi_settings_t *c, hfi_vec_t first, hfi_vec_t second,
		float rms, float width, hfi_motion_t *motion);

// Commission once with the available phase current and pulse voltage.
// Store this current with the profile, including when drive limits rise.
float hfi_sat_reference(const hfi_settings_t *c, float limit, float volts);

// Independent measurements of a round rotor can disagree in the last
// percent. Let the scan decide the axis in that case. A larger negative
// gap is unsupported and fails validation.
static inline void hfi_sat_normalize_axes(float *ld, float *lq) {
	if (*ld > *lq && *ld <= 1.01f * *lq) {
		*ld = *lq = .5f * (*ld + *lq);
	}
}

// Use the motor measurements and automatic profile (zero for a first
// scan). The only optional adjustments are running voltage and gain.
void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal);

// One owner. Reset at every start, handover, loss of sample synchronization
// or settings change. No initial position is required.
void hfi_sat_init(hfi_sat_t *s, hfi_cal_t calibration);
// Prime a stationary start. Call hfi_sat_init before using the ADC paths.
void hfi_sat_prime(hfi_sat_t *s, hfi_cal_t calibration);

// A falling-speed handover may reuse the no-load line and magnetic
// derivatives of a completed scan on this motor. The input angle is for
// the first V0 sample. Never retain measurements across a configuration.
void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed, bool retain);

// Builds without on-board calibration never set probing, wind or follow_axis.
// Constant false removes the calibration paths from flash and the interrupt.
#ifdef HFI_SAT_NO_PROBING
#define HFI_PROBING(s) (false)
#define HFI_WIND(s) (false)
#define HFI_FOLLOW_AXIS(s) (false)
#else
#define HFI_PROBING(s) ((s)->probing)
#define HFI_WIND(s) ((s)->wind)
#define HFI_FOLLOW_AXIS(s) ((s)->follow_axis)
#endif

// With weak transverse curvature the remaining pulse tail biases the
// slot signal. On a strong line the same timing limits current overshoot
// on low-side boards. Move only the running pulses, never the scan.
static inline bool hfi_sat_near_sample(const hfi_sat_t *s) {
	return s->cal.mode == HFI_AXIS_SIX && s->cal.a >= 0.f &&
			(s->cal.a < .03f || (s->v0_only && s->saliency > .20f && s->cal.a < .10f)) &&
			s->status == HFI_TRACKING && !HFI_PROBING(s) && !HFI_WIND(s);
}

// Only low-side hardware needs the full amplifier settling window.
// A phase-shunt axis probe just needs the current sampling aperture.
static inline uint32_t hfi_sat_margin(const hfi_sat_t *s, const hfi_settings_t *c, uint32_t top) {
	if (hfi_sat_low_side(c)) {
		return HFI_SAT_SETTLE_TICKS;
	}
	if (s->cal.mode == HFI_AXIS_SIX) {
		return hfi_sat_near_sample(s) ? top / 32 : 0;
	}
	if (s->cal.mode == HFI_CURVATURE || s->cal.mode == HFI_ECHO) {
		return s->status != HFI_ACQUIRING && !HFI_PROBING(s) ? HFI_SAT_SETTLE_TICKS : 0;
	}
	return 0;
}

// Optional hint: supply already-computed (cos(s->angle), sin(s->angle)) from the
// FOC loop so hfi_sat_pulse can rotate by a tiny speed advance without recomputing sincos.
static inline __attribute__((always_inline)) void hfi_sat_set_unit(hfi_sat_t *s, float c, float sn) {
	s->angle_unit.x = c;
	s->angle_unit.y = sn;
	s->angle_unit_ref = s->angle;
	s->angle_unit_valid = true;
}

// The balanced q probes can cross the saturation knee in a single
// command. Anticipate the smaller differential L along the step using
// the saliency current scale flux / (Lq - Ld).
static inline float hfi_sat_pulse_lq(const hfi_settings_t *c, float q, float target, bool probe) {
	float norm = q / c->current;
	float x = 4.f * norm * norm;
	float floor = c->ld;
	if (probe && (c->lq - c->ld) * c->current > 2.f * c->flux) {
		float inv = (c->lq - c->ld) / c->flux;
		float sat = (q * q + .5f * target * target) * inv * inv;
		x = sat > x ? sat : x;
		floor *= .4f;
	}
	float l = c->lq / (1.f + x);
	return l > floor ? l : floor;
}

// The bend at the reference current matters even when the fitted angle
// is still small. For q * (a + b*q^2 / (1 + 2*q^2)), the slope there is
// a + 5b/9. Require a stronger slope if the reference is already in the
// region where we reduce the current-loop gain.
static inline bool hfi_sat_large_tilt(const hfi_sat_t *s) {
	float x = s->lq_i_over_flux;
	float slope = s->cal.a + (5.f / 9.f) * s->cal.b;
	return s->cal.b > 0.f && (x > 2.5f ? slope > .35f :
			slope > 0.f && s->saliency * x > 1.f);
}

// The rotating carrier uses several currents to suppress ripple. With a
// slow PWM rate and Lq much larger than Ld, a PI tuned to their mean can
// be unstable through that delay. Limit its proportional term on this path.
float hfi_sat_rotating_kp(const hfi_sat_t *s, const hfi_settings_t *c, float kp);
static inline float hfi_sat_current_kp(const hfi_sat_t *s, const hfi_settings_t *c, float kp) {
	if (__builtin_expect(s->cal.mode == HFI_ROTATING && !HFI_PROBING(s) && s->status == HFI_TRACKING, 0)) {
		return hfi_sat_rotating_kp(s, c, kp);
	}
	return kp;
}

// Move common-mode duty to preserve a measurable all-low interval.
// hfi_sat_window3 takes the timer top ORed with this flag for an
// up-counting half period.
#define HFI_SAT_WINDOW_UP 0x80000000u
bool hfi_sat_window3(const hfi_sat_t *s, uint32_t duty[3], uint32_t top_up, uint32_t margin);
bool hfi_sat_window(
		const hfi_sat_t *s, bool up, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t top, uint32_t margin);

// Each trigger consumes its sample immediately. On false, discard
// queued duties and check the latched status before continuing.
bool hfi_sat_v0(hfi_sat_t *s, const hfi_settings_t *c,
		const float abc[3], const float duty[3], float bus);
bool hfi_sat_v7(hfi_sat_t *s, const hfi_settings_t *c,
		const float abc[3], const float duty[3], float bus);

// Called on both ADC triggers. Duty is the *applied* phase duty of the half
// period that just finished, after CCR preload. In V0-only control the V7
// interrupt supplies the applied duties. Pass NULL for low-side V7 currents.
void hfi_sat_adc_v0(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus);
void hfi_sat_adc_v7(
		hfi_sat_t *s, const hfi_settings_t *c, const float abc[3], const float duty[3], float bus);
void hfi_sat_adc(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus);

// At V0, process the samples, then use current and angle for the current PI.
// After the PI, supply voltage headroom. The first increment belongs to the
// upcoming up-counting half, the second to the following down-counting half.
void hfi_sat_sample(hfi_sat_t *s, const hfi_settings_t *c);
void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down);

// FOC form. Add each normalized pulse to the fundamental modulation.
// Headroom and pending amplitude stay in volts. On failure the
// status is terminal and both outputs are zero.
bool hfi_sat_pulse_mod(hfi_sat_t *s, const hfi_settings_t *c,
		hfi_vec_t *up, hfi_vec_t *down, float room, float norm, float bx, float by);

#endif
