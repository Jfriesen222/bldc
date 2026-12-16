// SPDX-License-Identifier: GPL-3.0-or-later
// Experimental HFI. No static state or allocation. All
// angles are electrical radians, currents are phase peaks, units otherwise SI.
// Three shunts. Supply V0 and V7 on phase hardware, only V0 on low-side.
#ifndef HFI_SATURATION_H_
#define HFI_SATURATION_H_

#include <stdbool.h>
#include <stdint.h>

// Controller settings. Standalone callers may instead supply their own
// absolute injection voltage in hfi_settings_t.
static inline bool hfi_sat_tuning_valid(float gain, float scale) {
	return gain >= .15f && gain <= .60f && scale >= .01f && scale <= 1.20f;
}

// The compact build keeps the two axis responses and relaxation.
// A motor requiring a different probe must fail commissioning explicitly.
#ifdef HFI_SAT_COMPACT
#define HFI_SAT_EXTENDED 0
#else
#define HFI_SAT_EXTENDED 1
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

// When the dead interval spans more than 2% of a half-period,
// small pulses on either side of the unobserved V7 are unreliable.
// Use the same test in calibration and tracking, independent of board ID.
static inline bool hfi_sat_long_deadtime(const hfi_settings_t *c) {
	return hfi_sat_low_side(c) && c->deadtime > .01f * c->dt;
}

typedef enum {
	HFI_ACQUIRING,
	HFI_TRACKING,
	HFI_INCONCLUSIVE,
	HFI_NO_ROOM,
	HFI_BAD_SAMPLE,
	HFI_NO_RESPONSE,
	HFI_BAD_CONFIG,
	HFI_SETTLING,
	HFI_OUT_OF_RANGE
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
	hfi_vec_t dc, first, second, third, linkage;
} hfi_block_t;

typedef struct {
	hfi_vec_t raw, duty, current, axis;
	float volts;
} hfi_pair_t;

typedef struct {
	hfi_block_t blocks[4];
	hfi_vec_t linkage, original;
	hfi_vec_t peak, end, positive, vector, sum;
	hfi_vec_t dc, first, second, third;
	hfi_vec_t forward, backward;
	float common, common_sum, xx, xy, yy, xc, yc, cc;
	hfi_vec_t common_second;
	float even_sum, even_power;
	float mean, power, peak_squared;
	int sent;
	bool primed, complete, rotating;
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
	float trim, moving, extra;
	float noise, speed, target, age;
} hfi_level_t;

typedef struct {
	hfi_vec_t zero[2], seven[2], positive, negative, base;
	hfi_vec_t rho, operating, voltage[2], sum, dc;
	float volt_sum, g, tref, reduction, bias, mid;
	// Axis, coded slot carrier and echo fields belong to different response
	// types. Calibration clears the carrier whenever it changes probe.
	union {
		struct {
			float half_inv_current, dead_ratio, min_run, load_shape, mean_error;
		};
		struct {
			hfi_vec_t edge, lag0, div[2], mix;
			float gain2;
			int chip;
		};
		struct {
			hfi_vec_t direction, walsh_i[3], walsh_v[3];
		};
	};
	int ng;
	int samples, index, count;
	bool fresh;
	bool flip;
	uint32_t rand;
} hfi_carrier_t;

typedef struct {
	// Outputs for the controller. Only HFI_TRACKING permits a torque request.
	float angle, speed, target, id_target;
	float lag, axial, pace, clipped_time, wind_voltage;
	hfi_status_t status;
	hfi_vec_t current;
	// Diagnostic and calibration outputs.
	float pole, saliency, cross, saturation, confidence, snr;
	hfi_vec_t spatial, correction;

	hfi_cal_t cal;
	hfi_pulse_t prev, pending;
	hfi_sample_t sample[2];
	hfi_vec_t artifact[2], last_delta[2], last_dv;
	float last_i[3], down_duty[3], down_areas[3];
	hfi_vec_t peak, end;
	// Keep only the motion estimate and pulse geometry after startup.
	struct {
		hfi_vec_t emf;
		float delta, scale;
		int stage, width;
	} sweep;
	union {
		hfi_evidence_t prior;
		hfi_level_t level;
	};
	union {
		hfi_sweep_t scan;
		struct {
			hfi_pair_t pairs[4];
			union {
				hfi_carrier_t carrier;
				volatile uint32_t words[(sizeof(hfi_carrier_t) + 15) / 16][4];
			};
		};
	};
	int missing, stage, idle, burst, rest;
	bool probing, wind, v0_only, configured, follow_axis;
	uint8_t next;
	float inv_l, inv_band, dv;
} hfi_sat_t;

// A terminal status latches until reset. The application must leave HFI
// immediately and discard queued duties when this returns false.
static inline bool hfi_sat_active(const hfi_sat_t *s) {
	return s->status == HFI_ACQUIRING || s->status == HFI_SETTLING || s->status == HFI_TRACKING;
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

// Use the motor measurements and automatic profile (zero for a first
// scan). The only optional adjustments are running voltage and gain.
void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal);

// One owner. Reset at every start, handover, loss of sample synchronization
// or settings change. No initial position is required.
void hfi_sat_init(hfi_sat_t *s, hfi_cal_t calibration);

// Start with an independently established pole and speed. The estimate
// refers to the time of the first incoming V0 sample.
void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed);

// Move common-mode duty to preserve a measurable all-low interval.
bool hfi_sat_window(
		const hfi_sat_t *s, bool up, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t top, uint32_t margin);

// Called on both ADC triggers. Duty is the *applied* phase duty of the half
// period that just finished, after CCR preload. In V0-only control the V7
// interrupt supplies the applied duties. Pass NULL for low-side V7 currents.
void hfi_sat_adc(
		hfi_sat_t *s, const hfi_settings_t *c, bool v7, const float abc[3], const float duty[3], float bus);

// At V0, process the samples, then use current and angle for the current PI.
// After the PI, supply voltage headroom. The first increment belongs to the
// upcoming up-counting half, the second to the following down-counting half.
void hfi_sat_sample(hfi_sat_t *s, const hfi_settings_t *c);
void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down);

#endif
