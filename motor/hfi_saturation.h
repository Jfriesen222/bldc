// SPDX-License-Identifier: GPL-3.0-or-later
// High-frequency injection on the estimated d axis. A scan of sixteen
// stator directions finds the saliency line and, from the saturation of
// the iron, which end of it is the pole. A square carrier along d then
// tracks the line. All angles are electrical radians, currents are phase peaks.
#ifndef HFI_SATURATION_H_
#define HFI_SATURATION_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#if defined(USE_STDPERIPH_DRIVER) && !defined(HFI_SAT_LOW_SIDE)
#include "hw.h"
#ifdef HW_HAS_PHASE_SHUNTS
#define HFI_SAT_LOW_SIDE 0
#else
#define HFI_SAT_LOW_SIDE 1
#endif
#endif

static inline bool hfi_sat_tuning_valid(float gain, float scale) {
	return gain >= .15f && gain <= .60f && scale >= .01f && scale <= 1.20f;
}

// Tracking gain of a new profile.
#define HFI_SAT_GAIN .30f

// Timer counts at 168 MHz that the shunt amplifiers need to settle.
#define HFI_SAT_SETTLE_TICKS 960U

// Electrical rad/s.
#define HFI_SAT_MAX_SPEED 900.f
#define HFI_SAT_SPEED_TAU .0015f

typedef struct {
	float x, y;
} hfi_vec_t;

typedef enum { HFI_AXIS } hfi_response_t;

// A stored profile number is the response plus one. Zero is no profile.
#define HFI_SAT_PROFILE_MAX (HFI_AXIS + 1)

// Result of the free-shaft test. a is the q response to a d pulse per unit
// of q current, in units of the calibration current. b is the saliency
// 1 - Ld/Lq that the scan measured. Keep the current with the profile.
typedef struct {
	hfi_response_t mode;
	bool invert; // A d pulse toward the pole draws less current than one away from it
	float a, b;
} hfi_cal_t;

typedef struct {
	// Current-loop interval, calibration current and motor measurements.
	float dt, current, ld, lq, flux, resistance;
	// Scan volts, carrier amps and tracking gain. See hfi_sat_defaults.
	float startup, run, gain;
	float run_scale; // Manual multiplier already included in run.
	uint8_t width; // PWM periods in half a scan pulse
	bool low_side;
} hfi_settings_t;

static inline bool hfi_sat_low_side(const hfi_settings_t *c) {
#ifdef HFI_SAT_LOW_SIDE
	(void)c;
	return HFI_SAT_LOW_SIDE;
#else
	return c->low_side;
#endif
}

// Keep the live states together for hfi_sat_active().
typedef enum {
	HFI_ACQUIRING,
	HFI_TRACKING,
	HFI_INCONCLUSIVE,
	HFI_NO_ROOM,
	HFI_NO_RESPONSE,
	HFI_BAD_CONFIG
} hfi_status_t;

typedef struct {
	uint8_t status;
	int8_t sign, prev; // Carrier polarity of this V0 and the one before it
	uint8_t skip; // Estimates until the history holds real currents
	bool random, raw, armed;
	uint8_t sweeps, sweep;
	uint16_t pos, miss;
	uint32_t noise;
	hfi_cal_t cal;
	float angle, speed;
	hfi_vec_t current; // Carrier removed, for the current controller
	hfi_vec_t axis;
	// The last sample, its change from the one before, and the carrier
	// flux between them. Flux steps of the half period in progress (b)
	// and of the next two (a, next), in units of the carrier flux.
	hfi_vec_t last, di, inc, a, b, next;
	float ripple; // Carrier current along axis
	float volts, level, amps_inv, kp, ki, gain, coupling;
	// Scan results. The pole terms are relative to axis.
	float saliency, snr, cross, response, pole, pole_sq;
	hfi_vec_t zero, first, sum[3], part[2];
} hfi_sat_t;

// A terminal status latches until the next start.
static inline __attribute__((always_inline)) bool hfi_sat_active(const hfi_sat_t *s) {
	return s->status <= HFI_TRACKING;
}

bool hfi_sat_valid(const hfi_settings_t *cfg, hfi_cal_t cal);

// Commission with the available phase current and pulse voltage.
float hfi_sat_reference(const hfi_settings_t *c, float limit, float volts);

// Independent measurements of a round rotor can disagree in the last
// percent. Let the scan decide the axis in that case.
static inline void hfi_sat_normalize_axes(float *ld, float *lq) {
	if (*ld > *lq && *ld <= 1.01f * *lq) {
		*ld = *lq = .5f * (*ld + *lq);
	}
}

// Pulse levels for the motor measurements and profile (zero before one exists).
void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal);

// Start with a scan of the stationary rotor, or from a known angle and speed.
void hfi_sat_init(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal);
void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed);

// At V0 pass the shunt currents, run the current controller on s->current
// and s->angle, then ask for the voltages of the next two half periods.
// Phase shunts also pass the V7 sample. On false the status is terminal.
bool hfi_sat_v0(hfi_sat_t *s, const hfi_settings_t *c, const float abc[3]);
void hfi_sat_v7(hfi_sat_t *s, const hfi_settings_t *c, const float abc[3]);

// Add the carrier to the fundamental modulation (bx, by). room is the
// voltage left for it, norm converts volts to modulation and (cs, sn)
// is the unit vector of s->angle.
bool hfi_sat_pulse_mod(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by, float cs, float sn);
// The carrier alone, in volts.
void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down);

#endif
