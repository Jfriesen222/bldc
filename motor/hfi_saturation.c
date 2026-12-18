// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef USE_STDPERIPH_DRIVER
#include "conf_general.h"
#endif
#include "hfi_saturation.h"
#include "hfi_math.h"
#include "utils_math.h"
#include <string.h>

// Stator directions in a scan, over a full turn. Opposite directions
// cancel what is odd in the direction of a pulse: the resistive drop, dead
// time and eddy currents would otherwise look like saturation.
#define DIRECTIONS 16
// Successive directions are nearly opposite, to leave the rotor at rest.
#define STRIDE 7u
// The pole must stand this many standard errors clear of zero.
#define POLE_CONFIDENCE 4.5f
#define MIN_SWEEPS 4
#define MAX_SWEEPS 16

// Carrier current over the calibration current, times the saliency, and
// its limits. The carrier is larger where less of it turns with the rotor.
#define RUN .012f
#define RUN_MIN .03f
#define RUN_MAX .08f
// Natural frequency of the angle loop in rad/s at a gain setting of one.
#define LOOP 1500.f

static inline hfi_vec_t clarke(const float abc[3]) {
	return (hfi_vec_t){(2.f * abc[0] - abc[1] - abc[2]) * (1.f / 3.f), (abc[1] - abc[2]) * ONE_BY_SQRT3};
}

static inline hfi_vec_t mul(hfi_vec_t a, hfi_vec_t b) {
	return (hfi_vec_t){a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x};
}

static inline hfi_vec_t conj_v(hfi_vec_t a) {
	return (hfi_vec_t){a.x, -a.y};
}

static inline float dot(hfi_vec_t a, hfi_vec_t b) {
	return a.x * b.x + a.y * b.y;
}

static inline void accumulate(hfi_vec_t *sum, hfi_vec_t v) {
	sum->x += v.x;
	sum->y += v.y;
}

HFI_COLD_OS static hfi_vec_t unit(float angle) {
	float sn, cs;
	utils_fast_sincos_call(angle, &sn, &cs);
	return (hfi_vec_t){cs, sn};
}

HFI_COLD_OS bool hfi_sat_valid(const hfi_settings_t *c, hfi_cal_t cal) {
	return c->dt > 1e-6f && c->dt < .01f && c->current > .01f && c->ld > 1e-9f && c->ld <= c->lq &&
			c->flux > 0.f && c->resistance >= 0.f && c->startup > 0.f && c->run > 0.f && c->gain > 0.f &&
			c->width >= 1 && fabsf(cal.a) < 100.f && cal.b >= 0.f && cal.b < 1.f && cal.mode == HFI_AXIS;
}

// The scan pulses reach half of this current, so keep Ld * I below the
// PM linkage and leave room for the resistive drop.
HFI_COLD_OS float hfi_sat_reference(const hfi_settings_t *c, float limit, float volts) {
	if (!(limit > 0.f && volts > 0.f && c->ld > 0.f && c->dt > 0.f && c->flux > 0.f && c->resistance >= 0.f)) {
		return 0.f;
	}
	float current = min_f(limit, c->flux / c->ld);
	return min_f(current, volts / (c->resistance + .1f * c->ld / c->dt));
}

HFI_COLD_OS void hfi_sat_defaults(hfi_settings_t *c, float bus, hfi_cal_t cal) {
	hfi_sat_normalize_axes(&c->ld, &c->lq);
	// Scan with half the calibration current. Lengthen the pulses when
	// one PWM period at a third of the bus cannot reach it.
	float full = .5f * c->current * c->ld / c->dt;
	float width = clip_f(full / (.33f * bus), 1.f, 8.f);
	c->width = (uint8_t)(width + .99f);
	c->startup = min_f(full / c->width, .33f * bus);
	// The angle error per amp of noise falls with saliency times carrier.
	float saliency = cal.b > 0.f ? cal.b : 1.f - c->ld / c->lq;
	c->run = c->current * clip_f(RUN / max_f(saliency, .02f), RUN_MIN, RUN_MAX);
	c->gain = HFI_SAT_GAIN;
	c->run_scale = 1.f;
}

HFI_COLD_OS void hfi_sat_init(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal) {
	memset(s, 0, sizeof(*s));
	s->cal = cal;
	s->noise = 0x9e3779b9u;
	s->sweeps = MIN_SWEEPS;
	// Begin in the idle interval that precedes a sweep.
	s->pos = DIRECTIONS * 2u * c->width;
	// The carrier flux is F at V0 and -F at the V7 after it, one tone at
	// the PWM frequency. Where that is within hearing, or V7 has no sample
	// to tell the carrier from the load current, choose the polarity of
	// each period at random. That leaves noise around the PWM frequency.
	s->random = hfi_sat_low_side(c) || c->dt > 1.f / 18000.f;
	// Mean weight of a sample in hfi_sat_v0.
	float weight = s->random ? .5f : 1.f;
	s->amps_inv = 4.f * c->ld / c->dt;
	s->level = c->run;
	s->ripple = c->run;
	s->volts = c->run * s->amps_inv;
	float saliency = cal.b > 0.f ? cal.b : 1.f - c->ld / c->lq;
	s->gain = 1.f / max_f(saliency, .04f);
	s->coupling = cal.a / c->current;
	float wn = LOOP * c->gain;
	s->kp = 2.f * wn * c->dt / weight;
	s->ki = wn * wn * c->dt / weight;
}

HFI_COLD_OS void hfi_sat_seed(hfi_sat_t *s, const hfi_settings_t *c, hfi_cal_t cal, float angle, float speed) {
	hfi_sat_init(s, c, cal);
	s->angle = angle;
	s->speed = speed;
	s->axis = unit(angle);
	s->skip = 2;
	s->status = HFI_TRACKING;
}

HFI_COLD_OS static hfi_vec_t scan_unit(unsigned m) {
	return unit((STRIDE * m & (DIRECTIONS - 1u)) * (2.f * (float)M_PI / DIRECTIONS));
}

// One direction is width PWM periods of voltage and as many of the
// opposite voltage, so the flux visits F and returns to zero. A sweep ends
// with one idle interval, which leaves time to decide on another sweep.
HFI_COLD_OS static hfi_vec_t scan_volts(const hfi_settings_t *c, unsigned pos, float volts) {
	unsigned span = 2u * c->width;
	unsigned m = pos / span;
	if (m >= DIRECTIONS) {
		return (hfi_vec_t){0};
	}
	if (pos % span >= c->width) {
		volts = -volts;
	}
	hfi_vec_t u = scan_unit(m);
	return (hfi_vec_t){volts * u.x, volts * u.y};
}

// The current at F, less the mean of the currents before and after, is
// G0 u + G2 conj(u) from the inductances, with G2 = |G2| exp(2j theta) for
// the line, and P + P/2 conj(d)^2 u^2 + H3 conj(u)^2 from saturation,
// with the pole P = |P| d. Each term is one harmonic of the direction.
HFI_COLD_OS static void scan_direction(hfi_sat_t *s, unsigned m, hfi_vec_t end) {
	hfi_vec_t r = {s->first.x - .5f * (s->zero.x + end.x), s->first.y - .5f * (s->zero.y + end.y)};
	hfi_vec_t u = scan_unit(m);
	hfi_vec_t u2 = mul(u, u);
	accumulate(&s->sum[0], mul(r, conj_v(u)));
	accumulate(&s->sum[1], mul(r, u));
	accumulate(&s->sum[2], mul(r, u2));
	accumulate(&s->part[0], r);
	accumulate(&s->part[1], mul(r, conj_v(u2)));
}

// After each sweep project its pole onto the line found so far. The
// spread between sweeps is the noise of that projection.
HFI_COLD_OS static bool scan_sweep(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t now) {
	hfi_vec_t d = unit(.5f * utils_fast_atan2_call(s->sum[1].y, s->sum[1].x));
	if (s->sweep && dot(d, s->axis) < 0.f) {
		d = (hfi_vec_t){-d.x, -d.y};
	}
	s->axis = d;
	// The constant term is twice as large as the one that turns with
	// u^2. Weight the two estimates of the pole accordingly.
	hfi_vec_t p = {4.f * s->part[0].x + 2.f * s->part[1].x, 4.f * s->part[0].y - 2.f * s->part[1].y};
	float along = dot(p, d) * (1.f / (5.f * DIRECTIONS));
	s->pole += along;
	s->pole_sq += along * along;
	s->part[0] = s->part[1] = (hfi_vec_t){0};
	unsigned n = ++s->sweep;
	if (n < s->sweeps) {
		return true;
	}
	float pole = s->pole / n;
	float variance = (s->pole_sq / n - pole * pole) / (n - 1);
	s->snr = fabsf(pole) / sqrtf(variance + 1e-12f * c->current * c->current);
	if (!s->raw && s->snr < POLE_CONFIDENCE) {
		if (n < MAX_SWEEPS) {
			s->sweeps = n + 1;
			return true;
		}
		s->status = HFI_INCONCLUSIVE;
		return false;
	}
	float inv = 1.f / (DIRECTIONS * n);
	float g0 = s->sum[0].x * inv;
	float g2 = sqrtf(dot(s->sum[1], s->sum[1])) * inv;
	float gd = g0 + g2, gq = g0 - g2;
	if (!(gq > .02f * c->current && g2 > .01f * g0)) {
		s->status = HFI_NO_RESPONSE;
		return false;
	}
	s->response = gd;
	s->saliency = 1.f - gq / gd;
	// The mixed derivative of the flux map is (P - 2 H3) / F^2. Divided
	// by the two responses it is the q current that a d pulse draws, per
	// unit of d response and of q current.
	hfi_vec_t d3 = mul(d, mul(d, d));
	float h3 = dot(s->sum[2], d3) * inv;
	s->pole = pole;
	s->cross = (pole - 2.f * h3) * c->current / (gd * gq);
	if (!s->raw && (pole < 0.f) != s->cal.invert) {
		d = (hfi_vec_t){-d.x, -d.y};
	}
	s->angle = utils_fast_atan2_call(d.y, d.x);
	if (!s->raw) {
		s->axis = d;
	}
	s->last = now;
	s->skip = 2;
	s->status = HFI_TRACKING;
	return true;
}

HFI_COLD_OS static bool scan_sample(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t i) {
	unsigned span = 2u * c->width;
	unsigned m = s->pos / span, r = s->pos % span;
	// The current controller holds zero volts through the scan.
	s->current = (hfi_vec_t){0};
	if (r == c->width) {
		s->first = i;
	} else if (!r) {
		bool complete = s->armed && m == DIRECTIONS;
		if (s->armed) {
			scan_direction(s, m - 1, i);
		}
		s->zero = i;
		s->armed = m < DIRECTIONS;
		if (complete) {
			return scan_sweep(s, c, i);
		}
	}
	return true;
}

HFI_COLD_OS static bool scan_pulse(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, hfi_vec_t base) {
	// The second half of an interval is written one V0 ahead of it.
	float volts = norm * min_f(c->startup, room);
	unsigned next = s->pos + 1;
	if (next > DIRECTIONS * 2u * c->width) {
		next = 0;
	}
	*up = scan_volts(c, s->pos, volts);
	*down = scan_volts(c, next, volts);
	accumulate(up, base);
	accumulate(down, base);
	s->pos = next;
	return true;
}

// One sample of the carrier. inc is the carrier flux commanded since
// the sample before, in units of the carrier flux. The second differences
// of flux and current over three samples reject a current ramp, and
// their directions differ by the angle error times the saliency.
static inline __attribute__((always_inline)) bool track(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t i,
		hfi_vec_t inc, bool update) {
	hfi_vec_t di = {i.x - s->last.x, i.y - s->last.y};
	hfi_vec_t d = {di.x - s->di.x, di.y - s->di.y};
	hfi_vec_t r = {inc.x - s->inc.x, inc.y - s->inc.y};
	s->last = i;
	s->di = di;
	s->inc = inc;
	if (!update) {
		return true;
	}
	float angle = s->angle + s->speed * c->dt;
	// Four carrier fluxes with alternating polarity, two or none otherwise.
	float n = dot(r, r);
	if (UTILS_UNLIKELY(s->skip)) {
		s->skip--;
	} else if (n > 1.f) {
		// The noise of the carrier current goes as 1 / n, so weight
		// each estimate by n / 16.
		float weight = n * (1.f / 16.f);
		float ed = dot(d, r) * (1.f / 16.f);
		float eq = (r.x * d.y - r.y * d.x) * (1.f / 16.f);
		s->ripple += .25f * (ed - weight * s->ripple);
		float level = s->ripple;
		if (UTILS_LIKELY(level > .25f * s->level)) {
			// A d pulse on the axis draws q current only through
			// cross saturation, which the calibration measured.
			float iq = s->axis.x * s->current.y - s->axis.y * s->current.x;
			float err = clamp_abs_f((eq / level - weight * s->coupling * iq) * s->gain, .4f);
			angle += s->kp * err;
			s->speed = clamp_abs_f(s->speed + s->ki * err, HFI_SAT_MAX_SPEED);
			s->miss = 0;
		} else if (UTILS_UNLIKELY(++s->miss > 1000)) {
			s->status = HFI_NO_RESPONSE;
			return false;
		}
		// Hold the carrier current against inductance and dead-time error.
		float nominal = s->level * s->amps_inv;
		s->volts = clip_f(s->volts + .02f * (weight * s->level - ed) * s->amps_inv, .3f * nominal, 3.f * nominal);
	}
	if (UTILS_UNLIKELY(fabsf(angle) > (float)M_PI)) {
		angle += angle > 0.f ? -2.f * (float)M_PI : 2.f * (float)M_PI;
	}
	s->angle = angle;
	return true;
}

HFI_ICODE bool hfi_sat_v0(hfi_sat_t *s, const hfi_settings_t *c, const float abc[3]) {
	hfi_vec_t i = clarke(abc);
	if (UTILS_UNLIKELY(s->status != HFI_TRACKING)) {
		return s->status == HFI_ACQUIRING && scan_sample(s, c, i);
	}
	bool low = hfi_sat_low_side(c);
	// The mean with an earlier sample of the opposite polarity has no
	// carrier: the V7 sample, or one of the last two V0 samples.
	hfi_vec_t pair = s->last;
	hfi_vec_t inc = s->a;
	if (low) {
		if (s->sign == s->prev) {
			pair = (hfi_vec_t){pair.x - s->di.x, pair.y - s->di.y};
		}
		accumulate(&inc, s->b);
	}
	s->current = s->skip ? i : (hfi_vec_t){.5f * (i.x + pair.x), .5f * (i.y + pair.y)};
	// With a sample at V7, the three samples around V0 see one step of
	// the current controller's voltage less than those around V7.
	return track(s, c, i, inc, low);
}

HFI_ICODE void hfi_sat_v7(hfi_sat_t *s, const hfi_settings_t *c, const float abc[3]) {
	if (!hfi_sat_low_side(c) && s->status == HFI_TRACKING) {
		track(s, c, clarke(abc), s->b, true);
	}
}

HFI_ICODE bool hfi_sat_pulse_mod(hfi_sat_t *s, const hfi_settings_t *c, hfi_vec_t *up, hfi_vec_t *down,
		float room, float norm, float bx, float by, float cs, float sn) {
	if (UTILS_UNLIKELY(!(room > 0.f))) {
		s->status = HFI_NO_ROOM;
		return false;
	}
	if (UTILS_UNLIKELY(s->status != HFI_TRACKING)) {
		return scan_pulse(s, c, up, down, room, norm, (hfi_vec_t){bx, by});
	}
	// The next sample finds the rotor one period further on.
	float turn = s->speed * c->dt;
	hfi_vec_t u = {cs - sn * turn, sn + cs * turn};
	int last = s->sign, x = 1;
	if (s->random) {
		uint32_t n = s->noise;
		n ^= n << 13;
		n ^= n >> 17;
		n ^= n << 5;
		s->noise = n;
		if ((int32_t)n < 0) {
			x = -1;
		}
		// No more than two periods alike, so that a V0 sample of the
		// opposite polarity is never far away.
		if (x == last && x == s->prev) {
			x = -x;
		}
		s->prev = last;
	}
	// From the opposite flux at V7 to this one at V0, and back.
	float v = norm * min_f(s->volts, room);
	float first = .5f * (float)(x + last) * v;
	float back = -(float)x * v;
	s->sign = x;
	s->axis = u;
	// The carrier flux of the half period in progress and the next two.
	s->b = s->next;
	s->a = (hfi_vec_t){(float)(x + last) * u.x, (float)(x + last) * u.y};
	s->next = (hfi_vec_t){-2.f * (float)x * u.x, -2.f * (float)x * u.y};
	*up = (hfi_vec_t){bx + first * u.x, by + first * u.y};
	*down = (hfi_vec_t){bx + back * u.x, by + back * u.y};
	return true;
}

HFI_COLD_OS void hfi_sat_pulse(hfi_sat_t *s, const hfi_settings_t *c, float room, hfi_vec_t *up, hfi_vec_t *down) {
	hfi_vec_t u = unit(s->angle);
	if (!hfi_sat_pulse_mod(s, c, up, down, room, 1.f, 0.f, 0.f, u.x, u.y)) {
		*up = *down = (hfi_vec_t){0};
	}
}
