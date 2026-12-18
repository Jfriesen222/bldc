// SPDX-License-Identifier: GPL-3.0-or-later
// A free rotor is part of this measurement. There is no index pulse, encoder,
// known inertia or prescribed shaft trajectory. The only persistent results
// are the response type, the magnet sign and at most two scalar coefficients.
#include "hfi_calibration.h"
#include "utils_math.h"
#include <stddef.h>
#define PASSES 5
#define WIND_ALIGN_BIAS .4f
#define WIND_RAMP_TIME .48f

typedef struct {
	// Gram matrix with two right-hand sides. Reused for each pulse train.
	float a[5][7];
	float energy, weight, qmin, qmax;
} fit_t;

static float square(float x) {
	return x * x;
}

// Out of line: calibration code is built for size.
static __attribute__((noinline)) float min_f(float a, float b) {
	return a < b ? a : b;
}

static __attribute__((noinline)) float max_f(float a, float b) {
	return a > b ? a : b;
}

static __attribute__((noinline)) int ceil_i(float x) {
	int n = (int)x;
	return x > (float)n ? n + 1 : n;
}

static __attribute__((noinline)) float magnitude(hfi_vec_t x) {
	return sqrtf(square(x.x) + square(x.y));
}

// The multi-turn q excitation can reach thousands of radians. Reduce
// it in constant time before using the same trig as the FOC loop.
static __attribute__((noinline)) hfi_vec_t wave(float a) {
	a -= (int)(a * (1.f / (2.f * (float)M_PI))) * (2.f * (float)M_PI);
	hfi_vec_t v;
	utils_fast_sincos_call(a, &v.y, &v.x);
	return v;
}

static __attribute__((noinline)) void reset_carrier(hfi_sat_t *s, hfi_response_t mode) {
	s->cal.mode = mode;
	s->stage = 0;
	s->pending.volts = 0.f;
	s->carrier = (hfi_carrier_t){0};
}

static void observe(fit_t *f, const float *x, int n, hfi_vec_t y, float weight) {
	for (int i = 0; i < n; i++) {
		float w = x[i] * weight;
		for (int j = 0; j < n; j++) {
			f->a[i][j] += w * x[j];
		}
		f->a[i][n] += w * y.x;
		f->a[i][n + 1] += w * y.y;
	}
	f->energy += weight * (square(y.x) + square(y.y));
	f->weight += weight;
}

// Eliminate a prefix of a positive semidefinite normal matrix. The remaining
// block is the marginal fit, with the nuisance intercept and drift removed.
static bool eliminate(fit_t *f, int n, int count) {
	for (int i = 0; i < count; i++) {
		float pivot = f->a[i][i];
		if (!(pivot > 1e-6f)) {
			return false;
		}
		float inv = 1.f / pivot;
		f->energy -= inv * (square(f->a[i][n]) + square(f->a[i][n + 1]));
		for (int k = i; k < n + 2; k++) {
			f->a[i][k] *= inv;
		}
		for (int j = 0; j < n; j++) {
			if (j != i) {
				float v = f->a[j][i];
				for (int k = i; k < n + 2; k++) {
					f->a[j][k] -= v * f->a[i][k];
				}
			}
		}
	}
	return true;
}

// The same sequence supplies the host controller and the hardware ISR.
// Only consume the resulting fit after the bridge has stopped.
static bool play(hfi_fixture_t *d, hfi_step_t step, void *pattern) {
	if (d->execute) {
		return d->execute(d, step, pattern);
	}
	for (int k = 0;; k++) {
		hfi_drive_t request = step(d, pattern, k);
		if (request.mode == HFI_END) {
			return true;
		}
		if (!d->advance(d->context, request)) {
			return false;
		}
	}
}

static __attribute__((noinline)) float smooth(float t) {
	t = min_f(max_f(t, 0.f), 1.f);
	return t * t * (3.f - 2.f * t);
}

// An optional slow field move (rise > 0) or balanced impulse (width > 0)
// immediately precedes the scan. The bridge stays on through the handoff.
typedef struct {
	float from, to, amplitude, rise, end;
	int width, settle, prefix;
} scan_t;

static hfi_drive_t scan_step(hfi_fixture_t *d, void *pattern, int k) {
	scan_t *p = pattern;
	if (k >= p->prefix) {
		bool done = d->state->status != HFI_ACQUIRING || k - p->prefix >= 1024;
		return (hfi_drive_t){.mode = done ? HFI_END : HFI_PROBE};
	}
	if (p->width) {
		int width = p->width;
		int pulse = k < width ? 1 : k < 2 * width ? -1 : 0;
		hfi_drive_mode_t mode = k < 2 * width + p->settle ? HFI_FORCE_FAST : HFI_DAMP;
		return (hfi_drive_t){mode, p->from, 0, p->amplitude * pulse};
	}
	float t = k * d->cfg->dt;
	float angle = p->from + (p->to - p->from) * smooth(t / p->rise);
	float id = p->amplitude * smooth(t / .045f) * smooth((p->end - t) / .1f);
	hfi_drive_mode_t mode = t < p->end ? HFI_ALIGN : t < p->end + .10f ? HFI_DAMP : HFI_FORCE;
	return (hfi_drive_t){mode, angle, t < p->end ? id : 0.f, 0};
}

static hfi_cal_result_t scan(hfi_fixture_t *d, scan_t plan) {
	hfi_sat_t *s = d->state;
	hfi_sat_init(s, (hfi_cal_t){0});
	s->probing = true;
	if (plan.width) {
		s->follow_axis = true;
		s->angle = plan.from;
		plan.prefix = 2 * plan.width + 2 * plan.settle;
	} else if (plan.rise) {
		plan.prefix = ceil_i((plan.end + .10f + .004f) / d->cfg->dt);
	}
	if (!play(d, scan_step, &plan)) {
		return HFI_CAL_ABORTED;
	}
	// The shaft is at rest unless an impulse came first. Repeat a scan
	// lost to noise once, without moving the field again.
	if (s->status == HFI_INCONCLUSIVE && !plan.width) {
		hfi_sat_init(s, (hfi_cal_t){0});
		s->probing = true;
		plan = (scan_t){0};
		if (!play(d, scan_step, &plan)) {
			return HFI_CAL_ABORTED;
		}
	}
	return s->status == HFI_TRACKING ? HFI_CAL_OK :
			s->status == HFI_INCONCLUSIVE ? HFI_CAL_AMBIGUOUS : HFI_CAL_WEAK;
}

// Compare saliency before and after equal, opposing q-current impulses.
// Brake immediately and rescan before cogging pulls the rotor back.
// Reversing the experiment separates displacement from a slow drift.
static hfi_cal_result_t motion_sign(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	float dt = d->cfg->dt;
	// Start with a short impulse. On a light rotor a long impulse can
	// rotate the saliency line past a quadrant and alias the sign.
	float dwell = max_f(1.f / 300.f, .5f * min_f(.020f, 100.f * dt));
	float level = .15f * d->cfg->current;
	for (int trial = 0; trial < 6; trial++) {
		float swing = 0, drift = 0, departure = 0;
		int width = ceil_i(dwell / dt);
		for (int side = 0; side < 2; side++) {
			float start = s->angle;
			float sign = side ? -1.f : 1.f;
			scan_t p = {.width = width, .settle = ceil_i(.001f / dt),
					.from = start, .amplitude = level * sign};
			hfi_cal_result_t code = scan(d, p);
			if (code != HFI_CAL_OK) {
				return code;
			}
			float angle = utils_angle_difference_rad_call(s->angle, start) * sign;
			if (fabsf(angle) > 1.25f) {
				return HFI_CAL_MOTION;
			}
			swing += .5f * angle;
			departure += .5f * s->speed * sign;
			drift += .5f * sign * angle;
		}
		if (fabsf(drift) > .24f) {
			return HFI_CAL_MOTION;
		}
		// A rotor still moving away from the origin after braking may
		// already have sprung through it. Verify with a slow field move.
		if (fabsf(swing) > .05f && swing * departure > 5.f * swing * swing) {
			return HFI_CAL_MOTION;
		}
		if (fabsf(swing) > max_f(.14f, 1.5f * fabsf(drift))) {
			// A large swing on a short pulse also means the rotor can
			// move appreciably during the scan itself.
			if (trial < 3) {
				return HFI_CAL_MOTION;
			}
			result->invert = swing < 0;
			return HFI_CAL_OK;
		}
		dwell *= trial ? 1.6f : 2.f;
		// Try longer impulses before raising torque to overcome cogging.
		if (trial >= 3) {
			level *= 1.3f;
		}
	}
	return HFI_CAL_MOTION;
}

typedef struct {
	fit_t fit;
	hfi_vec_t axis;
	int period;
	float amplitude, momentum, travel, target;
} tilt_t;

static hfi_drive_t tilt_step(hfi_fixture_t *d, void *pattern, int k) {
	tilt_t *p = pattern;
	hfi_sat_t *s = d->state;
	hfi_carrier_t *t = &s->carrier;
	int period = p->period;
	if (k) {
		int i = k - 1;
		float effort = (p->axis.x * s->current.x + p->axis.y * s->current.y) / d->cfg->current;
		p->travel += (p->momentum + .5f * effort / period) / period;
		p->momentum += effort / period;
		float q = t->operating.y;
		if (t->fresh && i % period >= .58f * period && magnitude(t->rho) > .06f &&
				fabsf(q - p->target / d->cfg->current) < .175f) {
			float angle = .5f * utils_fast_atan2_call(t->rho.y, t->rho.x);
			float x[] = {1.f, i / (3.f * period) - 1.f, q, q * q * q / (1.f + 2.f * q * q), p->travel};
			float weight = 1.f / (1.f + square(t->operating.x / .06f));
			observe(&p->fit, x, 5, (hfi_vec_t){angle, 0}, weight);
			p->fit.qmin = min_f(q, p->fit.qmin);
			p->fit.qmax = max_f(q, p->fit.qmax);
		}
	}
	if (k >= 6 * period || s->status != HFI_TRACKING) {
		return (hfi_drive_t){.mode = HFI_END};
	}
	int slot = k / period;
	float sign = slot == 0 || slot == 5 ? 0 : slot == 1 || slot == 4 ? 1 : -1;
	p->target = p->amplitude * sign;
	return (hfi_drive_t){HFI_PROBE_FAST, 0, 0, p->target};
}

// At high saliency ratios the axis can move by tens of degrees, even
// changing the sign of the cross term. Regress an odd bounded-slope tilt
// on the measured current, not the requested current. Use one local
// intercept and speed per balanced pulse group, then discard both.
static hfi_cal_result_t measure_tilt(hfi_fixture_t *d, hfi_cal_t *result) {
	static const float level[] = {.36f, .69f, 1.f, 1.f, .69f, .36f};
	const hfi_settings_t *c = d->cfg;
	hfi_sat_t *s = d->state;
	if (result->invert) {
		s->angle += (float)M_PI;
		utils_norm_angle_rad_call(&s->angle);
	}
	s->cal.mode = HFI_ROTATING;
	// A 0.42 modulation limit allows about 0.24 bus volts on q.
	// Include the settling tail when choosing a whole carrier period.
	float width = c->lq * c->current / (.27f * d->bus) + 6.f * c->dt;
	int period = 7 * (int)max_f(3.f, (float)ceil_i(width / (7.f * c->dt)));
	fit_t combined = {0};
	int terms = 5;
	int n = terms - 2;
	for (int group = 0; group < 6; group++) {
		float amp = .68f * c->current * level[group] * (group % 2 ? -1.f : 1.f);
		hfi_vec_t wv = wave(s->angle);
		tilt_t p = {.period = period, .amplitude = amp, .axis = {-wv.y, wv.x}};
		if (!play(d, tilt_step, &p)) {
			return HFI_CAL_ABORTED;
		}
		if (s->status != HFI_TRACKING) {
			return HFI_CAL_WEAK;
		}
		combined.qmin = min_f(combined.qmin, p.fit.qmin);
		combined.qmax = max_f(combined.qmax, p.fit.qmax);
		if (!eliminate(&p.fit, terms, 2)) {
			return HFI_CAL_FIT;
		}
		for (int i = 0; i < n; i++) {
			for (int j = 0; j < n + 2; j++) {
				combined.a[i][j] += p.fit.a[i + 2][j + 2];
			}
		}
		combined.energy += p.fit.energy;
		combined.weight += p.fit.weight;
	}
	if (combined.qmin > -.55f || combined.qmax < .55f || !eliminate(&combined, n, n) ||
			combined.energy > square(.12f) * combined.weight) {
		return HFI_CAL_FIT;
	}
	result->mode = HFI_ROTATING;
	result->a = combined.a[0][n];
	result->b = combined.a[1][n];
	return HFI_CAL_OK;
}

// Slowly move the stator field, taper its amplitude, then acquire a fresh
// signature with the shaft free. There is no assumption that the rotor
// followed the commanded step exactly.
static hfi_cal_result_t reposition(hfi_fixture_t *d, float from, float to, bool slow, float level) {
	const hfi_settings_t *c = d->cfg;
	float amp = min_f(level * c->current, .31f * c->flux / max_f(fabsf(c->lq - c->ld), 1e-8f));
	float rise = slow ? .52f : .25f;
	float end = rise + (slow ? .75f : .42f);
	return scan(d, (scan_t){.from = from, .to = to, .amplitude = amp, .rise = rise, .end = end});
}

static hfi_cal_result_t settle_sign(hfi_fixture_t *d, hfi_cal_t *cal, bool retry) {
	hfi_sat_t *s = d->state;
	float level = retry ? .38f : .18f;
	float step = retry ? 1.3f : .68f;
	float origin = s->angle;
	float cross = s->cross;
	float angle = origin;
	float direction = 0;
	bool moved = false;
	for (int i = 0; i < 2; i++) {
		float target = origin + (i == 0 ? step : -step);
		hfi_cal_result_t code = reposition(d, angle, target, true, level);
		if (code != HFI_CAL_OK) {
			return code;
		}
		float vote = wave(s->angle - target).x;
		if (i && (fabsf(vote) < .5f || vote * direction < 0)) {
			// A lightly damped rotor can swing well past the second
			// target after the field is released. Make one shorter move
			// from the newly measured pole. Do not use the sign of the
			// first vote to choose the start or direction of the move.
			angle = s->angle;
			target = angle + .4f;
			code = reposition(d, angle, target, true, level);
			if (code != HFI_CAL_OK) {
				return code;
			}
			vote = wave(s->angle - target).x;
		}
		if (fabsf(vote) < .5f || vote * direction < 0) {
			return HFI_CAL_MOTION;
		}
		// The two targets are only 39 degrees from the initial estimate.
		// An immobile rotor would pass both 60-degree polarity gates.
		float delta = utils_angle_difference_rad_call(s->angle, origin);
		float requested = utils_angle_difference_rad_call(target, origin);
		moved |= vote < 0.f ? fabsf(delta) > 1.f : delta * requested > .14f * fabsf(requested);
		cross += s->cross;
		direction = vote;
		angle = target;
	}
	if (!moved) {
		// Both polarities agreed but static friction or cogging may have
		// held the rotor. Retry once with a larger torque angle and
		// current. Start fresh and require the same displacement evidence.
		return retry ? HFI_CAL_MOTION : settle_sign(d, cal, true);
	}
	cal->invert = direction < 0;
	cal->a = (cal->invert ? -cross : cross) / 3.f;
	return HFI_CAL_OK;
}

static hfi_drive_t center_step(hfi_fixture_t *d, void *pattern, int k) {
	static const float level[] = {0, .40f, -.40f, -.40f, .40f, 0, .31f, -.31f, -.31f, .31f, 0};
	hfi_sat_t *s = d->state;
	hfi_carrier_t *t = &s->carrier;
	if (k > 7 && t->fresh) {
		float q = t->operating.y;
		float x[] = {1.f, q, q * q};
		observe(pattern, x, 3, t->rho, 1.f);
	}
	if (k >= 22 * 7 || s->status != HFI_TRACKING) {
		return (hfi_drive_t){.mode = HFI_END};
	}
	int j = k / 7;
	t->bias = level[j % 11] * (j >= 11 ? -1.f : 1.f);
	return (hfi_drive_t){.mode = HFI_PROBE};
}

static hfi_cal_result_t measure_center(hfi_fixture_t *d, float *a, float *b) {
	hfi_sat_t *s = d->state;
	reset_carrier(s, HFI_CURVATURE);
	fit_t f = {0};
	if (!play(d, center_step, &f)) {
		return HFI_CAL_ABORTED;
	}
	if (s->status != HFI_TRACKING) {
		return HFI_CAL_WEAK;
	}
	if (!eliminate(&f, 3, 3) || f.a[0][3] <= 0.f) {
		return HFI_CAL_FIT;
	}
	*a = f.a[2][3] / f.a[0][3];
	*b = f.a[1][4] * .5f;
	return HFI_CAL_OK;
}

typedef struct {
	float lag, axial, forward;
	int n;
} relaxation_t;

static hfi_drive_t response_step(hfi_fixture_t *d, void *pattern, int k) {
	hfi_sat_t *s = d->state;
	relaxation_t *r = pattern;
	if (k > 33 && s->carrier.fresh) {
		r->axial -= s->axial;
		r->lag -= s->lag;
		r->forward += s->carrier.rho.x;
		r->n++;
	}
	bool done = k >= 161 || s->status != HFI_TRACKING;
	return (hfi_drive_t){.mode = done ? HFI_END : HFI_PROBE};
}

static hfi_cal_result_t response(hfi_fixture_t *d, relaxation_t *r) {
	hfi_sat_t *s = d->state;
	s->speed = 0.f;
	reset_carrier(s, HFI_ECHO);
	if (!play(d, response_step, r)) {
		return HFI_CAL_ABORTED;
	}
	return s->status == HFI_TRACKING ? HFI_CAL_OK : HFI_CAL_WEAK;
}

static hfi_cal_result_t wind(hfi_fixture_t *d, hfi_cal_t *r, float bias);

// A provisional axis must show a consistent slot harmonic while turning.
// A poor fit here must not silently fall back to an uncompensated axis.
static hfi_cal_result_t confirm_axis(hfi_fixture_t *d, hfi_cal_t *result, float chi, float bias) {
	result->a = max_f(0.f, chi);
	hfi_cal_result_t code = wind(d, result, bias);
	if (code != HFI_CAL_OK) {
		return code;
	}
	return result->mode == HFI_AXIS_SIX ? HFI_CAL_OK : HFI_CAL_AMBIGUOUS;
}

// Both spatial columns are referenced to the measured direction of
// saturation. The command is used only as a polarity vote.
static hfi_cal_result_t classify(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	float start = s->angle;
	float last = start;
	float pole = s->pole;
	float travel = 0;
	float aligned = 0, forward = 0, backward = 0, overlap = 0, power = 0;
	float cross = 0, cubic = 0, a_sum = 0, b_sum = 0;
	int fits = 0;
	relaxation_t h = {0};
	for (int i = 0; i < PASSES; i++) {
		float target = start + .24f * (i + 1);
		hfi_cal_result_t code = reposition(d, last, target, i == 0, .18f);
		if (code != HFI_CAL_OK) {
			return code;
		}
		last = target;
		float angle = s->pole;
		travel += utils_angle_difference_rad_call(angle, pole);
		pole = angle;
		float x = s->spatial.x, y = s->spatial.y;
		hfi_vec_t w2 = wave(2.f * angle);
		float c4 = w2.x * w2.x - w2.y * w2.y;
		float s4 = 2.f * w2.x * w2.y;
		forward += x * w2.x + y * w2.y;
		backward += x * c4 - y * s4;
		overlap += c4 * w2.x - s4 * w2.y;
		power += x * x + y * y;
		float vote = wave(angle - target).x;
		aligned += vote;
		cross += s->cross;
		cubic += s->saturation - 3.f * s->cross;
		if (vote < 0) {
			s->angle += (float)M_PI;
			utils_norm_angle_rad_call(&s->angle);
		}
		code = response(d, &h);
		if (code != HFI_CAL_OK) {
			return code;
		}
		float a, b;
		if (h.n && h.forward > .012f * h.n && forward > .01f * (i + 1) && forward > .22f * fabsf(cross)) {
			continue;
		}
		code = measure_center(d, &a, &b);
		if (code == HFI_CAL_OK) {
			a_sum += a;
			b_sum += b;
			fits++;
		} else if (code != HFI_CAL_FIT) {
			return code;
		}
	}
	float peak = sqrtf(power * PASSES);
	// A fixed pole can pass every soft alignment vote. Verify that the
	// pole itself followed the field over the full 1.2 radian sweep.
	if (aligned < 0.f ? fabsf(travel) < 1.f : travel < .45f) {
		return HFI_CAL_MOTION;
	}
	if (fabsf(aligned) < .55f * PASSES) {
		return HFI_CAL_AMBIGUOUS;
	}
	result->invert = aligned < 0;
	float chi = (result->invert ? -cross : cross) / PASSES;
	// A strong reversed line crosses zero as magnetizing current
	// increases. Acquire the spatial harmonic above that crossing.
	bool reversed = forward < -.65f * peak && peak > .012f * PASSES && peak < .05f * PASSES;
	// With strong odd curvature the pole is observable even when
	// the second harmonic is almost absent. Weaker poles still need
	// the independent check over a complete turn.
	bool flat = chi < .060f && peak < .008f * PASSES;
	bool direct = peak >= .010f * PASSES && forward > .78f * peak && h.n && h.forward > .006f * h.n &&
			forward > fabsf(chi) * PASSES * .12f;
	bool faint = !direct && forward > .62f * peak && peak > .003f * PASSES && peak < .017f * PASSES && chi < .02f;
	if ((chi > .012f && (reversed || flat)) || faint) {
		return confirm_axis(d, result, chi, faint ? HFI_SAT_D_BIAS : WIND_ALIGN_BIAS);
	}
	// The backward slot term and forward saliency can nearly cancel at a
	// sampled position. A strong directional lag is independent evidence
	// against choosing a quasi-static slot tracker from that one ratio.
	// The echo tracker needs a measurable load correction as well.
	// A slow but nearly linear current response can mimic the lag
	// while the mixed derivative is too weak to observe that term.
	bool delayed = h.n && h.axial > .004f * h.n && h.lag > .12f * h.n &&
			(!direct || chi * h.lag > .0025f * h.n);
	if (delayed && forward > .24f * peak && h.forward > .006f * h.n && chi > 0.f) {
		result->a = chi;
		result->b = h.lag / h.n;
		result->mode = HFI_ECHO;
		return HFI_CAL_OK;
	}
	if (delayed) {
		return HFI_CAL_AMBIGUOUS;
	}
	if (direct) {
		result->a = chi;
		return HFI_CAL_OK;
	}
	if (fits < 3) {
		// A forward line can dominate the individual probes enough to
		// skip the centre fits, yet fall short after averaging over slots.
		// Check it independently over complete electrical turns.
		if (h.n && h.forward > .012f * h.n && forward > .62f * peak && forward > fabsf(backward)) {
			return confirm_axis(d, result, chi, HFI_SAT_D_BIAS);
		}
		return HFI_CAL_FIT;
	}
	if (peak < .017f * PASSES) {
		if (chi < .02f) {
			return HFI_CAL_WEAK;
		}
		result->a = (2.f * a_sum + b_sum) / (3.f * fits);
		// Hddd - 3 Hdqq is the odd third spatial harmonic. Its sign
		// distinguishes a steepening response from a soft shoulder.
		float bend = min_f(max_f((result->invert ? -cubic : cubic) * (5.f / PASSES), -.15f), .17f);
		result->a *= 1.f + bend;
		if (hfi_sat_long_deadtime(d->cfg)) {
			// The two terms in the q-slope residual are a*q^2 and
			// 3*chi*q*angle. Limit this extrapolation to one radian
			// at full current when blanking can inflate the fit.
			result->a = min_f(result->a, 3.f * chi);
		}
		result->b = chi;
		result->mode = HFI_CURVATURE;
		return HFI_CAL_OK;
	}
	float r = overlap / PASSES;
	if (backward < .65f * peak || backward - r * forward <= fabsf(forward - r * backward)) {
		return HFI_CAL_AMBIGUOUS;
	}
	result->mode = HFI_SLOTS;
	result->a = chi;
	result->b = .4f * (a_sum + b_sum) / fits;
	if (result->b < .5f * fabsf(chi)) {
		return HFI_CAL_FIT;
	}
	return HFI_CAL_OK;
}

typedef struct {
	fit_t fit;
	float si, co, s2, c2, angle, next, speed, q, bias, rise;
	int n, ramp;
} wind_t;

static hfi_drive_t wind_step(hfi_fixture_t *d, void *pattern, int k) {
	wind_t *w = pattern;
	hfi_sat_t *s = d->state;
	const hfi_settings_t *c = d->cfg;
	int i = k - w->ramp;
	int n = w->n;
	float speed = w->speed;
	if (i > n && i <= 3 * n && s->carrier.fresh) {
		float y = s->carrier.rho.y;
		float p = 6.f * (w->angle - (hfi_sat_low_side(c) || s->cal.mode == HFI_AXIS_SIX ? 1.5f : 3.f) * speed * c->dt);
		float x[] = {1.f, w->q, s->carrier.operating.y};
		observe(&w->fit, x, 3, (hfi_vec_t){y, 0}, 1.f);
		hfi_vec_t v = wave(p);
		w->si -= y * v.y;
		w->co += y * v.x;
		w->s2 -= y * (2.f * v.x * v.y);
		w->c2 += y * (v.x * v.x - v.y * v.y);
	}
	if (i >= 3 * n + w->ramp || s->status != HFI_TRACKING) {
		return (hfi_drive_t){.mode = HFI_END};
	}
	const float time0 = WIND_RAMP_TIME;
	float t = i * c->dt;
	float z = t + time0;
	float u = (i - 3 * n) * c->dt;
	float scale = smooth((z - .06f) / w->rise) * smooth(1.f - (u - .06f) / w->rise);
	float id = w->bias * smooth(z / .04f) * smooth((time0 - u) / .04f);
	w->q = t > 0 ? smooth(t / .06f) * smooth(1.f - u / .06f) * (w->bias > .3f ? .395f : .51f) * wave(27.f * speed * t).y : 0;
	s->angle = w->angle = w->next;
	s->speed = speed * scale;
	w->next += c->dt * speed * scale;
	utils_norm_angle_rad_call(&w->next);
	return (hfi_drive_t){HFI_WIND, s->angle, id * c->current, w->q * c->current};
}

// With a free shaft a synchronous rotating field provides a periodic
// excitation. Harmonic *magnitudes* are invariant to a constant slip
// angle. Modulate q faster than the rotor can follow, off the spatial
// harmonics. Fit the coupling using actual current, including phase lag.
#ifdef USE_STDPERIPH_DRIVER
__attribute__((section(".text2")))
#endif
static hfi_cal_result_t wind(hfi_fixture_t *d, hfi_cal_t *r, float bias) {
	hfi_sat_t *s = d->state;
	const hfi_settings_t *c = d->cfg;
	float a = s->angle + (r->invert ? (float)M_PI : 0.f);
	// A nearly round rotor can fall behind the winding field. Preserve
	// the stronger bias requested by confirm_axis and use more of the
	// existing ramp interval to accelerate before measuring the harmonic.
	bool round_axis = c->ld > .965f * c->lq;
	bool align = round_axis && bias == WIND_ALIGN_BIAS;
	float speed = 100.f;
	int n = (int)(4.f * (float)M_PI / (speed * c->dt) + .5f);
	speed = 4.f * (float)M_PI / (n * c->dt);
	hfi_sat_init(s, (hfi_cal_t){0});
	s->status = HFI_TRACKING;
	s->wind = true;
	if (round_axis && !align && r->a > -.005f && r->a < .018f) {
		// On a nearly round rotor the stationary tilt can be smaller
		// than its measurement error. Resolve its sign from the sweep.
		r->a = max_f(0.f, r->a);
		bias = HFI_SAT_D_BIAS;
		s->cal.mode = HFI_AXIS_SIX;
	}
	if (hfi_sat_long_deadtime(c)) {
		// Measure the slope with a probe above the blanking error.
		// Cap the requested half-step at 23.5% of the current limit.
		// This boost ends with the measurement.
		float step = 2.f * min_f(c->ld, c->lq) * c->current / c->dt;
		s->wind_voltage = min_f(.235f * step, 8.f * d->bus * c->deadtime / c->dt);
	}
	s->saliency = .15f;
	wind_t w = {.next = a, .speed = speed, .n = n, .ramp = ceil_i(WIND_RAMP_TIME / c->dt),
			.bias = bias, .rise = align ? .40f : .57f * WIND_RAMP_TIME};
	if (!play(d, wind_step, &w)) {
		return HFI_CAL_ABORTED;
	}
	if (s->status != HFI_TRACKING) {
		return HFI_CAL_WEAK;
	}
	float si = w.si, co = w.co, s2 = w.s2, c2 = w.c2;
	fit_t *f = &w.fit;
	if (f->weight < n || f->a[2][2] < .0225f * f->weight || !eliminate(f, 3, 3)) {
		return HFI_CAL_OK;
	}
	float fundamental = magnitude((hfi_vec_t){si, co});
	float second = magnitude((hfi_vec_t){s2, c2});
	float b1 = 2.f * fundamental / f->weight;
	float b2 = 2.f * second / f->weight;
	float k = f->a[2][3];
	float qual = f->energy / f->weight - .5f * (b1 * b1 + b2 * b2);
	// A small stationary tilt can change sign across the measurement.
	// A dominant sixth harmonic and a large loaded slope provide
	// independent evidence for a reversal of the transverse response.
	float load = c->lq * c->current / c->flux;
	if (c->ld < .75f * c->lq && b1 > .035f && b1 > 3.f * b2 &&
			si > .25f * fundamental && k > .075f * load && qual < 7.f * b1 * b1) {
		r->a = min_f(r->a, -.07f * load);
	}
	// A stationary tilt within the noise floor can have the wrong
	// sign. Let the moving fit resolve it only if its slope is positive.
	if (r->a < -.005f || (r->a < 0.f && k <= 0.f)) {
		// Drag can raise the broadband residual while the sixth
		// harmonic remains distinct. Require stronger rejection of
		// the twelfth harmonic before accepting a noisy fit.
		float limit = b1 > 8.f * b2 ? 36.f : 7.f;
		if (si > .25f * fundamental && b1 > .02f && b1 > 2.f * b2 && qual < limit * b1 * b1) {
			r->mode = HFI_AXIS_SIX;
			r->b = min_f(.047f, max_f(.037f, b1));
		}
		return HFI_CAL_OK;
	}
	// A constant rotor lag rotates the second phasor twice as far
	// as the first. Their phase difference phi12 - 2 phi6 survives
	// that rotation. The sign of the sixth harmonic is still needed.
	float coherence = (si * si - co * co) * s2 + 2.f * si * co * c2;
	// The mixed derivative and the spatial terms come from different
	// columns. A smooth rotor can have a good tilt fit with no slot term.
	// Distinguish broadband interference from uncertainty in a coherent
	// slot harmonic. A large in-phase line must also beat its overtone.
	// A sine projection of white residuals has variance 2*qual/N.
	// Accept a six-sigma line when it dominates both the quadrature
	// and the twelfth harmonic, even if broadband noise is high.
	bool strong = b1 > 2.f * b2 && fabsf(si) > .75f * fundamental;
	bool resolved = strong && qual * 72.f < f->weight * b1 * b1;
	bool clean = fabsf(f->a[0][3]) < .05f && k > .004f &&
			(qual < .045f * .045f + .5f * b1 * b1 || resolved);
	if (clean && k < .20f && k > 1.40f * r->a && b1 <= .003f) {
		r->a = .94f * k;
	}
	bool consistent = k < .21f || (k < .32f && (r->a < .08f || r->a > .8f * k || qual < .02f * .02f));
	bool clear = clean && consistent && b1 > .003f && fabsf(si) > .65f * fundamental;
	if (clear && b2 > .007f && coherence > .55f * (si * si + co * co) * second && b2 > .65f * b1 &&
			b2 < 3.0f * b1) {
		r->a = min_f(.20f, k);
		float mag = min_f(.016f, (b1 + 1.7f * b2) / 3.89f);
		r->b = si < 0.f ? -mag : mag;
	} else if (clear && (b2 <= .80f * b1 || coherence < 0.f)) {
		// A weak or oppositely phased second harmonic invalidates the
		// two-harmonic shape, but the measured fundamental still carries
		// position. Keep its sign and use the same two coefficients.
		r->mode = HFI_AXIS_SIX;
		// Only trust a large winding slope if the stationary probes
		// also saw a substantial mixed derivative.
		r->a = min_f(k, max_f(.20f, 2.f * r->a));
		float mag = min_f(.025f, b1);
		r->b = si < 0.f ? -mag : mag;
	}
	return HFI_CAL_OK;
}

hfi_cal_result_t hfi_calibrate(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_cal_t found = {0};
	if (!d || (!d->advance && !d->execute) || !d->state || !result || !hfi_sat_valid(d->cfg, found) || !isfinite(d->bus) ||
			d->bus <= 0.f) {
		return HFI_CAL_ABORTED;
	}
	hfi_cal_result_t code = scan(d, (scan_t){0});
	if (code == HFI_CAL_OK) {
		if (magnitude(d->state->spatial) < .05f) {
			code = classify(d, &found);
		} else if (d->state->saliency <= .55f || d->cfg->ld >= .4f * d->cfg->lq) {
			// A large spatial harmonic can overstate the mean saliency.
			// Require the measured inductances to confirm it before the tilt fit.
			code = settle_sign(d, &found, false);
			// Once q flux rivals PM flux, a small-signal cross term
			// can reverse under load. Use the same balanced tilt fit
			// on a clear line after the free rotor confirms polarity.
			if (code == HFI_CAL_OK && found.a > 0.f && d->state->saliency >= .35f &&
					d->cfg->lq * d->cfg->current > d->cfg->flux) {
				code = measure_tilt(d, &found);
			}
		} else {
			code = motion_sign(d, &found);
			if (code == HFI_CAL_MOTION) {
				code = scan(d, (scan_t){0});
				if (code == HFI_CAL_OK) {
					code = settle_sign(d, &found, false);
				}
			}
			if (code == HFI_CAL_OK) {
				code = measure_tilt(d, &found);
			}
		}
	}
	bool mixed = d->cfg->ld < .75f * d->cfg->lq && found.a < .05f * d->cfg->current * d->cfg->lq / d->cfg->flux;
	// A long pulse can mean limited bus voltage. Let the measured
	// harmonic strength and fit quality decide whether it is useful.
	if (code == HFI_CAL_OK && found.mode == HFI_AXIS && d->state->saliency > 0.f &&
			(d->state->saliency < (d->state->sweep.width == 1 ? .22f : .35f) ||
			mixed) && d->cfg->dt <= .000125f) {
		code = wind(d, &found, mixed || found.a < 0.f ? .33f : HFI_SAT_D_BIAS);
	}
	hfi_sat_init(d->state, (hfi_cal_t){0});
	if (code == HFI_CAL_OK) {
		*result = found;
	}
	return code;
}
