// A free rotor is part of this measurement. There is no index pulse, encoder,
// known inertia or prescribed shaft trajectory. The only persistent results
// are the response type, the magnet sign and at most two scalar coefficients.
#include "hfi_calibration.h"
#include "utils_math.h"
#define PASSES 5

typedef struct {
	// Gram matrix with two right-hand sides. Reused for each pulse train.
	float a[5][7];
	float energy, weight, qmin, qmax;
} fit_t;

static float square(float x) {
	return x * x;
}

static float magnitude(hfi_vec_t x) {
	return sqrtf(square(x.x) + square(x.y));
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

static bool advance(hfi_fixture_t *d, hfi_drive_mode_t mode, float angle, float id, float iq) {
	return d->advance(d->context, (hfi_drive_t){mode, angle, id, iq});
}

static hfi_cal_result_t sweep(hfi_fixture_t *d, bool follow) {
	hfi_sat_t *s = d->state;
	float reference = follow ? s->angle : 0.f;
	hfi_sat_init(s, (hfi_cal_t){0});
	s->probing = true;
	s->follow_axis = follow;
	s->angle = reference;
	for (int i = 0; i < 390 && s->status == HFI_ACQUIRING; i++) {
		if (!advance(d, HFI_PROBE, 0, 0, 0)) {
			return HFI_CAL_ABORTED;
		}
	}
	return s->status == HFI_TRACKING ? HFI_CAL_OK : HFI_CAL_WEAK;
}

static hfi_cal_result_t scan(hfi_fixture_t *d) {
	return sweep(d, false);
}

// Compare saliency before and after equal, opposing q-current impulses.
// Reversing the experiment cancels a slow residual drift. Only the sign of
// displacement is used. The speed and inertia need not be supplied.
static hfi_cal_result_t motion_sign(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	float dt = d->cfg->dt;
	// Start with a short impulse. On a light rotor a long impulse can
	// rotate the saliency line past a quadrant and alias the sign.
	float dwell = .5f * fminf(.020f, 100.f * dt);
	float level = .15f * d->cfg->current;
	for (int trial = 0; trial < 4; trial++) {
		float swing = 0;
		int width = (int)ceilf(dwell / dt);
		for (int side = 0; side < 2; side++) {
			float start = s->angle;
			float sign = side ? -1.f : 1.f;
			int settle = (int)ceilf(.012f / dt);
			for (int k = 0; k < 3 * width + settle; k++) {
				int pulse = k < width ? 1 : k >= 2 * width && k < 3 * width ? -1 : 0;
				if (!advance(d, HFI_FORCE_FAST, start, 0, level * pulse * sign)) {
					return HFI_CAL_ABORTED;
				}
			}
			// Remove residual momentum before increasing impulse length.
			// In particular a low-inertia rotor can otherwise coast through
			// the next scan, aliasing displacement modulo half a turn.
			for (int k = 0; k < settle; k++) {
				if (!advance(d, HFI_DAMP, start, 0, 0)) {
					return HFI_CAL_ABORTED;
				}
			}
			hfi_cal_result_t code = sweep(d, true);
			if (code != HFI_CAL_OK) {
				return code;
			}
			float angle = utils_angle_difference_rad(s->angle, start) * sign;
			if (fabsf(angle) > 1.25f) {
				return HFI_CAL_MOTION;
			}
			if (side && fabsf(angle - 2.f * swing) > .48f) {
				return HFI_CAL_MOTION;
			}
			swing += .5f * angle;
		}
		if (fabsf(swing) > .048f) {
			result->invert = swing < 0;
			return HFI_CAL_OK;
		}
		dwell *= trial ? 1.6f : 2.f;
	}
	return HFI_CAL_MOTION;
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
		utils_norm_angle_rad(&s->angle);
	}
	s->cal.mode = HFI_ROTATING;
	float width = c->lq * c->current / (.48f * d->bus) + 6.f * c->dt;
	int period = 7 * (int)fmaxf(3.f, ceilf(width / (7.f * c->dt)));
	fit_t combined = {0};
	int terms = 5;
	int n = terms - 2;
	float settle = .58f;
	for (int group = 0; group < 6; group++) {
		float amp = .68f * c->current * level[group] * (group % 2 ? -1.f : 1.f);
		fit_t f = {0};
		float momentum = 0.f, travel = 0.f;
		hfi_vec_t u = {-sinf(s->angle), cosf(s->angle)};
		for (int k = 0; k < 6 * period; k++) {
			int slot = k / period;
			float sign = slot == 0 || slot == 5 ? 0 : slot == 1 || slot == 4 ? 1 : -1;
			if (!advance(d, HFI_PROBE_FAST, 0, 0, amp * sign)) {
				return HFI_CAL_ABORTED;
			}
			hfi_carrier_t *t = &s->carrier;
			if (s->status != HFI_TRACKING) {
				return HFI_CAL_WEAK;
			}
			float effort = (u.x * s->current.x + u.y * s->current.y) / c->current;
			travel += (momentum + .5f * effort / period) / period;
			momentum += effort / period;
			if (!t->fresh || (k % period < settle * period)) {
				continue;
			}
			if (magnitude(t->rho) > .06f && fabsf(t->operating.y - amp * sign / c->current) < .175f) {
				float q = t->operating.y;
				float angle = .5f * utils_fast_atan2(t->rho.y, t->rho.x);
				float x[] = {1.f, k / (3.f * period) - 1.f, q, q * q * q / (1.f + 2.f * q * q), travel};
				float weight = 1.f / (1.f + square(t->operating.x / .06f));
				observe(&f, x, terms, (hfi_vec_t){angle, 0}, weight);
				combined.qmin = fminf(q, combined.qmin);
				combined.qmax = fmaxf(q, combined.qmax);
			}
		}
		if (!eliminate(&f, terms, 2)) {
			return HFI_CAL_FIT;
		}
		for (int i = 0; i < n; i++) {
			for (int j = 0; j < n + 2; j++) {
				combined.a[i][j] += f.a[i + 2][j + 2];
			}
		}
		combined.energy += f.energy;
		combined.weight += f.weight;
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

static float smooth(float t) {
	t = fminf(fmaxf(t, 0), 1);
	return t * t * (3.f - 2.f * t);
}

// Slowly move the stator field, taper its amplitude, then acquire a fresh
// signature with the shaft free. There is no assumption that the rotor
// followed the commanded step exactly.
static hfi_cal_result_t reposition(hfi_fixture_t *d, float from, float to, bool slow) {
	const hfi_settings_t *c = d->cfg;
	float amp = fminf(.18f * c->current, .31f * c->flux / fmaxf(fabsf(c->lq - c->ld), 1e-8f));
	float rise = slow ? .52f : .25f;
	float end = rise + (slow ? .75f : .42f);
	float stop = .10f;
	float relax = .004f;
	for (int k = 0; k * c->dt < end + stop + relax; k++) {
		float t = k * c->dt;
		float angle = from + (to - from) * smooth(t / rise);
		float id = amp * smooth(t / .045f) * smooth((end - t) / .1f);
		hfi_drive_mode_t mode = t < end ? HFI_ALIGN : t < end + stop ? HFI_DAMP : HFI_FORCE;
		if (!advance(d, mode, angle, t < end ? id : 0.f, 0)) {
			return HFI_CAL_ABORTED;
		}
	}
	return scan(d);
}

static hfi_cal_result_t settle_sign(hfi_fixture_t *d, hfi_cal_t *cal) {
	hfi_sat_t *s = d->state;
	float origin = s->angle;
	float cross = s->cross;
	float angle = origin;
	float direction = 0;
	bool moved = false;
	for (int i = 0; i < 2; i++) {
		float target = origin + (i == 0 ? .68f : -.68f);
		hfi_cal_result_t code = reposition(d, angle, target, true);
		if (code != HFI_CAL_OK) {
			return code;
		}
		float vote = cosf(s->angle - target);
		if (i && (fabsf(vote) < .5f || vote * direction < 0)) {
			// A lightly damped rotor can swing well past the second
			// target after the field is released. Make one shorter move
			// from the newly measured pole. Do not use the sign of the
			// first vote to choose the start or direction of the move.
			angle = s->angle;
			target = angle + .4f;
			code = reposition(d, angle, target, true);
			if (code != HFI_CAL_OK) {
				return code;
			}
			vote = cosf(s->angle - target);
		}
		if (fabsf(vote) < .5f || vote * direction < 0) {
			return HFI_CAL_MOTION;
		}
		// The two targets are only 39 degrees from the initial estimate.
		// An immobile rotor would pass both 60-degree polarity gates.
		moved |= fabsf(utils_angle_difference_rad(s->angle, origin)) > .14f;
		cross += s->cross;
		direction = vote;
		angle = target;
	}
	if (!moved) {
		return HFI_CAL_MOTION;
	}
	cal->invert = direction < 0;
	cal->a = (cal->invert ? -cross : cross) / 3.f;
	return HFI_CAL_OK;
}

static hfi_cal_result_t measure_center(hfi_fixture_t *d, float *a, float *b) {
	hfi_sat_t *s = d->state;
	s->cal.mode = HFI_CURVATURE;
	s->stage = 0;
	s->pending.volts = 0.f;
	s->carrier = (hfi_carrier_t){0};
	fit_t f = {0};
	static const float level[] = {0, .49f, -.49f, -.49f, .49f, 0, .31f, -.31f, -.31f, .31f, 0};
	for (int j = 0; j < (22); j++) {
		s->carrier.bias = level[j % 11] * (j / 11 % 2 ? -1.f : 1.f);
		for (int k = 0; k < 7; k++) {
			if (!advance(d, HFI_PROBE, 0, 0, 0)) {
				return HFI_CAL_ABORTED;
			}
			if (s->status != HFI_TRACKING) {
				return HFI_CAL_WEAK;
			}
			if (s->carrier.fresh && j != 0) {
				float q = s->carrier.operating.y;
				float x[] = {1.f, q, q * q};
				observe(&f, x, 3, s->carrier.rho, 1.f);
			}
		}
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

static hfi_cal_result_t response(hfi_fixture_t *d, relaxation_t *r) {
	hfi_sat_t *s = d->state;
	s->cal.mode = HFI_ECHO;
	s->pending.volts = s->speed = 0;
	s->stage = 0;
	s->carrier = (hfi_carrier_t){0};
	hfi_carrier_t *t = &s->carrier;
	for (int i = 0; i <= 160; i++) {
		if (!advance(d, HFI_PROBE, 0, 0, 0)) {
			return HFI_CAL_ABORTED;
		}
		if (s->status != HFI_TRACKING) {
			return HFI_CAL_WEAK;
		}
		if (t->fresh && i > 32) {
			r->axial -= s->axial;
			r->lag -= s->lag;
			r->forward += t->rho.x;
			r->n++;
		}
	}
	return HFI_CAL_OK;
}

// Both spatial columns are referenced to the measured direction of
// saturation. The command is used only as a polarity vote.
static hfi_cal_result_t classify(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_sat_t *s = d->state;
	float start = s->angle;
	float last = start;
	float aligned = 0, forward = 0, backward = 0, overlap = 0, power = 0;
	float cross = 0, a_sum = 0, b_sum = 0;
	int fits = 0;
	relaxation_t h = {0};
	for (int i = 0; i < PASSES; i++) {
		float target = start + .24f * (i + 1);
		hfi_cal_result_t code = reposition(d, last, target, i == 0);
		if (code != HFI_CAL_OK) {
			return code;
		}
		last = target;
		float angle = s->pole;
		float x = s->spatial.x, y = s->spatial.y;
		forward += x * cosf(2.f * angle) + y * sinf(2.f * angle);
		backward += x * cosf(4.f * angle) - y * sinf(4.f * angle);
		overlap += cosf(6.f * angle);
		power += x * x + y * y;
		float vote = cosf(angle - target);
		aligned += vote;
		cross += s->cross;
		if (vote < 0) {
			s->angle += (float)M_PI;
			utils_norm_angle_rad(&s->angle);
		}
		code = response(d, &h);
		if (code != HFI_CAL_OK) {
			return code;
		}
		float a, b;
		if (h.n && h.forward > .012f * h.n && forward > .01f * (i + 1) && forward > .22f * fabsf(cross)) {
			continue;
		}
		if (!HFI_SAT_EXTENDED) {
			return HFI_CAL_UNSUPPORTED;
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
	if (fabsf(aligned) < .55f * PASSES) {
		return HFI_CAL_AMBIGUOUS;
	}
	result->invert = aligned < 0;
	float chi = (result->invert ? -cross : cross) / PASSES;
	// The backward slot term and forward saliency can nearly cancel at a
	// sampled position. A strong directional lag is independent evidence
	// against choosing a quasi-static slot tracker from that one ratio.
	bool delayed = h.n && h.axial > .004f * h.n && h.lag > .12f * h.n;
	if (delayed && forward > .24f * peak && h.forward > .006f * h.n && chi > 0.f) {
		result->a = chi;
		result->b = h.lag / h.n;
		result->mode = HFI_ECHO;
		return HFI_CAL_OK;
	}
	if (delayed) {
		return HFI_CAL_AMBIGUOUS;
	}
	if (peak >= .010f * PASSES && forward > .78f * peak && h.n && h.forward > .006f * h.n &&
			(forward > fabsf(chi) * PASSES * .155f)) {
		result->a = chi;
		return HFI_CAL_OK;
	}
	if (fits < 3) {
		return HFI_CAL_FIT;
	}
	if (peak < .017f * PASSES) {
		if (chi < .02f) {
			return HFI_CAL_WEAK;
		}
		result->a = (2.f * a_sum + b_sum) / (3.f * fits);
		if (hfi_sat_long_deadtime(d->cfg)) {
			// The two terms in the q-slope residual are a*q^2 and
			// 3*chi*q*angle. Limit this extrapolation to one radian
			// at full current when blanking can inflate the fit.
			result->a = fminf(result->a, 3.f * chi);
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

// With a free shaft a synchronous rotating field provides a periodic
// excitation. Harmonic *magnitudes* are invariant to a constant slip
// angle. Modulate q faster than the rotor can follow, off the spatial
// harmonics. Fit the coupling using actual current, including phase lag.
static hfi_cal_result_t wind(hfi_fixture_t *d, hfi_cal_t *r) {
	hfi_sat_t *s = d->state;
	const hfi_settings_t *c = d->cfg;
	float a = s->angle + (r->invert ? (float)M_PI : 0.f);
	float speed = 100.f;
	float bias = HFI_SAT_D_BIAS;
	float test = .55f;

	float omega = 27.f;
	float time0 = .48f;
	int n = (int)roundf(4.f * (float)M_PI / (speed * c->dt));
	speed = 4.f * (float)M_PI / (n * c->dt);
	hfi_sat_init(s, (hfi_cal_t){0});
	s->status = HFI_TRACKING;
	s->wind = true;
	if (hfi_sat_long_deadtime(c)) {
		// Measure the slope with a probe above the blanking error.
		// Cap the requested half-step at 23.5% of the current limit.
		// This boost ends with the measurement.
		float step = 2.f * fminf(c->ld, c->lq) * c->current / c->dt;
		s->wind_voltage = fminf(.235f * step, 8.f * d->bus * c->deadtime / c->dt);
	}
	s->saliency = .15f;
	float si = 0, co = 0, s2 = 0, c2 = 0;
	fit_t f = {0};
	for (int i = -(int)ceilf(time0 / c->dt); i < 3 * n + (int)ceilf(time0 / c->dt); i++) {
		float t = i * c->dt;
		float z = t + time0;
		float u = (i - 3 * n) * c->dt;
		float scale = smooth((z - .06f) / (.57f * time0)) * smooth(1.f - (u - .06f) / (.57f * time0));
		float id = bias * smooth(z / .04f) * smooth((time0 - u) / .04f);
		float iq = t > 0 ? smooth(t / .06f) * smooth(1.f - u / .06f) * test * sinf(omega * speed * t) : 0;
		s->angle = a;
		s->speed = speed * scale;
		if (!advance(d, HFI_WIND, a, id * c->current, iq * c->current)) {
			return HFI_CAL_ABORTED;
		}
		if (s->status != HFI_TRACKING) {
			return HFI_CAL_WEAK;
		}
		if (s->carrier.fresh && i >= n && i < 3 * n) {
			hfi_carrier_t *h = &s->carrier;
			float y = h->rho.y;
			float p = 6.f * (a - (hfi_sat_low_side(c) ? 1.5f : 3.f) * speed * c->dt);
			float x[] = {1.f, iq, h->operating.y};
			observe(&f, x, 3, (hfi_vec_t){y, 0}, 1.f);
			si -= y * sinf(p);
			co += y * cosf(p);
			s2 -= y * sinf(p * 2.f);
			c2 += y * cosf(p * 2.f);
		}
		a += c->dt * speed * scale;
		utils_norm_angle_rad(&a);
	}
	if (f.weight < n || f.a[2][2] < .0225f * f.weight || !eliminate(&f, 3, 3)) {
		return HFI_CAL_OK;
	}
	float fundamental = magnitude((hfi_vec_t){si, co});
	float second = magnitude((hfi_vec_t){s2, c2});
	float b1 = 2.f * fundamental / f.weight;
	float b2 = 2.f * second / f.weight;
	float k = f.a[2][3];
	float qual = f.energy / f.weight - .5f * (b1 * b1 + b2 * b2);
	// A constant rotor lag rotates the second phasor twice as far
	// as the first. Their phase difference phi12 - 2 phi6 survives
	// that rotation. The sign of the sixth harmonic is still needed.
	float coherence = (si * si - co * co) * s2 + 2.f * si * co * c2;
	bool clear = fabsf(f.a[0][3]) < .050f && qual < .045f * .045f && k > .004f && k < .20f && b1 > .003f &&
			fabsf(si) > .65f * fundamental;
	if (clear && b2 > .007f && coherence > .55f * (si * si + co * co) * second && b2 > .65f * b1 &&
			b2 < 3.0f * b1) {
		r->a = k;
		r->b = copysignf(fminf(.016f, (b1 + 1.7f * b2) / 3.89f), si);
	} else if (clear && (b2 <= .80f * b1 || coherence < 0.f)) {
		// A weak or oppositely phased second harmonic invalidates the
		// two-harmonic shape, but the measured fundamental still carries
		// position. Keep its sign and use the same two coefficients.
		r->mode = HFI_AXIS_SIX;
		r->a = k;
		r->b = copysignf(fminf(.025f, b1), si);
	}
	return HFI_CAL_OK;
}

hfi_cal_result_t hfi_calibrate(hfi_fixture_t *d, hfi_cal_t *result) {
	hfi_cal_t found = {0};
	if (!d || !d->advance || !d->state || !result || !hfi_sat_valid(d->cfg, found) || !isfinite(d->bus) ||
			d->bus <= 0.f) {
		return HFI_CAL_ABORTED;
	}
	hfi_cal_result_t code = scan(d);
	if (code == HFI_CAL_OK) {
		if (magnitude(d->state->spatial) < .05f) {
			code = classify(d, &found);
		} else if (d->state->saliency <= .55f) {
			code = settle_sign(d, &found);
		} else if (HFI_SAT_EXTENDED) {
			code = motion_sign(d, &found);
			if (code == HFI_CAL_OK) {
				code = measure_tilt(d, &found);
			}
		} else {
			code = HFI_CAL_UNSUPPORTED;
		}
	}
	if (code == HFI_CAL_OK && found.mode == HFI_AXIS && d->state->saliency > 0.f && d->state->saliency < .20f &&
			d->cfg->dt <= .000125f && d->state->sweep.width <= 2) {
		code = wind(d, &found);
	}
	hfi_sat_init(d->state, (hfi_cal_t){0});
	if (code == HFI_CAL_OK) {
		*result = found;
	}
	return code;
}
