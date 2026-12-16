// SPDX-License-Identifier: GPL-3.0-or-later
// Standstill resistance, inverter voltage loss and q-axis saturation.
#include "foc_flux_calibration.h"
#include "utils_math.h"
#include <math.h>

enum { ALIGN, LOW_CURRENT, RELEASE, SETTLE, AXES, SWING };

bool foc_flux_begin(foc_flux_test_t *t, float dt, float current, float voltage,
		float ld, float lq, float pm, float resistance) {
	if (!(dt > 0.f && dt <= .00025f && current > 0.f && voltage > 0.f &&
			ld > 0.f && lq > 0.f && pm > 0.f && resistance > 0.f)) {
		return false;
	}
	*t = (foc_flux_test_t){.dt = dt, .current = current, .voltage = voltage,
			.ld = ld, .lq = lq, .pm = pm, .initial_r = resistance, .cosine = 1.f, .sign = 1};
	// Beyond I*(Lq-Ld) = PM flux the alignment can be unstable.
	t->high = fminf(.48f * current, .5f * voltage / resistance);
	if (lq > ld) {
		t->high = fminf(t->high, .39f * pm / (lq - ld));
	}
	t->kp = .15f * ld / dt;
	t->ki = .15f * resistance;
	t->ms = (int)(.001f / dt + .5f);
	float tau = 1000.f * lq / resistance;
	t->ramp = t->ms * (395 + (int)fminf(350.f, tau));
	// Allow a high-inertia rotor to settle before averaging the DC levels.
	t->hold = t->ms * (610 + (int)fmaxf(340.f, fminf(2200.f, 14.f * tau)));
	return t->high > .02f * current;
}

static bool small_response(const foc_flux_test_t *t) {
	return t->lq * t->current < .65f * t->pm && t->lq < 2.f * t->ld;
}

// Align on phase A so the signs of B and C are well defined. The transverse
// circuit acts as an electrical damper while the rotor settles.
static foc_flux_result align(foc_flux_test_t *t, float bus, float ia, float ib, float va,
		float *alpha, float *beta) {
	int ms = t->ms;
	int duration = t->stage == ALIGN ? t->hold : (t->stage == RELEASE ? 60 : 168) * ms;
	int n = ++t->tick;
	if (t->stage == ALIGN) {
		float u = fminf(1.f, (float)n / t->ramp);
		t->level = u * u * t->high;
	} else {
		float goal = t->stage == RELEASE ? 0.f : .38f * t->high;
		float step = goal - t->level;
		utils_truncate_number_abs(&step, t->high / ((t->stage == RELEASE ? 30 : 56) * ms));
		t->level += step;
	}

	float error = t->level - ia;
	t->integrator += t->ki * error;
	utils_truncate_number_abs(&t->integrator, t->voltage);
	*alpha = t->integrator + t->kp * error;
	float damping = ib;
	utils_truncate_number_abs(&damping, .5f * t->high);
	*beta = -t->kp * (ib - .92f * damping);
	utils_saturate_vector_2d(alpha, beta, t->voltage);

	int samples = 32 * ms;
	if (n > duration - samples) {
		t->sum_i += ia;
		t->sum_v += .5f * (t->last_v + va);
	}
	t->last_v = va;
	if (n < duration) {
		return FLUX_MEASURING;
	}

	float i = t->sum_i / samples;
	float v = t->sum_v / samples;
	if (t->stage == ALIGN) {
		// The last 32 ms of alignment already provide a steady
		// high-current reading. Use the second plateau to fit the slope.
		t->high_i = i;
		t->high_v = v;
	} else if (t->stage == LOW_CURRENT) {
		// The firmware applies foc_dt_us in modulation units. For a
		// positive alpha current, the sign vector contributes 4/3 and
		// conversion to volts adds 2/3. Fit the effective compensation
		// (including switch drops) from V = R*I + (8/9)*Vbus*f_zv*dead.
		if (!(t->high_i - i > .45f * t->high && i > .20f * t->high)) {
			return FLUX_INCONCLUSIVE;
		}
		float r = (t->high_v - v) / (t->high_i - i);
		float dead = (v - r * i) * .5625e6f * t->dt / bus;
		if (!(r > .25f * t->initial_r && r < 1.25f * t->initial_r && dead > 0.f && dead < 2.f)) {
			return FLUX_INCONCLUSIVE;
		}
		t->resistance = r;
		t->dead_us = dead;
	} else if (t->stage == RELEASE) {
		if (small_response(t)) {
			// A short electrical time constant leaves few usable
			// current samples. Keep more headroom on the optional swing.
			if (t->lq * t->current < .20f * t->pm || t->resistance * t->dt > .115f * t->lq) {
				return FLUX_COMPLETE;
			}
			// Limit the time at torque on a lightly loaded rotor. If the
			// bus cannot supply the nominal five-sample ramp, reduce
			// the current to keep its ideal rise within ten samples.
			t->current = fminf(.90f * t->current, 10.f * t->voltage * t->dt / t->lq);
		}
		// With a small electrical load, rotor acceleration can bias
		// the secant long before the electrical transient has decayed.
		// Shorten the ramp while retaining separation of the two knots.
		float ramp_samples = small_response(t) ? 5.f : 12.f;
		float drive = t->current * fmaxf(2.2f * t->resistance, t->lq / (ramp_samples * t->dt));
		t->probe = fminf(t->voltage, fmaxf(drive, 1.4e-6f * bus * t->dead_us / t->dt));
	}
	t->sum_i = t->sum_v = 0.f;
	t->tick = 0;
	t->stage++;
	return FLUX_MEASURING;
}

// Cogging can hold the rotor away from phase A. Measure the small-signal
// tensor using two opposite pulse pairs on each axis. Only the line matters.
static void axes(foc_flux_test_t *t, float ia, float ib, float *alpha, float *beta) {
	int n = t->tick++;
	float v = fminf(t->voltage, .25f * t->current * t->ld / t->dt);
	if (n == 16) {
		float min = .32f * v * t->dt / t->ld;
		if (t->ld < .96f * t->lq && t->gd * t->gd + t->gq * t->gq > min * min) {
			float angle = .5f * utils_fast_atan2(t->gq, t->gd);
			utils_fast_sincos_better(angle, &t->sine, &t->cosine);
		}
		t->tick = 0;
		t->stage = SWING;
		return;
	}

	bool x = n >= 8;
	float sign = (n & 4) ? -1.f : 1.f;
	if (!(n & 3)) {
		t->ia = ia;
		t->ib = ib;
	} else if ((n & 3) != 3) {
		float a = sign * (ia - t->ia);
		float b = sign * (ib - t->ib);
		t->gd += x ? a : b;
		t->gq += x ? b : -a;
	}
	if (!(n & 2)) {
		float u = (n & 1 ? -v : v) * sign;
		if (x) {
			*alpha = u;
		} else {
			*beta = -u;
		}
	}
}

// Each triangle crosses the two current levels twice. Interpolate between
// samples and use the closing flux at zero current to remove voltage bias.
static foc_flux_result swing(foc_flux_test_t *t, float ia, float ib, float va, float vb,
		float *alpha, float *beta) {
	float q = t->cosine * ib - t->sine * ia;
	float vq = t->cosine * vb - t->sine * va;
	float voltage = .5f * (t->last_v + vq) * t->sign;
	t->last_v = vq;
	int n = t->tick++;
	if (!n) {
		t->initial = q;
	}
	float i = (q - t->initial) * t->sign;
	float di = i - t->prev;
	float peak = .84f * t->current;
	if (n) {
		float step = t->dt * (voltage - .5f * t->resistance * (i + t->prev));
		// A single sample interval can contain both falling crossings.
		for (;;) {
			int k = t->edge;
			int j = k == 1 || k == 2;
			float threshold = k == 4 ? 0.f : (j ? .70f : .30f) * t->current;
			if (k < 2 ? i <= threshold : i > threshold) {
				break;
			}
			float h = (threshold - t->prev) / di;
			if (!(h >= 0.f && h <= 1.f)) {
				return FLUX_INCONCLUSIVE;
			}
			float flux = t->flux + h * step;
			float time = (float)(n - 1) + h;
			if (k == 4) {
				for (int m = 0; m < 2; m++) {
					float level = t->current * (m ? .70f : .30f);
					t->secant[m] += .25f * (t->sum[m] - t->time[m] * (flux / time)) / level;
				}
				if (t->sign < 0) {
					// The voltage loss has the same sign in the local
					// frame of both triangles. Shaft motion changes sign.
					float change = .5f * (t->closure - flux / time);
					t->motion = change * (.5f * (t->duration + time)) / t->current;
					return FLUX_COMPLETE;
				}
				t->closure = flux / time;
				t->duration = time;
				t->sign = -1;
				t->tick = 0;
				t->stage = SETTLE;
				return FLUX_MEASURING;
			}
			t->sum[j] += flux;
			t->time[j] += time;
			t->edge++;
		}
		t->flux += step;
		t->prev = i;
	}
	// Account for the half-cycle of voltage still in flight. Limit
	// a voltage-limited ramp to 4.2 ms at 40 kHz and reserve time
	// for the return to zero before declaring a failed crossing.
	float lead = small_response(t) ? .65f : .96f;
	if (!t->turn && (i + fmaxf(0.f, lead * di) > peak || n >= 84)) {
		t->turn = n;
	}
	if (n > 192 || (t->turn && i < 0.f) || (t->turn && t->edge < 2 && di < 0.f)) {
		return FLUX_INCONCLUSIVE;
	}
	float v = t->turn ? -t->probe : t->probe;
	if (!t->turn && i > .4f * t->current && di > .045f * t->current) {
		// The incremental Lq can collapse near the knee. Limit the next
		// step using the most recent measured current slope.
		float slope = fminf(t->lq / t->dt, (voltage - t->resistance * i) / di);
		v = fminf(v, i * t->resistance + fmaxf(.32f * v, (peak - i) * slope / 3.f));
	}
	*alpha = -t->sign * v * t->sine;
	*beta = t->sign * v * t->cosine;
	return FLUX_MEASURING;
}

foc_flux_result foc_flux_step(foc_flux_test_t *t, float bus, float ia, float ib,
		float va, float vb, float *alpha, float *beta) {
	*alpha = *beta = 0.f;
	if (t->stage <= RELEASE) {
		return align(t, bus, ia, ib, va, alpha, beta);
	}
	if (t->stage == SETTLE) {
		// Brake the current remaining from the first torque pulse
		// before starting the opposite pulse.
		float k = t->sign > 0 ? t->kp : 1.75f * t->kp;
		*alpha = -k * ia;
		*beta = -k * ib;
		utils_saturate_vector_2d(alpha, beta, t->voltage);
		if (++t->tick >= 24) {
			t->tick = t->edge = t->turn = 0;
			t->prev = t->flux = 0.f;
			t->sum[0] = t->sum[1] = t->time[0] = t->time[1] = 0.f;
			t->stage = t->sign > 0 ? AXES : SWING;
		}
	} else if (t->stage == AXES) {
		axes(t, ia, ib, alpha, beta);
	} else {
		return swing(t, ia, ib, va, vb, alpha, beta);
	}
	return FLUX_MEASURING;
}

bool foc_flux_fit(const foc_flux_test_t *t, float *percent, float *drop) {
	// When armature flux is small, the high-current knee is poorly
	// observable. Estimate the low-current secant from the motor
	// wizard's 10 kHz pulse. Decay between its voltage centroid and
	// ADC sample adds an apparent inductance proportional to R. The
	// intercept and effective delay are fitted across switched plants.
	if (t->stage == RELEASE) {
		float lq = 1.08f * t->lq - 60e-6f * t->resistance;
		*percent = (float)(int)fmaxf(80.f, 100.f * lq / t->lq + .5f);
		*drop = .106f;
		return true;
	}
	float a = t->secant[0], b = t->secant[1];
	if (!(a > .35f * t->lq && a < 2.f * t->lq && b > .5f * a && b < 1.18f * a)) {
		return false;
	}
	// The leakage path remains linear when the iron saturates. Fit a
	// hyperbolic law to the remaining flux. The two samples are secants
	// at 30 and 70% of the test current.
	// Linear endpoint subtraction leaves the curvature from rotor
	// acceleration. At fractional time u on a triangular current ramp
	// the residual scales as u - 4 u^3 / 3. Dividing by the current
	// fraction at each crossing gives roughly .56 and .45. Allow for
	// drag between pulses. Below the finite pulse bias, cogging and
	// pre-existing motion make this difference uninformative.
	float motion = fminf(t->motion, .25f * t->lq);
	a += fmaxf(.02f * a, .625f * motion);
	b += fmaxf(.02f * b, .50f * motion);
	float leak = .5f * fminf(t->ld, a);
	float ratio = (a - leak) / (b - leak);
	float x = SQ(ratio);
	utils_truncate_number(&x, 1.f, 4.f);
	float k = (x - 1.f) / (.49f - .09f * x);
	float lq = x > 1.f ? leak + (a - leak) * sqrtf(1.f + .09f * k) : .5f * (a + b);
	*percent = (float)(int)(100.f * lq / t->lq + .5f);
	float t0 = 1.f / sqrtf(1.f + k * SQ(t->pm / (lq * t->current)));
	*drop = fmaxf(.006f, (1.f - leak / lq) * (1.f - t0));
	// A strongly salient rotor can initially show increasing q inductance.
	// When both measurements lie on that shoulder, extrapolating zero
	// saturation would leave no roll-off above the measured range.
	if (small_response(t)) {
		*drop = .5f * (*drop + .106f);
	} else if (t->lq > 4.f * t->ld && t->lq * t->current < 2.f * t->pm) {
		*drop = fmaxf(*drop, .10f);
	}
	return *percent >= 35.f && *percent <= 255.f && *drop >= 0.f && *drop <= .95f;
}
