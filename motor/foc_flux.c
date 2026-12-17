// SPDX-License-Identifier: GPL-3.0-or-later
// Flux observer for a salient machine with magnetic saturation.
#include "foc_math.h"
#include <math.h>

#if defined(__GNUC__) && !defined(__clang__)
#define FOC_FLUX_COLD __attribute__((cold, optimize("Os")))
#else
#define FOC_FLUX_COLD __attribute__((cold))
#endif

static inline __attribute__((always_inline)) float min_f(float a, float b) {
	return a < b ? a : b;
}

static inline __attribute__((always_inline)) float max_f(float a, float b) {
	return a > b ? a : b;
}

static inline __attribute__((always_inline)) float clip_f(float x, float lo, float hi) {
	if (x < lo) {
		x = lo;
	}
	if (x > hi) {
		x = hi;
	}
	return x;
}

// Each coefficient is valid on its own, so the interrupt may see a mix
// of two models for one sample.
FOC_FLUX_COLD static void publish(foc_flux_state_t *live, const foc_flux_state_t *model) {
	live->ld = model->ld;
	live->lq = model->lq;
	live->leak = model->leak;
	live->knee = model->knee;
	live->cross = model->cross;
	live->coupling = model->coupling;
	live->gain = model->gain;
}

FOC_FLUX_COLD void foc_flux_configure(motor_all_state_t *motor) {
	const mc_configuration *c = motor->m_conf;
	// The interrupt may be running this observer. Build the model aside
	// and leave the state, so that a write does not disturb a turning motor.
	foc_flux_state_t model = {0}, *f = &model;
	float pm = c->foc_motor_flux_linkage;
	if (c->foc_observer_type != FOC_OBSERVER_SATURATED_FLUX || !(pm > 1e-6f) ||
			!(motor->p_lq > 0.f && motor->p_ld > 0.f && c->foc_motor_r > 0.f)) {
		// A later use starts from the angle of the observer before it.
		motor->m_flux.tracking = false;
		publish(&motor->m_flux, f);
		return;
	}
#ifdef HFI_SAT_FOC
	if (c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT) {
		motor->m_using_encoder = false;
	}
#endif
	if (c->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
		motor->m_using_encoder = false;
	}

	// The stock inductance measurement includes a 0.9 factor. A measured
	// low-current secant overrides this estimate. Both ratios are independent
	// of the controller current limits.
	float correction = c->foc_flux_lq ? .01f * c->foc_flux_lq : 1.f / .9f;
	f->lq = motor->p_lq * correction;
	// Apply a downward correction to both axes. An overestimate
	// of the pulse inductance can otherwise reverse the apparent
	// saliency of a nearly round rotor at zero current.
	f->ld = motor->p_ld * min_f(correction, 1.f);
	f->gain = clip_f(1750.f * pm * sqrtf(max_f(0.f, .001f * c->foc_observer_gain)), 300.f, 4000.f);
	if (c->foc_sat_comp > 0.f && (c->foc_sat_comp_mode == SAT_COMP_FACTOR ||
			c->foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR)) {
		// Fractional fall in secant Lq when Lq(0)*Iq equals magnet flux.
		float drop = clip_f(c->foc_sat_comp, 0.f, .95f);
		float one_m_drop = 1.f - drop;
		float strength = 1.f / (one_m_drop * one_m_drop) - 1.f;
		float scale = f->lq / pm;
		// Estimate leakage from the d-axis path. Only the remaining
		// iron-dependent inductance rolls off. Solve for the knee
		// that gives the requested drop of the full secant at PM/Lq.
		f->leak = min_f(.5f * motor->p_ld, f->lq * min_f(.5f, .875f * one_m_drop));
		float part = f->leak / f->lq;
		float ratio = (1.f - part) / (1.f - part - drop);
		f->knee = (ratio * ratio - 1.f) * (scale * scale);
		// On some IPMs the measured secant rises well above the pulse
		// inductance. The field maps show Ld rising with Iq on that
		// shoulder. Use a bounded fit to the measured ratio. Both axes
		// below share these coefficients to preserve reciprocity.
		float shoulder = clip_f(correction - 1.20f, 0.f, .40f);
		float g = min_f(1.1f, motor->p_ld / f->lq);
		float mixed = g * g + 3.5f * shoulder * g * (1.f - g);
		f->cross = .22f * scale * mixed * (.35f + min_f(.65f, 2.f * strength));
		f->coupling = max_f(-1.f, .23f - 4.f * shoulder) * motor->p_ld;
	}
	publish(&motor->m_flux, f);
}

FOC_FLUX_COLD void foc_flux_stop(motor_all_state_t *motor) {
	foc_flux_state_t *f = &motor->m_flux;
	observer_state *obs = &motor->m_observer_state;
	// Current disappears on release. Remove its flux before integrating the
	// open-circuit voltage and averaging the first two coasting estimates.
	float s, c;
	utils_fast_sincos_call(f->angle, &s, &c);
	motor->m_x1_prev = obs->x1 = c * obs->lambda_est;
	motor->m_x2_prev = obs->x2 = s * obs->lambda_est;
	f->tracking = false;
}

void foc_flux_update(motor_all_state_t *motor, observer_state *obs, float *phase,
		float i_alpha, float i_beta, float dt) {
	const mc_configuration *conf = motor->m_conf;
	const motor_state_t *st = &motor->m_motor_state;
	foc_flux_state_t *f = &motor->m_flux;
	float pm = conf->foc_motor_flux_linkage;
	float inv_pm = motor->p_flux_linkage_inv;
	float ld = f->ld;
	float r = conf->foc_temp_comp ? motor->m_res_temp_comp : conf->foc_motor_r;
	if (UTILS_UNLIKELY(!f->tracking)) {
		f->angle = *phase;
		// The PLL can still have the old sign after an HFI reversal.
		f->speed = motor->m_speed_est_fast;
		f->z_alpha = f->z_beta = f->r_bias = 0.f;
		obs->lambda_est = pm;
	}

	float spd = f->speed;
	float omega = fabsf(spd);
	float angle = f->angle + dt * spd;
	utils_norm_angle_rad(&angle);
	float s, c;
	utils_fast_sincos_better(angle, &s, &c);
	float id = c * i_alpha + s * i_beta;
	float iq = c * i_beta - s * i_alpha;
	float iq_spd = iq * spd;

	// Batch 1 simultaneous inversion:
	//   d_dead = max(1e-12, v_bus * dead * dt)
	//   s_sat  = sqrt(1 + knee * iq^2)         (skip sqrt when knee == 0)
	//   s1     = 1 + s_sat                     (t / (1 + t) = 1 / s1)
	//   d_w    = omega + 10 (when regenerating) or 1
	// One VDIV produces 1/d_dead, t = 1/s_sat, t/(1+t) = 1/s1, and 1/d_w.
	float dead = conf->foc_dt_us * (1e-6f * conf->foc_f_zv);
	float vbus_dt = st->v_bus * dt;
	float d_dead = max_f(1e-12f, vbus_dt * dead);
	float knee = f->knee;
	float s_sat = knee > 0.f ? sqrtf(1.f + knee * (iq * iq)) : 1.f;
	float s1 = 1.f + s_sat;
	float s_s1 = s_sat * s1;
	float d_w = iq_spd < 0.f ? (omega + 10.f) : 1.f;
	float dd_dw = d_dead * d_w;
	float inv_p1 = 1.f / (dd_dw * s_s1);
	float inv_ss1 = inv_p1 * dd_dw;
	float inv = ld * (inv_p1 * (s_s1 * d_w));
	float t = inv_ss1 * s1;
	float t_over_1pt = inv_ss1 * s_sat;

	// Integrate the applied voltage, including the timer preload delay.
	// Using the filtered voltage here introduces a speed-dependent phase error.
	float ia_inv = i_alpha * inv;
	float ib_inv = i_beta * inv;
	float half_ia = -.5f * ia_inv;
	float sq3_ib = (float)SQRT3_BY_2 * ib_inv;
	float a = clip_f(ia_inv, -1.f, 1.f);
	float b = clip_f(half_ia + sq3_ib, -1.f, 1.f);
	float d = clip_f(half_ia - sq3_ib, -1.f, 1.f);
	float volt = (2.f / 3.f) * vbus_dt;
	float r_dt = r * dt;
	float resist = r_dt * (1.f + f->r_bias);
	float da = volt * (st->mod_alpha_raw - dead * ((1.f / 3.f) * (2.f * a - b - d))) - resist * i_alpha;
	float db = volt * (st->mod_beta_raw - dead * ((float)ONE_BY_SQRT3 * (b - d))) - resist * i_beta;
	float x = obs->x1, y = obs->x2;
	// With one update per PWM period the pulse straddles the sample.
	// With two updates the previous pulse starts at this sample.
#ifdef HW_HAS_PHASE_SHUNTS
	if (conf->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0_V7)
#endif
	{
		da *= .5f;
		db *= .5f;
		x += da;
		y += db;
		if (conf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL) {
			x += .5f * volt * (f->first_alpha - st->mod_alpha_raw);
			y += .5f * volt * (f->first_beta - st->mod_beta_raw);
		}
	}

	// Differentiate one co-energy surface with respect to Id and Iq.
	// W = lambda*Id + Ld*(1-k*(1-t))*Id^2/2 + leak*Iq^2/2
	//     + ((1-C*Id)*Lq - leak)*Iq^2*t/(1+t).
	// Share part of the q-axis saturation with the d axis. This also
	// contributes to q flux and both off-diagonal inductance terms.
	float t2 = t * t;
	float lq = f->lq * t;
	float ldq = -f->cross * lq * iq;
	float iron = lq * (1.f - f->cross * id) - f->leak * t;
	float coupling = f->coupling;
	ld -= coupling * (1.f - t);
	float slope_q = knee * t2 * t;
	float shared = .5f * coupling * (id * id) * slope_q;
	float psi_d = obs->lambda_est + ld * id + (-f->cross * f->lq) * (iq * iq) * t_over_1pt;
	float psi_q = (f->leak + iron - shared) * iq;
	ldq -= coupling * id * slope_q * iq;
	f->psi_d = psi_d;
	f->psi_q = psi_q;
	if (UTILS_UNLIKELY(!f->tracking)) {
		x = c * psi_d - s * psi_q;
		y = c * psi_q + s * psi_d;
		if (motor->m_pwm_mode == FOC_PWM_DISABLED) {
			// The bridge stays off until the first timer preload takes
			// effect. Advance open-circuit flux over that interval.
			float turn = .5f * dt * spd;
#ifdef HW_HAS_PHASE_SHUNTS
			if (conf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
				turn *= 2.f;
			}
#endif
			float em = pm * turn;
			da = -em * (s + .5f * turn * c);
			db = em * (c - .5f * turn * s);
		}
		f->tracking = true;
	}

	// g = d(psi_alpha,beta)/d(angle) at fixed measured current, in dq.
	// Project the flux error onto g. This retains information on the d
	// axis when the usual q-axis error loses sensitivity under load.
	float ed = c * x + s * y - psi_d;
	float eq = c * y - s * x - psi_q;
	float gd = -psi_q + ld * iq - ldq * id;
	float lqq = f->leak + iron * t2 - shared * (3.f * t2 - 2.f);
	float gq = psi_d + ldq * iq - lqq * id;
	float r_iq = r * iq;
	float copper = fabsf(r_iq) * inv_pm;
	if (iq_spd < 0.f) {
		// In regeneration the q-axis voltage can vanish before the
		// rotor stops. Suppress the ambiguity between a d-axis flux
		// error and an angle error where copper drop dominates.
		float inv_w = inv_p1 * (s_s1 * d_dead);
		float use_d = clip_f(2.f - copper * inv_w, 0.f, 1.f);
		gd *= use_d;
	}

	// Prepare resistance sensitivity and radial/adaptation denominators
	// before Batch 2 simultaneous inversion (one VDIV for all four!).
	float za = f->z_alpha + r_dt * i_alpha;
	float zb = f->z_beta + r_dt * i_beta;
	float zd = c * za + s * zb;
	float zq = c * zb - s * za;
	float slope = gq * zd - gd * zq;
	float pm_scale = .25f * pm;
	float inv_pm2 = inv_pm * inv_pm;
	float dn = (gd * gd + gq * gq + (.09f * pm * pm)) * inv_pm2;
	float d_rad = slope * slope + (pm_scale * pm) * (pm_scale * pm) + (pm_scale * gq) * (pm_scale * gq);
	bool do_lambda = conf->foc_sat_comp_mode >= SAT_COMP_LAMBDA;
	float load = f->lq * iq * inv_pm;
	float d_load = do_lambda ? (1.f + load * load) : 1.f;
	float drop = r_iq * r_iq;
	float em_w = .38f * pm * omega;
	float d_rbias = drop + em_w * em_w + .001f;

	float p_nr = dn * d_rad;
	float p_lr = d_load * d_rbias;
	float inv_all = 1.f / (p_nr * p_lr);
	float inv_nr = inv_all * p_lr;
	float inv_lr = inv_all * p_nr;
	float norm = (inv_nr * d_rad) * inv_pm2;
	float inv_rad = inv_nr * dn;
	float inv_load = inv_lr * d_rbias;
	float inv_rbias = inv_lr * d_load;

	float error = clip_f((gd * ed + gq * eq) * norm, -.5f, .5f);
	float gain = min_f(.55f, dt * (f->gain + .6f * omega));
	float ge = gain * error;
	float fs = motor->p_fs;
	float new_spd = spd + .25f * gain * fs * ge;
	f->speed = clip_f(new_spd, -1.5f * fs, 1.5f * fs);
	f->angle = angle + ge;

	// Track sensitivity to a relative resistance error. Project out the
	// angular component before correcting either resistance or PM flux.
	float decay = min_f(1.f, dt * (24.f + .56f * max_f(omega, .7f * copper)));
	float parallel = (gd * zd + gq * zq) * norm;
	float d2 = 2.f * decay;
	f->z_alpha = za - d2 * (za - parallel * (c * gd - s * gq));
	f->z_beta = zb - d2 * (zb - parallel * (s * gd + c * gq));

	float rate = .8f * dt * min_f(omega, 300.f);
	float radial = (gq * ed - gd * eq) * inv_rad;
	if (do_lambda) {
		// At high Iq most of the residual can be uncertainty in iron saturation.
		obs->lambda_est = clip_f(
				obs->lambda_est + (.5f * rate * (pm_scale * pm_scale)) * gq * radial * inv_load,
				.84f * pm, 1.16f * pm);
	}
	float delta = clip_f(slope * radial, -.4f, .4f);
	// At constant speed the radial sensitivity is proportional to
	// Iq / omega. Reduce adaptation while its history has the old sign.
	if (iq_spd * slope <= 0.f) {
		delta *= .1f;
	}
	float old = f->r_bias;
	float next_r = clip_f(old + rate * delta * drop * inv_rbias, -.38f, .68f);
	f->r_bias = next_r;
	float dr = next_r - old;
	x -= dr * za;
	y -= dr * zb;

	// Remove only the unexplained part of the flux drift.
	ed -= gd * error;
	eq -= gq * error;
	obs->x1 = x + da - decay * (c * ed - s * eq);
	obs->x2 = y + db - decay * (s * ed + c * eq);
	// This estimate already refers to the sample instant. Cancel the
	// normal half-sample lag adjustment, preserving a user offset trim.
	*phase = f->angle + .5f * dt * motor->m_pll_speed;
}

// The ADC samples at a zero vector and the new compares latch at the
// following zero vector. Lead only the voltage by the time to its centre.
// The Park transform must keep the angle at which current was sampled.
void foc_flux_advance(motor_all_state_t *motor) {
	motor_state_t *st = &motor->m_motor_state;
	foc_flux_state_t *f = &motor->m_flux;
	mc_foc_control_sample_mode mode = motor->m_conf->foc_control_sample_mode;
	float lead = f->speed * motor->p_dt;
#ifdef HW_HAS_PHASE_SHUNTS
	if (mode == FOC_CONTROL_SAMPLE_MODE_V0_V7) {
		lead *= 1.5f;
	}
#endif
	if (mode == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL) {
		lead *= .75f;
	}
	lead = clip_f(lead, -.7f, .7f);
	float u = lead * lead;
	float s = lead * (1.f + u * (u * (1.f / 120.f) - 1.f / 6.f));
	float c = 1.f + u * (u * (1.f / 24.f) - .5f);
	float a = st->mod_alpha_raw, b = st->mod_beta_raw;
	st->mod_alpha_raw = c * a - s * b;
	st->mod_beta_raw = c * b + s * a;
	if (mode == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL) {
		f->first_alpha = st->mod_alpha_raw;
		f->first_beta = st->mod_beta_raw;
	}
}
