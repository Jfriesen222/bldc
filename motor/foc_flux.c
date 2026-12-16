// SPDX-License-Identifier: GPL-3.0-or-later
// Flux observer for a salient machine with magnetic saturation.
#include "foc_math.h"
#include <math.h>

void foc_flux_configure(motor_all_state_t *motor) {
	const mc_configuration *c = motor->m_conf;
	foc_flux_state_t *f = &motor->m_flux;
	*f = (foc_flux_state_t){0};
	float pm = c->foc_motor_flux_linkage;
	if (c->foc_observer_type != FOC_OBSERVER_SATURATED_FLUX || !(pm > 1e-6f) ||
			!(motor->p_lq > 0.f && motor->p_ld > 0.f && c->foc_motor_r > 0.f)) {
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
	f->ld = motor->p_ld * fminf(correction, 1.f);
	f->gain = 1750.f * pm * sqrtf(fmaxf(0.f, .001f * c->foc_observer_gain));
	utils_truncate_number(&f->gain, 300.f, 4000.f);
	if (c->foc_sat_comp > 0.f && (c->foc_sat_comp_mode == SAT_COMP_FACTOR ||
			c->foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR)) {
		// Fractional fall in secant Lq when Lq(0)*Iq equals magnet flux.
		float drop = c->foc_sat_comp;
		utils_truncate_number(&drop, 0.f, .95f);
		float strength = 1.f / SQ(1.f - drop) - 1.f;
		float scale = f->lq / pm;
		// Estimate leakage from the d-axis path. Only the remaining
		// iron-dependent inductance rolls off. Solve for the knee
		// that gives the requested drop of the full secant at PM/Lq.
		f->leak = fminf(.5f * motor->p_ld, f->lq * fminf(.5f, .875f * (1.f - drop)));
		float part = f->leak / f->lq;
		float ratio = (1.f - part) / (1.f - part - drop);
		f->knee = (SQ(ratio) - 1.f) * SQ(scale);
		// On some IPMs the measured secant rises well above the pulse
		// inductance. The field maps show Ld rising with Iq on that
		// shoulder. Use a bounded fit to the measured ratio. Both axes
		// below share these coefficients to preserve reciprocity.
		float shoulder = correction - 1.20f;
		utils_truncate_number(&shoulder, 0.f, .40f);
		float g = fminf(1.1f, motor->p_ld / f->lq);
		float mixed = g * g + 3.5f * shoulder * g * (1.f - g);
		f->cross = .22f * scale * mixed * (.35f + fminf(.65f, 2.f * strength));
		f->coupling = fmaxf(-1.f, .23f - 4.f * shoulder) * motor->p_ld;
	}
}

void foc_flux_stop(motor_all_state_t *motor) {
	foc_flux_state_t *f = &motor->m_flux;
	observer_state *obs = &motor->m_observer_state;
	// Current disappears on release. Remove its flux before integrating the
	// open-circuit voltage and averaging the first two coasting estimates.
	float s, c;
	utils_fast_sincos_better(f->angle, &s, &c);
	motor->m_x1_prev = obs->x1 = c * obs->lambda_est;
	motor->m_x2_prev = obs->x2 = s * obs->lambda_est;
	f->tracking = false;
}

// For a sample close to a phase-current zero crossing the signs of the
// switching edges can differ. Interpolate over one dead-time current step.
static inline float polarity(float i) {
	utils_truncate_number_abs(&i, 1.f);
	return i;
}

void foc_flux_update(motor_all_state_t *motor, observer_state *obs, float *phase,
		float i_alpha, float i_beta, float dt) {
	const mc_configuration *conf = motor->m_conf;
	const motor_state_t *st = &motor->m_motor_state;
	foc_flux_state_t *f = &motor->m_flux;
	float pm = conf->foc_motor_flux_linkage;
	float ld = f->ld;
	float r = conf->foc_temp_comp ? motor->m_res_temp_comp : conf->foc_motor_r;
	if (!f->tracking) {
		f->angle = *phase;
		// The PLL can still have the old sign after an HFI reversal.
		f->speed = motor->m_speed_est_fast;
		f->z_alpha = f->z_beta = f->r_bias = 0.f;
		obs->lambda_est = pm;
	}

	float omega = fabsf(f->speed);
	float angle = f->angle + dt * f->speed;
	utils_norm_angle_rad(&angle);
	float s, c;
	utils_fast_sincos_better(angle, &s, &c);
	float id = c * i_alpha + s * i_beta;
	float iq = c * i_beta - s * i_alpha;

	// Integrate the applied voltage, including the timer preload delay.
	// Using the filtered voltage here introduces a speed-dependent phase error.
	float dead = conf->foc_dt_us * 1e-6f * conf->foc_f_zv;
	float inv = ld / fmaxf(1e-12f, st->v_bus * dead * dt);
	float a = polarity(i_alpha * inv);
	float b = polarity((-.5f * i_alpha + SQRT3_BY_2 * i_beta) * inv);
	float d = polarity((-.5f * i_alpha - SQRT3_BY_2 * i_beta) * inv);
	float volt = (2.f / 3.f) * st->v_bus * dt;
	float resist = r * (1.f + f->r_bias) * dt;
	float da = volt * (st->mod_alpha_raw - dead * (1.f / 3.f) * (2.f * a - b - d)) - resist * i_alpha;
	float db = volt * (st->mod_beta_raw - dead * ONE_BY_SQRT3 * (b - d)) - resist * i_beta;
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
	float t = 1.f / sqrtf(1.f + f->knee * SQ(iq));
	float lq = f->lq * t;
	float ldq = -f->cross * lq * iq;
	float iron = lq * (1.f - f->cross * id) - f->leak * t;
	float coupling = f->coupling;
	ld -= coupling * (1.f - t);
	float slope_q = f->knee * SQ(t) * t;
	float shared = .5f * coupling * id * id * slope_q;
	float psi_d = obs->lambda_est + ld * id + ldq * iq / (1.f + t);
	float psi_q = (f->leak + iron - shared) * iq;
	ldq -= coupling * id * slope_q * iq;
	f->psi_d = psi_d;
	f->psi_q = psi_q;
	if (!f->tracking) {
		x = c * psi_d - s * psi_q;
		y = c * psi_q + s * psi_d;
		if (motor->m_pwm_mode == FOC_PWM_DISABLED) {
			// The bridge stays off until the first timer preload takes
			// effect. Advance open-circuit flux over that interval.
			float turn = .5f * dt * f->speed;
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
	float lqq = f->leak + iron * SQ(t) - shared * (3.f * SQ(t) - 2.f);
	float gq = psi_d + ldq * iq - lqq * id;
	float copper = fabsf(r * iq) * motor->p_flux_linkage_inv;
	if (iq * f->speed < 0.f) {
		// In regeneration the q-axis voltage can vanish before the
		// rotor stops. Suppress the ambiguity between a d-axis flux
		// error and an angle error where copper drop dominates.
		float use_d = 2.f - copper / (omega + 10.f);
		utils_truncate_number(&use_d, 0.f, 1.f);
		gd *= use_d;
	}
	float norm = 1.f / (SQ(gd) + SQ(gq) + SQ(.30f * pm));
	float error = (gd * ed + gq * eq) * norm;
	utils_truncate_number_abs(&error, .5f);
	float gain = fminf(.55f, dt * (f->gain + .6f * omega));
	f->speed += .25f * SQ(gain) * motor->p_fs * error;
	utils_truncate_number_abs(&f->speed, 1.5f * motor->p_fs);
	f->angle = angle + gain * error;

	// Track sensitivity to a relative resistance error. Project out the
	// angular component before correcting either resistance or PM flux.
	// At large Iq a winding resistance error can move the estimated
	// flux faster than the rotor. Bound the memory of that error by
	// the time for the resistive drop to integrate to one PM flux.
	float decay = fminf(1.f, dt * (24.f + .56f * fmaxf(omega, .7f * copper)));
	float za = f->z_alpha + r * dt * i_alpha;
	float zb = f->z_beta + r * dt * i_beta;
	float zd = c * za + s * zb;
	float zq = c * zb - s * za;
	float parallel = (gd * zd + gq * zq) * norm;
	f->z_alpha = za - 2.f * decay * (za - parallel * (c * gd - s * gq));
	f->z_beta = zb - 2.f * decay * (zb - parallel * (s * gd + c * gq));

	float slope = gq * zd - gd * zq;
	float pm_scale = .25f * pm;
	float rate = .8f * dt * fminf(omega, 300.f);
	float radial = (gq * ed - gd * eq) / (SQ(slope) + SQ(pm_scale * pm) + SQ(pm_scale * gq));
	if (conf->foc_sat_comp_mode == SAT_COMP_LAMBDA || conf->foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR) {
		// At high Iq most of the residual can be uncertainty in iron saturation.
		float load = f->lq * iq * motor->p_flux_linkage_inv;
		obs->lambda_est += .5f * rate * SQ(pm_scale) * gq * radial / (1.f + SQ(load));
		utils_truncate_number(&obs->lambda_est, .84f * pm, 1.16f * pm);
	}
	float drop = SQ(r * iq);
	float delta = slope * radial;
	utils_truncate_number_abs(&delta, .4f);
	// At constant speed the radial sensitivity is proportional to
	// Iq / omega. Reduce adaptation while its history has the old sign.
	if (iq * slope * f->speed <= 0.f) {
		delta *= .1f;
	}
	float old = f->r_bias;
	f->r_bias += rate * delta * drop / (drop + SQ(.38f * pm * omega) + .001f);
	utils_truncate_number(&f->r_bias, -.38f, .68f);
	x -= (f->r_bias - old) * za;
	y -= (f->r_bias - old) * zb;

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
	utils_truncate_number_abs(&lead, .7f);
	float u = SQ(lead);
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
