// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef USE_STDPERIPH_DRIVER
#include "conf_general.h"
#endif
#include "hfi_foc.h"
#include "hfi_window.h"
#include "ema.h"
#include "hfi_math.h"

// EMF filters express speed in units of the maximum innovation (rad/s).
#define EMF_INNOVATION_LIMIT 330.f

static inline bool flux_active(const motor_all_state_t *m) {
	return m->m_conf->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX;
}

static inline uint32_t float_bits(float x) {
	uint32_t u;
	__builtin_memcpy(&u, &x, sizeof(u));
	return u;
}

// Out-of-line scalar helpers for cold setup and handover paths.
HFI_COLD_OS static __attribute__((noinline)) float min_c(float a, float b) {
	return a < b ? a : b;
}

HFI_COLD_OS static __attribute__((noinline)) float max_c(float a, float b) {
	return a > b ? a : b;
}

HFI_COLD_OS static __attribute__((noinline)) float clip_c(float x, float lo, float hi) {
	if (x < lo) {
		x = lo;
	}
	if (x > hi) {
		x = hi;
	}
	return x;
}

HFI_COLD_OS static __attribute__((noinline)) float clamp_abs_c(float x, float lim) {
	return clip_c(x, -lim, lim);
}

HFI_COLD_OS static __attribute__((noinline)) void set_pll(motor_all_state_t *m, float phase, float speed) {
	m->m_pll_phase = m->m_phase_before_speed_est = phase;
	m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = speed;
}

HFI_COLD_OS static __attribute__((noinline)) void set_obs_flux(
		motor_all_state_t *m, float x1, float x2, float ia, float ib) {
	observer_state *obs = &m->m_observer_state;
	obs->lambda_est = m->m_conf->foc_motor_flux_linkage;
	obs->i_alpha_last = ia;
	obs->i_beta_last = ib;
	obs->x1 = x1;
	obs->x2 = x2;
}

HFI_COLD_OS static float drive_limit(const volatile mc_configuration *c) {
	float high = c->l_current_max * c->l_current_max_scale;
	return high > 0.f && c->l_abs_current_max > 0.f ? min_c(c->l_abs_current_max, high) : 0.f;
}

HFI_COLD_OS float hfi_foc_current_limit(const volatile mc_configuration *c) {
	float low = -c->l_current_min * c->l_current_min_scale;
	return low > 0.f ? min_c(drive_limit(c), low) : 0.f;
}

HFI_COLD_OS bool hfi_foc_supported(const volatile mc_configuration *c, float rate) {
	float ld = c->foc_motor_l - .5f * c->foc_motor_ld_lq_diff;
	float dt = 2.f / rate;
	return c->motor_type == MOTOR_TYPE_FOC && rate >= 20000.f && rate <= 40000.f &&
			c->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0 &&
			c->foc_motor_ld_lq_diff >= -.00995f * c->foc_motor_l && ld > 0.f &&
			c->foc_motor_r > 0.f && c->foc_motor_flux_linkage > 0.f &&
			c->foc_current_kp > 0.f && c->foc_current_kp * dt < .55f * ld &&
			c->foc_current_ki > 0.f && c->foc_current_ki * dt * dt < .10f * ld;
}

HFI_COLD_OS bool hfi_foc_has_profile(const volatile mc_configuration *c, float amps_per_count) {
	// The coefficients are normalized to the original measurement. The
	// current requested by a ride profile can change without a new fit.
	return c->foc_hfi_sat_mode >= 1 && c->foc_hfi_sat_mode <= HFI_SAT_PROFILE_MAX &&
			fabsf(c->foc_hfi_sat_a) < 100.f && fabsf(c->foc_hfi_sat_b) < 100.f &&
			c->foc_hfi_sat_current >= .1f && c->foc_hfi_sat_current <= 3276.7f &&
			c->foc_hfi_sat_current >= 32.f * amps_per_count &&
			c->foc_hfi_sat_current <= c->l_abs_current_max;
}

HFI_COLD_OS bool hfi_foc_config_ok(const volatile mc_configuration *c, float amps_per_count) {
	return c->foc_sensor_mode != FOC_SENSOR_MODE_HFI_SAT ||
			(hfi_foc_supported(c, c->foc_f_zv) && hfi_foc_has_profile(c, amps_per_count) &&
			drive_limit(c) >= 32.f * amps_per_count &&
			c->l_current_min * c->l_current_min_scale <= 0.f);
}

HFI_COLD_OS static void release(hfi_foc_t *h) {
	h->injecting = h->observer = h->locked = false;
	h->split_pending = false;
	h->coast_time = 0.f;
	h->coast_turn = 0.f;
	h->lag = (hfi_vec_t){0};
}

HFI_COLD_OS void hfi_foc_reset(hfi_foc_t *h) {
	release(h);
	h->scanned = false;
}

HFI_COLD_OS static void update_crossover(hfi_foc_t *h, const motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	h->crossover = clip_c(RPM2RADPS_f(c->foc_sl_erpm_hfi), 30.f, 340.f);

	// Do not carry gains from the last lock across a configuration change.
	h->q_kp_extra = h->q_ki_max = 0.f;
	h->flux_obs = flux_active(m);
	if (!h->flux_obs) {
		h->emf_valid = false;
	}
	h->temp_comp = c->foc_temp_comp;
	bool fitted = h->flux_obs && c->foc_flux_lq > 0.f;
	if (fitted) {
		// Hand over while the bridge still has voltage for the probe.
		// For a rotating probe, allow for the q-axis flux at the
		// calibration current as well as the permanent magnets.
		// Leave room for the resistive drop on high-resistance windings.
		// The observer still needs a measurable EMF at handover.
		float bus = m->m_motor_state.v_bus;
		float current = drive_limit(c);
		float drop = c->foc_motor_r * current;
		float room = .5f * bus - drop;
		float cap = clip_c(.4f * room, .08f * bus, .12f * bus) * m->p_flux_linkage_inv;
		if (c->foc_hfi_sat_mode == HFI_ROTATING + 1) {
			// A rolling pickup can already be carrying full torque when
			// it first needs the rotating probe. Without a scan, leave
			// the voltage margin for that load on reentry.
			float amps = c->foc_hfi_sat_current;
			if (h->observer && !h->scanned) {
				amps = max_f(amps, current);
			}
			float q = amps * m->p_lq * m->p_flux_linkage_inv;
			cap /= max_f(1.f, q);
		}
		h->crossover = min_f(h->crossover, max_f(30.f, cap));
	}
	h->r_inv_pm = (h->flux_obs ? .30f : 1.f) * c->foc_motor_r * m->p_flux_linkage_inv;
	h->emf_dead_scale = foc_deadtime_fundamental(foc_deadtime_fraction(c));
}

static void configure_acceleration(hfi_foc_t *h, const motor_all_state_t *m);

HFI_COLD_OS static void update_ceiling(hfi_foc_t *h, const motor_all_state_t *m) {
	float inv_top = 1.f / m->p_svm_top;
	h->inv_top = inv_top;
	float ceil_v = h->cfg.low_side ? .96f - HFI_SAT_SETTLE_TICKS * inv_top : .95f;
#ifdef HW_HAS_DUAL_MOTORS
	if (h->cfg.spare_v7 && h->cfg.low_side) {
		// Reserve both ends before limiting the pulse. One count
		// covers rounding the two bounding SVM comparisons.
		ceil_v = 1.f - (HFI_SAT_SETTLE_TICKS + HFI_SUBRATE_EDGE_TICKS + 1u) * inv_top;
	}
#endif
	h->sample_ceiling = ceil_v;
}

// Compare with the running carrier. The configuration may have been
// overwritten in place, so comparing two configuration pointers is unsafe.
HFI_COLD_OS bool hfi_foc_reconfigure(hfi_foc_t *h, const motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	const hfi_settings_t *cfg = &h->cfg;
	const hfi_cal_t *cal = &h->sat.cal;
	bool sub = hfi_foc_is_subrate(m);
	float ld = m->p_ld;
	float lq = m->p_lq;
	hfi_sat_normalize_axes(&ld, &lq);
	update_crossover(h, m);
	if (c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT &&
			c->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0 &&
			cfg->dt == (sub ? 2.f * m->p_dt : m->p_dt) && cfg->spare_v7 == sub &&
			cfg->ld == ld && cfg->lq == lq && cfg->flux == c->foc_motor_flux_linkage &&
			cfg->resistance == c->foc_motor_r && cfg->sample_limit == c->l_abs_current_max &&
			cfg->current == c->foc_hfi_sat_current && cfg->gain == c->foc_hfi_sat_gain &&
			cfg->run_scale == c->foc_hfi_sat_scale && cal->mode + 1 == c->foc_hfi_sat_mode &&
			cal->invert == c->foc_hfi_sat_invert && cal->a == c->foc_hfi_sat_a && cal->b == c->foc_hfi_sat_b) {
		if (h->injecting) {
			update_ceiling(h, m);
		}
		// Nearly round axes can still have different raw inductances.
		// A carried Lq * iq term belongs to the old winding model.
		if (h->injecting && !h->prime) {
			if (h->lq_inv_pm != m->p_lq * m->p_flux_linkage_inv) {
				h->emf_valid = false;
			}
			configure_acceleration(h, m);
		}
		return true;
	}
	h->scanned = false;
	return !h->injecting;
}

// At rest the first V0 already validates the profile and clears the
// scan state. Compute the acceleration gains on the last priming V7,
// after both PWM writes. Rolling transfers have no priming interval.
HFI_COLD_OS static __attribute__((noinline)) void configure_acceleration(
		hfi_foc_t *h, const motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	const bool pair_pi = hfi_foc_pair_pi(m);
	const float pi_dt = pair_pi ? 2.f * h->cfg.dt : h->cfg.dt;
	float emf_k = min_c(.38f, 1800.f * pi_dt);
	h->emf_decay = 1.f - emf_k;
	h->emf_k2 = min_c(.48f, 2700.f * pi_dt);
	// With little voltage left for injection, give the fast change in
	// back-EMF the same weight as on the single-harmonic tracker.
	bool limited = c->foc_motor_r * drive_limit(c) > .2f * m->m_motor_state.v_bus;
	hfi_response_t mode = h->sat.cal.mode;
	// Start with the full scan response. On re-entry reduce it for
	// a weak axis. The carrier caches Ld/Lq only after priming.
	bool six = mode == HFI_AXIS_SIX;
	bool slot = six && (!h->sat.configured || !hfi_sat_weak_axis(&h->sat));
	float gain = slot || (mode == HFI_AXIS && limited) ? 1.30f : mode == HFI_CURVATURE ? .86f : 1.15f;
	h->emf_gain_k = (EMF_INNOVATION_LIMIT * gain) * emf_k;
	h->emf_scale = m->p_flux_linkage_inv * (1.f / EMF_INNOVATION_LIMIT);
	h->inv_cur4 = 4.f / h->cfg.current;
	h->lq_inv_pm = m->p_lq * m->p_flux_linkage_inv;
	float fs = (hfi_foc_is_subrate(m) || pair_pi) ? .5f * m->p_fs : m->p_fs;
	h->lq_fs = m->p_lq * fs;
	h->r_lq_fs = c->foc_motor_r + h->lq_fs;

	// foc_bemf leaves most of the voltage change near zero speed to
	// the current loop. On a slow winding that can reverse the torque.
	// A strong saliency gap keeps the axis visible through slot ripple.
	// As on the plain axial probe, allow R + Kp to rise to 2 Kp within
	// the sample delay bound. Limit Ki for at least 1/sqrt(2) damping
	// in the nominal q-axis model and account for held PI steps.
	h->q_kp_extra = h->q_ki_max = 0.f;
	bool boost_pi = (mode == HFI_AXIS && h->sat.cal.b == 0.f) || (six && m->p_ld < .75f * m->p_lq);
	// At a third of the calibration current, the cross term should
	// exceed the sixth harmonic before adding q-axis damping.
	bool resolved = six && !boost_pi && h->sat.cal.a > 3.f * fabsf(h->sat.cal.b);
	if ((boost_pi || resolved) && h->flux_obs &&
			(c->foc_cc_decoupling == FOC_CC_DECOUPLING_BEMF ||
			 c->foc_cc_decoupling == FOC_CC_DECOUPLING_CROSS_BEMF)) {
		float kp = c->foc_current_kp;
		// A spring load can reverse faster than the speed filter.
		// On a weaker slotted axis use proportional damping only.
		// Fade out at R = Kp/2 or Kp. The total gain peaks at 1.5 Kp.
		float r = c->foc_motor_r;
		float extra = kp - r;
		if (resolved) {
			extra = min_c(2.f * extra, 2.f * r - kp);
		}
		extra = min_c(extra, .35f * m->p_ld * fs - kp);
		h->q_kp_extra = max_c(extra, 0.f);
		if (boost_pi && extra > 0.f) {
			float damping = r + kp + extra;
			h->q_inv_bw = c->foc_motor_l / kp;
			// The magnet voltage dominates at low q-axis flux. Fade out
			// by 1/16 of PM flux or half the calibration current.
			h->q_inv_load = max_f(.5f * h->inv_cur4, 16.f * h->lq_inv_pm);
			h->q_ki_max = min_c(.5f * damping * damping / m->p_lq, .1f * m->p_ld * fs * fs);
		}
	}
	h->emf_last_iq = 0.f;
	h->emf_gain = h->emf_gain_k;
}

// Each q voltage contributes half of the preceding period. Carry
// the sum and the old Lq * iq / dt term to the next current sample.
HFI_COLD_OS static __attribute__((noinline)) void seed_emf(hfi_foc_t *h, const motor_state_t *st) {
	float v = st->mod_q * (st->v_bus * (1.f / 3.f));
	h->vq_half = v;
	h->emf_carry = (v + v) + h->lq_fs * st->iq;
	h->emf_diff = 0.f;
}

// Start with a zero-voltage pair on the stationary motor. On a falling
// speed crossing use the existing observer pole and keep the PI running.
HFI_COLD_OS static bool start(hfi_foc_t *h, motor_all_state_t *m, float deadtime, bool moving) {
	const mc_configuration *c = m->m_conf;
	const motor_state_t *st = &m->m_motor_state;
	hfi_settings_t *cfg = &h->cfg;
	hfi_cal_t cal = {.mode = c->foc_hfi_sat_mode - 1, .invert = c->foc_hfi_sat_invert,
			.a = c->foc_hfi_sat_a, .b = c->foc_hfi_sat_b};
	const bool sub = hfi_foc_is_subrate(m);
	const float hfi_dt = sub ? (2.f * m->p_dt) : m->p_dt;
	cfg->dt = hfi_dt;
	cfg->current = c->foc_hfi_sat_current;
	cfg->ld = m->p_ld;
	cfg->lq = m->p_lq;
	cfg->flux = c->foc_motor_flux_linkage;
	cfg->resistance = c->foc_motor_r;
	cfg->deadtime = deadtime;
	cfg->low_side = HFI_SAT_LOW_SIDE;
	cfg->spare_v7 = sub;
	hfi_sat_defaults(cfg, st->v_bus, cal);
	cfg->sample_limit = c->l_abs_current_max;
	cfg->run_scale = c->foc_hfi_sat_scale;
	cfg->run *= cfg->run_scale;
	cfg->gain = c->foc_hfi_sat_gain;
	// An older record or the second motor can supply a different PWM rate
	// from the one at which the profile was written.
	if (!hfi_foc_supported(c, c->foc_f_zv) || m->p_svm_top <= 2 * HFI_SAT_SETTLE_TICKS ||
			(!moving && !hfi_sat_valid(cfg, cal)) || !hfi_sat_tuning_valid(cfg->gain, c->foc_hfi_sat_scale)) {
		h->sat.status = HFI_BAD_CONFIG;
		return false;
	}
	update_ceiling(h, m);
	h->voltage_normalize = 1.5f / st->v_bus;
	h->reserve_base = (.5f / 1.5f) * cfg->run * (2.f * (float)SQRT3_BY_2);
	h->mod_mag = 0.f;
	for (int i = 0; i < 3; i++) {
		h->duty[0][i] = h->duty[1][i] = .5f;
	}
	if (moving) {
		float phase = m->m_phase_now_observer + m->m_speed_est_fast * m->p_dt;
		hfi_sat_seed(&h->sat, cfg, cal, phase, m->m_speed_est_fast, h->scanned);
	} else {
		h->scanned = false;
		hfi_sat_prime(&h->sat, cal);
		m->m_motor_state.vd_int = m->m_motor_state.vq_int = 0.f;
		set_pll(m, 0.f, 0.f);
	}
	if (moving) {
		configure_acceleration(h, m);
	}
	h->holdoff = true;
	bool emf_valid = moving && h->flux_obs;
	h->emf_valid = emf_valid;
	if (emf_valid) {
		seed_emf(h, st);
	}
	h->transfer = false;
	h->split_pending = false;
	h->prime = moving ? 0 : (uint8_t)(HFI_FOC_PRIME + h->stagger);
	// A seeded tracker can still be measuring its zero-load reference.
	h->locked = h->sat.status == HFI_TRACKING;
	h->observer = false;
	h->injecting = true;
	return hfi_sat_active(&h->sat);
}

// Preserve the pole through the first normal observer update. MxLemming
// integrates rotor flux, while Ortega and MXV integrate stator flux.
HFI_COLD_OS static void handover(motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	const motor_state_t *st = &m->m_motor_state;
	if (c->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX) {
		// Seed from the tracked pole. foc_flux_update reconstructs both
		// stator flux components from the incoming current measurement.
		m->m_cc_was_hfi = false;
		m->m_flux.tracking = false;
		return;
	}
	float l = m->p_lq;
	if (c->foc_observer_type == FOC_OBSERVER_MXLEMMING ||
			c->foc_observer_type == FOC_OBSERVER_MXLEMMING_LAMBDA_COMP) {
		l = 0.f;
	}
	float lam = c->foc_motor_flux_linkage;
	float sn, cs;
	utils_fast_sincos_call(st->phase, &sn, &cs);
	float ia = cs * st->id - sn * st->iq;
	float ib = sn * st->id + cs * st->iq;
	set_obs_flux(m, cs * lam + l * ia, sn * lam + l * ib, ia, ib);
}

// Restore rotor flux before the off-state observer starts integrating
// terminal voltages. Its history can be stale after a long HFI run.
HFI_COLD_OS void hfi_foc_stop(hfi_foc_t *h, motor_all_state_t *m) {
	observer_state *obs = &m->m_observer_state;
	if (h->injecting && h->locked) {
		float lam = m->m_conf->foc_motor_flux_linkage;
		float sn, cs;
		utils_fast_sincos_call(m->m_motor_state.phase, &sn, &cs);
		set_obs_flux(m, cs * lam, sn * lam, 0.f, 0.f);
	}
	if (h->injecting || h->observer) {
		m->m_x1_prev = obs->x1;
		m->m_x2_prev = obs->x2;
	}
	// Releasing current leaves the last measured magnetic response valid.
	release(h);
}

// With the bridge off the back-EMF vector rotates in the same direction
// as the rotor. Its cross product with a lagging copy gives the sign
// even when a long coast has allowed the integrated flux to drift.
HFI_COLD_OS void hfi_foc_coast(hfi_foc_t *h, const motor_all_state_t *m) {
	// Average the signed rotation too. At low voltage the last ADC
	// sample alone can reverse the apparent direction of travel.
	float x = m->m_motor_state.v_alpha;
	float y = m->m_motor_state.v_beta;
	float alpha = m->p_alpha_speed_fast;
	h->terminal[2] = h->terminal[1];
	h->terminal[1] = h->terminal[0];
	h->terminal[0] = (hfi_vec_t){x, y};
	ema_step(&h->coast_turn, h->lag.x * y - h->lag.y * x, alpha);
	ema_step(&h->lag.x, x, alpha);
	ema_step(&h->lag.y, y, alpha);
	if (h->coast_time < HFI_COAST_TIME) {
		h->coast_time += m->p_dt;
	}
}

// A rolling pickup has no scan to tell the two saliency axes apart.
// Hold on to back-EMF a little longer on strongly slotted rotors.
static inline bool unscanned_slots(const hfi_foc_t *h, const motor_all_state_t *m) {
	return !h->scanned && m->m_conf->foc_hfi_sat_mode == HFI_AXIS_SIX + 1;
}

// At the tracking limit the load angle can hide a weak response.
// A rolling start has no signed measurement of the d axis yet.
HFI_COLD_OS static bool weak_slots(const motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	return m->p_ld > .925f * m->p_lq && m->p_lq * drive_limit(c) > .35f * c->foc_motor_flux_linkage;
}

// E = omega * j * psi. Seed both the phase and the current integrators
// at the measured open-circuit voltage before enabling the bridge.
HFI_COLD_OS bool hfi_foc_catch_rotor(const hfi_foc_t *h, motor_all_state_t *m) {
	motor_state_t *st = &m->m_motor_state;
	float x = st->v_alpha, y = st->v_beta;
	// A single ADC count is a large angle step on a low-flux rotor.
	// For a rotating vector, V = lag + tau * d(lag)/dt. The component
	// lost to the filter is perpendicular to lag. Estimate it from the
	// averaged cross product, retaining the raw voltage in a transient.
	float lag2 = h->lag.x * h->lag.x + h->lag.y * h->lag.y;
	if (x * x + y * y < .25f * .25f && lag2 > .0002f && fabsf(h->coast_turn) < .65f * lag2) {
		float turn = h->coast_turn / lag2;
		x += .65f * (h->lag.x - h->lag.y * turn - x);
		y += .65f * (h->lag.y + h->lag.x * turn - y);
	}
	if (flux_active(m) && h->coast_time >= HFI_COAST_TIME) {
		// Reject slot ripple at pickup. The three-point mean lags by
		// one sample and has gain (1 + 2 cos(turn)) / 3. Estimate
		// turn from RMS voltage since the mean can vanish at speed.
		const hfi_vec_t *v = h->terminal;
		float power = 0.f;
		for (int i = 0; i < 3; ++i) {
			power += v[i].x * v[i].x + v[i].y * v[i].y;
		}
		float turn = sqrtf(power * (1.f / 3.f)) * (m->p_dt * m->p_flux_linkage_inv);
		if (turn > .1f && turn < .6f) {
			float u = (v[0].x + v[1].x + v[2].x) * (1.f / 3.f);
			float w = (v[0].y + v[1].y + v[2].y) * (1.f / 3.f);
			// Expand exp(j*turn) divided by the gain through turn^4.
			float t2 = turn * turn;
			float p = (1.f / 6.f) * t2 * (1.f + .25f * t2);
			float re = 1.f - p;
			float im = copysignf(turn * (1.f + p), h->coast_turn);
			x = re * u - im * w;
			y = re * w + im * u;
		}
	}
	float emf = sqrtf(x * x + y * y);
	float speed = emf * m->p_flux_linkage_inv;

	// The sign comes from the angle between the terminal voltage and
	// its filtered value. Scale the pickup threshold with sample rate.
	float step = flux_active(m) ? (unscanned_slots(h, m) ? .005f : .009f) :
			(HFI_SAT_SCAN_SPEED / 3.f) * m->p_dt;
	// Clipping can leave just one changing phase. In that case the
	// voltage is large enough, but the cross product is only roundoff.
	if (emf < .06f || fabsf(h->coast_turn) < .001f * emf * emf) {
		return false;
	}
	float rotation = h->coast_turn;
	if (speed * m->p_dt < step) {
		// Get the saliency sign from the normal scan if there is
		// enough voltage for it and HFI would resume soon anyway.
		if (emf < .05f * st->v_bus && m->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT &&
				unscanned_slots(h, m) && weak_slots(m)) {
			return false;
		}
		// Long scans can span a large arc even below the normal pickup
		// threshold. A well-resolved EMF rotating against its own lag
		// gives both polarity and direction directly.
		if (!flux_active(m) || speed < 45.f || emf < .0025f * st->v_bus ||
				fabsf(rotation) < .035f * emf * emf) {
			return false;
		}
	}
	if (rotation < 0.f) {
		speed = -speed;
		emf = -emf;
	}
	float inv = 1.f / speed;
	set_obs_flux(m, y * inv, -x * inv, 0.f, 0.f);
	float phase = utils_fast_atan2_call(-x * inv, y * inv);
	m->m_phase_now_observer = phase;
	set_pll(m, phase, speed);
	st->vd_int = 0.f;
	mc_foc_cc_decoupling_mode mode = m->m_conf->foc_cc_decoupling;
	st->vq_int = emf;
	if (!flux_active(m)) {
		// A negative observer offset retards the frame used for the first
		// PWM update. Advance the preload, leaving the sampled angle alone.
		// Limit the correction to 3/4 of a period for the spread in observer
		// phase lag. The flux observer already leads its PWM voltage.
		float lead = clip_c(-m->m_conf->foc_observer_offset, 0.f, .75f);
		float sn, cs;
		utils_fast_sincos_call(clamp_abs_c(speed * m->p_dt * lead, .7f), &sn, &cs);
		st->vd_int = -sn * emf;
		st->vq_int = cs * emf;
	}
	if (mode == FOC_CC_DECOUPLING_BEMF || mode == FOC_CC_DECOUPLING_CROSS_BEMF) {
		st->vq_int -= foc_bemf(m->m_conf, speed);
	}
	return true;
}

// Duty control can use the current limit as a placeholder target.
// Use measured torque current while duty is clamped.
static inline float hfi_torque_current(const motor_all_state_t *m) {
	return m->m_was_control_duty && !m->duty_was_pi ?
			m->m_motor_state.iq_filter : m->m_motor_state.iq_target;
}

// Keep HFI until the back-EMF is comparable with the winding voltage drop.
HFI_COLD_OS static __attribute__((noinline)) float drop_speed(
		const hfi_foc_t *h, const motor_all_state_t *m) {
	return min_c(fabsf(hfi_torque_current(m)) * h->r_inv_pm, HFI_FOC_HANDOVER_LIMIT);
}

// Decide on V7 after writing PWM. Consume the decision at the next V0,
// where the back-EMF integrator sees the corresponding current sample.
HFI_COLD_OS static __attribute__((noinline)) bool transfer_ready(const hfi_foc_t *h, motor_all_state_t *m) {
	float speed = fabsf(m->m_speed_est_fast);
	float threshold = max_c(drop_speed(h, m), h->crossover);
	// The first angle correction after a braking handoff also
	// appears in the differentiated speed. Let it decay for four
	// filter time constants before switching back on that signal.
	float tracker = fabsf(h->sat.speed);
	bool braking = h->sat.speed * h->sat.target < 0.f;
	// During braking a lagging observer can enter HFI just above the
	// nominal crossover. Keep the hysteresis on the return trip too.
	if (braking) {
		threshold = min_c(1.15f * threshold, HFI_FOC_HANDOVER_LIMIT);
	}
	// Reject a momentary change of the tracked axis under load.
	bool assisted = flux_active(m);
	bool motion = !assisted || fabsf(h->sat.level.speed) > .65f * threshold || tracker > 1.2f * threshold;
	bool crossed = motion && speed > threshold && tracker > threshold &&
			(!braking || m->m_hfi.observer_zero_time >= 4.f * HFI_SAT_SPEED_TAU);
	// Limit injection speed and release a saturated
	// tracker even if the speed estimates no longer agree.
	return crossed || (!braking && (tracker > HFI_FOC_HANDOVER_LIMIT || speed > (assisted ? 2.3f : 1.8f) * threshold)) ||
			h->sat.clipped_time >= 1.5f * HFI_SAT_SPEED_TAU;
}

// V7 is idle in ordinary V0 control. Seed the tracker here so the first
// injected V0 has the whole PWM deadline available to the current loop.
HFI_COLD_OS bool hfi_foc_reenter(hfi_foc_t *h, motor_all_state_t *m, float deadtime) {
	float w = m->m_speed_est_fast;
	float speed = fabsf(w);
	if (speed >= HFI_FOC_HANDOVER_LIMIT) {
		return true;
	}
	float drop = drop_speed(h, m);
	bool braking = hfi_torque_current(m) * w < 0.f;
	float limit = max_c(drop, h->crossover);
	if (flux_active(m)) {
		// Estimate the speed change during one filter time constant.
		// Compare both derivatives of the angle with the flux PLL.
		// The faster estimate leads on reversals but is also noisier.
		float change = (w + m->m_speed_est_faster - 2.f * m->m_flux.speed) * (1.f / 3.f);
		change = clamp_abs_c(change, 200.f);
		if (braking) {
			speed += (w < 0.f ? -change : change);
			limit = max_c(.90f * drop, .88f * h->crossover);
		} else {
			limit *= .58f;
		}
		if (unscanned_slots(h, m)) {
			// Applying torque can briefly pull down the estimated speed.
			// Keep the earlier return to HFI when slowing through zero.
			float step = !braking && weak_slots(m) ? .003f : .004f;
			limit = max_c(.90f * drop, min_c(limit, step * m->p_fs));
		} else if (!h->scanned && m->m_control_mode == CONTROL_MODE_CURRENT &&
				m->m_conf->foc_hfi_sat_mode == HFI_AXIS + 1 &&
				h->r_inv_pm * drive_limit(m->m_conf) > h->crossover) {
			// Winding drop can dominate the probe on a rolling start.
			// Stay on the measured pole down to the pickup speed.
			limit = min_c(limit, max_c(.25f * drop, 30.f));
		}
		if (speed >= limit) {
			return true;
		}
		// The speed from the differentiated angle lags the rotor by
		// about one speed-filter time constant during braking. Lead
		// the two EMF filters less than the seed to avoid adding the
		// same acceleration again on the first few carrier periods.
		h->emf_speed = (m->m_flux.speed + 2.f * change) * (1.f / EMF_INNOVATION_LIMIT);
		m->m_speed_est_fast = clamp_abs_c(m->m_speed_est_fast + 2.f * change, 800.f);
		m->m_phase_now_observer += HFI_SAT_SPEED_TAU * change;
		utils_norm_angle_rad_call(&m->m_phase_now_observer);
	} else {
		limit *= .85f;
		if (braking) {
			limit = max_c(limit, .95f * drop);
		}
		if (speed >= limit) {
			return true;
		}
	}
	m->m_hfi.observer_zero_time = 0.f;
	if (!start(h, m, deadtime, true)) {
		return false;
	}
	h->transfer = h->locked && transfer_ready(h, m);
	return true;
}

// Startup and handover, kept out of hfi_foc_sample so that it stays small in RAM.
HFI_COLD_OS static bool sample_transition(hfi_foc_t *h, motor_all_state_t *m, float deadtime) {
	if (!h->injecting) {
		h->observer = h->coast_time > 0.f ? hfi_foc_catch_rotor(h, m) : fabsf(m->m_speed_est_fast) > 75.f;
		update_crossover(h, m);
		if (h->observer) {
			return true;
		}
		if (!start(h, m, deadtime, false)) {
			return false;
		}
		m->m_hfi.observer_zero_time = 0.f;
		return true;
	}
	if (flux_active(m)) {
		m->m_speed_est_fast += .65f * (h->sat.speed - m->m_speed_est_fast);
	}
	handover(m);
	h->injecting = false;
	h->observer = true;
	return true;
}

HFI_COLD_OS static __attribute__((noinline)) bool sample_cold(
		hfi_foc_t *h, motor_all_state_t *m, float deadtime) {
	if (h->observer) {
		return true;
	}
	if (!h->injecting || h->transfer) {
		bool was_injecting = h->injecting;
		if (!sample_transition(h, m, deadtime)) {
			return false;
		}
		if (was_injecting || h->observer) {
			return true;
		}
	}
	if (h->prime) {
		m->m_phase_now_observer = 0.f;
	}
	return true;
}

HFI_COLD_OS static __attribute__((noinline)) void sample_frame(hfi_foc_t *h, motor_all_state_t *m) {
	const hfi_sat_t *s = &h->sat;
	// Finding the pole is a change of coordinates, not a speed step.
	set_pll(m, s->angle, s->speed);
	// A cold pole estimate can precede the zero-load reference.
	// Keep torque disabled until the reference is complete.
	h->locked = s->status == HFI_TRACKING;
	h->scanned |= s->snr > 0.f;
}

// Called before the regular observer and Park transform at V0. The raw
// shunt samples must reach the estimator before any phase reconstruction.
HFI_ICODE bool hfi_foc_sample(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, float deadtime) {
	// h->injecting and h->observer are mutually exclusive, so !h->injecting covers both.
	if (UTILS_UNLIKELY(!h->injecting || h->transfer || h->prime)) {
		return sample_cold(h, m, deadtime);
	}
	hfi_sat_t *s = &h->sat;
	if (UTILS_UNLIKELY(!hfi_sat_v0(s, &h->cfg, abc, h->duty[0], bus))) {
		return false;
	}
	motor_state_t *st = &m->m_motor_state;
	st->i_alpha = s->current.x;
	st->i_beta = s->current.y;
	if (UTILS_UNLIKELY(!h->locked) && (s->status == HFI_TRACKING ||
			(s->status == HFI_SETTLING && !h->scanned && s->snr > 0.f))) {
		sample_frame(h, m);
	}
	m->m_phase_now_observer = s->angle;
	return true;
}

// Reserve modulation for the carrier before PI anti-windup. The ordinary
// battery, thermal and current-vector limits are applied after this.
HFI_ICODE void hfi_foc_limits(hfi_foc_t *h, motor_all_state_t *m, float *id, float *iq) {
	motor_state_t *st = &m->m_motor_state;
	const hfi_sat_t *s = &h->sat;
	if (UTILS_UNLIKELY(!h->locked)) {
		*iq = 0.f;
		*id = 0.f;
	} else if (UTILS_UNLIKELY(s->id_target != 0.f)) {
		*id = s->id_target;
	}
	float voltage_normalize = 1.5f / st->v_bus;
	h->voltage_normalize = voltage_normalize;
	float reserve = min_f(h->reserve_base * voltage_normalize, .12f);
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING && s->pending.volts > 0.f)) {
		float more = ((1.02f * 2.f / 1.5f) * (float)SQRT3_BY_2) * s->pending.volts * voltage_normalize;
		reserve = max_f(reserve, more);
	}
	// Ride profiles can lower the SVM limit while we are injecting. Use
	// the same voltage budget for the current controller and both pulses.
	const mc_configuration *conf = m->m_conf;
	float ceiling = min_f(h->sample_ceiling, conf->l_max_duty);
	h->ceiling_s3 = ceiling * (float)SQRT3_BY_2;
	float limit = ceiling - reserve;
	if (UTILS_UNLIKELY(conf->foc_overmod_factor > 1.f)) {
		// control_current multiplies max_duty by this factor.
		limit /= conf->foc_overmod_factor;
	}
	if (UTILS_UNLIKELY(limit < 0.f)) {
		limit = 0.f;
	}
	float md = st->max_duty;
	if (md > limit) {
		st->max_duty = limit;
	} else if (UTILS_UNLIKELY(md < -limit)) {
		st->max_duty = -limit;
	}
}

#ifdef HFI_FOC_SPLIT
HFI_COLD_OS static __attribute__((noinline)) void remember_split(
		hfi_foc_t *h, bool v7, const uint32_t duty[3]) {
	float inv = .5f * h->inv_top;
	float *dst = h->duty[v7];
	// Dead-time correction works on the mean applied voltage.
	for (int i = 0; i < 3; i++) {
		dst[i] = (duty[i] + h->follow[i]) * inv;
	}
}
#endif

static inline void remember(hfi_foc_t *h, bool v7, const uint32_t duty[3]) {
#ifdef HFI_FOC_SPLIT
	if (UTILS_UNLIKELY(h->split_pending)) {
		remember_split(h, v7, duty);
		return;
	}
#endif
	float inv = h->inv_top;
	float *dst = h->duty[v7];
	dst[0] = duty[0] * inv;
	dst[1] = duty[1] * inv;
	dst[2] = duty[2] * inv;
}

// One copy of foc_svm and the settling window for both halves of the PWM period.
HFI_ICODE static __attribute__((noinline)) bool svm_and_window(
		const hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3], hfi_vec_t mod, bool up) {
#if defined(HFI_SAT_LOW_SIDE) && HFI_SAT_LOW_SIDE
	// Work in line-to-line ticks with phase C at a positive origin.
	// Even at full modulation every count fits between zero and 4*top.
	uint32_t top = m->p_svm_top;
	uint32_t origin = 2u * top;
	float scale = 2.f * m->p_svm_half_top;
	float base = 2.f * scale + .5f;
	float x = mod.x * scale;
	float half_y = mod.y * m->p_svm_beta_gain;
	if (UTILS_UNLIKELY(!(mod.x * mod.x + mod.y * mod.y <= 1.f))) {
		return false;
	}
	uint32_t b = (uint32_t)(base + (half_y + half_y));
	// Round B - C first so its error stays on beta.
	uint32_t a = (uint32_t)(base + (x + .5f * ((float)b - 2.f * scale)));
	uint32_t lo = a < b ? a : b;
	uint32_t hi = a > b ? a : b;
	if (lo > origin) {
		lo = origin;
	}
	if (hi < origin) {
		hi = origin;
	}
	uint32_t span = hi - lo;
	if (UTILS_UNLIKELY(!hfi_sat_active(&h->sat) || top > UINT16_MAX || span > top)) {
		return false;
	}
	uint32_t mid = (top - span) / 2;
	uint32_t c = origin;
	uint32_t ceiling = lo + m->p_svm_t_max - mid;
	if (UTILS_UNLIKELY(hi > ceiling)) {
		a = a > ceiling ? ceiling : a;
		b = b > ceiling ? ceiling : b;
		c = origin > ceiling ? ceiling : origin;
		span = ceiling - lo;
	}
	uint32_t margin = HFI_SAT_SETTLE_TICKS;
	uint32_t target;
	if (UTILS_UNLIKELY(span + margin > top ||
			!hfi_sat_window_start(&h->sat, top, margin, mid, span, up, &target))) {
		return false;
	}
	uint32_t shift = target - lo;
	duty[0] = a + shift;
	duty[1] = b + shift;
	duty[2] = c + shift;
	return true;
#else
	foc_svm(mod.x, mod.y, m, duty, duty + 1, duty + 2);
	uint32_t top = m->p_svm_top;
	uint32_t margin = hfi_sat_margin(&h->sat, &h->cfg, top);
	return !margin || hfi_sat_place(&h->sat, duty, top, margin, up);
#endif
}

#ifdef HFI_FOC_SPLIT
// At half rate a probe spans four physical halves. Shape the cumulative
// flux at their ends as [-.45, 1, -.45, 0]. The negative side lobes
// cancel most low-frequency ripple. If voltage runs out, reduce the side
// lobes while preserving both the measured peak and zero net volt-seconds.
HFI_COLD_OS static bool split_pulse(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3], bool down) {
	const motor_state_t *st = &m->m_motor_state;
	const hfi_pulse_t *p = &h->sat.pending;
	float room = (h->ceiling_s3 - h->mod_mag) * (st->v_bus * (2.f / 3.f));
	float v = down ? -p->volts : p->volts;
	float norm = h->voltage_normalize;
	float x = p->axis.x * norm, y = p->axis.y * norm;
	float ma = st->mod_alpha_raw, mb = st->mod_beta_raw;
	float inner = clamp_abs_f(2.9f * v, room);
	// Fast sincos and the phase advance can stretch the axis by 0.153%.
	// Check the largest line-to-line voltage. Trim only the inner peak
	// that would consume the sampling margin and return it to the outer half.
	float beta = fabsf(mb + y * inner);
	float span = max_f(beta, (float)SQRT3_BY_2 * fabsf(ma + x * inner) + .5f * beta);
	if (UTILS_UNLIKELY(span > h->ceiling_s3)) {
		inner *= .9984f;
	}
	float outer = 2.f * v - inner;
	float first = down ? inner : outer;
	float second = down ? outer : inner;
	hfi_vec_t a = {ma + x * first, mb + y * first};
	hfi_vec_t b = {ma + x * second, mb + y * second};
	uint32_t next[3];
	if (UTILS_UNLIKELY(!svm_and_window(h, m, duty, a, down) ||
			!svm_and_window(h, m, next, b, !down))) {
		return false;
	}
	h->follow[0] = (uint16_t)next[0];
	h->follow[1] = (uint16_t)next[1];
	h->follow[2] = (uint16_t)next[2];
	h->split_pending = true;
	return true;
}

// The scan shares carrier storage. Only a locked tracker can split a pulse.
static inline bool split_ready(const hfi_foc_t *h) {
	return h->locked && h->sat.pending.volts != 0.f;
}

HFI_COLD_OS static bool voltage_split_v7(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]) {
	if (split_ready(h)) {
		return split_pulse(h, m, duty, true);
	}
	return svm_and_window(h, m, duty, h->next, false);
}
#endif

// Keep the fundamental modulation separate for the flux observer. Only
// the timer compares carry the high-frequency voltages.
HFI_ICODE bool hfi_foc_voltage_v0(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]) {
	hfi_sat_t *s = &h->sat;
	const motor_state_t *st = &m->m_motor_state;
	float bx = st->mod_alpha_raw, by = st->mod_beta_raw;
#ifdef HW_HAS_DUAL_MOTORS
	const bool hold = s->hold_pi;
#else
	const bool hold = false;
#endif
	float mag;
	if (UTILS_LIKELY(!hold)) {
		mag = sqrtf(bx * bx + by * by);
		if (UTILS_LIKELY(!h->prime)) {
			hfi_sat_set_unit(s, st->phase_cos, st->phase_sin);
		}
		h->mod_mag = mag;
	} else {
		mag = h->mod_mag;
	}
	hfi_vec_t mod;
	if (UTILS_LIKELY(!h->prime)) {
		// A held PI step reuses the modulation magnitude. Headroom
		// still depends on the current bus voltage.
		float room = (h->ceiling_s3 - mag) * (st->v_bus * (2.f / 3.f));
		// With duty clamped (including zero-duty braking), iq_target is
		// a limit. Waiting for that current would suppress angle feedback.
		s->target = hfi_torque_current(m);
		// Bound the AC probe by both the temporary drive profile and
		// the live derating. The regen limit still applies to torque.
		const mc_configuration *c = m->m_conf;
		float drive = min_f(c->lo_current_max, c->l_current_max * c->l_current_max_scale);
		if (UTILS_UNLIKELY(!hfi_sat_pulse_mod(s, &h->cfg, &mod, &h->next,
				room, h->voltage_normalize, bx, by, drive))) {
			return false;
		}
	} else {
		mod = (hfi_vec_t){bx, by};
		h->next = mod;
	}
	bool ok;
#ifdef HFI_FOC_SPLIT
	if (UTILS_UNLIKELY(s->carrier.shape == HFI_PULSE_SPLIT && split_ready(h))) {
		ok = split_pulse(h, m, duty, false);
	} else
#endif
	{
		ok = svm_and_window(h, m, duty, mod, true);
	}
	if (UTILS_UNLIKELY(!ok)) {
		return false;
	}
	remember(h, false, duty);
	return true;
}

HFI_ICODE bool hfi_foc_voltage_v7(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]) {
#ifdef HFI_FOC_SPLIT
	if (UTILS_UNLIKELY(h->sat.carrier.shape == HFI_PULSE_SPLIT)) {
		return voltage_split_v7(h, m, duty);
	}
#endif
	return svm_and_window(h, m, duty, h->next, false);
}

// HFI follows the pole well at rest but lags on a fast reversal. Estimate
// back EMF from the q-axis voltage balance over the preceding PWM period.
// Use the change in filtered speed to reject steady voltage errors.
// A strongly biased slot tracker also needs damping near standstill.
HFI_ICODE_SINGLE static __attribute__((noinline)) void accelerate(
		hfi_foc_t *h, const motor_all_state_t *m) {
	const motor_state_t *st = &m->m_motor_state;
	if (UTILS_UNLIKELY(!h->emf_valid)) {
		h->emf_valid = true;
		h->emf_speed = h->sat.speed * (1.f / EMF_INNOVATION_LIMIT);
		seed_emf(h, st);
		return;
	}
	float iq = st->iq;
	float bus = st->v_bus;
	float v = st->mod_q * (bus * (1.f / 3.f));
	// A change of torque sign also reverses the inverter voltage error.
	// Remove its repeatable part with a soft transition through zero.
	float dead = h->emf_dead_scale * bus;
	float sign = iq * h->inv_cur4;
	float bias_weight = 0.f;
	if (UTILS_UNLIKELY(h->sat.cal.mode == HFI_AXIS_SIX && h->sat.carrier.bias > HFI_SAT_D_BIAS)) {
		// At light torque the d bias dominates. A q reversal need not
		// reverse the bridge drop. Fade the sign correction back in
		// as torque current approaches the calibration current.
		float q = h->sat.target * h->sat.inv_current;
		bias_weight = clip_f(2.f * (1.f - q * q), 0.f, 1.f);
		sign *= 1.f - bias_weight;
	}
	if (sign < 1.f) {
		dead = sign <= -1.f ? -dead : dead * sign;
	}
	float spd = h->sat.speed;
	float drop = UTILS_UNLIKELY(h->temp_comp) ? m->m_res_temp_comp + h->lq_fs : h->r_lq_fs;
	float emf = h->emf_carry - drop * iq - m->p_ld * st->id * spd - dead;
	h->emf_carry = (h->vq_half + v) + h->lq_fs * iq;
	h->vq_half = v;
	// Track fast minus slow instead of the slow pole itself. Update
	// both poles with the full innovation before limiting the speed step.
	float change = h->emf_k2 * (emf * h->emf_scale - h->emf_speed);
	h->emf_speed += change;
	float diff = h->emf_diff + change;
	h->emf_diff = h->emf_decay * diff;
	if (UTILS_UNLIKELY(bias_weight > 0.f)) {
		// With little restoring slope near a slot, the PLL can drift
		// even at standstill. Damp it toward the voltage estimate.
		diff += .15f * bias_weight * (h->emf_speed - spd * (1.f / EMF_INNOVATION_LIMIT));
	}
	if (UTILS_UNLIKELY(fabsf(diff) > 1.f)) {
		diff = diff > 0.f ? 1.f : -1.f;
	}
	// When armature flux dominates, the linear di/dt correction is
	// less reliable. Leave the steady correction to the saliency PLL.
	float iq_target = h->sat.target;
	float gain = h->emf_gain;
	if (UTILS_UNLIKELY(float_bits(iq_target) != float_bits(h->emf_last_iq))) {
		float load = h->lq_inv_pm * iq_target;
		float q = load * load;
		if (h->sat.cal.mode == HFI_ROTATING) {
			q *= 1.f + q;
		} else if (h->sat.cal.mode == HFI_AXIS_SIX) {
			// The slot correction loses slope as the magnetic axes
			// approach one another under load. Retain more of the
			// transient voltage information through a reversal.
			q *= .5f;
		}
		gain = h->emf_gain_k / (1.f + .25f * q);
		h->emf_last_iq = iq_target;
		h->emf_gain = gain;
	}
	spd += gain * diff;
	if (UTILS_UNLIKELY(fabsf(spd) > HFI_SAT_MAX_SPEED - 10.f)) {
		spd = spd > 0.f ? (HFI_SAT_MAX_SPEED - 10.f) : -(HFI_SAT_MAX_SPEED - 10.f);
	}
	h->sat.speed = spd;
}

// Write the second half before reducing the directional scan on V7.
HFI_ICODE bool hfi_foc_seven(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, const uint32_t duty[3]) {
	if (UTILS_UNLIKELY(h->prime)) {
		// Leave the first V7 free for a simultaneous start on the other motor.
		if (--h->prime == 1) {
			hfi_sat_init(&h->sat, h->sat.cal);
		} else if (!h->prime) {
			configure_acceleration(h, m);
		}
		if (UTILS_UNLIKELY(!hfi_sat_active(&h->sat))) {
			return false;
		}
	} else if (UTILS_UNLIKELY(!hfi_sat_v7(&h->sat, &h->cfg, abc, h->duty[1], bus))) {
		return false;
	}
	remember(h, true, duty);
	bool skip_accel = hfi_sat_low_side(&h->cfg) && h->sat.hold_pi;
	if (skip_accel) {
		h->sat.hold_pi = false;
	}
	if (UTILS_LIKELY(h->locked)) {
		if (!skip_accel && UTILS_LIKELY(h->flux_obs)) {
			accelerate(h, m);
		}
		// Keep the original elapsed time and crossing tick at every rate.
		if (UTILS_UNLIKELY(h->holdoff)) {
			m->m_hfi.observer_zero_time += h->cfg.dt;
			h->holdoff = m->m_hfi.observer_zero_time < 4.f * HFI_SAT_SPEED_TAU;
		}
		// Binary32 magnitudes sort as unsigned integers. Only reject
		// obvious cases here, then check the full handover conditions.
		uint32_t speed = float_bits(m->m_speed_est_fast) & 0x7fffffffu;
		uint32_t tracker = float_bits(h->sat.speed) & 0x7fffffffu;
		uint32_t peak = speed > tracker ? speed : tracker;
		h->transfer = UTILS_UNLIKELY(peak > float_bits(h->crossover) ||
				float_bits(h->sat.clipped_time) != 0u) && transfer_ready(h, m);
	} else {
		if (!skip_accel && UTILS_UNLIKELY(h->emf_valid && h->flux_obs)) {
			accelerate(h, m);
		}
		h->transfer = false;
	}
	return true;
}
