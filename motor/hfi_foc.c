// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef USE_STDPERIPH_DRIVER
#include "conf_general.h"
#endif
#include "hfi_foc.h"
#include "ema.h"

#ifndef FOC_ICODERAM
#define FOC_ICODERAM
#endif
#define HFI_FOC_ICODE FOC_ICODERAM
#ifdef HW_HAS_DUAL_MOTORS
#define HFI_FOC_ICODE_SINGLE
#else
#define HFI_FOC_ICODE_SINGLE FOC_ICODERAM
#endif

#if defined(__GNUC__) && !defined(__clang__)
#define HFI_FOC_COLD __attribute__((cold, optimize("Os")))
#else
#define HFI_FOC_COLD __attribute__((cold))
#endif

// Allow the tracker to lead the filtered speed on acceleration.
#define HANDOVER_LIMIT (HFI_SAT_MAX_SPEED - 25.f)

static inline __attribute__((always_inline)) float min_f(float a, float b) {
	return a < b ? a : b;
}

static inline __attribute__((always_inline)) float max_f(float a, float b) {
	return a > b ? a : b;
}

static inline __attribute__((always_inline)) float clamp_abs_f(float x, float lim) {
	if (x > lim) {
		return lim;
	}
	if (x < -lim) {
		return -lim;
	}
	return x;
}

static inline bool flux_active(const motor_all_state_t *m) {
#ifdef FOC_FLUX_OBSERVER
	return m->m_conf->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX;
#else
	(void)m;
	return false;
#endif
}

HFI_FOC_COLD float hfi_foc_current_limit(const volatile mc_configuration *c) {
	float high = c->l_current_max * c->l_current_max_scale;
	float low = -c->l_current_min * c->l_current_min_scale;
	if (!(high > 0.f && low > 0.f && c->l_abs_current_max > 0.f)) {
		return 0.f;
	}
	return min_f(c->l_abs_current_max, min_f(high, low));
}

HFI_FOC_COLD bool hfi_foc_supported(const volatile mc_configuration *c) {
	float ld = c->foc_motor_l - .5f * c->foc_motor_ld_lq_diff;
	float rate = c->foc_f_zv;
	float dt = 2.f / rate;
	return c->motor_type == MOTOR_TYPE_FOC && rate >= 20000.f && rate <= 40000.f &&
			c->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0 &&
			c->foc_motor_ld_lq_diff >= -.00995f * c->foc_motor_l && ld > 0.f &&
			c->foc_motor_r > 0.f && c->foc_motor_flux_linkage > 0.f &&
			c->foc_current_kp > 0.f && c->foc_current_kp * dt < .55f * ld &&
			c->foc_current_ki > 0.f && c->foc_current_ki * dt * dt < .10f * ld;
}

HFI_FOC_COLD bool hfi_foc_has_profile(const volatile mc_configuration *c, float amps_per_count) {
	return c->foc_hfi_sat_mode >= 1 && c->foc_hfi_sat_mode <= HFI_AXIS_SIX + 1 &&
			fabsf(c->foc_hfi_sat_a) < 100.f && fabsf(c->foc_hfi_sat_b) < 100.f &&
			c->foc_hfi_sat_current >= 32.f * amps_per_count &&
			c->foc_hfi_sat_current <= hfi_foc_current_limit(c);
}

HFI_FOC_COLD static void release(hfi_foc_t *h) {
	h->injecting = h->observer = h->locked = false;
	h->coast_time = 0.f;
	h->lag = (hfi_vec_t){0};
}

HFI_FOC_COLD void hfi_foc_reset(hfi_foc_t *h) {
	release(h);
	h->scanned = false;
}

// Start with a zero-voltage pair on the stationary motor. On a falling
// speed crossing use the existing observer pole and keep the PI running.
HFI_FOC_COLD static bool start(hfi_foc_t *h, motor_all_state_t *m, float deadtime, bool moving) {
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
	if (c->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0 || m->p_svm_top <= 1920 ||
			(!moving && !hfi_sat_valid(cfg, cal)) || !hfi_sat_tuning_valid(cfg->gain, c->foc_hfi_sat_scale)) {
		return false;
	}
	h->inv_top = 1.f / m->p_svm_top;
	h->ceiling = cfg->low_side ? .96f - 960.f * h->inv_top : .95f;
	h->ceiling_s3 = h->ceiling * (float)SQRT3_BY_2;
	h->inv_vbus = 1.f / st->v_bus;
	h->reserve_base = .5f * cfg->run * (2.f * (float)SQRT3_BY_2);
	h->r_inv_pm = (flux_active(m) ? .30f : 1.f) * c->foc_motor_r * m->p_flux_linkage_inv;
	h->mod_mag = 0.f;
	for (int i = 0; i < 3; i++) {
		h->duty[0][i] = h->duty[1][i] = .5f;
	}
	if (moving) {
		float phase = m->m_phase_now_observer + m->m_speed_est_fast * m->p_dt;
		hfi_sat_seed(&h->sat, cfg, cal, phase, m->m_speed_est_fast, h->scanned);
	} else {
		h->scanned = false;
		hfi_sat_init(&h->sat, cal);
		m->m_motor_state.vd_int = m->m_motor_state.vq_int = 0.f;
		m->m_pll_phase = m->m_phase_before_speed_est = 0.f;
		m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = 0.f;
	}
#ifdef FOC_FLUX_OBSERVER
	h->emf_k = min_f(.38f, 1800.f * hfi_dt);
	h->emf_k2 = min_f(.48f, 2700.f * hfi_dt);
	float gain = h->sat.cal.mode == HFI_AXIS_SIX ? 1.30f :
			h->sat.cal.mode == HFI_CURVATURE ? .86f : 1.15f;
	h->emf_gain_k = gain * h->emf_k;
	h->inv_cur4 = 4.f / cfg->current;
	h->emf_dead_scale = .35e-6f * c->foc_dt_us * c->foc_f_zv;
	h->lq_inv_pm = m->p_lq * m->p_flux_linkage_inv;
	h->emf_valid = moving && flux_active(m);
	if (h->emf_valid) {
		h->vq_last = h->vq = st->mod_q * (st->v_bus * (2.f / 3.f));
		h->iq_last = st->iq;
	}
#endif
	h->transfer = false;
	h->prime = moving ? 0 : (uint8_t)(4 + h->stagger);
	// A seeded tracker can still be measuring its zero-load reference.
	h->locked = h->sat.status == HFI_TRACKING;
	h->observer = false;
	h->injecting = true;
	return hfi_sat_active(&h->sat);
}

// Preserve the pole through the first normal observer update. MxLemming
// integrates rotor flux, while Ortega and MXV integrate stator flux.
HFI_FOC_COLD static void handover(motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	const motor_state_t *st = &m->m_motor_state;
	observer_state *obs = &m->m_observer_state;
#ifdef FOC_FLUX_OBSERVER
	if (c->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX) {
		// Seed from the tracked pole. foc_flux_update reconstructs both
		// stator flux components from the incoming current measurement.
		m->m_cc_was_hfi = false;
		m->m_flux.tracking = false;
		return;
	}
#endif
	float l = m->p_lq;
	if (c->foc_observer_type == FOC_OBSERVER_MXLEMMING ||
			c->foc_observer_type == FOC_OBSERVER_MXLEMMING_LAMBDA_COMP) {
		l = 0;
	}
	obs->lambda_est = c->foc_motor_flux_linkage;
	obs->i_alpha_last = st->phase_cos * st->id - st->phase_sin * st->iq;
	obs->i_beta_last = st->phase_sin * st->id + st->phase_cos * st->iq;
	obs->x1 = st->phase_cos * obs->lambda_est + l * obs->i_alpha_last;
	obs->x2 = st->phase_sin * obs->lambda_est + l * obs->i_beta_last;
}

// Restore rotor flux before the off-state observer starts integrating
// terminal voltages. Its history can be stale after a long HFI run.
HFI_FOC_COLD void hfi_foc_stop(hfi_foc_t *h, motor_all_state_t *m) {
	observer_state *obs = &m->m_observer_state;
	if (h->injecting && h->locked) {
		obs->lambda_est = m->m_conf->foc_motor_flux_linkage;
		obs->x1 = m->m_motor_state.phase_cos * obs->lambda_est;
		obs->x2 = m->m_motor_state.phase_sin * obs->lambda_est;
		obs->i_alpha_last = obs->i_beta_last = 0.f;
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
HFI_FOC_COLD void hfi_foc_coast(hfi_foc_t *h, const motor_all_state_t *m) {
	ema_step(&h->lag.x, m->m_motor_state.v_alpha, m->p_alpha_speed_fast);
	ema_step(&h->lag.y, m->m_motor_state.v_beta, m->p_alpha_speed_fast);
	if (h->coast_time < HFI_COAST_TIME) {
		h->coast_time += m->p_dt;
	}
}

// A rolling pickup has no scan to tell the two saliency axes apart.
// Hold on to back-EMF a little longer on strongly slotted rotors.
static inline bool unscanned_slots(const hfi_foc_t *h, const motor_all_state_t *m) {
	return !h->scanned && m->m_conf->foc_hfi_sat_mode == HFI_AXIS_SIX + 1;
}

// E = omega * j * psi. Seed both the phase and the current integrators
// at the measured open-circuit voltage before enabling the bridge.
HFI_FOC_COLD static bool catch_rotor(const hfi_foc_t *h, motor_all_state_t *m) {
	motor_state_t *st = &m->m_motor_state;
	float x = st->v_alpha, y = st->v_beta;
	float emf = sqrtf(x * x + y * y);
	float speed = emf * m->p_flux_linkage_inv;

	// The sign comes from the angle between the terminal voltage and
	// its filtered value. Scale the pickup threshold with sample rate.
	float step = flux_active(m) ? (unscanned_slots(h, m) ? .005f : .009f) :
			(HFI_SAT_SCAN_SPEED / 3.f) * m->p_dt;
	if (emf < .12f || speed * m->p_dt < step) {
		return false;
	}
	if (h->lag.x * y < h->lag.y * x) {
		speed = -speed;
		emf = -emf;
	}
	float inv = 1.f / speed;
	observer_state *obs = &m->m_observer_state;
	obs->x1 = y * inv;
	obs->x2 = -x * inv;
	obs->lambda_est = m->m_conf->foc_motor_flux_linkage;
	obs->i_alpha_last = obs->i_beta_last = 0.f;
	m->m_pll_phase = m->m_phase_before_speed_est = m->m_phase_now_observer = utils_fast_atan2_call(obs->x2, obs->x1);
	m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = speed;
	st->vd_int = 0.f;
	mc_foc_cc_decoupling_mode mode = m->m_conf->foc_cc_decoupling;
	st->vq_int = emf;
	if (mode == FOC_CC_DECOUPLING_BEMF || mode == FOC_CC_DECOUPLING_CROSS_BEMF) {
		st->vq_int -= foc_bemf(m->m_conf, speed);
	}
	return true;
}

// Keep HFI until the back-EMF is comparable with the winding voltage drop.
static inline float drop_speed_cold(const motor_all_state_t *m) {
	float drop = fabsf(m->m_motor_state.iq_target) * m->m_conf->foc_motor_r * m->p_flux_linkage_inv;
	if (flux_active(m)) {
		drop *= .30f;
	}
	return min_f(drop, HANDOVER_LIMIT);
}

// Decide on V7 after writing PWM. Consume the decision at the next V0,
// where the back-EMF integrator sees the corresponding current sample.
HFI_FOC_COLD static __attribute__((noinline)) bool transfer_ready(const hfi_foc_t *h, motor_all_state_t *m) {
	float speed = fabsf(m->m_speed_est_fast);
	float drop = min_f(fabsf(m->m_motor_state.iq_target) * h->r_inv_pm, HANDOVER_LIMIT);
	float threshold = max_f(drop, h->crossover);
	// The first angle correction after a braking handoff also
	// appears in the differentiated speed. Let it decay for four
	// filter time constants before switching back on that signal.
	float tracker = fabsf(h->sat.speed);
	bool braking = h->sat.speed * h->sat.target < 0.f;
	// During braking a lagging observer can enter HFI just above the
	// nominal crossover. Keep the hysteresis on the return trip too.
	if (braking) {
		threshold = min_f(1.15f * threshold, HANDOVER_LIMIT);
	}
	// Reject a momentary change of the tracked axis under load.
	bool assisted = flux_active(m);
	bool motion = !assisted || fabsf(h->sat.level.speed) > .65f * threshold || tracker > 1.2f * threshold;
	bool crossed = motion && speed > threshold && tracker > threshold &&
			(!braking || m->m_hfi.observer_zero_time >= 4.f * HFI_SAT_SPEED_TAU);
	// Limit injection speed and release a saturated
	// tracker even if the speed estimates no longer agree.
	return crossed || (!braking && (tracker > HANDOVER_LIMIT || speed > (assisted ? 2.3f : 1.8f) * threshold)) ||
			h->sat.clipped_time >= 1.5f * HFI_SAT_SPEED_TAU;
}

// V7 is idle in ordinary V0 control. Seed the tracker here so the first
// injected V0 has the whole PWM deadline available to the current loop.
HFI_FOC_COLD bool hfi_foc_reenter(hfi_foc_t *h, motor_all_state_t *m, float deadtime) {
	float w = m->m_speed_est_fast;
	float speed = fabsf(w);
	if (speed >= HANDOVER_LIMIT) {
		return true;
	}
	float drop = drop_speed_cold(m);
	bool braking = m->m_motor_state.iq_target * w < 0.f;
	float limit = max_f(drop, h->crossover);
#ifdef FOC_FLUX_OBSERVER
	if (flux_active(m)) {
		// Estimate the speed change during one filter time constant.
		// Compare both derivatives of the angle with the flux PLL.
		// The faster estimate leads on reversals but is also noisier.
		float change = (w + m->m_speed_est_faster - 2.f * m->m_flux.speed) * (1.f / 3.f);
		change = clamp_abs_f(change, 200.f);
		if (braking) {
			speed += (w < 0.f ? -change : change);
			limit = max_f(.90f * drop, .88f * h->crossover);
		} else {
			limit *= .58f;
		}
		if (unscanned_slots(h, m)) {
			limit = max_f(.90f * drop, min_f(limit, .004f * m->p_fs));
		}
		if (speed >= limit) {
			return true;
		}
		// The speed from the differentiated angle lags the rotor by
		// about one speed-filter time constant during braking. Lead
		// the two EMF filters less than the seed to avoid adding the
		// same acceleration again on the first few carrier periods.
		h->emf_speed = h->emf_lag = m->m_flux.speed + 2.f * change;
		m->m_speed_est_fast = clamp_abs_f(m->m_speed_est_fast + 2.f * change, 800.f);
		m->m_phase_now_observer += HFI_SAT_SPEED_TAU * change;
		utils_norm_angle_rad_call(&m->m_phase_now_observer);
	} else
#endif
	{
		limit *= .85f;
		if (braking) {
			limit = max_f(limit, .95f * drop);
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

// Cold startup / handover path split out so hfi_foc_sample stays tiny in .icoderam.
HFI_FOC_COLD static bool sample_transition(hfi_foc_t *h, motor_all_state_t *m, float deadtime) {
	if (!h->injecting) {
		h->crossover = RPM2RADPS_f(m->m_conf->foc_sl_erpm_hfi);
		h->crossover = max_f(30.f, min_f(340.f, h->crossover));
		if (h->coast_time > 0.f ? catch_rotor(h, m) : fabsf(m->m_speed_est_fast) > 75.f) {
			h->observer = true;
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

// Called before the regular observer and Park transform at V0. The raw
// shunt samples must reach the estimator before any phase reconstruction.
HFI_FOC_ICODE bool hfi_foc_sample(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, float deadtime) {
	if (UTILS_UNLIKELY(h->observer)) {
		return true;
	}
	if (UTILS_UNLIKELY(!h->injecting || h->transfer)) {
		bool was_injecting = h->injecting;
		if (!sample_transition(h, m, deadtime)) {
			return false;
		}
		if (was_injecting || h->observer) {
			return true;
		}
	}
	if (UTILS_UNLIKELY(h->prime)) {
		m->m_phase_now_observer = 0.f;
		return true;
	}
	hfi_sat_t *s = &h->sat;
	hfi_sat_adc_v0(s, &h->cfg, abc, h->duty[0], bus);
	hfi_sat_sample(s, &h->cfg);
	if (UTILS_UNLIKELY(!hfi_sat_active(s))) {
		return false;
	}
	motor_state_t *st = &m->m_motor_state;
	st->i_alpha = s->current.x;
	st->i_beta = s->current.y;
	if (UTILS_UNLIKELY(!h->locked && s->status == HFI_TRACKING)) {
		// Finding the pole is a change of coordinates, not a speed step.
		m->m_pll_phase = m->m_phase_before_speed_est = s->angle;
		m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = s->speed;
		h->locked = true;
		h->scanned |= s->snr > 0.f;
	}
	m->m_phase_now_observer = s->angle;
	return true;
}

// Reserve modulation for the carrier before PI anti-windup. The ordinary
// battery, thermal and current-vector limits are applied after this.
HFI_FOC_ICODE void hfi_foc_limits(hfi_foc_t *h, motor_state_t *st, float *id, float *iq) {
	const hfi_sat_t *s = &h->sat;
	if (UTILS_UNLIKELY(!h->locked)) {
		*iq = 0.f;
		*id = 0.f;
	} else if (UTILS_UNLIKELY(s->id_target != 0.f)) {
		*id = s->id_target;
	}
	float inv_vbus = 1.f / st->v_bus;
	h->inv_vbus = inv_vbus;
	float reserve = min_f(h->reserve_base * inv_vbus, .12f);
	if (UTILS_UNLIKELY(s->status == HFI_ACQUIRING && s->pending.volts > 0.f)) {
		float more = 1.02f * s->pending.volts * (2.f * (float)SQRT3_BY_2) * inv_vbus;
		reserve = max_f(reserve, more);
	}
	float limit = max_f(0.f, h->ceiling - reserve);
	st->max_duty = clamp_abs_f(st->max_duty, limit);
}

static inline void remember(hfi_foc_t *h, bool v7, const uint32_t duty[3]) {
	float inv = h->inv_top;
	float *dst = h->duty[v7];
	dst[0] = duty[0] * inv;
	dst[1] = duty[1] * inv;
	dst[2] = duty[2] * inv;
}

// Shared SVM + settling-window helper avoids duplicating foc_svm in .icoderam.
HFI_FOC_ICODE static __attribute__((noinline)) bool svm_and_window(
		const hfi_foc_t *h, motor_all_state_t *m, hfi_vec_t mod, uint32_t up_mask, uint32_t duty[3]) {
	foc_svm(mod.x, mod.y, m, duty, duty + 1, duty + 2);
	uint32_t top = m->p_svm_top;
	uint32_t margin = hfi_sat_margin(&h->sat, &h->cfg, top);
	if (margin) {
		if (UTILS_UNLIKELY(!hfi_sat_window3(&h->sat, duty, top | up_mask, margin))) {
			return false;
		}
	}
	return true;
}

// Keep the fundamental modulation separate for the flux observer. Only
// the timer compares carry the high-frequency voltages.
HFI_FOC_ICODE bool hfi_foc_voltage_v0(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]) {
	hfi_sat_t *s = &h->sat;
	const motor_state_t *st = &m->m_motor_state;
	float x = st->mod_alpha_raw, y = st->mod_beta_raw;
	float mag_sq = x * x + y * y;
	float mag = mag_sq > 0.f ? sqrtf(mag_sq) : 0.f;
	h->mod_mag = mag;
	hfi_vec_t up = {0}, down = {0};
	if (UTILS_LIKELY(!h->prime)) {
		float room = (h->ceiling_s3 - mag) * st->v_bus * (2.f / 3.f);
		s->target = st->iq_target;
		hfi_sat_set_unit(s, st->phase_cos, st->phase_sin);
		hfi_sat_pulse(s, &h->cfg, room, &up, &down);
		if (UTILS_UNLIKELY(!hfi_sat_active(s))) {
			return false;
		}
	}
	float norm = 1.5f * h->inv_vbus;
	hfi_vec_t mod = {x + up.x * norm, y + up.y * norm};
	h->next = (hfi_vec_t){x + down.x * norm, y + down.y * norm};
	if (UTILS_UNLIKELY(!svm_and_window(h, m, mod, 0x80000000u, duty))) {
		return false;
	}
	remember(h, false, duty);
	return true;
}

HFI_FOC_ICODE bool hfi_foc_voltage_v7(hfi_foc_t *h, motor_all_state_t *m, uint32_t duty[3]) {
	return svm_and_window(h, m, h->next, 0u, duty);
}

#ifdef FOC_FLUX_OBSERVER
// HFI follows the pole well at rest but lags on a fast reversal. Estimate
// back EMF from the q-axis voltage balance over the preceding PWM period.
// Only feed the change in filtered speed into the tracker. A steady error
// in R, Lq or the bridge drop must never integrate into a false angle.
HFI_FOC_ICODE_SINGLE static __attribute__((noinline)) void accelerate(
		hfi_foc_t *h, const motor_all_state_t *m) {
	const motor_state_t *st = &m->m_motor_state;
	float v = st->mod_q * (st->v_bus * (2.f / 3.f));
	if (UTILS_UNLIKELY(!h->emf_valid)) {
		h->emf_valid = true;
		h->vq_last = h->vq = v;
		h->iq_last = st->iq;
		h->emf_speed = h->emf_lag = h->sat.speed;
		return;
	}
	// A change of torque sign also reverses the inverter voltage error.
	// Remove its repeatable part with a soft transition through zero.
	float dead = h->emf_dead_scale * st->v_bus;
	float sign = clamp_abs_f(st->iq * h->inv_cur4, 1.f);
	float fs = hfi_foc_is_subrate(m) ? (.5f * m->p_fs) : m->p_fs;
	float emf = .5f * (h->vq_last + h->vq) - m->m_conf->foc_motor_r * st->iq
			- m->p_ld * st->id * h->sat.speed - m->p_lq * (st->iq - h->iq_last) * fs - dead * sign;
	h->vq_last = h->vq;
	h->vq = v;
	h->iq_last = st->iq;
	h->emf_speed += h->emf_k2 * (emf * m->p_flux_linkage_inv - h->emf_speed);
	float diff = h->emf_speed - h->emf_lag;
	h->emf_lag += h->emf_k * diff;
	// When armature flux dominates, the linear di/dt correction is
	// less reliable. Leave the steady correction to the saliency PLL.
	float load = h->lq_inv_pm * st->iq_target;
	diff = clamp_abs_f(diff, 330.f);
	// The rotating probe samples several axes during one observation.
	// At a high magnetic load its q-axis ripple leaks into the EMF
	// derivative, so limit its influence more steeply.
	float q = load * load;
	if (h->sat.cal.mode == HFI_ROTATING) {
		q *= 1.f + q;
	}
	h->sat.speed = clamp_abs_f(h->sat.speed + h->emf_gain_k * diff / (1.f + .25f * q),
			HFI_SAT_MAX_SPEED - 10.f);
}
#endif

// Write the second half before reducing the directional scan on V7.
HFI_FOC_ICODE bool hfi_foc_seven(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, const uint32_t duty[3]) {
	if (UTILS_UNLIKELY(h->prime)) {
		h->prime--;
	} else {
		hfi_sat_adc_v7(&h->sat, &h->cfg, abc, h->duty[1], bus);
	}
	remember(h, true, duty);
#ifdef FOC_FLUX_OBSERVER
	if ((h->locked || h->emf_valid) && flux_active(m)) {
		accelerate(h, m);
	}
#endif
	if (UTILS_LIKELY(h->locked)) {
		if (UTILS_UNLIKELY(m->m_hfi.observer_zero_time < 4.f * HFI_SAT_SPEED_TAU)) {
			m->m_hfi.observer_zero_time += h->cfg.dt;
		}
		h->transfer = UTILS_UNLIKELY(fabsf(m->m_speed_est_fast) > h->crossover ||
				fabsf(h->sat.speed) > h->crossover || h->sat.clipped_time > 0.f) &&
				transfer_ready(h, m);
	} else {
		h->transfer = false;
	}
	return hfi_sat_active(&h->sat);
}
