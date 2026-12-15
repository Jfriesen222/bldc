// SPDX-License-Identifier: GPL-3.0-or-later
#include "hfi_foc.h"

void hfi_foc_reset(hfi_foc_t *h) {
	h->injecting = h->observer = h->locked = false;
}

// Start with a zero-voltage pair on the stationary motor. On a falling
// speed crossing use the existing observer pole and keep the PI running.
static bool start(hfi_foc_t *h, motor_all_state_t *m, float deadtime, bool moving) {
	const mc_configuration *c = m->m_conf;
	const motor_state_t *st = &m->m_motor_state;
	hfi_settings_t *cfg = &h->cfg;
	hfi_cal_t cal = {.mode = c->foc_hfi_sat_mode - 1, .invert = c->foc_hfi_sat_invert,
			.a = c->foc_hfi_sat_a, .b = c->foc_hfi_sat_b};
	cfg->dt = m->p_dt;
	cfg->current = c->foc_hfi_sat_current;
	cfg->ld = m->p_ld;
	cfg->lq = m->p_lq;
	cfg->flux = c->foc_motor_flux_linkage;
	cfg->resistance = c->foc_motor_r;
	cfg->deadtime = deadtime;
	cfg->low_side = HFI_SAT_LOW_SIDE;
	hfi_sat_defaults(cfg, st->v_bus, cal);
	cfg->run *= c->foc_hfi_sat_scale;
	cfg->gain = c->foc_hfi_sat_gain;
	if (c->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0 || m->p_svm_top <= 1920 ||
			(!moving && !hfi_sat_valid(cfg, cal)) || cfg->gain < .15f || cfg->gain > .6f ||
			c->foc_hfi_sat_scale < .7f || c->foc_hfi_sat_scale > 1.2f) {
		return false;
	}
	h->inv_top = 1.f / m->p_svm_top;
	h->ceiling = cfg->low_side ? .96f - 960.f * h->inv_top : .95f;
	for (int i = 0; i < 3; i++) {
		h->duty[0][i] = h->duty[1][i] = .5f;
	}
	if (moving) {
		hfi_sat_seed(&h->sat, cfg, cal, m->m_phase_now_observer + m->m_speed_est_fast * cfg->dt, m->m_speed_est_fast);
	} else {
		hfi_sat_init(&h->sat, cal);
		m->m_motor_state.vd_int = m->m_motor_state.vq_int = 0.f;
		m->m_pll_phase = m->m_phase_before_speed_est = 0.f;
		m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = 0.f;
	}
	h->prime = moving ? 0 : 4;
	// A seeded tracker can still be measuring its zero-load reference.
	h->locked = h->sat.status == HFI_TRACKING;
	h->observer = false;
	h->injecting = true;
	return hfi_sat_active(&h->sat);
}

// Preserve the pole through the first normal observer update. MxLemming
// integrates rotor flux, while Ortega and MXV integrate stator flux.
static void handover(motor_all_state_t *m) {
	const mc_configuration *c = m->m_conf;
	const motor_state_t *st = &m->m_motor_state;
	observer_state *obs = &m->m_observer_state;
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

// Called before the regular observer and Park transform at V0. The raw
// shunt samples must reach the estimator before any phase reconstruction.
bool hfi_foc_sample(hfi_foc_t *h, motor_all_state_t *m, const float abc[3], float bus, float deadtime) {
	motor_state_t *st = &m->m_motor_state;
	float speed = fabsf(m->m_speed_est_fast);
	if (!h->injecting) {
		if (!h->observer) {
			// Leave margin below the tracker's 400 rad/s limit.
			h->crossover = RPM2RADPS_f(m->m_conf->foc_sl_erpm_hfi);
			utils_truncate_number(&h->crossover, 30.f, 340.f);
		}
		if (speed >= h->crossover * (h->observer ? .8f : 1.f)) {
			h->observer = true;
			return true;
		}
		bool moving = h->observer || (speed > 75.f && st->vq * m->m_speed_est_fast > 0.f &&
				fabsf(st->vq) > .45f * speed * m->m_conf->foc_motor_flux_linkage);
		if (!start(h, m, deadtime, moving)) {
			return false;
		}
	} else if (h->locked && (speed > h->crossover || fabsf(h->sat.speed) > 375.f)) {
		handover(m);
		h->injecting = false;
		h->observer = true;
		return true;
	}
	if (h->prime) {
		m->m_phase_now_observer = 0.f;
		return true;
	}
	hfi_sat_t *s = &h->sat;
	hfi_sat_adc(s, &h->cfg, false, abc, h->duty[0], bus);
	hfi_sat_sample(s, &h->cfg);
	if (!hfi_sat_active(s)) {
		return false;
	}
	st->i_alpha = s->current.x;
	st->i_beta = s->current.y;
	if (!h->locked && s->status == HFI_TRACKING) {
		// Finding the pole is a change of coordinates, not a speed step.
		m->m_pll_phase = m->m_phase_before_speed_est = s->angle;
		m->m_pll_speed = m->m_speed_est_fast = m->m_speed_est_faster = s->speed;
		h->locked = true;
	}
	m->m_phase_now_observer = s->angle;
	return true;
}

// Reserve modulation for the carrier before PI anti-windup. The ordinary
// battery, thermal and current-vector limits are applied after this.
void hfi_foc_limits(hfi_foc_t *h, motor_state_t *st, float *id, float *iq) {
	const hfi_sat_t *s = &h->sat;
	if (!h->locked) {
		*iq = 0.f;
		*id = 0.f;
	} else if (s->id_target != 0.f) {
		*id = s->id_target;
	}
	float reserve = .5f * h->cfg.run * (2.f * SQRT3_BY_2) / st->v_bus;
	if (reserve > .12f) {
		reserve = .12f;
	}
	if (s->status == HFI_ACQUIRING && s->pending.volts > 0.f) {
		float more = 1.02f * s->pending.volts * (2.f * SQRT3_BY_2) / st->v_bus;
		if (more > reserve) {
			reserve = more;
		}
	}
	float limit = h->ceiling - reserve;
	utils_truncate_number_abs(&st->max_duty, limit > 0.f ? limit : 0.f);
}

static inline void remember(hfi_foc_t *h, bool v7, const uint32_t duty[3]) {
	for (int i = 0; i < 3; i++) {
		h->duty[v7][i] = duty[i] * h->inv_top;
	}
}

// Keep the fundamental modulation separate for the flux observer. Only
// the timer compares carry the high-frequency voltages.
bool hfi_foc_voltage(hfi_foc_t *h, motor_all_state_t *m, bool v7, uint32_t duty[3]) {
	hfi_sat_t *s = &h->sat;
	hfi_vec_t mod = h->next;
	if (!v7) {
		const motor_state_t *st = &m->m_motor_state;
		float x = st->mod_alpha_raw, y = st->mod_beta_raw;
		hfi_vec_t up = {0}, down = {0};
		if (!h->prime) {
			float room = (h->ceiling * SQRT3_BY_2 - sqrtf(x * x + y * y)) * st->v_bus * (2.f / 3.f);
			s->target = st->iq_target;
			hfi_sat_pulse(s, &h->cfg, room, &up, &down);
			if (!hfi_sat_active(s)) {
				return false;
			}
		}
		float norm = 1.5f / st->v_bus;
		mod = (hfi_vec_t){x + up.x * norm, y + up.y * norm};
		h->next = (hfi_vec_t){x + down.x * norm, y + down.y * norm};
	}
	foc_svm(mod.x, mod.y, m, duty, duty + 1, duty + 2);
	if (hfi_sat_low_side(&h->cfg) || (s->status != HFI_ACQUIRING &&
			(s->cal.mode == HFI_CURVATURE || s->cal.mode == HFI_ECHO))) {
		if (!hfi_sat_window(s, !v7, duty, duty + 1, duty + 2, m->p_svm_top, 960)) {
			return false;
		}
	}
	if (!v7) {
		remember(h, false, duty);
	}
	return true;
}

// Write the second half before reducing the directional scan on V7.
bool hfi_foc_seven(hfi_foc_t *h, const float abc[3], float bus, const uint32_t duty[3]) {
	if (h->prime) {
		h->prime--;
	} else {
		hfi_sat_adc(&h->sat, &h->cfg, true, abc, h->duty[1], bus);
	}
	remember(h, true, duty);
	return hfi_sat_active(&h->sat);
}
