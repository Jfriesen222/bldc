// Host bridge to the controller. The two current samples within a PWM period
// have different reconstruction and delay in V0 mode. The V7 ISR can write
// the queued duty without executing another current PI.
#include <string.h>
#include <stdlib.h>
#include "controller.h"
#include "hfi_calibration.h"
#include "mcconf_default.h"

_Static_assert(sizeof(1.0) == sizeof(float), "Firmware requires single-precision constants");

#define FOC_ICODERAM
#define FOC_PROFILE_LINE_FINE() ((void)0)
#define CURRENT_FILTER_ON() ((void)0)
#define CURRENT_FILTER_OFF() ((void)0)
#define TIMER_UPDATE_DUTY_M1(a, b, c) (((controller_t *)motor)->write = (pwm_t){a, b, c})
#define TIMER_UPDATE_DUTY_M2(a, b, c) TIMER_UPDATE_DUTY_M1(a, b, c)
static float phase_voltage[3];
#define ADC_V_L1_VOLTS (phase_voltage[0] * .5f)
#ifdef HW_HAS_3_SHUNTS
#define ADC_V_L2_VOLTS (phase_voltage[1] * .5f)
#define ADC_V_L3_VOLTS (phase_voltage[2] * .5f)
#else
// Two-shunt boards sense phase b on channel 3.
#define ADC_V_L2_VOLTS (phase_voltage[2] * .5f)
#define ADC_V_L3_VOLTS (phase_voltage[1] * .5f)
#endif
#ifdef HFI_SAT_FOC
#define foc_correct_hall(...) (abort(), 0.f)
#endif
#define ADC_VOLTS_PH_FACTOR 1
#define VIN_R1 1
#define VIN_R2 1
#define virtual_motor_is_connected() true
#define full_brake_hw(motor) abort()
#define start_pwm_hw(motor) abort()
// Only used with phases that full_brake_hw shorted
#define stop_pwm_hw(motor) abort()
#ifdef HFI_SAT_FOC
static float ADC_curr_norm_value[6];
#endif
#define audio_inject(...) abort()
static void commands_plot_set_graph(int n) {
	(void)n;
}
static void commands_send_plot_points(float x, float y) {
	(void)x;
	(void)y;
}
static void utils_sys_lock_cnt(void) {
}
static void utils_sys_unlock_cnt(void) {
}

static motor_all_state_t m_motor_1;
#ifdef HFI_SAT_FOC
#ifdef HW_HAS_DUAL_MOTORS
#define M_SAT(m) ((m) == &m_motor_1 ? &m_sat[0] : &m_sat[1])
#else
#define M_SAT(m) (&m_sat)
#endif
#endif
#define FAC_CURRENT (((controller_t *)motor)->adc_step)
#include "production.inc"
#undef FAC_CURRENT

// The ADC sees the timer preload bank at this point in the interrupt.
static inline void longest_zero(motor_all_state_t *motor_now, pwm_t preload, bool is_v7,
		float curr0, float curr1, float curr2) {
	struct { uint32_t CCR1, CCR2, CCR3; } bank = {preload.a, preload.b, preload.c}, *tim = &bank;
	bool full_clarke = true;
	(void)is_v7;
#define HFI_PICK_SHUNTS
#include "production.inc"
#undef HFI_PICK_SHUNTS
	motor_state_t *s = &motor_now->m_motor_state;
	s->i_alpha = full_clarke ? (2.0/3.0)*curr0 - (1.0/3.0)*curr1 - (1.0/3.0)*curr2 : curr0;
	s->i_beta = full_clarke ? ONE_BY_SQRT3*curr1 - ONE_BY_SQRT3*curr2 : ONE_BY_SQRT3*curr0 + TWO_BY_SQRT3*curr1;
}

void configure(controller_t *d, setup_t s, float angle) {
	memset(d, 0, sizeof(*d));
	d->algo = s.algo;
	d->three = s.three;
	motor_all_state_t *m = &d->motor;
	mc_configuration *c = &d->conf;
	m->m_conf = c;
	m->m_state = MC_STATE_RUNNING;
	m->m_control_mode = CONTROL_MODE_CURRENT;
	const mc_foc_sensor_mode modes[] = {[CLASSIC] = FOC_SENSOR_MODE_HFI,
			[V2] = FOC_SENSOR_MODE_HFI_V2,
			[V3] = FOC_SENSOR_MODE_HFI_V3,
			[V4] = FOC_SENSOR_MODE_HFI_V4,
			[V5] = FOC_SENSOR_MODE_HFI_V5,
			[RESEARCH] = FOC_SENSOR_MODE_SENSORLESS,
			[REFERENCE] = FOC_SENSOR_MODE_SENSORLESS};
	c->foc_sensor_mode = modes[s.algo];
	c->foc_control_sample_mode = s.both_zero ? FOC_CONTROL_SAMPLE_MODE_V0_V7 : FOC_CONTROL_SAMPLE_MODE_V0;
	c->motor_type = MOTOR_TYPE_FOC;
	c->foc_f_zv = s.f_zv;
	c->foc_hfi_voltage_run = s.v_run;
	c->foc_hfi_voltage_max = s.v_max;
	c->foc_hfi_voltage_start = s.v_start;
	c->foc_hfi_start_samples = s.start_count ? s.start_count : MCCONF_FOC_HFI_START_SAMPLES;
	c->foc_hfi_hyst = MCCONF_FOC_HFI_HYST;
	c->foc_hfi_gain = s.gain;
	c->foc_hfi_max_err = MCCONF_FOC_HFI_MAX_ERR;
	c->foc_hfi_amb_current = s.max_current * 0.55f;
	c->foc_hfi_amb_mode = s.ambiguity;
	c->foc_hfi_amb_tres = MCCONF_FOC_HFI_AMB_TRES;
	// Isolate HFI. No observer can rescue a loss of lock in this test.
	c->foc_sl_erpm_hfi = 1e6f;
	c->foc_motor_l = 0.5f * (s.lq + s.ld);
	c->foc_motor_ld_lq_diff = s.lq - s.ld;
	c->foc_motor_flux_linkage = s.pm;
	c->foc_motor_r = s.r;
	c->l_current_max = c->lo_current_max = s.max_current;
	c->l_current_max_scale = 1.f;
	c->l_abs_current_max = 1.5f * s.max_current;
	c->l_max_duty = MCCONF_L_MAX_DUTY;
	c->foc_mag_vd_max = MCCONF_FOC_MAG_VD_MAX;
	c->foc_overmod_factor = MCCONF_FOC_OVERMOD_FACTOR;
	c->foc_current_filter_const = MCCONF_FOC_CURRENT_FILTER_CONST;
	c->foc_current_kp = c->foc_motor_l * s.bandwidth;
	c->foc_current_ki = c->foc_motor_r * s.bandwidth;
	c->foc_cc_decoupling = FOC_CC_DECOUPLING_DISABLED;
	c->foc_pll_kp = MCCONF_FOC_PLL_KP;
	c->foc_pll_ki = MCCONF_FOC_PLL_KI;
	c->foc_sl_erpm = 5000;
	c->foc_fw_ramp_time = 1;
	c->foc_dt_us = MCCONF_FOC_DT_US;
	c->foc_hfi_samples = s.samples == 8 ? HFI_SAMPLES_8 : s.samples == 32 ? HFI_SAMPLES_32 : HFI_SAMPLES_16;
	update_hfi_samples(c->foc_hfi_samples, m);
	foc_precalc_svm(m, (uint32_t)(168000000 / s.f_zv));
	foc_precalc_values(m);
	m->m_motor_state.max_duty = c->l_max_duty;
	m->m_motor_state.v_bus = s.bus;
	m->m_using_encoder = true;
	m->m_hfi.angle = angle;
	m->m_phase_now_observer = angle;
	m->m_phase_before_speed_est = angle;
	m->m_pll_phase = angle;
	d->next_worker = .0005;
	d->cfg = (hfi_settings_t){.dt = m->p_dt,
			.current = s.reference > 0 ? s.reference : s.max_current,
			.ld = s.ld,
			.lq = s.lq,
			.flux = s.pm,
			.resistance = s.r,
			.startup = s.v_start,
			.run = s.v_run,
			.gain = s.gain};
#ifdef HFI_LAB_LOW_SIDE
	d->cfg.low_side = true;
#endif
	hfi_sat_init(&d->sat, &d->cfg, s.cal);
	uint32_t mid = m->p_svm_top / 2;
	d->applied = d->write = (pwm_t){mid, mid, mid};
	d->resolved = s.start_count == 0;
	if (d->resolved) {
		m->m_hfi.est_done_cnt = c->foc_hfi_start_samples;
		hfi_sat_seed(&d->sat, &d->cfg, s.cal, angle, 0.f);
		d->resolved = d->sat.status == HFI_TRACKING;
	}
}

static void speed_update(motor_all_state_t *m, float angle) {
	float delta = utils_angle_difference_rad(angle, m->m_phase_before_speed_est);
	utils_truncate_number_abs(&delta, M_PI / 3.0);
	foc_pll_run(angle, m->p_dt, &m->m_pll_phase, &m->m_pll_speed, m->m_conf);
	ema_step(&m->m_speed_est_fast, delta * m->p_fs, m->p_alpha_speed_fast);
	ema_step(&m->m_speed_est_faster, delta * m->p_fs, m->p_alpha_speed_faster);
	utils_truncate_number_abs(&m->m_pll_speed, fabsf(m->m_speed_est_fast) * 3.0);
	m->m_phase_before_speed_est = angle;
}

pwm_t current_tick(controller_t *d, bool v7, const float abc[3], float bus, float iq, float reference) {
	motor_all_state_t *m = &d->motor;
	motor_state_t *s = &m->m_motor_state;
	mc_configuration *c = m->m_conf;
	float a = abc[0], b = abc[1], z = abc[2];
	// CCR reads see the preload bank, updated at the previous IRQ.
	// The ADC above observed the half period ending at this latch.
	d->applied = d->write;
	if (d->algo <= V5) {
		if (d->time >= d->next_worker) {
			hfi_update(m, 0.0005f);
			d->next_worker += .0005;
		}
		d->time += 1.0 / c->foc_f_zv;
	}
	if (v7 && c->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0_V7) {
		if (m->m_duty_next_set) {
			m->m_duty_next_set = false;
			d->write = (pwm_t){m->m_duty1_next, m->m_duty2_next, m->m_duty3_next};
			if (!d->cfg.low_side) {
				m->m_i_alpha_sample_next = d->three ? (2.f * a - b - z) / 3.f : a;
				m->m_i_beta_sample_next =
						d->three ? ONE_BY_SQRT3 * (b - z) : ONE_BY_SQRT3 * a + TWO_BY_SQRT3 * b;
			}
		}
		return d->write;
	}

	longest_zero(m, d->applied, v7, a, b, z);
#ifdef HW_HAS_PHASE_SHUNTS
	m->m_i_alpha_sample_with_offset = s->i_alpha;
	m->m_i_beta_sample_with_offset = s->i_beta;
	if (m->m_i_alpha_beta_has_offset) {
		s->i_alpha = 0.5 * (s->i_alpha + m->m_i_alpha_sample_next);
		s->i_beta = 0.5 * (s->i_beta + m->m_i_beta_sample_next);
		m->m_i_alpha_beta_has_offset = false;
	}
#endif
	ema_step(&s->v_bus, bus, m->p_alpha_v_bus);
	if (d->algo <= V5) {
		d->resolved = m->m_hfi.est_done_cnt >= c->foc_hfi_start_samples;
	}
	if (d->align) {
		m->m_hfi.angle = d->align_angle;
		s->id_override_hfi = true;
		s->id_target = d->align_current;
		if (d->damp) {
			s->vq_int = 0;
		}
	}
	s->phase = d->algo == REFERENCE ? reference : m->m_hfi.angle;
	utils_fast_sincos_better(s->phase, &s->phase_sin, &s->phase_cos);
	if (!s->id_override_hfi) {
		s->id_target = 0;
	}
	s->iq_target = iq;
	s->max_duty = c->l_max_duty;
	control_current(m, m->p_dt);
	s->duty_now = SIGN(s->vq) * NORM2_f(s->mod_d, s->mod_q) * m->p_duty_norm;
	speed_update(m, s->phase);
	return d->write;
}
