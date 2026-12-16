// SPDX-License-Identifier: GPL-3.0-or-later
// Opt-in bench drive for a secured, unloaded motor. One USB request owns
// the ADC until completion, cancellation or a watchdog trip. There is no
// interception of normal motor commands outside a bench operation.
#include "mcpwm_foc.h"
#include "hal.h"
#include "hfi_lab.h"
#include "hfi_calibration.h"
#include "foc_flux_calibration.h"
#include "mc_interface.h"
#include "comm_usb.h"
#include "buffer.h"
#include "utils_sys.h"
#include "timeout.h"
#include "stm32f4xx_conf.h"
#include <string.h>

#if !defined(HW60_IS_MK3) || !defined(HW_HAS_PHASE_SHUNTS) || !defined(HW_HAS_3_SHUNTS) || \
	defined(HW_HAS_DUAL_MOTORS) || defined(DISABLE_HW_LIMITS)
#error "The HFI Lab adapter requires the single-motor VESC 6 MK3 with hardware limits"
#endif

enum { LAB_STATUS, LAB_CALIBRATE, LAB_SCAN, LAB_FORWARD, LAB_REVERSE, LAB_STOP, LAB_FLUX };
enum { LAB_IDLE, LAB_BUSY, LAB_SUCCESS, LAB_FAILED };
// Codes 0..6 have the same values as hfi_cal_result_t.
enum { LAB_CONFIG = 7, LAB_NOT_IDLE, LAB_TIMING, LAB_LIMIT, LAB_FAULT, LAB_TIMEOUT, LAB_NO_PROFILE };

#define LAB_MARGIN 960U
#define LAB_SCAN_MS 64U
#define LAB_MAX_IQ 5.f

typedef struct {
	uint32_t v[3];
} compare_t;

typedef struct {
	union {
		hfi_sat_t sat;
		foc_flux_test_t flux;
	};
	hfi_settings_t cfg;
	motor_all_state_t *motor;
	hfi_fixture_t *fixture;
	hfi_step_t step;
	void *pattern;
	hfi_drive_t command;
	compare_t applied, preload;
	hfi_vec_t other;
	uint32_t ticks, settle, finish, last_cycle, start;
	uint32_t top, samples_ms;
	float inv_top, span;
	float peak2, angle, snr, saliency, origin, speed, iq, travel;
	unsigned error;
} drive_t;

FOC_CCMRAM static drive_t drive;
static volatile unsigned operation;
static volatile bool cancelled;
static volatile systime_t heartbeat;
volatile bool hfi_lab_active;

static __attribute__((noinline)) float min_f(float a, float b) {
	return a < b ? a : b;
}

static __attribute__((noinline)) float max_f(float a, float b) {
	return a > b ? a : b;
}

static float current_limit(const volatile mc_configuration *c) {
	float high = c->l_current_max * c->l_current_max_scale;
	float low = -c->l_current_min * c->l_current_min_scale;
	if (!(high > 0.f && low > 0.f && c->l_abs_current_max > 0.f)) {
		return 0.f;
	}
	return min_f(c->l_abs_current_max, min_f(high, low));
}

static bool has_profile(const volatile mc_configuration *c) {
	return c->foc_hfi_sat_mode >= 1 && c->foc_hfi_sat_mode <= HFI_AXIS_SIX + 1 &&
			fabsf(c->foc_hfi_sat_a) < 100.f && fabsf(c->foc_hfi_sat_b) < 100.f &&
			c->foc_hfi_sat_current >= 32.f * FAC_CURRENT1 &&
			c->foc_hfi_sat_current <= current_limit(c);
}

static bool supported(const volatile mc_configuration *c) {
	float ld = c->foc_motor_l - .5f * c->foc_motor_ld_lq_diff;
	float rate = c->foc_f_zv;
	float dt = 2.f / rate;
	return c->motor_type == MOTOR_TYPE_FOC && (rate == 30000.f || rate == 40000.f) &&
			c->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0 &&
			(c->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS || c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT) &&
			c->foc_motor_ld_lq_diff >= -.00995f * c->foc_motor_l && ld > 0.f &&
			c->foc_motor_r > 0.f && c->foc_motor_flux_linkage > 0.f &&
			c->foc_current_kp > 0.f && c->foc_current_kp * dt < .55f * ld &&
			c->foc_current_ki > 0.f && c->foc_current_ki * dt * dt < .10f * ld;
}

bool hfi_lab_config_ok(const mc_configuration *c) {
	return c->foc_sensor_mode != FOC_SENSOR_MODE_HFI_SAT || (supported(c) && has_profile(c));
}

static __attribute__((cold)) void reply_status(hfi_reply_t reply, unsigned op, unsigned state, unsigned code,
		const hfi_cal_t *found) {
	if (!reply) {
		return;
	}
	const volatile mc_configuration *c = mc_interface_get_configuration();
	bool flux = op == LAB_FLUX && state == LAB_SUCCESS;
	bool measured = state == LAB_SUCCESS && (op == LAB_CALIBRATE || flux) && found;
	bool stored = op != LAB_CALIBRATE && has_profile(c);
	uint8_t out[44] = {COMM_HFI_SAT, 'H', 'F', 'I', 1, op, state, code};
	out[8] = flux ? 0 : measured ? found->mode + 1 : stored ? c->foc_hfi_sat_mode : 0;
	out[9] = measured ? found->invert : stored && c->foc_hfi_sat_invert;
	out[10] = c->m_sensor_port_mode == SENSOR_PORT_MODE_HALL ? utils_read_hall(false, 0) : 0;
	out[11] = mc_interface_get_fault();
	int32_t i = 12;
	float vals[8] = {
		measured ? found->a : stored ? c->foc_hfi_sat_a : 0.f,
		measured ? found->b : stored ? c->foc_hfi_sat_b : 0.f,
		measured ? drive.cfg.current : stored ? c->foc_hfi_sat_current : 0.f,
	};
	int count = 3;
	// A passive read must not race the ADC's updates.
	if (flux) {
		// a and b carry the low-current Lq percentage and fractional drop.
		vals[3] = drive.flux.dead_us;
		vals[4] = sqrtf(drive.peak2);
		vals[5] = drive.flux.resistance;
		vals[6] = drive.flux.probe > 0.f;
		count = 7;
	} else if (state != LAB_BUSY && code != LAB_NOT_IDLE) {
		vals[3] = RAD2DEG_f(drive.angle);
		vals[4] = sqrtf(drive.peak2);
		vals[5] = drive.snr;
		vals[6] = drive.saliency;
		vals[7] = RAD2DEG_f(drive.travel);
		count = 8;
	}
	for (int k = 0; k < count; k++) {
		buffer_append_float32_auto(out, vals[k], &i);
	}
	reply(out, sizeof(out));
}

// Read requests may proceed during a bench operation. A drive command
// cancels the test and is consumed here. Always pass on an emergency stop.
bool hfi_lab_allow(uint8_t id) {
	if (operation == LAB_STATUS) {
		return true;
	}
	static const uint8_t allowed[] = {
		COMM_ALIVE, COMM_GET_VALUES, COMM_GET_VALUES_SELECTIVE, COMM_GET_VALUES_SETUP,
		COMM_GET_VALUES_SETUP_SELECTIVE, COMM_GET_MCCONF, COMM_GET_APPCONF, COMM_FW_VERSION, COMM_FW_INFO
	};
	static const uint8_t stop[] = {
		COMM_MOTOR_ESTOP, COMM_SET_CURRENT, COMM_SET_CURRENT_REL, COMM_SET_CURRENT_BRAKE,
		COMM_SET_HANDBRAKE, COMM_SET_RPM, COMM_SET_DUTY, COMM_SET_POS
	};
	for (unsigned i = 0; i < sizeof(allowed); i++) {
		if (id == allowed[i]) {
			return true;
		}
	}
	for (unsigned i = 0; i < sizeof(stop); i++) {
		if (id == stop[i]) {
			cancelled = true;
			return id == COMM_MOTOR_ESTOP;
		}
	}
	return false;
}

void hfi_lab_alive(hfi_reply_t reply) {
	if (reply == comm_usb_send_packet) {
		heartbeat = chVTGetSystemTimeX();
	}
}

static void reserve(unsigned op) {
	cancelled = false;
	heartbeat = chVTGetSystemTimeX();
	operation = op;
	timeout_reset();
}

__attribute__((cold)) bool hfi_lab_request(const uint8_t *data, unsigned len, hfi_reply_t reply, bool busy) {
	if (len != 5 || memcmp(data, "HFI\1", 4) || data[4] > LAB_FLUX) {
		return false;
	}
	unsigned op = data[4];
	if (op == LAB_STATUS || op == LAB_STOP) {
		if (op == LAB_STOP) {
			cancelled = true;
		}
		reply_status(reply, op, operation ? LAB_BUSY : LAB_IDLE, 0, NULL);
	} else if (reply != comm_usb_send_packet) {
		reply_status(reply, op, LAB_FAILED, HFI_CAL_UNSUPPORTED, NULL);
	} else if (busy || operation) {
		reply_status(reply, op, LAB_FAILED, LAB_NOT_IDLE, NULL);
	} else {
		reserve(op);
		return true;
	}
	return false;
}

static void finish(unsigned code) {
	mcpwm_foc_hfi_switch(false);
	drive.error = code;
	__DMB();
	hfi_lab_active = false;
}

static inline uint32_t ticks_left(bool v7) {
	uint32_t count = TIM1->CNT;
	if (v7 != !(TIM1->CR1 & TIM_CR1_DIR)) {
		return 0;
	}
	return v7 ? drive.top - count : count;
}

// The compares written now are preloaded, not the duty that produced
// the current sample. Keep the two banks separate, including at start.
static bool output(bool v7, hfi_vec_t volts, float bus) {
	if (!(volts.x * volts.x + volts.y * volts.y < 9.1f * 9.1f)) {
		finish(LAB_LIMIT);
		return false;
	}
	float norm = 1.5f / bus;
	compare_t p;
	foc_svm(norm * volts.x, norm * volts.y, drive.motor, p.v, p.v + 1, p.v + 2);
	// Unsigned subtraction checks both ends of the sampling window.
	uint32_t span = drive.top - 2U * LAB_MARGIN;
	if (p.v[0] - LAB_MARGIN > span || p.v[1] - LAB_MARGIN > span || p.v[2] - LAB_MARGIN > span) {
		finish(LAB_LIMIT);
		return false;
	}
	if (ticks_left(v7) < 360) {
		finish(LAB_TIMING);
		return false;
	}
	mcpwm_foc_hfi_duty(p.v[0], p.v[1], p.v[2]);
	if (ticks_left(v7) < 160) {
		finish(LAB_TIMING);
		return false;
	}
	drive.applied = drive.preload;
	drive.preload = p;
	return true;
}

static float ramp(float t) {
	utils_truncate_number(&t, 0.f, 1.f);
	return t * t * (3.f - 2.f * t);
}

// The reference supplies a position error, never the commutation angle.
static bool track(drive_t *d) {
	hfi_sat_t *s = &d->sat;
	if (!(fabsf(s->angle) < 3.15f && fabsf(s->speed) <= 125.f)) {
		return false;
	}
	if (!d->start) {
		d->start = d->ticks;
		d->origin = d->angle = s->angle;
		return isfinite(s->saliency) && s->snr >= 6.f;
	}
	float delta = utils_angle_difference_rad_call(s->angle, d->angle);
	d->travel += delta;
	d->speed += 315.f * (delta - d->cfg.dt * d->speed);
	if (fabsf(delta) > .075f || fabsf(d->speed) > 110.f) {
		return false;
	}
	float t = (d->ticks - d->start) * (.5f * d->cfg.dt);
	float z = (t - .080f) * 2.f;
	float span = operation == LAB_FORWARD ? 2.f * (float)M_PI : -2.f * (float)M_PI;
	float ref = d->origin + span * ramp(z);
	utils_norm_angle_rad_call(&ref);
	float speed = z > 0.f && z < 1.f ? 12.f * span * z * (1.f - z) : 0.f;
	float error = utils_angle_difference_rad_call(ref, s->angle);
	if (fabsf(error) > 1.67f) {
		return false;
	}
	float iq = 6.5f * error + .055f * (speed - d->speed);
	utils_truncate_number_abs(&iq, LAB_MAX_IQ);
	iq *= ramp((.75f - t) / .08f);
	float max_iq = min_f(.30f * d->cfg.current, LAB_MAX_IQ);
	utils_truncate_number_abs(&iq, max_iq);
	d->iq = iq * ramp(t / .06f);
	s->target = d->iq;
	return fabsf(d->iq) <= LAB_MAX_IQ;
}

static bool live(const motor_all_state_t *m) {
	if (mc_interface_get_fault() != FAULT_CODE_NONE || IS_DRV_FAULT() ||
			timeout_kill_sw_active() || timeout_has_timeout() || TIM1->ARR != drive.top ||
			m->p_svm_top != drive.top || m->m_conf->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0) {
		return false;
	}
	if (!drive.ticks) {
		return m->m_state == MC_STATE_OFF && m->m_pwm_mode == FOC_PWM_DISABLED;
	}
	return m->m_state == MC_STATE_RUNNING && m->m_pwm_mode == FOC_PWM_ENABLED &&
			m->m_phase_override && !m->m_motor_released && m->m_control_mode == CONTROL_MODE_OPENLOOP_PHASE;
}

// Match the balanced-pulse controller used for commissioning in the
// simulator. Only the q integrator is preset for these short tests.
static void pulse_gain(drive_t *d, motor_state_t *st) {
	const mc_configuration *c = d->motor->m_conf;
	float q = st->phase_cos * st->i_beta - st->phase_sin * st->i_alpha;
	float norm = q / d->cfg.current;
	float k = .22f * max_f(d->cfg.ld, d->cfg.lq / (1.f + 4.f * norm * norm)) / d->cfg.dt;
	float feed = 0.f;
	if (d->command.mode == HFI_WIND) {
		feed = d->sat.speed * (d->cfg.flux + st->id_target * d->cfg.ld);
		k *= 1.2f;
	}
	st->vq_int = feed + d->cfg.resistance * st->iq_target +
			(k - c->foc_current_kp - c->foc_current_ki * d->cfg.dt) * (st->iq_target - q);
}

void hfi_lab_adc(bool v7, const float *sample) {
	drive_t *d = &drive;
	if (!d->ticks && v7) {
		return;
	}
	motor_all_state_t *m = d->motor;
	motor_state_t *st = &m->m_motor_state;
	const mc_configuration *c = m->m_conf;
	uint32_t now = DWT->CYCCNT;
	uint32_t gap = now - d->last_cycle;
	d->last_cycle = now;
	if (cancelled || !live(m)) {
		finish(cancelled ? HFI_CAL_ABORTED : LAB_FAULT);
		return;
	}
	if ((d->ticks & 1) != v7 || (d->ticks && (gap < 2300 || gap > d->top + d->top * 2 / 3))) {
		finish(LAB_TIMING);
		return;
	}
	if (d->ticks >= d->finish) {
		bool short_move = (operation == LAB_FORWARD || operation == LAB_REVERSE) &&
				(operation == LAB_FORWARD ? d->travel : -d->travel) < 1.5f * (float)M_PI;
		finish(!d->start ? LAB_TIMEOUT : short_move ? HFI_CAL_MOTION : HFI_CAL_OK);
		return;
	}
	float physical[3];
	if (v7) {
		physical[0] = (GET_CURRENT1() - c->foc_offsets_current[0]) * FAC_CURRENT1;
		physical[1] = (GET_CURRENT2() - c->foc_offsets_current[1]) * FAC_CURRENT2;
		physical[2] = (GET_CURRENT3() - c->foc_offsets_current[2]) * FAC_CURRENT3;
		sample = physical;
	}
	float bus = GET_INPUT_VOLTAGE();
	float alpha = (2.f * sample[0] - sample[1] - sample[2]) * (1.f / 3.f);
	float beta = (sample[1] - sample[2]) * ONE_BY_SQRT3;
	float norm2 = alpha * alpha + beta * beta;
	float common = fabsf(sample[0] + sample[1] + sample[2]);
	if (norm2 > d->peak2) {
		d->peak2 = norm2;
	}
	hfi_drive_t p = d->ticks >= d->settle ? d->command : (hfi_drive_t){.mode = HFI_FORCE};
	bool probe = p.mode == HFI_PROBE || p.mode == HFI_PROBE_FAST || p.mode == HFI_WIND;
	bool flux = operation == LAB_FLUX;
	float limit = (flux ? .96f : !probe ? .49f : d->start ? .68f : .90f) * d->cfg.current;
	if (!(bus >= 21.8f && bus <= 26.f && st->v_bus >= 21.8f && st->v_bus <= 26.f &&
			bus > c->l_min_vin && bus < c->l_max_vin &&
			c->lo_current_max >= d->cfg.current && -c->lo_current_min >= d->cfg.current &&
			limit < c->l_abs_current_max && norm2 <= limit * limit && common < hfi_lab_sum_limit(FAC_CURRENT1) &&
			fabsf(sample[0]) < limit + 1.f && fabsf(sample[1]) < limit + 1.f &&
			fabsf(sample[2]) < limit + 1.f)) {
		finish(LAB_LIMIT);
		return;
	}
	if (!d->ticks) {
		if (norm2 > 1.f || ticks_left(false) < 1800) {
			finish(LAB_NOT_IDLE);
			return;
		}
		mcpwm_foc_hfi_switch(true);
	}
	// V7 must write its pending half before reducing the last scan.
	compare_t applied = d->applied;
	if (v7 && !output(true, d->other, st->v_bus)) {
		return;
	}
	if (flux) {
		if (!v7) {
			float scale = bus * d->inv_top;
			float a = applied.v[0], b = applied.v[1], third = applied.v[2];
			float va = (2.f * a - b - third) * (scale / 3.f);
			float vb = (b - third) * (scale * ONE_BY_SQRT3);
			foc_flux_result result = foc_flux_step(&d->flux, bus, alpha, beta, va, vb, &d->other.x, &d->other.y);
			if (result != FLUX_MEASURING) {
				finish(result == FLUX_COMPLETE ? HFI_CAL_OK : HFI_CAL_WEAK);
				return;
			}
			st->i_abs = sqrtf(norm2);
			if (!output(false, d->other, st->v_bus)) {
				return;
			}
		}
		goto check_time;
	}
	hfi_sat_t *s = &d->sat;
	if (probe) {
		float duty[3];
		for (int i = 0; i < 3; i++) {
			duty[i] = applied.v[i] * d->inv_top;
		}
		hfi_sat_adc(s, &d->cfg, v7, sample, duty, bus);
		if (!v7) {
			hfi_sat_sample(s, &d->cfg);
		}
		if (!hfi_sat_active(s)) {
			finish(s->status == HFI_INCONCLUSIVE ? HFI_CAL_AMBIGUOUS : HFI_CAL_WEAK);
			return;
		}
		if (v7 && s->status == HFI_TRACKING) {
			d->snr = s->snr;
			d->saliency = s->saliency;
			if (operation == LAB_SCAN) {
				d->angle = s->angle;
				finish(HFI_CAL_OK);
				return;
			}
			if (!d->step && !track(d)) {
				finish(HFI_CAL_MOTION);
				return;
			}
			d->angle = s->angle;
		}
		if (!d->step && !d->start && d->ticks - d->settle >= LAB_SCAN_MS * d->samples_ms) {
			finish(LAB_TIMEOUT);
			return;
		}
	}
	if (!v7) {
		float id = p.id, iq = p.iq, phase = p.angle;
		if (probe) {
			phase = s->angle;
			alpha = s->current.x;
			beta = s->current.y;
			if (s->status != HFI_TRACKING) {
				id = iq = 0;
			} else if (!d->step) {
				id = s->id_target;
				iq = d->iq;
			}
		} else if (p.mode == HFI_ALIGN) {
			st->vq_int = 0.f;
		}
		if (!(fabsf(phase) < 7.f && fabsf(alpha) < c->l_abs_current_max && fabsf(beta) < c->l_abs_current_max &&
				id * id + iq * iq <= .5f * d->cfg.current * d->cfg.current)) {
			finish(LAB_LIMIT);
			return;
		}
		st->phase = phase;
		st->i_alpha = alpha;
		st->i_beta = beta;
		utils_fast_sincos_call(phase, &st->phase_sin, &st->phase_cos);
		st->id_target = id;
		st->iq_target = iq;
		bool fast = p.mode == HFI_PROBE_FAST || p.mode == HFI_FORCE_FAST || p.mode == HFI_WIND;
		if (fast) {
			pulse_gain(d, st);
		}
		st->max_duty = fast ? .42f : .08f;
		mcpwm_foc_hfi_pi();
		st->i_abs = sqrtf(norm2);
		st->duty_now = SIGN(st->vq) * NORM2_f(st->mod_d, st->mod_q) * m->p_duty_norm;
		float scale = st->v_bus * (2.f / 3.f);
		hfi_vec_t base = {st->mod_alpha_raw * scale, st->mod_beta_raw * scale};
		if (p.mode == HFI_DAMP) {
			base = (hfi_vec_t){0};
			st->vd_int = st->vq_int = st->duty_now = 0;
		}
		hfi_vec_t up = {0}, down = {0};
		if (probe) {
			float room = d->span * st->v_bus;
			if (room > 9.f) {
				room = 9.f;
			}
			room -= sqrtf(base.x * base.x + base.y * base.y);
			s->target = iq;
			hfi_sat_pulse(s, &d->cfg, room, &up, &down);
			if (!hfi_sat_active(s)) {
				finish(s->status == HFI_NO_ROOM ? LAB_LIMIT : HFI_CAL_WEAK);
				return;
			}
		}
		d->other = (hfi_vec_t){base.x + down.x, base.y + down.y};
		up.x += base.x;
		up.y += base.y;
		if (!output(false, up, st->v_bus)) {
			return;
		}
	} else if (d->step && d->ticks >= d->settle) {
		int k = (d->ticks - d->settle + 1) / 2;
		d->command = d->step(d->fixture, d->pattern, k);
		if (d->command.mode == HFI_END) {
			finish(HFI_CAL_OK);
			return;
		}
	}
check_time:
	if (ticks_left(v7) < 130) {
		finish(LAB_TIMING);
		return;
	}
	d->ticks++;
}

static unsigned guard(void) {
	if (cancelled) {
		return HFI_CAL_ABORTED;
	}
	if (mc_interface_get_fault() != FAULT_CODE_NONE || timeout_kill_sw_active() || IS_DRV_FAULT()) {
		return LAB_FAULT;
	}
	if (timeout_has_timeout() || chVTTimeElapsedSinceX(heartbeat) > MS2ST(350)) {
		return LAB_TIMEOUT;
	}
	return HFI_CAL_OK;
}

// Runs on the existing blocking command thread. The ADC owns all drive
// state between the two barriers, including the final PWM shutdown.
static __attribute__((cold)) bool execute(hfi_fixture_t *fixture, hfi_step_t step, void *pattern) {
	drive_t *d = fixture->context;
	motor_all_state_t *m = d->motor;
	d->ticks = d->start = 0;
	d->other = (hfi_vec_t){0};
	uint32_t mid = d->top / 2;
	d->applied = d->preload = (compare_t){{mid, mid, mid}};
	d->fixture = fixture;
	d->step = step;
	d->pattern = pattern;
	d->command = step ? step(fixture, pattern, 0) :
			(hfi_drive_t){.mode = operation == LAB_FLUX ? HFI_FORCE : HFI_PROBE};
	if (d->command.mode == HFI_END) {
		return false;
	}
	d->settle = d->command.mode == HFI_PROBE && d->sat.status == HFI_ACQUIRING ? 32 : 0;
	d->finish = operation == LAB_FLUX ? 3600 * d->samples_ms :
			step ? 1430 * d->samples_ms : operation == LAB_SCAN ?
			d->settle + LAB_SCAN_MS * d->samples_ms : 807 * d->samples_ms;
	d->error = guard();
	if (d->error) {
		return false;
	}
	if (mcpwm_foc_hfi_idle() != m || fabsf(mc_interface_get_rpm()) >= 10.f ||
			m->p_svm_top != drive.top || mc_interface_temp_fet_filtered() > 42.f) {
		d->error = LAB_NOT_IDLE;
		return false;
	}
	mcpwm_foc_hfi_duty(mid, mid, mid);
	chThdSleepMilliseconds(1);
	utils_sys_lock_cnt();
	systime_t t0 = chVTGetSystemTimeX();
	if (!cancelled && live(m) && TIM1->CCR1 == mid && TIM1->CCR2 == mid && TIM1->CCR3 == mid) {
		__DMB();
		hfi_lab_active = true;
	} else {
		d->error = HFI_CAL_ABORTED;
	}
	utils_sys_unlock_cnt();
	while (hfi_lab_active) {
		chThdSleepMilliseconds(1);
		unsigned error = guard();
		if (chVTTimeElapsedSinceX(t0) > MS2ST(d->finish / d->samples_ms + 12)) {
			error = LAB_TIMEOUT;
		}
		if (error) {
			utils_sys_lock_cnt();
			if (hfi_lab_active) {
				finish(error);
			}
			utils_sys_unlock_cnt();
		}
	}
	__DMB();
	// Give the undriven observer time to settle before the next test.
	if (operation == LAB_CALIBRATE && !d->error) {
		for (int i = 0; i < 24 && !d->error; i++) {
			chThdSleepMilliseconds(10);
			d->error = guard();
		}
	}
	return !d->error;
}

static __attribute__((cold)) unsigned prepare(drive_t *d) {
	const volatile mc_configuration *c = mc_interface_get_configuration();
	if (!supported(c) || timeout_get_timeout_msec() < 800 || timeout_get_timeout_msec() > 1500 ||
			timeout_get_brake_current() != 0.f) {
		return LAB_CONFIG;
	}
	if (mc_interface_get_state() != MC_STATE_OFF || mc_interface_try_input() || !mcpwm_foc_hfi_idle()) {
		return LAB_NOT_IDLE;
	}
	float bus = mc_interface_get_input_voltage_filtered();
	float temp = mc_interface_temp_fet_filtered();
	if (!(bus > 22.f && bus < 25.8f && temp > 10.f && temp < 42.f)) {
		return LAB_LIMIT;
	}
	hfi_cal_t cal = {0};
	bool move = operation == LAB_FORWARD || operation == LAB_REVERSE;
	if (move) {
		if (!has_profile(c)) {
			return LAB_NO_PROFILE;
		}
		cal.mode = c->foc_hfi_sat_mode - 1;
		cal.a = c->foc_hfi_sat_a;
		cal.b = c->foc_hfi_sat_b;
		cal.invert = c->foc_hfi_sat_invert;
	}
	d->motor = mcpwm_foc_hfi_idle();
	if (!d->motor) {
		return LAB_NOT_IDLE;
	}
	// Keep the shunt settling window in timer counts and all movement
	// and watchdog durations in milliseconds at both supported rates.
	d->samples_ms = (uint32_t)c->foc_f_zv / 1000;
	d->top = (SYSTEM_CORE_CLOCK / 1000) / d->samples_ms;
	d->inv_top = 1.f / d->top;
	d->span = (1.f - 2.f * LAB_MARGIN * d->inv_top) * ONE_BY_SQRT3;
	d->cfg = (hfi_settings_t){.dt = d->motor->p_dt,
			.ld = d->motor->p_ld, .lq = d->motor->p_lq, .flux = c->foc_motor_flux_linkage,
			.resistance = c->foc_motor_r, .deadtime = HW_DEAD_TIME_NSEC * 1e-9f};
	// The wire format stores tenths of an amp. Quantize before we fit
	// the profile. A change in available current must never rescale it.
	float room = min_f(9.f, d->span * bus);
	float ref_a = 10.f * hfi_sat_reference(&d->cfg, current_limit(c), .805f * room);
	float current = operation == LAB_FLUX ? current_limit(c) : move ? c->foc_hfi_sat_current :
			(ref_a >= 0.f ? (float)(int)ref_a : 0.f) * .1f;
	if (!(current >= 32.f * FAC_CURRENT1 && c->lo_current_max >= current && -c->lo_current_min >= current)) {
		return LAB_LIMIT;
	}
	d->cfg.current = current;
	if (fabsf((.5f * c->foc_f_zv) * d->cfg.dt - 1.f) > 1e-5f) {
		return LAB_CONFIG;
	}
	if (operation == LAB_FLUX) {
		// A V0-only frame supplies both halves. Reserve modulation
		// headroom for bus ripple and the shunt settling window.
		return foc_flux_begin(&d->flux, d->cfg.dt, current, .94f * room, d->cfg.ld,
				d->cfg.lq, d->cfg.flux, d->cfg.resistance) ? HFI_CAL_OK : LAB_CONFIG;
	}
	hfi_sat_defaults(&d->cfg, bus, cal);
	d->cfg.startup = min_f(d->cfg.startup, 7.9f);
	// Fit at the nominal probe level even if the user has reduced the
	// running carrier. Only the closed-loop moves use the saved tuning.
	if (move) {
		d->cfg.gain = c->foc_hfi_sat_gain;
		d->cfg.run_scale = c->foc_hfi_sat_scale;
		d->cfg.run *= d->cfg.run_scale;
	}
	d->cfg.run = min_f(7.9f, d->cfg.run);
	hfi_sat_init(&d->sat, cal);
	if (!hfi_sat_valid(&d->cfg, cal) ||
			!hfi_sat_tuning_valid(c->foc_hfi_sat_gain, c->foc_hfi_sat_scale)) {
		return LAB_CONFIG;
	}
	return HFI_CAL_OK;
}

__attribute__((cold)) void hfi_lab_execute(hfi_reply_t reply) {
	unsigned op = operation;
	if (!op) {
		return;
	}
	memset(&drive, 0, sizeof(drive));
	hfi_cal_t found = {0};
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	uint32_t t = DWT->CYCCNT;
	chThdSleepMilliseconds(25);
	unsigned code = DWT->CYCCNT == t ? LAB_TIMING : prepare(&drive);
	if (!code) {
		mc_interface_lock();
		hfi_fixture_t test = {.state = &drive.sat, .cfg = &drive.cfg, .execute = execute,
				.bus = mc_interface_get_input_voltage_filtered(), .context = &drive};
		if (op == LAB_CALIBRATE) {
			code = hfi_calibrate(&test, &found);
			if (!code && !hfi_sat_valid(&drive.cfg, found)) {
				code = HFI_CAL_UNSUPPORTED;
			}
		} else if (op == LAB_FLUX) {
			if (execute(&test, NULL, NULL) && !foc_flux_fit(&drive.flux, &found.a, &found.b)) {
				code = HFI_CAL_WEAK;
			}
		} else {
			execute(&test, NULL, NULL);
		}
		if (drive.error) {
			code = drive.error;
		} else if (!code) {
			code = guard();
		}
		mc_interface_unlock();
	}
	reply_status(reply, op, code ? LAB_FAILED : LAB_SUCCESS, code, &found);
	operation = LAB_STATUS;
}
