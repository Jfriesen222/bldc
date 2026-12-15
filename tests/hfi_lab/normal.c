// SPDX-License-Identifier: GPL-3.0-or-later
// Native V0 PI and V7 preload path. The plant alone sees true rotor angle.
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "hfi_foc.h"
static hfi_foc_t m_sat;
static bool hfi_lab_active;
static void mcpwm_foc_stop_pwm(bool second) {
	(void)second;
	fprintf(stderr, "Stopped, status %d\n", (int)m_sat.sat.status);
	abort();
}
#include "firmware.c"

static controller_t d;
static plant_t plant;

static void setup(float angle, int rate, int observer) {
	configure(&d, (setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
			.pm = .00245f, .max_current = 60.f, .f_zv = rate, .bus = 24.4f, .bandwidth = 2500.f,
			.start_count = 32}, 0.f);
	mc_configuration *c = &d.conf;
	c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c->foc_hfi_sat_mode = HFI_AXIS + 1;
	c->foc_hfi_sat_current = 31.f;
	c->foc_hfi_sat_a = .055321831f;
	c->foc_hfi_sat_gain = .30f;
	c->foc_hfi_sat_scale = 1.f;
	c->foc_current_kp = .03f;
	c->foc_current_ki = 50.f;
	c->foc_sl_erpm_hfi = 3000;
	c->foc_observer_type = observer;
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
	d.motor.m_gamma_now = 4.f * MCCONF_FOC_OBSERVER_GAIN * MCCONF_FOC_OBSERVER_GAIN_SLOW;
	d.motor.m_pwm_mode = FOC_PWM_ENABLED;
	hfi_foc_reset(&m_sat);
	plant = (plant_t){.m = {.r = .023315, .ld = 9.07e-6, .lq = 14.77e-6, .pm = .00245,
			.pairs = 7, .rated = 31, .inertia = .00026, .a30 = .027, .a12 = .0276,
			.a40 = .007, .a22 = .012, .a04 = .006, .damper = .035, .tau = 90e-6},
			.inv = {.bus = 24.4, .low_side = HFI_SAT_LOW_SIDE, .adc_step = .0805860758, .noise = .010, .dead = 360e-9,
			.diode = .75, .ron = .0018, .filter = 1.2e-6, .substeps = 2, .sample_delay = .37e-6,
			.slices = 5}, .friction = .00015, .coulomb = .003, .rng = 991};
	init_poles(&plant.inv, 1.);
	initialize(&plant, angle, 0);
}

static bool tick(bool v7, float target) {
	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = &d.conf;
	pwm_t preload = d.write;
	double raw[3];
	sample_adc(&plant, v7, raw);
	float abc[3] = {raw[0], raw[1], raw[2]};
	if (v7) {
		if (m_sat.injecting) {
			uint32_t duty[3];
			if (!hfi_foc_voltage(&m_sat, m, true, duty) ||
					!hfi_foc_seven(&m_sat, HFI_SAT_LOW_SIDE ? NULL : abc, st->v_bus, duty)) {
				return false;
			}
			d.write = (pwm_t){duty[0], duty[1], duty[2]};
		}
	} else {
		longest_zero(m, preload, false, abc[0], abc[1], abc[2]);
		if (!hfi_foc_sample(&m_sat, m, abc, st->v_bus, 360e-9f)) {
			return false;
		}
		if (!m_sat.injecting) {
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta, m->p_dt,
					&m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_phase_now_observer += m->m_pll_speed * m->p_dt * (.5f + c->foc_observer_offset);
			utils_norm_angle_rad(&m->m_phase_now_observer);
		}
		st->phase = m->m_phase_now_observer;
		utils_fast_sincos_better(st->phase, &st->phase_sin, &st->phase_cos);
		st->id_target = 0;
		st->iq_target = target;
		st->max_duty = c->l_max_duty;
		if (m_sat.injecting) {
			hfi_foc_limits(&m_sat, st, &st->id_target, &st->iq_target);
			assert(m_sat.locked || (!st->iq_target && !st->id_target));
		}
		control_current(m, m->p_dt);
		speed_update(m, st->phase);
	}
	switch_half(&plant, preload, m->p_svm_top, v7, 1. / c->foc_f_zv);
	return true;
}

static double error(void) {
	return remainder(d.motor.m_motor_state.phase - plant.x.theta, 2.0 * M_PI) * 180. / M_PI;
}

static void run(int rate, int direction, bool ramp, int observer) {
	setup(.81f * direction, rate, observer);
	plant.driven = true;
	int up = 0, down = 0, lock = 0;
	bool was = false;
	double worst = 0., rms = 0., crossing = 0.;
	int count = 0;
	for (int n = 0; n < (ramp ? rate * 3 / 5 : rate * 6 / 5); n++) {
		if (ramp) {
			plant.acceleration = n < rate / 20 ? 0 : n < rate / 4 ? 2500 * direction :
					n < rate * 7 / 20 ? 0 : n < rate * 11 / 20 ? -2500 * direction : 0;
		}
		float demand = n < rate * 3 / 10 ? 8.f : n < rate * 4 / 5 ? -9.f : 12.f;
		if (!tick(n & 1, demand * direction)) {
			fprintf(stderr, "halt %d s=%.6f status=%d err=%f\n", n, plant.time, m_sat.sat.status, error());
			abort();
		}
		if (!lock && m_sat.locked) lock = n;
		if (m_sat.observer != was) {
			if (was) down++; else up++;
			was = m_sat.observer;
			crossing = fmax(crossing, fabs(error()));
		}
		if (n > rate / 40 && !(n & 1)) {
			worst = fmax(worst, fabs(error()));
			rms += error() * error();
			count++;
		}
	}
	rms = sqrt(rms / count);
	printf("%dHz %s %d obs%d lock %.2fms switches %d/%d RMS %.2f worst %.2f crossing %.2f peak %.2f final iq %.2f\n",
			rate, ramp ? "ramp" : "hold", direction, observer, 1e3 * lock / rate, up, down,
			rms, worst, crossing, plant.max_current, plant.at.iq);
	fflush(stdout);
	assert(lock > 0 && lock < rate / 40);
	assert(!plant.outside && !plant.inv.early && plant.max_current < 35);
	if (ramp) {
		assert(up == 1 && down == 1 && crossing < 25 && worst < 40);
	} else {
		assert(!up && !down && worst < 15 && rms < 6 && direction * plant.at.iq > 9.);
	}
}

// No imposed motion. Torque must accelerate the inertia, carry the
// observer across a reversal, and restart HFI on the way through zero.
static void free_shaft(int rate, int direction) {
	setup(1.71f * direction, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	int changes = 0;
	double forward = 0., worst = 0.;
	for (int n = 0; n < rate * 3 / 5; n++) {
		bool was = m_sat.observer;
		assert(tick(n & 1, (n < rate / 5 ? 4.f : -4.f) * direction));
		changes += was != m_sat.observer;
		forward = fmax(forward, direction * plant.x.speed);
		if (n > rate / 40 && !(n & 1)) {
			worst = fmax(worst, fabs(error()));
		}
	}
	printf("%dHz free %d switches %d speed %.1f to %.1f rad/s worst %.2f peak %.2f\n",
			rate, direction, changes, forward, direction * plant.x.speed, worst, plant.max_current);
	fflush(stdout);
	assert(!plant.outside && !plant.inv.early && plant.max_current < 35);
	assert(changes == 3 && forward > 350 && direction * plant.x.speed < -350 && worst < 35);
}

// A falling speed crossing provides a pole. Slots and Curvature still
// have to measure their own reference before applying the torque request.
static void reenter(int rate, hfi_response_t mode, int direction) {
	setup(.8f, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	d.conf.foc_hfi_sat_mode = mode + 1;
	d.conf.foc_hfi_sat_b = .025f;
	d.motor.m_speed_est_fast = direction * 340.f;
	d.motor.m_phase_now_observer = .8f;
	assert(hfi_foc_sample(&m_sat, &d.motor, NULL, 24.4f, 360e-9f));
	assert(m_sat.observer && !m_sat.injecting);
	d.motor.m_speed_est_fast = direction * 200.f;
	if (!HFI_SAT_EXTENDED && mode != HFI_AXIS && mode != HFI_AXIS_SIX && mode != HFI_ECHO) {
		assert(!tick(false, direction * 5.f));
		return;
	}
	assert(tick(false, direction * 5.f));
	assert(!m_sat.observer && m_sat.injecting);
	bool settle = mode == HFI_SLOTS || mode == HFI_CURVATURE;
	assert(m_sat.sat.status == (settle ? HFI_SETTLING : HFI_TRACKING));
	assert(m_sat.locked == !settle);
	assert(d.motor.m_motor_state.iq_target == (settle ? 0.f : direction * 5.f));
}

int main(void) {
	for (int rate = 30000; rate <= 40000; rate += 10000) {
		for (int dir = -1; dir <= 1; dir += 2) {
			for (int mode = HFI_AXIS; mode <= HFI_AXIS_SIX; mode++) {
				reenter(rate, mode, dir);
			}
			free_shaft(rate, dir);
			run(rate, dir, false, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXV);
		}
	}
	setup(1.f, 30000, FOC_OBSERVER_MXV);
	d.conf.foc_hfi_sat_mode = 0;
	assert(!tick(false, 5.f));
	setup(.4f, 30000, FOC_OBSERVER_MXV);
	for (int i = 0; i < 40; i++) assert(tick(i & 1, 5.f));
	assert(!tick(false, 5.f) || !tick(false, 5.f));
	puts("Normal FOC HFI tests passed");
	return 0;
}
