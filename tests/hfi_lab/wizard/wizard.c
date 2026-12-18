// SPDX-License-Identifier: GPL-3.0-or-later
// Replay the stock wizard on a motor with no Hall sensors or encoder. No precomputed
// motor coefficients cross into the controller. Separate timer and plant state.
#ifdef WIZARD_BOARD
#include "wizard-factory.h"
#else
// The fleet contains high-voltage inverters. Keep the generic motor defaults.
#define MCCONF_L_MAX_VOLTAGE 900.0
#endif
#define main motor_test_main
#include "normal.c"
#undef main
#include "mechanics.h"
#include "appconf_default.h"
#include "foc_calibration.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "confgenerator.c"
#include "hfi_storage.h"

typedef struct {
	int edge, fault, clocks, elapsed, free_edges;
	float speed, release, peak, duty, r_target, ki;
	float current_limit, abs_limit, supply;
	double step;
	bool pulse, turning, coast, ripple;
} simulation_t;
static simulation_t sim;
static mc_configuration pool[8];
static int pool_pos;

static void configure_spin(const mc_configuration *conf) {
	motor_all_state_t *m = &d.motor;
	d.conf = *conf;
	m->m_conf = &d.conf;
	foc_precalc_svm(m, (unsigned)(168000000.f / d.conf.foc_f_zv));
	foc_precalc_values(m);
	m->m_motor_state.max_duty = d.conf.l_max_duty;
	if (m->m_state != MC_STATE_RUNNING) {
		unsigned mid = m->p_svm_top / 2;
		d.applied = d.write = (pwm_t){mid, mid, mid};
		m->m_duty_next_set = false;
		update_hfi_samples(d.conf.foc_hfi_samples, m);
	}
	if (conf->foc_f_zv == 10000.f && conf->foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS) {
		sim.ki = conf->foc_current_ki;
	}
}

static void drive_open(float amps, float rpm) {
	motor_all_state_t *m = &d.motor;
	sim.turning = true;
	sim.speed = RPM2RADPS_f(rpm);
	if (fabsf(amps) >= d.conf.cc_min_current || m->m_state == MC_STATE_RUNNING) {
		m->m_iq_set = fminf(d.conf.l_current_max * d.conf.l_current_max_scale, amps);
		m->m_state = MC_STATE_RUNNING;
		m->m_pwm_mode = FOC_PWM_ENABLED;
		m->m_control_mode = CONTROL_MODE_OPENLOOP;
	}
}

static void drive_pulse(float duty) {
	assert(duty == 0.f);
	sim.pulse = true;
	d.motor.m_state = MC_STATE_RUNNING;
	d.motor.m_pwm_mode = FOC_PWM_ENABLED;
	d.motor.m_control_mode = CONTROL_MODE_DUTY;
}

static void release_spin(void) {
	motor_all_state_t *m = &d.motor;
	if (sim.turning && !sim.coast) {
		sim.coast = true;
		sim.release = plant.x.speed;
		for (int i = 0; i < 3; i++)
			phase_voltage[i] = 0;
	}
	sim.pulse = false;
	m->m_state = MC_STATE_OFF;
	m->m_control_mode = CONTROL_MODE_NONE;
	m->m_pwm_mode = FOC_PWM_DISABLED;
	m->m_iq_set = 0.f;
	m->m_id_set = 0.f;
	m->m_motor_state.vd_int = 0.f;
	m->m_motor_state.vq_int = 0.f;
	m->m_duty_next_set = false;
	sim.free_edges = 0;
}

static void step_coast(motor_all_state_t *m) {
	double dt = 1. / d.conf.foc_f_zv;
	double theta = plant.x.theta + sim.free_edges * dt * plant.x.speed;
	double h = .18 * m->p_dt;
	vec_t a = terminal_flux(theta - .5 * h * plant.x.speed);
	vec_t b = terminal_flux(theta + .5 * h * plant.x.speed);
	terminal_sample((vec_t){(b.x - a.x) / h, (b.y - a.y) / h}, sim.step, false, 0.);
	sim.free_edges += 2;
	if (1000 * sim.free_edges >= d.conf.foc_f_zv) {
		open_circuit_ms(&plant);
		sim.free_edges -= (int)(d.conf.foc_f_zv / 1000);
	}
}

static void active_frame(motor_all_state_t *m, bool v7) {
	motor_state_t *st = &m->m_motor_state;
	pwm_t previous = d.write;
	double abc[3];
	sample_adc(&plant, v7, abc);
	if (sim.pulse) {
		interrupt_step(&d, v7, abc, plant.inv.bus, 0.f, 0.f);
	} else if (!v7) {
		if (sim.ripple) {
			plant.inv.bus = sim.supply * supply_ripple(plant.time);
			ema_step(&st->v_bus, plant.inv.bus, m->p_alpha_v_bus);
		}
		longest_zero(m, previous, false, abc[0], abc[1], abc[2]);
		if (sim.turning) {
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta, m->p_dt,
			                    &m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_openloop_angle += m->p_dt * sim.speed;
			utils_norm_angle_rad(&m->m_openloop_angle);
			st->phase = m->m_openloop_angle;
		} else {
			st->phase = m->m_phase_now_override;
		}
		utils_fast_sincos_better(st->phase, &st->phase_sin, &st->phase_cos);
		st->id_target = 0.f;
		st->iq_target = m->m_iq_set;
		st->max_duty = d.conf.l_max_duty;
		m->m_pwm_mode = FOC_PWM_ENABLED;
		control_current(m, m->p_dt);
		speed_update(m, st->phase);
	}
	switch_half(&plant, previous, m->p_svm_top, v7, 1. / d.conf.foc_f_zv);
	if (plant.outside || plant.inv.early || plant.inv.clipped || stopped || !isfinite(st->i_abs) ||
	    st->i_abs > d.conf.l_abs_current_max) {
		sim.fault = plant.outside ? 1 : plant.inv.early ? 2 : plant.inv.clipped ? 3 : stopped ? 4 : 5;
	}
	sim.peak = fmaxf(plant.max_current, sim.peak);
}

static void step_time(int ticks) {
	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	for (int i = 0; i < ticks && !sim.fault; i++) {
		sim.elapsed++;
		sim.clocks += (int)d.conf.foc_f_zv;
		while (sim.clocks >= 10000) {
			sim.clocks -= 10000;
			bool v7 = sim.edge++ & 1;
			if (m->m_state == MC_STATE_RUNNING)
				active_frame(m, v7);
			else if (sim.coast && !v7)
				step_coast(m);
			else
				continue;
			if (!v7) {
				float duty = NORM2_f(st->mod_d, st->mod_q) * m->p_duty_norm;
				st->duty_now = st->vq < 0.f ? -duty : duty;
				if (sim.turning)
					sim.duty = fmaxf(duty, sim.duty);
			}
		}
		if (sim.elapsed % 10)
			continue;
		if (m->m_state == MC_STATE_RUNNING) {
			m->m_samples.avg_current_tot += NORM2_f(st->id, st->iq);
			m->m_samples.avg_voltage_tot += NORM2_f(st->vd, st->vq);
			m->m_samples.sample_num++;
			if (m->m_phase_override)
				sim.r_target = m->m_iq_set;
		} else if (!sim.coast) {
			open_circuit_ms(&plant);
		}
		observer_gain();
	}
}
#define timeout_get_timeout_msec() 0
#define timeout_get_brake_current() 0.f
#define timeout_get_kill_sw_mode() KILL_SW_MODE_DISABLED
#define timeout_reset() ((void)0)
#define timeout_configure(x, y, z) ((void)(x), (void)(y), (void)(z))
#define mc_interface_lock() ((void)0)
#define mc_interface_unlock() ((void)0)
#define mc_interface_lock_override_once() ((void)0)
#define mc_interface_get_fault() (sim.fault)
#define mc_interface_get_configuration() (&d.conf)
#define mc_interface_set_configuration(c) configure_spin(c)
#define mc_interface_set_openloop_current(i, w) drive_open(i, w)
#define mc_interface_release_motor() release_spin()
#define mc_interface_wait_for_motor_release(x) ((void)0)
#define mc_interface_get_motor_thread() 1
#define mcpwm_foc_stop_pwm(m) release_spin()
#define mcpwm_foc_set_current(a) release_spin()
#define mc_interface_get_duty_cycle_now() (d.motor.m_motor_state.duty_now)
#define mcpwm_foc_get_duty_cycle_now() mc_interface_get_duty_cycle_now()
#define mcpwm_foc_get_id() (d.motor.m_motor_state.id)
#define mcpwm_foc_get_iq() (d.motor.m_motor_state.iq)
#define mcpwm_foc_get_vd() (d.motor.m_motor_state.vd)
#define timer_time_now() ((uint32_t)sim.elapsed)
#define timer_calc_diff(a, b) ((float)((b) - (a)) * .0001f)
#define mcpwm_foc_get_v_alpha() (d.motor.m_motor_state.v_alpha)
#define mcpwm_foc_get_v_beta() (d.motor.m_motor_state.v_beta)
#define mcpwm_foc_get_vq() (d.motor.m_motor_state.vq)
#define mcpwm_foc_get_phase_observer() RAD2DEG_f(d.motor.m_phase_now_observer)
#define mcpwm_foc_get_rpm() RADPS2RPM_f(d.motor.m_pll_speed)
#define mcpwm_foc_get_rpm_faster() RADPS2RPM_f(d.motor.m_speed_est_faster)
#define encoder_read_deg() 0.f
static mc_configuration *mempools_alloc_mcconf(void) {
	assert(pool_pos < (int)(sizeof(pool) / sizeof(*pool)));
	return &pool[pool_pos++];
}
#define mempools_free_mcconf(c) ((void)(c))
#define chThdSleepMilliseconds(n) step_time(10 * (n))
#define chThdSleep(n) step_time(n)
#define sincosf(a, s, c) (*(s) = sinf(a), *(c) = cosf(a))
static int no_sensors(int *result) {
	d.conf.foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	*result = 0;
	return FAULT_CODE_NONE;
}
#define wait_motor_stop(x) ((void)0)
#define wait_fault(x) (!sim.fault)
#define mc_interface_get_input_voltage_filtered() (d.motor.m_motor_state.v_bus)
#define mc_interface_select_motor_thread(x) ((void)(x))
#define mc_interface_temp_motor_filtered() (-100.f)
#define mcpwm_foc_dc_cal(s) 0
#define mcpwm_foc_set_configuration(c) configure_spin(c)
#define mcpwm_foc_set_duty(v) drive_pulse(v)
#define conf_general_autodetect_apply_sensors_foc(current, store, send, res)                             \
	((void)(store), (void)(send), no_sensors(res))
#define get_motor_now() (&d.motor)
#define stop_pwm_hw(m) release_spin()
#define HW_LIM_CURRENT (-sim.current_limit), sim.current_limit
#define HW_LIM_CURRENT_ABS 0.f, sim.abs_limit
#define HW_DEAD_TIME_NSEC (deadtime * 1.e9f)
#include "detect.inc"

// Apply the same limits as COMM_SET_MCCONF. Virtual controllers have
// their own power stage, with ranges derived from the modeled shunts.
#ifdef WIZARD_BOARD
#define HW_LIM_CURRENT_IN BOARD_HW_LIM_CURRENT_IN
#define HW_LIM_ERPM BOARD_HW_LIM_ERPM
#define HW_LIM_DUTY_MIN BOARD_HW_LIM_DUTY_MIN
#define HW_LIM_DUTY_MAX BOARD_HW_LIM_DUTY_MAX
#define HW_LIM_VIN BOARD_HW_LIM_VIN
#define HW_LIM_TEMP_FET BOARD_HW_LIM_TEMP_FET
#endif
#if HFI_SAT_LOW_SIDE
#define HW_HAS_DUAL_MOTORS
#endif
#include "wizard-limits.inc"

// Generic Li-ion usage in SetupWizardFoc.qml, including the cell-count
// suggestion and Utility::setBatteryCutCanFromCurrentConfig.
static void post_detection(mc_configuration *c, double supply) {
	c->si_battery_cells = supply > 39. && supply < 51. ? 12 : (int)ceil(supply / 4.2);
	c->l_battery_cut_start = 3.4 * c->si_battery_cells;
	c->l_battery_cut_end = 3.0 * c->si_battery_cells;
	if (c->foc_temp_comp)
		c->foc_openloop_rpm *= .5f;
	commands_apply_mcconf_hw_limits(c);
}

int main(void) {
	load_noise();
	load_map("data/lrk.bin");
	puts("motor,env,seed,board,angle,hz,loss,error,fault,probe,ki,r,ld,lq,limit,abs,pm,pm_true,pm_ratio,"
	     "spin,release,duty,peak,observer_gain,kp,current_ki,tracking_gain,scale,erpm,lsb,dead,bus,"
	     "seconds,wire");
	char line[256];
	while (fgets(line, sizeof(line), stdin)) {
		job_t j = {.method = "new", .profile = "hold", .volts = 1., .samples = 16};
		double loss;
		int open, closed, poles;
		float duty;
		if (sscanf(line, "%31s %31s %d %d %lf %lf %lf %d %d %d %f", j.motor, j.env, &j.seed, &j.board,
		           &j.angle, &j.freq, &loss, &open, &closed, &poles, &duty) != 11 ||
		    !(loss > 0. && loss <= 20000.) || !valid_rate(j.freq) || open <= 0 || closed <= 0 ||
		    poles <= 0 || poles > 255 || !(duty > 0.f && duty <= 1.f))
			return 2;
		bool drift = !strcmp(j.motor, "drift");
		if (drift)
			strcpy(j.motor, "skate");
		setup_t s = {0};
		plant = (plant_t){0};
		prepare(&j, &plant, &s);
		plant.driven = false;
		shaft_load(&plant, j.motor);
		initialize(&plant, j.angle * M_PI / 180., 0.);
		if (drift)
			strcpy(j.motor, "drift");
		deadtime = s.deadtime;
		plant.inv.dead = s.deadtime;
#ifdef WIZARD_BOARD
		const float limits[] = {BOARD_HW_LIM_CURRENT};
		const float abs_limits[] = {BOARD_HW_LIM_CURRENT_ABS};
		const float current = limits[1];
		const float absolute = abs_limits[1];
		const double full_scale = 3.3 * (BOARD_VIN_R1 + BOARD_VIN_R2) / BOARD_VIN_R2;
#else
		const float current = 1300.f * plant.inv.adc_step;
		const float absolute = 1950.f * plant.inv.adc_step;
		const double full_scale = fmax(3.3 * 41.2 / 2.2, 1.18 * plant.inv.bus);
#endif
		sim = (simulation_t){.supply = plant.inv.bus,
		                     .step = full_scale / 4095.,
		                     .current_limit = current,
		                     .abs_limit = absolute,
		                     .ripple = stress_supply(&j)};
		pool_pos = 0;
		stopped = false;
		hfi_foc_reset(&m_sat);
		memset(&d, 0, sizeof(d));
		d.motor.m_state = MC_STATE_OFF;
		d.motor.m_pwm_mode = FOC_PWM_DISABLED;
		d.motor.m_motor_state.v_bus = sim.supply;
		d.algo = CLASSIC;
		d.three = true;
		d.adc_step = plant.inv.adc_step;
		d.cfg.low_side = HFI_SAT_LOW_SIDE;
		d.next_worker = .0005;
		mc_configuration *c = &d.conf;
		confgenerator_set_defaults_mcconf(c);
		// Generic usage, with the speed and pole count supplied by the wizard.
		c->foc_openloop_rpm = open;
		c->si_motor_poles = poles;
		c->foc_sl_erpm = closed;
		c->l_duty_start = duty;
		c->foc_f_zv = j.freq;
		commands_apply_mcconf_hw_limits(c);
		configure_spin(c);
		int result = conf_general_detect_apply_all_foc(loss, true, true);
		uint8_t wire[HFI_MCCONF_LEN];
		if (!result) {
			post_detection(c, sim.supply);
			hfi_storage_pack(c);
			assert(hfi_storage_unpack(c, sizeof(*c)));
			assert(confgenerator_serialize_mcconf(wire, c) == sizeof(wire));
			if (!confgenerator_deserialize_mcconf(wire, c))
				result = -21;
		}
		printf("%s,%s,%d,%d,%.9g,%.9g,%.9g,%d,%d,%.8g,%.8g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.7g,"
		       "%.8g,%.8g,%.8g,%.8g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.6g,",
		       j.motor, j.env, j.seed, j.board, j.angle, j.freq, loss, result, sim.fault, sim.r_target,
		       sim.ki, result ? 0.f : c->foc_motor_r,
		       result ? 0.f : c->foc_motor_l - .5f * c->foc_motor_ld_lq_diff,
		       result ? 0.f : c->foc_motor_l + .5f * c->foc_motor_ld_lq_diff,
		       result ? 0.f : c->l_current_max, result ? 0.f : c->l_abs_current_max,
		       result ? 0.f : c->foc_motor_flux_linkage, plant.m.pm,
		       result ? 0. : c->foc_motor_flux_linkage / plant.m.pm, sim.speed, sim.release, sim.duty,
		       sim.peak, c->foc_observer_gain, c->foc_current_kp, c->foc_current_ki, c->foc_hfi_sat_gain,
		       c->foc_hfi_sat_scale, c->foc_sl_erpm_hfi, plant.inv.adc_step, s.deadtime * 1.e9,
		       sim.supply, sim.elapsed / 10000.);
		if (!result) {
			for (unsigned i = 0; i < sizeof(wire); i++)
				printf("%02x", wire[i]);
		}
		putchar('\n');
		fflush(stdout);
	}
}
