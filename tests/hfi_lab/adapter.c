// SPDX-License-Identifier: GPL-3.0-or-later
// Host test of the calibration drive. The timer, bridge, USB and RTOS are
// stand-ins. The estimator, calibration, PI, modulation and protocol are
// production C. No ports are opened. With phase shunts it is the MK3:
// one motor, and three recorded ADC scans that use the original offset
// calibration and include every V0 and V7 sample. With low-side shunts it
// is the DUET XS60: two motors on TIM1 and TIM8, and no V7 current.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "foc_calibration.h"
#include "hfi_calibration.h"
#include "foc_flux_calibration.h"
#include "buffer.h"

// Normal FOC reads the same run-time state that the drive borrows.
#ifdef HW_HAS_DUAL_MOTORS
#define MOTORS 2
// The XS60 dead time.
static float series_dead = 200.f;
#define HW_DEAD_TIME_NSEC series_dead
static hfi_foc_t m_sat[2];
typedef struct {
	uint16_t pwm[3];
	bool staged;
	bool odd;
} hfi_subrate_t;
static hfi_subrate_t m_sat_sub[2];
static motor_all_state_t m_motor_2;
#define CURRENT_FILTER_ON_M2() ((void)0)
#define CURRENT_FILTER_OFF_M2() ((void)0)
#define ADC_V_L4_VOLTS ADC_V_L1_VOLTS
#define ADC_V_L5_VOLTS ADC_V_L2_VOLTS
#define ADC_V_L6_VOLTS ADC_V_L3_VOLTS
#else
#define MOTORS 1
static float series_dead = 360.f;
#define HW_DEAD_TIME_NSEC series_dead
static hfi_foc_t m_sat;
#endif
// Only an injecting estimator stops PWM from the current loop. A stopped
// motor's estimator never injects.
static void hfi_stop(bool second, hfi_status_t reason) {
	(void)second;
	(void)reason;
	abort();
}
#include "firmware.c"
#include "cases.h"

static controller_t boards[MOTORS], *board = boards;
static plant_t plant;
typedef struct {
	unsigned CNT, ARR, CR1, CCR1, CCR2, CCR3;
} tim_t;
static tim_t timer[2];
static struct {
	unsigned DEMCR, CTRL, CYCCNT;
} dwt;
static unsigned ms, starts, stops, scan_pos, thread = 1, drv_reads[2];
static float adc[3], supply;
static bool simulated, motor_locked, kill, timed_out, drv[2], reply_locked;
static mc_fault_code fault;
static double seen_theta;
static unsigned char response[44];
enum { NORMAL, STUCK, NO_SIGNAL, CANCEL, UNPLUG, LATE, OVERCURRENT, UNBALANCED, FAULTED, KILLED, NO_ISR, ORDER,
	MODEL, TRIPPED, SAG, PEER, APP_TIMEOUT, ESTOP, QUEUED_ESTOP, BRAKE_STOP, BRAKE_CURRENT,
	CUTOFF, CUTOFF_V7, CUTOFF_BEFORE_ARM };
static int event;

// No compare value can reach this, so a write to the idle timer shows.
#define UNTOUCHED 1U
#define TIM1 (&timer[0])
#define TIM8 (&timer[1])
#define DWT (&dwt)
#define CoreDebug (&dwt)
#define TIM_CR1_DIR 1
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
#define SYSTEM_CORE_CLOCK 168000000
#define FOC_CCMRAM
#define __DMB() ((void)0)
#define chVTGetSystemTimeX() ms
#define chVTTimeElapsedSinceX(t) (ms - (t))
#define MS2ST(t) (t)
#define GET_INPUT_VOLTAGE() supply
#define IS_DRV_FAULT() drv_fault(0)
#define IS_DRV_FAULT_2() drv_fault(1)
#define GET_CURRENT1() adc[0]
#define GET_CURRENT2() adc[1]
#define GET_CURRENT3() adc[2]
// The MK3 shunt step, also that of the XS60.
static float series_step = .0805860758f, series_bus;
static bool series_tone;
#define FAC_CURRENT series_step
#define FAC_CURRENT1 FAC_CURRENT
#define FAC_CURRENT2 FAC_CURRENT
#define FAC_CURRENT3 FAC_CURRENT
#define mc_interface_get_configuration() (&board->conf)
#define mc_interface_get_input_voltage_filtered() supply
#define mc_interface_get_fault() fault
#define mc_interface_get_state() board->motor.m_state
#define mc_interface_get_motor_thread() thread
#define mc_interface_try_input() motor_locked
#define mc_interface_get_rpm() (simulated ? RADPS2RPM_f(board->motor.m_pll_speed) : 0.f)
#define mc_interface_lock() (motor_locked = true)
#define mc_interface_unlock() (motor_locked = false)
#define mc_interface_temp_fet_filtered() 25.f
#define timeout_kill_sw_active() kill
#define timeout_has_timeout() timed_out
#define timeout_reset() (timed_out = false)
#define timeout_get_brake_current() 5.f
#define utils_read_hall(...) 2

static bool drv_fault(int i) {
	drv_reads[i]++;
	return drv[i];
}

// The reply precedes the unlock. Record whether the motor was locked.
static void comm_usb_send_packet(unsigned char *data, unsigned len) {
	assert(len == sizeof(response));
	memcpy(response, data, len);
	reply_locked = motor_locked;
}

static void other_port(unsigned char *data, unsigned len) {
	comm_usb_send_packet(data, len);
}

static void chThdSleepMilliseconds(unsigned delay);

// With the bridge off the firmware reads speed from its observer on the
// phase voltages. A separate generator leaves the current noise unchanged.
static uint32_t voltage_noise;
static void undriven_ms(void) {
	motor_all_state_t *m = &board->motor;
	const double step = fmax(3.3 * 41200. / 2200., 1.8 * plant.inv.bus) / 4095.;
	const int n = round(.001 / m->p_dt);
	const double w = plant.x.speed, emf = plant.m.pm * w;
	for (int k = 1 - n; k <= 0; k++) {
		double theta = plant.x.theta + k * w * m->p_dt, v[3];
		phase_currents((vec_t){-sin(theta) * emf, cos(theta) * emf}, v);
		double clamp = fmin(0., fmin(v[0], fmin(v[1], v[2])) + .18);
		for (int i = 0; i < 3; i++) {
			double offset = .5 - .5 * i + random_signed(&voltage_noise);
			phase_voltage[i] = step * fmax(0., fmin(4095., round((v[i] - clamp) / step + offset)));
		}
		control_loop_off(m, m->p_dt, false);
		speed_update(m, m->m_motor_state.phase);
	}
}
// The host motor factory and the private driver routine share a name.
#define prepare prepare_drive
#define m_motor_1 boards[0].motor
#define m_motor_2 boards[1].motor
#include "adapter.inc"
#undef m_motor_1
#undef m_motor_2
#undef prepare

#ifdef HW_HAS_PHASE_SHUNTS
static unsigned capture[3][194][7];
#endif

static unsigned unit_of(const motor_all_state_t *m) {
	for (unsigned i = 0; i < MOTORS; i++) {
		if (m == &boards[i].motor) {
			return i;
		}
	}
	abort();
}

static bool bridge_idle(const motor_all_state_t *m) {
	return m->m_state == MC_STATE_OFF && m->m_pwm_mode == FOC_PWM_DISABLED && !m->m_phase_override;
}

motor_all_state_t *mcpwm_foc_hfi_idle(void) {
	for (unsigned i = 0; i < MOTORS; i++) {
		if (!bridge_idle(&boards[i].motor)) {
			return NULL;
		}
	}
	return &boards[thread - 1].motor;
}

const motor_all_state_t *mcpwm_foc_hfi_peer(const motor_all_state_t *m) {
#ifdef HW_HAS_DUAL_MOTORS
	return &boards[!unit_of(m)].motor;
#else
	unit_of(m);
	return NULL;
#endif
}

hfi_foc_t *mcpwm_foc_hfi_state(const motor_all_state_t *m) {
#ifdef HW_HAS_DUAL_MOTORS
	return &m_sat[unit_of(m)];
#else
	unit_of(m);
	return &m_sat;
#endif
}

void mcpwm_foc_hfi_switch(motor_all_state_t *m, bool enabled) {
	assert(motor_locked && m == &board->motor);
	if (enabled) {
		assert(m->m_state == MC_STATE_OFF);
		starts++;
		scan_pos = 0;
	} else {
		stops++;
	}
	m->m_control_mode = enabled ? CONTROL_MODE_OPENLOOP_PHASE : CONTROL_MODE_NONE;
	m->m_state = enabled ? MC_STATE_RUNNING : MC_STATE_OFF;
	m->m_phase_override = enabled;
	m->m_motor_released = !enabled;
	m->m_pwm_mode = enabled ? FOC_PWM_ENABLED : FOC_PWM_DISABLED;
	m->m_motor_state.vd_int = m->m_motor_state.vq_int = 0;
}

void mcpwm_foc_hfi_duty(const motor_all_state_t *m, uint32_t a, uint32_t b, uint32_t c) {
	assert(m == &board->motor);
	tim_t *t = &timer[unit_of(m)];
	uint32_t last = t->ARR - 960;
	if (!a && !b && !c) {
		assert(operation == CAL_CALIBRATE && drive.command.mode == HFI_END);
		assert(drive.ticks < drive.brake_until && drive.brake_until < drive.finish);
	} else {
		assert(a >= 960 && b >= 960 && c >= 960 && a <= last && b <= last && c <= last);
	}
	t->CCR1 = a;
	t->CCR2 = b;
	t->CCR3 = c;
}

void mcpwm_foc_hfi_pi(motor_all_state_t *m) {
	assert(m == &board->motor);
	assert(fabsf(m->m_motor_state.id_target) <= .40f * drive.cfg->current);
	assert(fabsf(m->m_motor_state.iq_target) <= (operation == CAL_CALIBRATE ? .68f * drive.cfg->current : 5.f));
	drive_pi(m);
}

// Step the interrupts while the actual blocking driver is asleep.
static void chThdSleepMilliseconds(unsigned delay) {
	tim_t *tim = &timer[thread - 1], *idle = &timer[2 - thread];
	while (delay--) {
		if (event == CUTOFF_BEFORE_ARM && motor_locked && !foc_calibration_motor) {
			board->conf.lo_in_current_max = 0.f;
		}
		// Between calibration stages the bridge is off for 240 ms.
		// Decay shaft speed under friction and relax the windings.
		if (simulated && operation == CAL_CALIBRATE && !foc_calibration_motor && stops) {
			open_circuit_ms(&plant);
			undriven_ms();
		}
		ms++;
		if (event != UNPLUG && ms % 100 == 0) {
			foc_calibration_alive(comm_usb_send_packet);
		}
		for (unsigned k = 0; k < (unsigned)board->conf.foc_f_zv / 1000; k++) {
			dwt.CYCCNT += tim->ARR;
			if (!foc_calibration_motor || event == NO_ISR) {
				continue;
			}
			int n = drive.ticks;
			bool inject = n == (event == CUTOFF_V7 ? 45 : 44);
			bool v7 = n & 1;
			tim->CR1 = v7 ? 0 : TIM_CR1_DIR;
			tim->CNT = v7 ? 800 : tim->ARR - 800;
			if (MOTORS > 1) {
				// The other timer leaves no time in this half.
				idle->CR1 = v7 ? TIM_CR1_DIR : 0;
				idle->CNT = 0;
			}
			float amps[3] = {0};
			for (int j = 0; j < 3; j++) {
				adc[j] = board->conf.foc_offsets_current[j];
			}
			if (simulated) {
				double sample[3];
				if (series_tone) {
					plant.inv.bus = supply = series_bus * supply_ripple(plant.time);
				}
				sample_adc(&plant, v7, sample);
				for (int j = 0; j < 3; j++) {
					amps[j] = sample[j];
					adc[j] += amps[j] / FAC_CURRENT;
				}
#ifdef HW_HAS_PHASE_SHUNTS
			// These 30 kHz recordings begin at the directional sweep. Feed
			// a neutral input through the new range check first.
			} else if (operation == CAL_CALIBRATE && board->conf.foc_f_zv == 30000 && n >= (int)drive.settle &&
					drive.command.mode == HFI_PROBE && drive.est->sat.sweep.scale && (scan_pos || !v7) &&
					drive.est->sat.status == HFI_ACQUIRING && scan_pos < 194 && event != NO_SIGNAL) {
				unsigned scan = event == STUCK ? 0 : starts - 1;
				assert(scan < 3);
				const unsigned *row = capture[scan][scan_pos++];
				for (int j = 0; j < 3; j++) {
					adc[j] = row[j];
					amps[j] = (adc[j] - board->conf.foc_offsets_current[j]) * FAC_CURRENT;
					drive.applied.v[j] = row[3 + j];
				}
				supply = row[6] * (3.3f / 4095) * (41200.f / 2200);
#endif
			}
			bool braking = drive.command.mode == HFI_END && !v7 && !tim->CCR1 && !tim->CCR2 && !tim->CCR3;
			if (braking && event == BRAKE_CURRENT) {
				amps[0] = 40.f;
			}
			if (inject || (braking && event == BRAKE_STOP)) {
				if (event == CANCEL || event == BRAKE_STOP) {
					const uint8_t stop[] = {'H', 'F', 'I', 1, CAL_STOP};
					assert(!foc_calibration_request(stop, 5, comm_usb_send_packet, true));
				}
				if (event == LATE) tim->CNT = 240;
				if (event == ORDER) v7 = !v7;
				if (event == OVERCURRENT) amps[0] = 40.f;
				if (event == UNBALANCED) {
					amps[0] = amps[1] = amps[2] = 1.51f;
				}
				if (event == FAULTED) drv[thread - 1] = true;
				if (event == TRIPPED) fault = FAULT_CODE_ABS_OVER_CURRENT;
				if (event == ESTOP) assert(foc_calibration_allow(COMM_MOTOR_ESTOP));
				if (event == KILLED) kill = true;
				if (event == APP_TIMEOUT) timed_out = true;
				if (event == SAG) supply *= .88f;
				if (event == CUTOFF || event == CUTOFF_V7) board->conf.lo_in_current_max = 0.f;
#ifdef HW_HAS_DUAL_MOTORS
				if (event == PEER) boards[2 - thread].motor.m_state = MC_STATE_RUNNING;
#endif
			}
			pwm_t preload = {tim->CCR1, tim->CCR2, tim->CCR3};
			float angle = drive.angle;
			// Low-side shunts have no current at V7. Phase shunts read
			// it in the drive.
			foc_calibration_adc(v7, v7 ? NULL : amps);
			if (simulated && drive.angle != angle) {
				seen_theta = plant.x.theta;
			}
			if (simulated && foc_calibration_motor) {
				switch_half(&plant, preload, tim->ARR, v7, 1. / board->conf.foc_f_zv);
			}
		}
	}
}

static void job(int op, int test, int result, int expected_starts) {
	unsigned char request[] = {'H', 'F', 'I', 1, op};
	kill = timed_out = drv[0] = drv[1] = reply_locked = false;
	fault = FAULT_CODE_NONE;
	starts = stops = drv_reads[0] = drv_reads[1] = 0;
	supply = test == MODEL ? plant.inv.bus : 24.4f;
	event = test;
	voltage_noise = 7919;
	// Without recorded scans, low-side faults are injected on the plant.
	simulated = test == MODEL || (MOTORS > 1 && test != NO_SIGNAL);
	memset(response, 0, sizeof(response));
	assert(foc_calibration_request(request, sizeof(request), comm_usb_send_packet, false));
	assert(!foc_calibration_request(request, sizeof(request), comm_usb_send_packet, true));
	assert(response[7] == CAL_NOT_IDLE);
	if (test == QUEUED_ESTOP) assert(foc_calibration_allow(COMM_MOTOR_ESTOP));
	foc_calibration_execute(comm_usb_send_packet);
	const motor_all_state_t *m = &board->motor;
	assert(!motor_locked && !foc_calibration_motor && operation == CAL_STATUS && bridge_idle(m));
	assert(response[0] == 160 && !memcmp(response + 1, request, sizeof(request)));
	if (result < 0) {
		result = response[7];
	}
	if (response[7] != result || (expected_starts >= 0 && starts != (unsigned)expected_starts)) {
		fprintf(stderr, "motor %u op %d test %d result %u expected %d starts %u stops %u\n",
				thread, op, test, response[7], result, starts, stops);
		abort();
	}
	assert(response[6] == (result ? CAL_FAILED : CAL_SUCCESS));
	if (result && op == CAL_CALIBRATE) assert(response[8] == 0);
	// A started test reports before it releases the motor.
	assert(stops >= starts && (!starts || reply_locked));
	if (MOTORS > 1) {
		// Only the selected motor's timer and gate driver are used.
		const tim_t *idle = &timer[2 - thread];
		assert(idle->CCR1 == UNTOUCHED && idle->CCR2 == UNTOUCHED && idle->CCR3 == UNTOUCHED);
		assert(!drv_reads[2 - thread] && (!starts || drv_reads[thread - 1]));
	}
}

static void setup_board(setup_t s) {
	for (unsigned i = 0; i < MOTORS; i++) {
		controller_t *b = &boards[i];
		configure(b, s, 0);
		timer[i] = (tim_t){.ARR = SYSTEM_CORE_CLOCK / (unsigned)s.f_zv, .CCR1 = UNTOUCHED, .CCR2 = UNTOUCHED,
				.CCR3 = UNTOUCHED};
		b->motor.m_state = MC_STATE_OFF;
		mc_configuration *c = &b->conf;
		c->motor_type = MOTOR_TYPE_FOC;
		c->foc_offsets_current[0] = 2049.15894f;
		c->foc_offsets_current[1] = 2049.85303f;
		c->foc_offsets_current[2] = 2050.64893f;
		c->lo_current_max = s.max_current;
		c->lo_in_current_max = s.max_current;
		c->l_current_min = c->lo_current_min = -s.max_current;
		c->l_current_max_scale = c->l_current_min_scale = 1.f;
		c->l_min_vin = 8.f;
		c->l_max_vin = 55.f;
		c->l_temp_fet_start = 85.f;
		c->l_abs_current_max = 100.f;
		c->foc_hfi_sat_gain = .30f;
		c->foc_hfi_sat_scale = 1.f;
	}
	board = &boards[thread - 1];
}

// Electrical scale and shunts of the board under test.
static inverter_t bench_inverter(int substeps, int slices) {
	return (inverter_t){.bus = 24.4, .low_side = MOTORS > 1, .adc_step = FAC_CURRENT, .noise = .010,
			.dead = HW_DEAD_TIME_NSEC * 1e-9, .diode = .75, .ron = .0018, .filter = 1.2e-6,
			.substeps = substeps, .sample_delay = .37e-6, .slices = slices};
}

// On the low-side plant the round-magnet winding ends at the current
// guard or as ambiguous, so the selection matrix runs on phase shunts.
#ifdef HW_HAS_PHASE_SHUNTS
// Exercise the actual USB selection and its board limits. Supply only
// nameplate and electrical parameters. The expected result stays here.
static void select_response(int rate, const char *name, int expected, float amps, double scale) {
	job_t j = {.method = "new", .env = "adc10", .profile = "hold", .freq = 1, .volts = 1, .gain = .3, .seed = 68};
	snprintf(j.motor, sizeof(j.motor), "%s", name);
	setup_t s;
	prepare(&j, &plant, &s);
	machine_t *m = &plant.m;
	// Scale an analytic winding and its load together. In the ideal
	// circuit the voltage, flux and trajectory would be unchanged.
	// Keep the same real shunts, ADC resolution, offsets and inverter.
	m->rated *= scale;
	m->inertia *= scale;
	m->r /= scale;
	m->ld /= scale;
	m->lq /= scale;
	plant.inv = bench_inverter(1, 4);
	plant.driven = false;
	plant.friction = m->inertia < .00001 ? .000012 : .00015;
	plant.coulomb = .012 * 1.5 * m->pm * m->pairs * amps;
	init_poles(&plant.inv, 1.);
	initialize(&plant, .61, 0);
	setup_board((setup_t){.algo = RESEARCH, .r = m->r, .ld = m->ld, .lq = m->lq, .pm = m->pm,
			.max_current = amps, .bus = 24.4f, .f_zv = rate, .bandwidth = 1000});
	board->conf.l_abs_current_max = fminf(160.f, 1.5f * amps);
	unsigned start = ms;
	job(CAL_CALIBRATE, MODEL, HFI_CAL_OK, -1);
	int32_t i = 12;
	float a = buffer_get_float32_auto(response, &i);
	float b = buffer_get_float32_auto(response, &i);
	float ref = buffer_get_float32_auto(response, &i);
	printf("Motor %u %d Hz calibration %s %.1f A -> %u, a %.5f b %.5f (%u ms)\n", thread, rate, name,
			(double)ref, response[8], a, b, ms - start);
	assert(fabsf(ref - amps) < .01f && plant.max_current < amps);
	fflush(stdout);
	assert(response[8] == expected + 1 && isfinite(a) && isfinite(b));
	assert(starts && ms - start < 15000 && !plant.outside && !plant.inv.early);
}
#endif

static void packet_check(void) {
	// Enumerate the settings wire format, including a limit just below
	// each tenth that rounds up when multiplied by ten.
	for (int i = 1; i <= INT16_MAX; i++) {
		float amps = i / 10.f;
		assert(reference_current(amps) == amps);
		assert(reference_current(nextafterf(amps, 0.f)) == (i - 1) / 10.f);
		assert(reference_current(nextafterf(amps, INFINITY)) == (i == INT16_MAX ? 0.f : amps));
	}
	assert(reference_current(NAN) == 0.f);
	assert(reference_current(INFINITY) == 0.f);
	assert(reference_current(-1.f) == 0.f);
	assert(reference_current(0.f) == 0.f);
	for (unsigned id = 0; id <= UINT8_MAX; id++) {
		operation = CAL_STATUS;
		cancelled = false;
		assert(foc_calibration_allow(id) && !cancelled);
		operation = CAL_CALIBRATE;
		bool read = id == COMM_ALIVE || id == COMM_GET_VALUES || id == COMM_GET_VALUES_SELECTIVE ||
				id == COMM_GET_VALUES_SETUP || id == COMM_GET_VALUES_SETUP_SELECTIVE ||
				id == COMM_GET_MCCONF || id == COMM_GET_APPCONF || id == COMM_FW_VERSION || id == COMM_FW_INFO ||
				id == COMM_FORWARD_CAN;
		bool stop = id == COMM_MOTOR_ESTOP || id == COMM_SET_CURRENT || id == COMM_SET_CURRENT_REL ||
				id == COMM_SET_CURRENT_BRAKE || id == COMM_SET_HANDBRAKE || id == COMM_SET_RPM ||
				id == COMM_SET_DUTY || id == COMM_SET_POS;
		assert(foc_calibration_allow(id) == (read || id == COMM_MOTOR_ESTOP));
		assert(cancelled == stop);
	}
	operation = CAL_STATUS;
	cancelled = false;
}

// The bench moves are retired, and only this controller's own USB port
// may start a test. Neither reserves the drive.
static void refused(void) {
	const unsigned char ops[] = {2, 3, 4, 7, 255};
	for (unsigned k = 0; k <= sizeof(ops); k++) {
		bool port = k == sizeof(ops);
		for (int busy = 0; busy < 2 && (!port || !busy); busy++) {
			unsigned char op = port ? CAL_CALIBRATE : ops[k];
			unsigned char r[] = {'H', 'F', 'I', 1, op};
			memset(response, 0, sizeof(response));
			assert(!foc_calibration_request(r, 5, port ? other_port : comm_usb_send_packet, busy));
			assert(operation == CAL_STATUS && !cancelled);
			assert(response[0] == 160 && !memcmp(response + 1, r, 5));
			assert(response[6] == CAL_FAILED && response[7] == HFI_CAL_UNSUPPORTED);
		}
	}
	const unsigned char flux[] = {'H', 'F', 'I', 1, CAL_FLUX};
	assert(!foc_calibration_request(flux, 5, other_port, false));
	assert(operation == CAL_STATUS && response[7] == HFI_CAL_UNSUPPORTED);
	assert(!starts);
}

// Electrical scale from the 6374. Inertia, friction, higher
// derivatives and switching parasitics are assumptions.
static void setup_skate(void) {
	plant = (plant_t){.m = {.r = .023315, .ld = 9.07e-6, .lq = 14.77e-6, .pm = .00245,
				.pairs = 7, .rated = 31, .inertia = .00026, .a30 = .027, .a12 = .0276,
				.a40 = .007, .a22 = .012, .a04 = .006, .damper = .035, .tau = 90e-6},
			.inv = bench_inverter(2, 8), .friction = .00015, .coulomb = .003, .rng = 991};
	init_poles(&plant.inv, 1.);
	initialize(&plant, .6, 0);
}

static void setup_6374(int rate) {
	setup_board((setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
			.pm = .00245f, .max_current = 31.f, .f_zv = rate, .bus = 24.4f, .bandwidth = 2500.f});
	for (unsigned i = 0; i < MOTORS; i++) {
		boards[i].conf.foc_current_kp = .03f;
		boards[i].conf.foc_current_ki = 50.f;
	}
}

// Budget the longest reposition and every V0 sample of a repeated
// scan. A zero command exercises the real ISR timeout and release path
// independently of which models happen to need all those samples.
static hfi_drive_t long_step(hfi_fixture_t *d, void *pattern, int k) {
	(void)d;
	return (hfi_drive_t){.mode = k < *(int *)pattern ? HFI_FORCE : HFI_END};
}

static void test_scan_watchdog(void) {
	const int rates[] = {20000, 23000, 30000, 40000};
	for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
		setup_6374(rates[i]);
		supply = 24.4f;
		simulated = false;
		event = NORMAL;
		starts = stops = 0;
		reserve(CAL_CALIBRATE);
		memset(&drive, 0, sizeof(drive));
		assert(prepare_drive(&drive) == HFI_CAL_OK);
		mc_interface_lock();
		hfi_fixture_t fixture = {.context = &drive};
		int n = (int)ceilf(1.374f / drive.cfg->dt) + 1024;
		assert(execute(&fixture, long_step, &n));
		assert(starts == 1 && stops == 1 && bridge_idle(&board->motor));
		assert(drive.ticks >= drive.brake_until && drive.ticks < drive.finish);
		// An unbounded step must still time out and release the bridge.
		n = INT32_MAX;
		assert(!execute(&fixture, long_step, &n) && drive.error == CAL_TIMEOUT);
		assert(starts == 2 && stops == 2 && bridge_idle(&board->motor));
		mc_interface_unlock();
		operation = CAL_STATUS;
	}
	starts = stops = 0;
}

static void test_brake(void) {
	for (int i = 0; i < MOTORS; i++) {
		motor_all_state_t *m = &boards[i].motor;
		m->m_state = MC_STATE_RUNNING;
		m->m_control_mode = CONTROL_MODE_CURRENT_BRAKE;
		m->m_iq_set = i ? -5.f : 5.f;
		m->m_pll_speed = -2.f;
		m->m_motor_released = false;
	}
	mcpwm_foc_hfi_release_brake(5.f);
	for (int i = 0; i < MOTORS; i++) {
		motor_all_state_t *m = &boards[i].motor;
		assert(!m->m_motor_released && fabsf(m->m_iq_set) == 5.f);
		m->m_pll_speed = 0.f;
	}
	mcpwm_foc_hfi_release_brake(4.f);
	for (int i = 0; i < MOTORS; i++) {
		motor_all_state_t *m = &boards[i].motor;
		assert(!m->m_motor_released && fabsf(m->m_iq_set) == 5.f);
		m->m_control_mode = CONTROL_MODE_CURRENT;
	}
	mcpwm_foc_hfi_release_brake(5.f);
	for (int i = 0; i < MOTORS; i++) {
		motor_all_state_t *m = &boards[i].motor;
		assert(!m->m_motor_released && fabsf(m->m_iq_set) == 5.f);
		m->m_control_mode = CONTROL_MODE_CURRENT_BRAKE;
	}
	mcpwm_foc_hfi_release_brake(5.f);
	for (int i = 0; i < MOTORS; i++) {
		assert(boards[i].motor.m_motor_released && boards[i].motor.m_iq_set == 0.f);
	}
	setup_6374(30000);
}

static void flux_test(int rate, int level) {
	setup_skate();
	machine_t *m = &plant.m;
	bool pulse = level > 0;
	if (level == 1) {
		// Modest q flux. Resolve the secant with a reduced swing.
		m->rated = 46.;
		m->ld = 20e-6;
		m->lq = 29e-6;
		m->pm = .0032;
		initialize(&plant, .95, 0.);
	} else if (level == 2 || level == 4) {
		// Raise Lq * I / PM enough to expose the knee.
		m->rated = 60.;
		m->ld = 24e-6;
		m->lq = 68e-6;
		m->pm = .004;
		if (level == 4) {
			// An electrically similar high-voltage drive. Keep the L/R
			// time constants and torque per unit inertia unchanged.
			double scale = 400. / plant.inv.bus;
			plant.inv.bus = 400.;
			// Rebuild the switch-charge curve at the higher DC link.
			init_poles(&plant.inv, .25);
			plant.inv.ron *= scale;
			m->r *= scale;
			m->ld *= scale;
			m->lq *= scale;
			m->pm *= scale;
			m->inertia *= scale;
			plant.friction *= scale;
			plant.coulomb *= scale;
		}
		initialize(&plant, 1.9, 0.);
	} else if (level == 3) {
		// Large Lq relative to the 24 V DC link. At 40 kHz it takes
		// more than 32 V0 samples to reach the upper crossing.
		job_t j = {.method = "new", .env = "adc10", .profile = "hold", .motor = "bbshd",
				.freq = rate / 30000., .volts = 1., .gain = .3, .seed = 68};
		setup_t s;
		inverter_t inv = plant.inv;
		prepare(&j, &plant, &s);
		plant.inv = inv;
		plant.driven = false;
		plant.friction = .00015;
		initialize(&plant, .62, 0.);
	} else if (level == 5) {
		// A 460 V, 60 Hz machine on a low supply. At the voltage limit its
		// q flux takes more than 84 samples to reach the upper crossing.
		job_t j = {.method = "new", .env = "adc10", .profile = "hold", .motor = "baldor",
				.freq = rate, .volts = 1., .gain = .3, .seed = 68};
		setup_t s;
		prepare(&j, &plant, &s);
		plant.inv.bus *= .9;
		plant.inv.dead = HW_DEAD_TIME_NSEC * 1e-9;
		plant.driven = false;
		plant.friction = .00015;
		initialize(&plant, .62, 0.);
	}
	float limit = level == 3 ? 76.f : level == 5 ? 16.5f : m->rated;
	setup_board((setup_t){.algo = RESEARCH, .r = m->r, .ld = m->ld, .lq = m->lq, .pm = m->pm,
			.max_current = limit, .bus = plant.inv.bus, .f_zv = rate, .bandwidth = 1000});
	if (level >= 4) {
		board->conf.l_max_vin = 1.15f * plant.inv.bus;
	}
	mc_foc_sensor_mode mode = level == 1 ? FOC_SENSOR_MODE_HALL :
			(level == 2 ? FOC_SENSOR_MODE_ENCODER : FOC_SENSOR_MODE_SENSORLESS);
	sensor_port_mode port = level == 2 ? SENSOR_PORT_MODE_AS5047_SPI :
			(level == 3 ? SENSOR_PORT_MODE_ABI : SENSOR_PORT_MODE_HALL);
	board->conf.m_sensor_port_mode = port;
	board->conf.foc_sensor_mode = mode;
	if (mode != FOC_SENSOR_MODE_SENSORLESS) {
		job(CAL_CALIBRATE, NORMAL, CAL_CONFIG, 0);
	}
	unsigned begin = ms;
	job(CAL_FLUX, MODEL, HFI_CAL_OK, 1);
	assert(board->conf.foc_sensor_mode == mode);
	assert(board->conf.m_sensor_port_mode == port);
	int32_t i = 12;
	float percent = buffer_get_float32_auto(response, &i);
	float drop = buffer_get_float32_auto(response, &i);
	float current = buffer_get_float32_auto(response, &i);
	float dead = buffer_get_float32_auto(response, &i);
	float peak = buffer_get_float32_auto(response, &i);
	float resistance = buffer_get_float32_auto(response, &i);
	float measured = buffer_get_float32_auto(response, &i);
	printf("Motor %u flux %d Hz %.0f%% Lq, drop %.3f, %.6f ohm, %.3f us, %.1f/%.1f A (%u ms)\n",
			thread, rate, percent, drop, resistance, dead, peak, current, ms - begin);
	assert(measured == (float)pulse && current == limit && peak < current);
	assert(peak > (pulse ? .6f : .35f) * current);
	assert(fabs(resistance / (m->r + plant.inv.ron) - 1.) < .08);
	// The measured blanking is a fraction of the board dead time.
	assert(dead > .42e-3f * HW_DEAD_TIME_NSEC && dead < 1.25e-3f * HW_DEAD_TIME_NSEC && percent > 75.f && percent < 140.f && drop >= 0.f && drop < .6f);
	if (!pulse) {
		// The q flux is too small to resolve curvature. Check the
		// short-pulse estimate, including decay before the ADC sample.
		float expected = roundf(108.f - .006f * resistance / m->lq);
		assert(percent == expected && fabsf(drop - .106f) < 1e-5f);
	} else if (level == 1) {
		assert(drop > .05f && peak < .9f * current);
	} else if (level == 3) {
		assert(drop > .26f && drop < .40f && percent < 95.f);
	} else if (level == 5) {
		assert(peak > .70f * current && drop < .10f);
	}
	assert(ms - begin < 3600 && !response[8]);
}

// A complete calibration on the switched plant. The reported angle is
// the estimate at its last tracking sample.
static void calibrate_plant(int rate, int expected_starts) {
	setup_6374(rate);
	setup_skate();
	unsigned begin = ms;
	job(CAL_CALIBRATE, MODEL, HFI_CAL_OK, expected_starts);
	double error = remainder(drive.angle - seen_theta, 2 * M_PI);
	printf("Motor %u %d Hz calibration of the 6374 plant -> %u in %u starts, angle error %.1f degrees, "
			"peak %.1f A (%u ms)\n", thread, rate, response[8], starts, error * 180 / M_PI,
			plant.max_current, ms - begin);
	assert(response[8] == HFI_AXIS + 1 && fabs(error) < .15 && !plant.outside && !plant.inv.early);
}

static void inject(int op, int test, int result, int expected_starts) {
	// A fresh plant each time. The windings may still carry current.
	if (MOTORS > 1) {
		setup_skate();
	}
	job(op, test, result, expected_starts);
}

// Interrupt faults that need no recorded current. Each but the lost
// interrupt and heartbeat ends the first start at the 45th interrupt.
static void faults(int op) {
	if (op == CAL_CALIBRATE) {
		inject(op, BRAKE_STOP, HFI_CAL_ABORTED, 1);
		inject(op, BRAKE_CURRENT, CAL_LIMIT, 1);
	}
	inject(op, CANCEL, HFI_CAL_ABORTED, 1);
	inject(op, ESTOP, HFI_CAL_ABORTED, 1);
	inject(op, QUEUED_ESTOP, HFI_CAL_ABORTED, 0);
	inject(op, FAULTED, CAL_FAULT, 1);
	inject(op, TRIPPED, CAL_FAULT, 1);
	inject(op, KILLED, CAL_FAULT, 1);
	inject(op, APP_TIMEOUT, CAL_FAULT, 1);
	inject(op, OVERCURRENT, CAL_LIMIT, 1);
	inject(op, UNBALANCED, CAL_LIMIT, 1);
	inject(op, SAG, CAL_LIMIT, 1);
	float input_max = board->conf.lo_in_current_max;
	inject(op, CUTOFF, CAL_LIMIT, 1);
	job(op, NORMAL, CAL_LIMIT, 0);
	board->conf.lo_in_current_max = NAN;
	job(op, NORMAL, CAL_LIMIT, 0);
	board->conf.lo_in_current_max = input_max;
	inject(op, CUTOFF_V7, CAL_LIMIT, 1);
	board->conf.lo_in_current_max = input_max;
	inject(op, CUTOFF_BEFORE_ARM, CAL_LIMIT, 0);
	board->conf.lo_in_current_max = input_max;
	inject(op, LATE, CAL_TIMING, 1);
	inject(op, ORDER, CAL_TIMING, 1);
	inject(op, NO_ISR, CAL_TIMEOUT, 0);
	inject(op, UNPLUG, CAL_TIMEOUT, op == CAL_FLUX ? 1 : -1);
}

// The two timer layouts use synthetic front ends with enough headroom
// for each plant. No MK3 or XS60 voltage or current rating is implied.
static int controller_series(void) {
	load_noise();
	load_map("data/lrk.bin");
	puts("layout,motor,env,seed,hz,operation,error,mode,invert,a,b,ref,peak_sensed,peak_true,ms,"
			"engagements,outside,early,theta,speed,limit,ld,lq,state,stage,polarity,adc,dead,"
			"resistance,r_fit,dead_fit,pulsed,est_pm");
	for (;;) {
		job_t j = {.method = "new", .profile = "hold", .volts = 1., .gain = .3, .samples = 16};
		double a, current, r, dead;
		int n = scanf("%31s %31s %d %d %lf %lf %lf %lf %lf %lf %lf",
				j.motor, j.env, &j.seed, &j.board, &a, &j.freq, &current, &r, &dead, &j.ld, &j.lq);
		if (n == EOF) return 0;
		if (n != 11 || !isfinite(a) || !valid_rate(j.freq) ||
				!(current > 0. && r > 0. && dead >= 0. && j.ld > 0. && j.ld <= j.lq && j.lq < 1.)) {
			return 2;
		}
		bool drift = !strcmp(j.motor, "drift");
		if (drift) strcpy(j.motor, "skate");
		j.angle = a;
		setup_t s = {0};
		plant = (plant_t){0};
		prepare(&j, &plant, &s);
		s.r = r;
		s.max_current = current;
		s.bus = plant.inv.bus;
		plant.driven = false;
		plant.friction = (plant.m.model == LRK || plant.m.model == TEN || plant.m.model == LRK_AC ||
				plant.m.model == TEN_AC) ? .000012 : rc_motor(plant.m.model) ? 4.7e-6 : .00015;
		initialize(&plant, j.angle * M_PI / 180., 0.);
		thread = MOTORS == 2 && j.board % 1000 >= 100 ? 2 : 1;
		setup_board(s);
		if (drift) strcpy(j.motor, "drift");
		seen_theta = 0.;
		if (dead > 0.) board->conf.foc_dt_us = dead;
		board->conf.l_min_vin = .5f * s.bus;
		board->conf.l_max_vin = 1.25f * s.bus;
		board->conf.l_abs_current_max = 1.5f * s.max_current;
		series_step = plant.inv.adc_step;
		// One constant sets the timer and the estimator. DEAD_ERR scales only
		// the bridge, for the gate delays the firmware does not know.
		series_dead = s.deadtime * 1e9;
		plant.inv.dead = s.deadtime * (getenv("DEAD_ERR") ? atof(getenv("DEAD_ERR")) : 1.);
		series_tone = stress_supply(&j);
		series_bus = s.bus;
		unsigned begin = ms;
		int op = getenv("FLUX") ? CAL_FLUX : CAL_CALIBRATE;
		job(op, MODEL, -1, -1);
		int32_t pos = 12;
		float v[8];
		for (int i = 0; i < 8; i++) {
			v[i] = buffer_get_float32_auto(response, &pos);
		}
		printf("%s,%s,%s,%d,%.8g,%d,%u,%u,%u,%.8g,%.8g,%.8g,%.8g,%.8g,%u,%u,%d,%d,"
				"%.8g,%.8g,%.8g,%.8g,%.8g,%d,%d,%.8g,%.8g,%.8g,%.9g,%.9g,%.9g,%.8g,%.9g\n",
				MOTORS == 1 ? "phase" : "low", j.motor, j.env, j.board, s.f_zv, op, response[7],
				response[8], response[9], v[0], v[1], v[2], v[4], plant.max_current, ms - begin, starts,
				plant.outside, plant.inv.early, plant.x.theta, plant.x.speed, s.max_current, j.ld, j.lq,
				drive.error, drive.command.mode, seen_theta, series_step, series_dead, r, v[5], v[3], v[6], s.pm);
		fflush(stdout);
	}
}

#ifdef HW_HAS_DUAL_MOTORS
int main(void) {
	if (getenv("SERIES")) {
		return controller_series();
	}
	packet_check();
	test_scan_watchdog();
	setup_6374(30000);
	test_brake();
	refused();
	load_map("data/lrk.bin");
	for (thread = 1; thread <= 2; thread++) {
		const int rates[] = {23000, 30000};
		for (int k = 0; k < 2; k++) {
			for (int level = 0; level <= 5; level++) {
				flux_test(rates[k], level);
			}
			calibrate_plant(rates[k], 3);
		}
		setup_6374(30000);
		faults(CAL_CALIBRATE);
		faults(CAL_FLUX);
		job(CAL_CALIBRATE, NO_SIGNAL, HFI_CAL_WEAK, 1);
		// Both bridges must be idle before a test starts on either.
		controller_t *peer = &boards[2 - thread];
		peer->motor.m_state = MC_STATE_RUNNING;
		job(CAL_CALIBRATE, NORMAL, CAL_NOT_IDLE, 0);
		job(CAL_FLUX, NORMAL, CAL_NOT_IDLE, 0);
		peer->motor.m_state = MC_STATE_OFF;
		// The other motor starting during a test ends it.
		inject(CAL_CALIBRATE, PEER, CAL_FAULT, 1);
		assert(peer->motor.m_state == MC_STATE_RUNNING);
		peer->motor.m_state = MC_STATE_OFF;
		inject(CAL_FLUX, PEER, CAL_FAULT, 1);
		peer->motor.m_state = MC_STATE_OFF;
	}
	printf("Dual low-side adapter passed on both motors.\n");
	return 0;
}
#else
int main(void) {
	if (getenv("SERIES")) {
		return controller_series();
	}
	(void)control_loop_off;
	packet_check();
	test_scan_watchdog();
	for (int i = 0; i < 3; i++) {
		for (int k = 0; k < 194; k++) {
			unsigned *r = capture[i][k];
			int a, b;
			assert(scanf("%d%d%u%u%u%u%u%u%u", &a, &b, r, r + 1, r + 2, r + 3, r + 4, r + 5, r + 6) == 9);
			assert(a == i && b == k);
		}
	}
	setup_6374(30000);
	mc_configuration *c = &board->conf;
	unsigned char r[] = {'H','F','I',1,0,0};
	for (int n = 0; n <= 6; n++) {
		assert(!foc_calibration_request(r, n, comm_usb_send_packet, false));
	}
	assert(operation == CAL_STATUS && !starts);
	refused();
	// The recorded sweeps used the commissioning order. A normal
	// start swaps the order of selected pairs, so drive the plant.
	calibrate_plant(30000, 3);
	setup_6374(30000);
	faults(CAL_CALIBRATE);
	job(CAL_CALIBRATE, NO_SIGNAL, HFI_CAL_WEAK, 1);
	job(CAL_FLUX, CANCEL, HFI_CAL_ABORTED, 1);
	job(CAL_FLUX, OVERCURRENT, CAL_LIMIT, 1);
	test_brake();
	assert(foc_calibration_sum_limit(FAC_CURRENT) == 4.5f);
	assert(foc_calibration_sum_limit(.25f) == 12.f);
	job(CAL_FLUX, UNBALANCED, CAL_LIMIT, 1);
	job(CAL_FLUX, UNPLUG, CAL_TIMEOUT, 1);
	job(CAL_FLUX, NO_ISR, CAL_TIMEOUT, 0);
	job(CAL_CALIBRATE, UNPLUG, CAL_TIMEOUT, 2);
	job(CAL_CALIBRATE, STUCK, HFI_CAL_MOTION, 4);
	c->foc_hfi_sat_scale = .01f;
	job(CAL_CALIBRATE, NORMAL, HFI_CAL_OK, 3);
	float run = drive.cfg->run;
	c->foc_hfi_sat_scale = 1.f;
	// An encoder can be present for independent angle measurements.
	// Only the selected control mode determines whether it is in use.
	c->m_sensor_port_mode = SENSOR_PORT_MODE_ABI;
	job(CAL_CALIBRATE, NORMAL, HFI_CAL_OK, 3);
	assert(c->m_sensor_port_mode == SENSOR_PORT_MODE_ABI);
	assert(drive.cfg->run == run && run > 0.f);
	int32_t i = 12;
	float a = buffer_get_float32_auto(response, &i);
	assert(response[8] == 1 && !response[9] && fabsf(a - .055321831f) < 1e-6f);
	printf("Paired adapter replay passed. MK3 axis coefficient %.8f.\n", (double)a);
	c->foc_hfi_sat_current = 31.f;
	c->foc_hfi_sat_mode = 1;
	c->foc_hfi_sat_a = a;
	c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	assert(hfi_foc_config_ok(c, FAC_CURRENT));
	// Any switching rate from 20 to 40 kHz. A rate that no longer
	// matches the motor's sample period is stale.
	const float rates[] = {19000.f, 20000.f, 36000.f, 40000.f, 41000.f};
	for (unsigned k = 0; k < sizeof(rates) / sizeof(rates[0]); k++) {
		c->foc_f_zv = rates[k];
		assert(hfi_foc_config_ok(c, FAC_CURRENT) == (rates[k] >= 20000.f && rates[k] <= 40000.f));
		job(CAL_CALIBRATE, MODEL, CAL_CONFIG, 0);
	}
	c->foc_f_zv = 30000;
	c->m_sensor_port_mode = SENSOR_PORT_MODE_AS5047_SPI;
	job(CAL_CALIBRATE, NORMAL, HFI_CAL_OK, 3);
	assert(c->m_sensor_port_mode == SENSOR_PORT_MODE_AS5047_SPI);
	c->m_sensor_port_mode = SENSOR_PORT_MODE_HALL;
	// The fit keeps its scale after reducing regen or applying a ride
	// profile. A new calibration must still observe both signed limits.
	c->l_current_max = c->lo_current_max = 120.f;
	c->l_current_min = c->lo_current_min = -80.f;
	assert(hfi_foc_current_limit(c) == 80.f && hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_current_min_scale = .25f;
	assert(hfi_foc_current_limit(c) == 20.f && hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_current_min_scale = 1.f;
	c->l_current_min = -12.f;
	c->l_current_max_scale = .125f;
	assert(hfi_foc_current_limit(c) == 12.f && hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_current_min_scale = 0.f;
	assert(hfi_foc_current_limit(c) == 0.f && hfi_foc_config_ok(c, FAC_CURRENT));
	job(CAL_CALIBRATE, NORMAL, CAL_LIMIT, 0);
	job(CAL_FLUX, NORMAL, CAL_LIMIT, 0);
	c->l_current_max_scale = 0.f;
	assert(hfi_foc_has_profile(c, FAC_CURRENT) && !hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_current_max_scale = c->l_current_min_scale = 1.f;
	c->l_current_min = -80.f;
	assert(c->foc_hfi_sat_current == 31.f && c->foc_hfi_sat_a == a);
	const float invalid[] = {0.f, -1.f, 31.f * FAC_CURRENT, INFINITY, NAN};
	for (unsigned k = 0; k < sizeof(invalid) / sizeof(invalid[0]); k++) {
		c->foc_hfi_sat_current = invalid[k];
		assert(!hfi_foc_config_ok(c, FAC_CURRENT) && !hfi_foc_has_profile(c, FAC_CURRENT));
	}
	c->foc_hfi_sat_current = 31.f;
	c->l_abs_current_max = 30.f;
	assert(!hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_abs_current_max = 100.f;
	c->l_current_max_scale = NAN;
	assert(!hfi_foc_config_ok(c, FAC_CURRENT));
	c->l_current_max_scale = 1.f;
	assert(hfi_foc_config_ok(c, FAC_CURRENT));
	load_map("data/lrk.bin");
	for (int rate = 30000; rate <= 40000; rate += 10000) {
		if (rate == 40000) {
			setup_6374(rate);
			c = &board->conf;
			c->foc_hfi_sat_current = 31.f;
			c->foc_hfi_sat_mode = 1;
			c->foc_hfi_sat_a = a;
			c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
			assert(hfi_foc_config_ok(c, FAC_CURRENT));
			job(CAL_CALIBRATE, LATE, CAL_TIMING, 1);
			job(CAL_CALIBRATE, ORDER, CAL_TIMING, 1);
			job(CAL_CALIBRATE, NO_ISR, CAL_TIMEOUT, 0);
		}
		for (int k = 0; k <= 5; k++) {
			flux_test(rate, k);
		}
		const float current[] = {5.f, 12.f, 31.f, 60.f, 75.6f, 120.f};
		for (unsigned k = 0; k < sizeof(current) / sizeof(current[0]); k++) {
			select_response(rate, "interior", HFI_AXIS, current[k], current[k] / 31.);
		}
		select_response(rate, "salient", HFI_ROTATING, 31.f, 1.);
		select_response(rate, "roundpm", HFI_CURVATURE, 31.f, 1.);
		select_response(rate, "lrk", HFI_SLOTS, 14.f, 1.);
		select_response(rate, "lrk_ac", HFI_ECHO, 14.f, 1.);
		select_response(rate, "wide", HFI_AXIS_SIX, 31.f, 1.);
	}
	return 0;
}
#endif
