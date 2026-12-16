// SPDX-License-Identifier: GPL-3.0-or-later
// Host test of the MK3 adapter. The timer, bridge, USB and RTOS are
// stand-ins. The estimator, calibration, PI, modulation and protocol are
// production C. No ports are opened. The three recorded ADC scans use
// the original offset calibration and include every V0 and V7 sample.
#include <assert.h>
#include <stdio.h>
#include "hfi_lab.h"
#include "hfi_calibration.h"
#include "foc_flux_calibration.h"
#include "buffer.h"
#include "firmware.c"
#include "cases.h"

static controller_t board;
static plant_t plant;
static struct {
	unsigned CNT, ARR, CR1, CCR1, CCR2, CCR3, DEMCR, CTRL, CYCCNT;
} tim;
static unsigned ms, starts, stops, scan_pos;
static float adc[3], supply;
static bool locked, kill, fault;
static unsigned char response[44];
enum { NORMAL, STUCK, NO_SIGNAL, CANCEL, UNPLUG, LATE, OVERCURRENT, UNBALANCED, FAULTED, KILLED, NO_ISR, ORDER, MODEL };
static int event;

#define TIM1 (&tim)
#define DWT (&tim)
#define CoreDebug (&tim)
#define TIM_CR1_DIR 1
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
#define HW60_IS_MK3
#define SYSTEM_CORE_CLOCK 168000000
#define HW_DEAD_TIME_NSEC 360
#define FOC_CCMRAM
#define __DMB() ((void)0)
#define chVTGetSystemTimeX() ms
#define chVTTimeElapsedSinceX(t) (ms - (t))
#define MS2ST(t) (t)
#define GET_INPUT_VOLTAGE() supply
#define IS_DRV_FAULT() fault
#define GET_CURRENT1() adc[0]
#define GET_CURRENT2() adc[1]
#define GET_CURRENT3() adc[2]
#define FAC_CURRENT1 .0805860758f
#define FAC_CURRENT2 FAC_CURRENT1
#define FAC_CURRENT3 FAC_CURRENT1
#define mc_interface_get_configuration() (&board.conf)
#define mc_interface_get_input_voltage_filtered() supply
#define mc_interface_get_fault() fault
#define mc_interface_get_state() board.motor.m_state
#define mc_interface_try_input() locked
#define mc_interface_get_rpm() (event == MODEL ? RADPS2RPM_f((float)plant.x.speed) : 0.f)
#define mc_interface_lock() (locked = true)
#define mc_interface_unlock() (locked = false)
#define mc_interface_temp_fet_filtered() 25.f
#define timeout_kill_sw_active() kill
#define timeout_get_timeout_msec() 1000
#define timeout_get_brake_current() 0.f
#define timeout_has_timeout() false
#define timeout_reset() ((void)0)
#define utils_read_hall(...) 2

static void comm_usb_send_packet(unsigned char *data, unsigned len) {
	assert(len == sizeof(response));
	memcpy(response, data, len);
}

static void chThdSleepMilliseconds(unsigned delay);
// The host motor factory and the private driver routine share a name.
#define prepare prepare_drive
#include "adapter.inc"
#undef prepare

static unsigned capture[3][194][7];

motor_all_state_t *mcpwm_foc_hfi_idle(void) {
	return board.motor.m_state == MC_STATE_OFF ? &board.motor : NULL;
}

void mcpwm_foc_hfi_switch(bool enabled) {
	motor_all_state_t *m = &board.motor;
	assert(locked);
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

void mcpwm_foc_hfi_duty(uint32_t a, uint32_t b, uint32_t c) {
	uint32_t last = tim.ARR - 960;
	assert(a >= 960 && b >= 960 && c >= 960 && a <= last && b <= last && c <= last);
	tim.CCR1 = a;
	tim.CCR2 = b;
	tim.CCR3 = c;
}

void mcpwm_foc_hfi_pi(void) {
	motor_all_state_t *m = &board.motor;
	assert(fabsf(m->m_motor_state.id_target) <= .40f * drive.cfg.current);
	assert(fabsf(m->m_motor_state.iq_target) <= (operation == LAB_CALIBRATE ? .68f * drive.cfg.current : 5.f));
	control_current(m, m->p_dt);
}

// Step the interrupts while the actual blocking driver is asleep.
static void chThdSleepMilliseconds(unsigned delay) {
	while (delay--) {
		// Between calibration stages the bridge is off for 240 ms.
		// Decay shaft speed under friction and relax the windings.
		if (event == MODEL && operation == LAB_CALIBRATE && !hfi_lab_active && stops) {
			double w = plant.x.speed;
			double drag = plant.friction * w / plant.m.pairs + plant.coulomb * tanh(2 * w / plant.m.pairs);
			double drop = .001 * drag * plant.m.pairs / plant.m.inertia;
			w -= copysign(fmin(fabs(w), fabs(drop)), w);
			initialize(&plant, plant.x.theta + .001 * w, w);
		}
		ms++;
		if (event != UNPLUG && ms % 100 == 0) {
			hfi_lab_alive(comm_usb_send_packet);
		}
		for (unsigned k = 0; k < (unsigned)board.conf.foc_f_zv / 1000; k++) {
			tim.CYCCNT += tim.ARR;
			if (!hfi_lab_active || event == NO_ISR) {
				continue;
			}
			int n = drive.ticks;
			bool inject = n == 44;
			bool v7 = n & 1;
			tim.CR1 = v7 ? 0 : TIM_CR1_DIR;
			tim.CNT = v7 ? 800 : tim.ARR - 800;
			float amps[3] = {0};
			for (int j = 0; j < 3; j++) {
				adc[j] = board.conf.foc_offsets_current[j];
			}
			if (event == MODEL) {
				double sample[3];
				sample_adc(&plant, v7, sample);
				for (int j = 0; j < 3; j++) {
					amps[j] = sample[j];
					adc[j] += amps[j] / FAC_CURRENT1;
				}
			// These recordings begin at the directional sweep. Feed a
			// neutral input through the new range check first.
			} else if (operation == LAB_CALIBRATE && n >= (int)drive.settle && drive.command.mode == HFI_PROBE &&
					drive.sat.sweep.scale && (scan_pos || !v7) &&
					drive.sat.status == HFI_ACQUIRING && scan_pos < 194 && event != NO_SIGNAL) {
				unsigned scan = event == STUCK ? 0 : starts - 1;
				assert(scan < 3);
				const unsigned *row = capture[scan][scan_pos++];
				for (int j = 0; j < 3; j++) {
					adc[j] = row[j];
					amps[j] = (adc[j] - board.conf.foc_offsets_current[j]) * FAC_CURRENT1;
					drive.applied.v[j] = row[3 + j];
				}
				supply = row[6] * (3.3f / 4095) * (41200.f / 2200);
			}
			if (inject) {
				if (event == CANCEL) {
					const uint8_t stop[] = {'H', 'F', 'I', 1, LAB_STOP};
					assert(!hfi_lab_request(stop, 5, comm_usb_send_packet, true));
				}
				if (event == LATE) tim.CNT = 240;
				if (event == ORDER) v7 = !v7;
				if (event == OVERCURRENT) amps[0] = 40.f;
				if (event == UNBALANCED) {
					amps[0] = amps[1] = amps[2] = 1.51f;
				}
				if (event == FAULTED) fault = true;
				if (event == KILLED) kill = true;
			}
			pwm_t preload = {tim.CCR1, tim.CCR2, tim.CCR3};
			hfi_lab_adc(v7, v7 ? NULL : amps);
			if (event == MODEL && hfi_lab_active) {
				switch_half(&plant, preload, tim.ARR, v7, 1. / board.conf.foc_f_zv);
			}
		}
	}
}

static void job(int op, int test, int result, int expected_starts) {
	unsigned char request[] = {'H', 'F', 'I', 1, op};
	kill = fault = false;
	starts = stops = 0;
	supply = 24.4f;
	event = test;
	memset(response, 0, sizeof(response));
	assert(hfi_lab_request(request, sizeof(request), comm_usb_send_packet, false));
	assert(!hfi_lab_request(request, sizeof(request), comm_usb_send_packet, true));
	assert(response[7] == LAB_NOT_IDLE);
	hfi_lab_execute(comm_usb_send_packet);
	assert(!locked && !hfi_lab_active && operation == LAB_STATUS && mcpwm_foc_hfi_idle());
	assert(response[0] == 160 && !memcmp(response + 1, request, sizeof(request)));
	if (response[7] != result || (expected_starts >= 0 && starts != (unsigned)expected_starts)) {
		fprintf(stderr, "op %d test %d result %u expected %d starts %u stops %u\n",
				op, test, response[7], result, starts, stops);
		abort();
	}
	assert(response[6] == (result ? LAB_FAILED : LAB_SUCCESS));
	if (result && op == LAB_CALIBRATE) assert(response[8] == 0);
}

static void setup_board(setup_t s) {
	configure(&board, s, 0);
	tim.ARR = SYSTEM_CORE_CLOCK / (unsigned)s.f_zv;
	board.motor.m_state = MC_STATE_OFF;
	mc_configuration *c = &board.conf;
	c->motor_type = MOTOR_TYPE_FOC;
	c->foc_offsets_current[0] = 2049.15894f;
	c->foc_offsets_current[1] = 2049.85303f;
	c->foc_offsets_current[2] = 2050.64893f;
	c->lo_current_max = s.max_current;
	c->l_current_min = c->lo_current_min = -s.max_current;
	c->l_current_max_scale = c->l_current_min_scale = 1.f;
	c->l_min_vin = 8.f;
	c->l_max_vin = 55.f;
	c->l_abs_current_max = 100.f;
	c->foc_hfi_sat_gain = .30f;
	c->foc_hfi_sat_scale = 1.f;
}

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
	plant.inv = (inverter_t){.bus = 24.4, .adc_step = FAC_CURRENT1, .noise = .010, .dead = 360e-9,
			.diode = .75, .ron = .0018, .filter = 1.2e-6, .substeps = 1, .sample_delay = .37e-6, .slices = 4};
	plant.driven = false;
	plant.friction = m->inertia < .00001 ? .000012 : .00015;
	plant.coulomb = .012 * 1.5 * m->pm * m->pairs * amps;
	init_poles(&plant.inv, 1.);
	initialize(&plant, .61, 0);
	setup_board((setup_t){.algo = RESEARCH, .r = m->r, .ld = m->ld, .lq = m->lq, .pm = m->pm,
			.max_current = amps, .bus = 24.4f, .f_zv = rate, .bandwidth = 1000});
	board.conf.l_abs_current_max = fminf(160.f, 1.5f * amps);
	unsigned start = ms;
	job(LAB_CALIBRATE, MODEL, HFI_CAL_OK, -1);
	int32_t i = 12;
	float a = buffer_get_float32_auto(response, &i);
	float b = buffer_get_float32_auto(response, &i);
	float ref = buffer_get_float32_auto(response, &i);
	printf("MK3 %d Hz calibration %s %.1f A -> %u, a %.5f b %.5f (%u ms)\n", rate, name, (double)ref,
			response[8], a, b, ms - start);
	assert(fabsf(ref - amps) < .01f && plant.max_current < amps);
	fflush(stdout);
	assert(response[8] == expected + 1 && isfinite(a) && isfinite(b));
	assert(starts && stops == starts && ms - start < 15000 && !plant.outside && !plant.inv.early);
}

static void packet_check(void) {
	for (unsigned id = 0; id <= UINT8_MAX; id++) {
		operation = LAB_STATUS;
		cancelled = false;
		assert(hfi_lab_allow(id) && !cancelled);
		operation = LAB_SCAN;
		bool read = id == COMM_ALIVE || id == COMM_GET_VALUES || id == COMM_GET_VALUES_SELECTIVE ||
				id == COMM_GET_VALUES_SETUP || id == COMM_GET_VALUES_SETUP_SELECTIVE ||
				id == COMM_GET_MCCONF || id == COMM_GET_APPCONF || id == COMM_FW_VERSION || id == COMM_FW_INFO;
		bool stop = id == COMM_MOTOR_ESTOP || id == COMM_SET_CURRENT || id == COMM_SET_CURRENT_REL ||
				id == COMM_SET_CURRENT_BRAKE || id == COMM_SET_HANDBRAKE || id == COMM_SET_RPM ||
				id == COMM_SET_DUTY || id == COMM_SET_POS;
		assert(hfi_lab_allow(id) == (read || id == COMM_MOTOR_ESTOP));
		assert(cancelled == stop);
	}
	operation = LAB_STATUS;
	cancelled = false;
}

// Electrical scale from the 6374. Inertia, friction, higher
// derivatives and switching parasitics are assumptions.
static void setup_skate(void) {
	plant = (plant_t){.m = {.r = .023315, .ld = 9.07e-6, .lq = 14.77e-6, .pm = .00245,
				.pairs = 7, .rated = 31, .inertia = .00026, .a30 = .027, .a12 = .0276,
				.a40 = .007, .a22 = .012, .a04 = .006, .damper = .035, .tau = 90e-6},
			.inv = {.bus = 24.4, .adc_step = FAC_CURRENT1, .noise = .010, .dead = 360e-9,
				.diode = .75, .ron = .0018, .filter = 1.2e-6, .substeps = 2,
				.sample_delay = .37e-6, .slices = 8}, .friction = .00015, .coulomb = .003, .rng = 991};
	init_poles(&plant.inv, 1.);
	initialize(&plant, .6, 0);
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
	} else if (level == 2) {
		// Raise Lq * I / PM enough to expose the knee.
		m->rated = 60.;
		m->ld = 24e-6;
		m->lq = 68e-6;
		m->pm = .004;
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
	}
	float limit = level == 3 ? 76.f : m->rated;
	setup_board((setup_t){.algo = RESEARCH, .r = m->r, .ld = m->ld, .lq = m->lq, .pm = m->pm,
			.max_current = limit, .bus = 24.4f, .f_zv = rate, .bandwidth = 1000});
	unsigned begin = ms;
	job(LAB_FLUX, MODEL, HFI_CAL_OK, 1);
	int32_t i = 12;
	float percent = buffer_get_float32_auto(response, &i);
	float drop = buffer_get_float32_auto(response, &i);
	float current = buffer_get_float32_auto(response, &i);
	float dead = buffer_get_float32_auto(response, &i);
	float peak = buffer_get_float32_auto(response, &i);
	float resistance = buffer_get_float32_auto(response, &i);
	float measured = buffer_get_float32_auto(response, &i);
	printf("Flux %d Hz %.0f%% Lq, drop %.3f, %.6f ohm, %.3f us, %.1f/%.1f A (%u ms)\n",
			rate, percent, drop, resistance, dead, peak, current, ms - begin);
	assert(measured == (float)pulse && current == limit && peak < current);
	assert(peak > (pulse ? .6f : .35f) * current);
	assert(fabs(resistance / (m->r + plant.inv.ron) - 1.) < .08);
	assert(dead > .15f && dead < .45f && percent > 75.f && percent < 140.f && drop >= 0.f && drop < .6f);
	if (!pulse) {
		// The q flux is too small to resolve curvature. Check the
		// short-pulse estimate, including decay before the ADC sample.
		float expected = roundf(108.f - .006f * resistance / m->lq);
		assert(percent == expected && fabsf(drop - .106f) < 1e-5f);
	} else if (level == 1) {
		assert(drop > .05f && peak < .9f * current);
	} else if (level == 3) {
		assert(drop > .26f && drop < .40f && percent < 95.f);
	}
	assert(ms - begin < 3600 && !response[8]);
}

int main(void) {
	packet_check();
	for (int i = 0; i < 3; i++) {
		for (int k = 0; k < 194; k++) {
			unsigned *r = capture[i][k];
			int a, b;
			assert(scanf("%d%d%u%u%u%u%u%u%u", &a, &b, r, r + 1, r + 2, r + 3, r + 4, r + 5, r + 6) == 9);
			assert(a == i && b == k);
		}
	}
	setup_board((setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
			.pm = .00245f, .max_current = 31.f, .f_zv = 30000, .bus = 24.4f, .bandwidth = 2500.f});
	mc_configuration *c = &board.conf;
	c->foc_current_kp = .03f;
	c->foc_current_ki = 50.f;
	unsigned char r[] = {'H','F','I',1,0,0};
	for (int n = 0; n <= 6; n++) {
		assert(!hfi_lab_request(r, n, comm_usb_send_packet, false));
	}
	assert(operation == LAB_STATUS && !starts);
	job(LAB_FORWARD, NORMAL, LAB_NO_PROFILE, 0);
	// The recorded sweeps used the commissioning order. A normal
	// start swaps the order of selected pairs, so drive the plant.
	setup_skate();
	job(LAB_SCAN, MODEL, HFI_CAL_OK, 1);
	assert(fabs(remainder(drive.angle - plant.x.theta, 2 * M_PI)) < .15);
	job(LAB_SCAN, CANCEL, HFI_CAL_ABORTED, 1);
	job(LAB_SCAN, FAULTED, LAB_FAULT, 1);
	job(LAB_SCAN, KILLED, LAB_FAULT, 1);
	job(LAB_SCAN, OVERCURRENT, LAB_LIMIT, 1);
	job(LAB_SCAN, LATE, LAB_TIMING, 1);
	job(LAB_SCAN, ORDER, LAB_TIMING, 1);
	job(LAB_SCAN, NO_SIGNAL, HFI_CAL_WEAK, 1);
	job(LAB_SCAN, NO_ISR, LAB_TIMEOUT, 0);
	job(LAB_FLUX, CANCEL, HFI_CAL_ABORTED, 1);
	job(LAB_FLUX, OVERCURRENT, LAB_LIMIT, 1);
	assert(hfi_lab_sum_limit(FAC_CURRENT1) == 4.5f);
	assert(hfi_lab_sum_limit(.25f) == 12.f);
	job(LAB_FLUX, UNBALANCED, LAB_LIMIT, 1);
	job(LAB_SCAN, UNBALANCED, LAB_LIMIT, 1);
	job(LAB_FLUX, UNPLUG, LAB_TIMEOUT, 1);
	job(LAB_FLUX, NO_ISR, LAB_TIMEOUT, 0);
	job(LAB_CALIBRATE, UNPLUG, LAB_TIMEOUT, 2);
	job(LAB_CALIBRATE, STUCK, HFI_CAL_MOTION, 4);
	c->foc_hfi_sat_scale = .01f;
	job(LAB_CALIBRATE, NORMAL, HFI_CAL_OK, 3);
	float run = drive.cfg.run;
	c->foc_hfi_sat_scale = 1.f;
	job(LAB_CALIBRATE, NORMAL, HFI_CAL_OK, 3);
	assert(drive.cfg.run == run && run > 0.f);
	int32_t i = 12;
	float a = buffer_get_float32_auto(response, &i);
	assert(response[8] == 1 && !response[9] && fabsf(a - .055321831f) < 1e-6f);
	printf("Paired adapter replay passed. MK3 axis coefficient %.8f.\n", (double)a);
	c->foc_hfi_sat_current = 31.f;
	c->foc_hfi_sat_mode = 1;
	c->foc_hfi_sat_a = a;
	c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	assert(hfi_lab_config_ok(c));
	c->foc_f_zv = 36000;
	assert(!hfi_lab_config_ok(c));
	job(LAB_SCAN, MODEL, LAB_CONFIG, 0);
	c->foc_f_zv = 40000;
	assert(hfi_lab_config_ok(c));
	job(LAB_SCAN, MODEL, LAB_CONFIG, 0); // Stale sample period
	c->foc_f_zv = 30000;
	// The same stored profile remains usable if the motor current
	// increases, but a later reduction cannot silently rescale it.
	c->l_current_max = c->lo_current_max = 120.f;
	c->l_current_min = c->lo_current_min = -80.f;
	assert(current_limit(c) == 80.f && hfi_lab_config_ok(c));
	c->l_current_min_scale = .25f;
	assert(current_limit(c) == 20.f && !hfi_lab_config_ok(c));
	c->l_current_min_scale = 1.f;
	c->l_abs_current_max = 30.f;
	assert(!hfi_lab_config_ok(c));
	c->l_abs_current_max = 100.f;
	c->l_current_max_scale = NAN;
	assert(!hfi_lab_config_ok(c));
	c->l_current_max_scale = 1.f;
	assert(hfi_lab_config_ok(c));
	load_map("data/lrk.bin");
	for (int rate = 30000; rate <= 40000; rate += 10000) {
		if (rate == 40000) {
			setup_board((setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
					.pm = .00245f, .max_current = 31.f, .f_zv = rate, .bus = 24.4f, .bandwidth = 2500.f});
			c->foc_hfi_sat_current = 31.f;
			c->foc_hfi_sat_mode = 1;
			c->foc_hfi_sat_a = a;
			c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
			assert(hfi_lab_config_ok(c));
			job(LAB_SCAN, LATE, LAB_TIMING, 1);
			job(LAB_SCAN, ORDER, LAB_TIMING, 1);
			job(LAB_SCAN, NO_ISR, LAB_TIMEOUT, 0);
		}
		for (int dir = -1; dir <= 1; dir += 2) {
			setup_skate();
			job(dir == 1 ? LAB_FORWARD : LAB_REVERSE, MODEL, HFI_CAL_OK, 1);
			double motion = plant.x.theta - .6;
			printf("Paired closed loop %+d, shaft %.2f, estimated %.2f electrical degrees, peak %.2f A\n",
					dir, motion * 180 / M_PI, (double)drive.travel * 180 / M_PI, plant.max_current);
			assert(fabs(motion - 2 * M_PI * dir) < .25 && fabs(motion - drive.travel) < .15);
			assert(plant.max_current < 28.04 && !plant.outside && !plant.inv.early);
		}
		for (int k = 0; k <= 3; k++) {
			flux_test(rate, k);
		}
		if (HFI_SAT_EXTENDED) {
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
	}
	return 0;
}
