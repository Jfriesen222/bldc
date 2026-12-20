// SPDX-License-Identifier: GPL-3.0-or-later
// One PWM timer serves both motors of a dual controller. This runs the
// production rules for its rate at boot, on a live change, on storage and
// on a write through either motor. Settings test, not motor performance.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define HFI_SAT_FOC
#include "datatypes.h"
#include "mcconf_default.h"
#include "appconf_default.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "../../../confgenerator.c"
#include "crc.h"

static unsigned mc_interface_calc_crc(mc_configuration *conf, bool is_motor_2) {
	(void)is_motor_2;
	unsigned old = conf->crc;
	conf->crc = 0;
	unsigned crc = crc16((uint8_t*)conf, sizeof(*conf));
	conf->crc = old;
	return crc;
}

#define HW_HAS_DUAL_MOTORS
#include "hfi_foc.h"
#define HFI_COLD_OS
#define SYSTEM_CORE_CLOCK 168000000
#define EEPROM_BASE_MCCONF 1000
#define EEPROM_BASE_MCCONF_2 6000
#define FLASH_COMPLETE 9
#define FLASH_Unlock() ((void)0)
#define FLASH_Lock() ((void)0)
#define FLASH_ClearFlag(x) ((void)0)
#define timeout_configure_IWDT_slowest() ((void)0)
#define timeout_configure_IWDT() ((void)0)
#define utils_sys_lock_cnt() ((void)0)
#define utils_sys_unlock_cnt() ((void)0)
#define mc_interface_ignore_input_both(ms) ((void)0)
#define mc_interface_release_motor_override_both() ((void)0)
#define mc_interface_wait_for_motor_release_both(s) true

// Emulated EEPROM with one variable per configuration word.
static uint16_t rom[2][sizeof(mc_configuration) / 2];
static bool rom_set[2][sizeof(mc_configuration) / 2];
static int reads[2], writes[2], fail_after = -1, corrupt;
static uint16_t EE_ReadVariable(unsigned addr, uint16_t *data) {
	int m = addr >= EEPROM_BASE_MCCONF_2;
	unsigned i = addr - (m ? EEPROM_BASE_MCCONF_2 : EEPROM_BASE_MCCONF);
	reads[m]++;
	*data = rom[m][i];
	return !rom_set[m][i];
}
static uint16_t EE_WriteVariable(unsigned addr, uint16_t data) {
	int m = addr >= EEPROM_BASE_MCCONF_2;
	unsigned i = addr - (m ? EEPROM_BASE_MCCONF_2 : EEPROM_BASE_MCCONF);
	if (fail_after >= 0 && fail_after-- == 0)
		return 0;
	rom[m][i] = data;
	rom_set[m][i] = true;
	writes[m] += i == 0;
	return FLASH_COMPLETE;
}
static void terminal_add_fault_data(fault_data *f) { corrupt += f->fault == FAULT_CODE_FLASH_CORRUPTION_MC_CFG; }
static mc_configuration pool[3];
static bool taken[3];
static int pool_fail;
static mc_configuration *mempools_alloc_mcconf(void) {
	for (int i = 0; i < 3 && !pool_fail; i++) {
		if (!taken[i]) {
			taken[i] = true;
			return pool + i;
		}
	}
	return NULL;
}
static void mempools_free_mcconf(mc_configuration *c) {
	if (c)
		taken[c - pool] = false;
}
#include "store.inc"

#include "limits.inc"

// The two motors as mcpwm_foc keeps them, and their timer.
static mc_configuration conf[2];
static motor_all_state_t m_motor_1 = {.m_conf = conf}, m_motor_2 = {.m_conf = conf + 1};
static uint32_t timer_top;
static void timer_reinit(int f_zv) { timer_top = SYSTEM_CORE_CLOCK / f_zv; }
void foc_precalc_values(motor_all_state_t *m) { m->p_dt = 2.f / m->m_conf->foc_f_zv; }
static void boot(void) {
	mc_configuration *conf_m1 = conf, *conf_m2 = conf + 1;
	conf_general_read_mc_configuration(conf_m1, false);
	conf_general_read_mc_configuration(conf_m2, true);
#include "init.inc"
	foc_precalc_values(&m_motor_1);
	foc_precalc_values(&m_motor_2);
	timer_reinit((int)m_motor_1.m_conf->foc_f_zv);
}
// mcpwm_foc_set_configuration() with a new timer top.
static void retime(mc_configuration *configuration) {
	if (timer_top != SYSTEM_CORE_CLOCK / (uint32_t)configuration->foc_f_zv) {
#include "live.inc"
	}
}
// Both motors must derive the sample time from the period that is running.
static void check_clock(float rate) {
	assert(conf[0].foc_f_zv == rate && conf[1].foc_f_zv == rate);
	assert(timer_top == SYSTEM_CORE_CLOCK / (uint32_t)rate);
	assert(m_motor_1.p_dt == 2.f / rate && m_motor_2.p_dt == 2.f / rate);
}

static int motor_thread = 1;
static const char *refusal;
static int mc_interface_get_motor_thread(void) { return motor_thread; }
static void mc_interface_select_motor_thread(int m) { motor_thread = m; }
static const volatile mc_configuration *mc_interface_get_configuration(void) { return conf + motor_thread - 1; }
static void commands_printf(const char *text) { refusal = text; }
// COMM_SET_MCCONF after the hardware limits, as in commands.c. The mirror
// in mc_interface_set_configuration() is upstream code.
static bool write_conf(int motor, const mc_configuration *wanted) {
	mc_configuration *mcconf = mempools_alloc_mcconf();
	*mcconf = *wanted;
	motor_thread = motor;
	refusal = NULL;
	for (;;) {
#include "write.inc"
		if (!conf_general_store_mc_configuration(mcconf, mc_interface_get_motor_thread() == 2)) {
			mempools_free_mcconf(mcconf);
			return false;
		}
		conf[motor - 1] = *mcconf;
		conf[2 - motor].foc_f_zv = mcconf->foc_f_zv;
		retime(conf + motor - 1);
		mempools_free_mcconf(mcconf);
		assert(motor_thread == motor && !taken[0] && !taken[1] && !taken[2]);
		return true;
	}
	assert(refusal && motor_thread == motor && !taken[0] && !taken[1] && !taken[2]);
	return false;
}

// Synthetic settings for rate validation. No motor simulation.
static mc_configuration motor(float rate, bool hfi) {
	mc_configuration c = {0};
	c.motor_type = MOTOR_TYPE_FOC;
	c.foc_sensor_mode = hfi ? FOC_SENSOR_MODE_HFI_SAT : FOC_SENSOR_MODE_SENSORLESS;
	c.foc_control_sample_mode = FOC_CONTROL_SAMPLE_MODE_V0;
	c.foc_f_zv = rate;
	c.foc_motor_l = 30e-6f;
	c.foc_motor_r = .02f;
	c.l_current_max = 60.f;
	c.foc_hfi_sat_current = 31.f;
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c.foc_flux_lq = 107;
	c.foc_motor_flux_linkage = .005f;
	c.foc_current_kp = .03f;
	c.foc_current_ki = 20.f;
	return c;
}
// Records as older firmware left them: each side saved on its own.
static void old_records(float first, bool hfi_first, float second, bool hfi_second) {
	memset(rom_set, 0, sizeof(rom_set));
	mc_configuration c = motor(first, hfi_first);
	assert(write_mc_configuration(&c, false));
	c = motor(second, hfi_second);
	assert(write_mc_configuration(&c, true));
	writes[0] = writes[1] = 0;
}

int main(void) {
	static const float rates[] = {20000.f, 23000.f, 25000.f, 30000.f};
	mc_configuration c;
	assert(hfi_foc_supported(&(mc_configuration){0}, 0.f) == false);
	for (int i = 0; i < 4; i++) {
		c = motor(rates[i], true);
		assert(hfi_foc_supported(&c, rates[i]));
	}
	c = motor(30000.f, true);
	assert(!hfi_foc_supported(&c, 15000.f) && !hfi_foc_supported(&c, 19999.f) &&
			!hfi_foc_supported(&c, HFI_FOC_MAX_KHZ * 1000.f + 1.f) && hfi_foc_supported(&c, c.foc_f_zv));

	// Every pair of saved rates boots on the first motor's period.
	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < 4; j++) {
			old_records(rates[i], true, rates[j], true);
			boot();
			check_clock(rates[i]);
			assert(hfi_foc_supported(conf, conf[0].foc_f_zv) && hfi_foc_supported(conf + 1, conf[1].foc_f_zv));
		}
	}

	// A write through either motor moves the timer and both saved records.
	// The next boot keeps it, whichever side was written last.
	for (int side = 1; side <= 2; side++) {
		for (int i = 0; i < 4; i++) {
			old_records(30000.f, true, 30000.f, true);
			boot();
			// A temporary current limit on the peer must never be stored.
			int peer = 2 - side;
			reads[0] = reads[1] = 0;
			conf[peer].l_current_max = 11.f;
			c = motor(rates[i], true);
			assert(write_conf(side, &c));
			check_clock(rates[i]);
			assert(writes[side - 1] == 1 && writes[peer] == (rates[i] != 30000.f));
			assert((reads[peer] != 0) == (rates[i] != 30000.f));
			memset(conf, 0, sizeof(conf));
			boot();
			check_clock(rates[i]);
			assert(!corrupt);
			assert(conf[peer].l_current_max == 60.f);
			assert(conf[peer].foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT);
			assert(conf[peer].foc_observer_type == FOC_OBSERVER_SATURATED_FLUX);
			assert(conf[peer].foc_flux_lq == 107 && conf[peer].foc_hfi_sat_current == 31.f);
			// An unchanged rate leaves the other record alone.
			assert(write_conf(3 - side, &c) && writes[side - 1] == 1);
		}
	}

	// A legal board rate outside the other motor's HFI range is
	// refused before anything is stored, from either side.
	for (int side = 1; side <= 2; side++) {
		old_records(30000.f, side == 2, 30000.f, side == 1);
		boot();
		c = motor(15000.f, false);
		assert(!write_conf(side, &c) && strstr(refusal, "other motor"));
		assert(!writes[0] && !writes[1]);
		check_clock(30000.f);
		// A rate can be inside the global range but too slow for the
		// other motor's current controller.
		conf[2 - side].foc_current_kp = .19f;
		c = motor(20000.f, false);
		assert(!write_conf(side, &c) && !writes[0] && !writes[1]);
		check_clock(30000.f);
		conf[2 - side].foc_current_kp = .03f;
		// Rates that both can use still pass.
		c = motor(23000.f, false);
		assert(write_conf(side, &c));
		check_clock(23000.f);
		// A peer without HFI does not restrict the rates of the board.
		conf[2 - side].foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
		c = motor(15000.f, false);
		assert(write_conf(side, &c));
		check_clock(15000.f);
	}

	// Older records can already hold a rate the HFI motor cannot use. The
	// clock is still shared, the motor reports it and other edits remain possible.
	old_records(15000.f, false, 30000.f, true);
	boot();
	check_clock(15000.f);
	assert(hfi_foc_supported(conf, conf[0].foc_f_zv) == false &&
			!hfi_foc_supported(conf + 1, conf[1].foc_f_zv));
	c = motor(15000.f, false);
	c.l_current_max = 40.f;
	assert(write_conf(1, &c) && conf[0].l_current_max == 40.f);
	c = motor(30000.f, false);
	assert(write_conf(1, &c));
	check_clock(30000.f);
	assert(hfi_foc_supported(conf + 1, conf[1].foc_f_zv));

	// Motor detection edits one configuration in place and restores it.
	conf[0].foc_f_zv = 10000.f;
	retime(conf);
	check_clock(10000.f);
	assert(!hfi_foc_supported(conf + 1, conf[1].foc_f_zv));
	conf[0].foc_f_zv = 30000.f;
	retime(conf);
	check_clock(30000.f);

	// A blank or damaged second record gets defaults at the shared rate.
	old_records(23000.f, true, 30000.f, true);
	rom_set[1][5] = false;
	memset(conf, 0, sizeof(conf));
	boot();
	check_clock(23000.f);
	assert(corrupt == 1);
	c = motor(30000.f, true);
	assert(write_conf(1, &c) && writes[1] == 1);
	memset(conf, 0, sizeof(conf));
	boot();
	check_clock(30000.f);

	// Storage that fails part way is reported and still boots on one clock.
	for (int side = 1; side <= 2; side++) {
		for (int at = 0; at < 2; at++) {
			old_records(30000.f, true, 30000.f, true);
			boot();
			c = motor(23000.f, true);
			fail_after = at * (int)(sizeof(mc_configuration) / 2) + 20;
			assert(!write_conf(side, &c));
			fail_after = -1;
			check_clock(30000.f);
			memset(conf, 0, sizeof(conf));
			boot();
			assert(conf[0].foc_f_zv == conf[1].foc_f_zv && m_motor_1.p_dt == m_motor_2.p_dt);
		}
	}
	// A normal save never needs a second buffer. Without one a change
	// of rate must fail before either record is written.
	old_records(30000.f, true, 30000.f, true);
	boot();
	pool_fail = 1;
	c = motor(23000.f, true);
	assert(!conf_general_store_mc_configuration(&c, false));
	assert(!writes[0] && !writes[1]);
	c.foc_f_zv = 30000.f;
	assert(conf_general_store_mc_configuration(&c, false));
	assert(writes[0] == 1 && !writes[1]);
	puts("Shared PWM rate: one clock at boot, on writes from either motor and after storage");
	return 0;
}
