// SPDX-License-Identifier: GPL-3.0-or-later
// Wire format and sanitizing of the motor configuration. Built once as stock
// and once with the HFI code: both have the same parser and must give the same
// length and signature. No controller or device access.
#ifdef NDEBUG
#error The settings checks use assert.
#endif
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "datatypes.h"
#include "mcconf_default.h"
#include "appconf_default.h"
#include "hfi_saturation.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "../../confgenerator.c"

// Hardware with and without the DC drive
static int dc_supported;
#define MCPWM_DC_SUPPORTED dc_supported
#include "sanitize.inc"

#ifdef HFI_SAT_FOC
#include "hfi_foc.h"
#define BUILD_NAME "HFI  "
// Amps in one step of the current measurement
#define AMPS_PER_COUNT .05f
#else
#define BUILD_NAME "Stock"
#endif

// The motor configuration of the VESC Tool XML, signature included. A packet
// holds 512 bytes, three of which a forwarded command uses.
#define WIRE_LEN 461
#define SIGNATURE 3078977509u
_Static_assert(WIRE_LEN + 3 <= 512, "The motor configuration must fit a forwarded packet");

static uint8_t wire[512];

static mc_configuration defaults(void) {
	mc_configuration c = {0};
	confgenerator_set_defaults_mcconf(&c);
	return c;
}

static mc_configuration round_trip(const mc_configuration *c) {
	mc_configuration r = {0};
	assert(confgenerator_serialize_mcconf(wire, c) == WIRE_LEN);
	assert(confgenerator_deserialize_mcconf(wire, &r));
	return r;
}

// Every field that the parser reads comes back from the wire as it was.
// Returns the number of fields.
static int check_defaults(void) {
	mc_configuration d = defaults();
	assert(confgenerator_serialize_mcconf(wire, &d) == WIRE_LEN);
	assert(MCCONF_SIGNATURE == SIGNATURE && wire[0] == SIGNATURE >> 24 && wire[1] == (SIGNATURE >> 16 & 0xff) &&
			wire[2] == (SIGNATURE >> 8 & 0xff) && wire[3] == (SIGNATURE & 0xff));
	mc_configuration r = round_trip(&d);
	int fields = 0, failed = 0;
#define SAME(f) \
	fields++; \
	if (memcmp(&d.f, &r.f, sizeof(d.f))) { \
		printf("%s does not come back from the wire\n", #f); \
		failed++; \
	}
#define F16(f, scale) \
	fields++; \
	if (r.f != d.f) { \
		printf("%s: %.9g comes back as %.9g with the float16 scale %g\n", #f, (double)d.f, (double)r.f, \
				(double)(scale)); \
		failed++; \
	}
#include "fields.inc"
#undef SAME
#undef F16
	assert(!failed);
	// The old byte encodings of these held the same numbers.
	assert(r.foc_flux_lq == 111.f && r.foc_hfi_sat_bias == 0.f && r.foc_hfi_sat_floor == 0.f && !r.foc_hfi_sat_invert);
	return fields;
}

static void check_hfi_round_trip(void) {
	mc_configuration c = defaults();
	// No calibration, and the stock estimate of the unsaturated Lq
	assert(!c.foc_hfi_sat_invert && !c.foc_hfi_sat_current && !c.foc_hfi_sat_load && !c.foc_hfi_sat_cross[0] &&
			!c.foc_hfi_sat_cross[1] && !c.foc_hfi_sat_slot && !c.foc_hfi_sat_bias && !c.foc_hfi_sat_floor &&
			c.foc_flux_lq == 111.f);
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c.foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR;
	c.foc_sat_comp = .337f;
	c.foc_flux_lq = 121.5f;
	c.foc_hfi_sat_invert = true;
	c.foc_hfi_sat_current = 31.5f;
	c.foc_hfi_sat_load = 48.5f;
	c.foc_hfi_sat_cross[0] = 5.f;
	c.foc_hfi_sat_cross[1] = -26.75f;
	c.foc_hfi_sat_slot = -3.25f;
	c.foc_hfi_sat_bias = 60.5f;
	c.foc_hfi_sat_floor = 30.25f;
	mc_configuration r = round_trip(&c);
	assert(r.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT && r.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX &&
			r.foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR && fabsf(r.foc_sat_comp - .337f) < 1e-5f);
	assert(r.foc_flux_lq == c.foc_flux_lq && r.foc_hfi_sat_invert && r.foc_hfi_sat_current == c.foc_hfi_sat_current &&
			r.foc_hfi_sat_load == c.foc_hfi_sat_load && r.foc_hfi_sat_cross[0] == c.foc_hfi_sat_cross[0] &&
			r.foc_hfi_sat_cross[1] == c.foc_hfi_sat_cross[1] && r.foc_hfi_sat_slot == c.foc_hfi_sat_slot &&
			r.foc_hfi_sat_bias == c.foc_hfi_sat_bias && r.foc_hfi_sat_floor == c.foc_hfi_sat_floor);

	// The percentages keep two decimals and the currents one
	c.foc_hfi_sat_bias = 12.349f;
	c.foc_hfi_sat_current = 7.06f;
	r = round_trip(&c);
	assert(fabsf(r.foc_hfi_sat_bias - 12.34f) < 1e-4f && fabsf(r.foc_hfi_sat_current - 7.f) < 1e-4f);

	// The invert byte reads as a bool
	uint8_t on[sizeof(wire)];
	confgenerator_serialize_mcconf(on, &c);
	c.foc_hfi_sat_invert = false;
	confgenerator_serialize_mcconf(wire, &c);
	int at = -1;
	for (int i = 0; i < WIRE_LEN; i++) {
		if (on[i] != wire[i]) {
			assert(at < 0 && on[i] == 1 && wire[i] == 0);
			at = i;
		}
	}
	assert(at > 0);
	wire[at] = 2;
	assert(confgenerator_deserialize_mcconf(wire, &r) && r.foc_hfi_sat_invert);

	// A configuration with another signature is refused
	wire[0] ^= 1;
	assert(!confgenerator_deserialize_mcconf(wire, &r));
}

static void sanitized(mc_configuration *c, int dc) {
	dc_supported = dc;
	mc_interface_sanitize_configuration(c);
}

// The values that this build runs stay, the others become ones that it runs.
static void check_sanitize(void) {
	const mc_configuration d = defaults();
	uint8_t before[sizeof(wire)];
	assert(confgenerator_serialize_mcconf(before, &d) == WIRE_LEN);
	for (int dc = 0; dc < 2; dc++) {
		mc_configuration c = d;
		sanitized(&c, dc);
		assert(confgenerator_serialize_mcconf(wire, &c) == WIRE_LEN && !memcmp(wire, before, WIRE_LEN));
	}

	// DC 1 and FOC 2. 0, which was BLDC, and any other number run FOC.
	const struct {
		int type, dc, result;
	} motor[] = {
		{0, 1, MOTOR_TYPE_FOC}, {1, 1, MOTOR_TYPE_DC}, {1, 0, MOTOR_TYPE_FOC}, {2, 1, MOTOR_TYPE_FOC},
		{2, 0, MOTOR_TYPE_FOC}, {3, 1, MOTOR_TYPE_FOC}, {255, 1, MOTOR_TYPE_FOC},
	};
	assert(MOTOR_TYPE_DC == 1 && MOTOR_TYPE_FOC == 2);
	for (unsigned i = 0; i < sizeof(motor) / sizeof(motor[0]); i++) {
		mc_configuration c = d;
		c.motor_type = motor[i].type;
		sanitized(&c, motor[i].dc);
		assert((int)c.motor_type == motor[i].result);
	}

	for (int m = 0; m <= FOC_SENSOR_MODE_ENCODER_AB; m++) {
		mc_configuration c = d;
		c.foc_sensor_mode = m;
		sanitized(&c, 1);
		assert((int)c.foc_sensor_mode == m);
	}
	for (int m = 0; m <= FOC_OBSERVER_MXV_LAMBDA_COMP_LIN; m++) {
		for (int s = 0; s <= SAT_COMP_LAMBDA_AND_FACTOR; s++) {
			mc_configuration c = d;
			c.foc_observer_type = m;
			c.foc_sat_comp_mode = s;
			c.foc_sat_comp = .1f;
			sanitized(&c, 1);
			assert((int)c.foc_observer_type == m && (int)c.foc_sat_comp_mode == s && c.foc_sat_comp == .1f);
		}
	}

	mc_configuration c = d;
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c.foc_sat_comp_mode = SAT_COMP_FACTOR;
	c.foc_sat_comp = .1f;
	sanitized(&c, 1);
#ifdef HFI_SAT_FOC
	assert(c.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT);
#else
	assert(c.foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS);
#endif
#ifdef FOC_FLUX_OBSERVER
	assert(c.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX && c.foc_sat_comp_mode == SAT_COMP_FACTOR &&
			c.foc_sat_comp == .1f);
#else
	// The stock observers read the saturation compensation differently
	assert(c.foc_observer_type == MCCONF_FOC_OBSERVER_TYPE && c.foc_sat_comp_mode == MCCONF_FOC_SAT_COMP_MODE &&
			c.foc_sat_comp == MCCONF_FOC_SAT_COMP);
#endif

	// Numbers past the last mode
	c = d;
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT + 1;
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX + 1;
	c.foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR + 1;
	sanitized(&c, 1);
	assert(c.foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS && c.foc_observer_type == MCCONF_FOC_OBSERVER_TYPE &&
			c.foc_sat_comp_mode == MCCONF_FOC_SAT_COMP_MODE);

	// The ranges that the HFI code and the flux observer handle. NaN takes the low end.
	const struct {
		size_t offset;
		float value, result;
	} range[] = {
		{offsetof(mc_configuration, foc_flux_lq), 0.f, 35.f},
		{offsetof(mc_configuration, foc_flux_lq), 34.99f, 35.f},
		{offsetof(mc_configuration, foc_flux_lq), 35.f, 35.f},
		{offsetof(mc_configuration, foc_flux_lq), 255.f, 255.f},
		{offsetof(mc_configuration, foc_flux_lq), 255.5f, 255.f},
		{offsetof(mc_configuration, foc_flux_lq), NAN, 35.f},
		{offsetof(mc_configuration, foc_hfi_sat_bias), -.01f, 0.f},
		{offsetof(mc_configuration, foc_hfi_sat_bias), 100.f * HFI_SAT_BIAS_MAX, 100.f * HFI_SAT_BIAS_MAX},
		{offsetof(mc_configuration, foc_hfi_sat_bias), 100.f * HFI_SAT_BIAS_MAX + .01f, 100.f * HFI_SAT_BIAS_MAX},
		{offsetof(mc_configuration, foc_hfi_sat_bias), NAN, 0.f},
		{offsetof(mc_configuration, foc_hfi_sat_floor), -1.f, 0.f},
		{offsetof(mc_configuration, foc_hfi_sat_floor), 95.f, 95.f},
		{offsetof(mc_configuration, foc_hfi_sat_floor), 95.01f, 95.f},
		{offsetof(mc_configuration, foc_hfi_sat_floor), 100.f, 95.f},
		{offsetof(mc_configuration, foc_hfi_sat_floor), NAN, 0.f},
		{offsetof(mc_configuration, foc_hfi_sat_load), -.1f, 0.f},
		{offsetof(mc_configuration, foc_hfi_sat_load), 3276.7f, 3276.7f},
		{offsetof(mc_configuration, foc_hfi_sat_load), NAN, 0.f},
		// The fit and the calibration current are checked where HFI starts
		{offsetof(mc_configuration, foc_hfi_sat_current), -1.f, -1.f},
		{offsetof(mc_configuration, foc_hfi_sat_cross), -327.f, -327.f},
		{offsetof(mc_configuration, foc_hfi_sat_slot), 327.f, 327.f},
	};
	for (unsigned i = 0; i < sizeof(range) / sizeof(range[0]); i++) {
		c = d;
		memcpy((char *)&c + range[i].offset, &range[i].value, sizeof(float));
		sanitized(&c, 1);
		float result;
		memcpy(&result, (char *)&c + range[i].offset, sizeof(float));
		assert(result == range[i].result);
	}

	// From the wire, as a written configuration is set
	c = d;
	c.foc_flux_lq = 1.f;
	c.foc_hfi_sat_bias = 327.f;
	c.foc_hfi_sat_floor = 250.f;
	c.foc_hfi_sat_load = -5.f;
	c = round_trip(&c);
	sanitized(&c, 1);
	assert(c.foc_flux_lq == 35.f && c.foc_hfi_sat_bias == 100.f * HFI_SAT_BIAS_MAX && c.foc_hfi_sat_floor == 95.f &&
			c.foc_hfi_sat_load == 0.f);
}

#ifdef HFI_SAT_FOC
// HFI Saturation is checked as it is written, on FOC only. A calibrated motor
// changed to DC keeps the sensor mode and the profile unused.
static void check_hfi_write(void) {
	mc_configuration c = defaults();
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c.foc_control_sample_mode = FOC_CONTROL_SAMPLE_MODE_V0;
	c.foc_f_zv = 30000.f;
	c.foc_motor_l = 30e-6f;
	c.foc_motor_ld_lq_diff = 0.f;
	c.foc_motor_r = .02f;
	c.foc_motor_flux_linkage = .005f;
	c.foc_current_kp = .03f;
	c.foc_current_ki = 20.f;
	c.l_abs_current_max = 100.f;
	c.foc_hfi_sat_current = 31.f;
	c.foc_hfi_sat_load = 60.f;
	assert(c.motor_type == MOTOR_TYPE_FOC && hfi_foc_config_ok(&c, AMPS_PER_COUNT));

	c.motor_type = MOTOR_TYPE_DC;
	mc_configuration r = round_trip(&c);
	sanitized(&r, 1);
	assert(r.motor_type == MOTOR_TYPE_DC && r.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT &&
			r.foc_hfi_sat_current == c.foc_hfi_sat_current && r.foc_hfi_sat_load == c.foc_hfi_sat_load);
	assert(hfi_foc_config_ok(&r, AMPS_PER_COUNT));
	// HFI starts on FOC only
	assert(!hfi_foc_supported(&r, r.foc_f_zv));

	// Without a profile as well. FOC refuses that.
	r.foc_hfi_sat_current = 0.f;
	assert(hfi_foc_config_ok(&r, AMPS_PER_COUNT));
	r.motor_type = MOTOR_TYPE_FOC;
	assert(!hfi_foc_config_ok(&r, AMPS_PER_COUNT));
}

// The floor leaves q current for the profile. hfi_sat_init divides by what
// is left, so a profile without it is refused whatever set it.
static void check_hfi_floor(void) {
	hfi_settings_t cfg = {.dt = 1.f / 30000.f, .current = 31.f, .ld = 30e-6f, .lq = 45e-6f, .flux = .005f,
			.resistance = .02f};
	hfi_sat_defaults(&cfg, 48.f);
	mc_configuration c = defaults();
	c.foc_hfi_sat_floor = 100.f;
	sanitized(&c, 1);
	hfi_cal_t cal = {.bias = HFI_SAT_BIAS_MAX, .load = 60.f, .floor = .01f * c.foc_hfi_sat_floor};
	assert(c.foc_hfi_sat_floor == 95.f && hfi_sat_valid(&cfg, cal));
	const float none[] = {1.f, 1.5f, NAN};
	for (unsigned k = 0; k < sizeof(none) / sizeof(none[0]); k++) {
		cal.floor = none[k];
		assert(!(hfi_sat_span(cal.bias, cal.floor) > 0.f) && !hfi_sat_valid(&cfg, cal));
	}
}
#endif

int main(void) {
	int fields = check_defaults();
	check_hfi_round_trip();
	check_sanitize();
#ifdef HFI_SAT_FOC
	check_hfi_write();
	check_hfi_floor();
#endif
	printf("%s %d wire bytes, signature %u. The defaults of all %d fields come back from the wire. "
			"HFI, flux observer and sanitize checks passed.\n",
			BUILD_NAME, WIRE_LEN, (unsigned)MCCONF_SIGNATURE, fields);
	return 0;
}
