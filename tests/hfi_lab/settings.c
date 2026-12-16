// SPDX-License-Identifier: GPL-3.0-or-later
// Compile the same serializer once as stock and once as the paired build.
// No controller or device access. Exchange the real byte records via files.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "datatypes.h"
#include "mcconf_default.h"
#include "appconf_default.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "../../confgenerator.c"
#include "crc.h"
#ifdef HFI_LAB
#include "hfi_lab_storage.h"
#endif

static uint8_t wire[512];

int main(int argc, char **argv) {
	assert(argc == 2);
	mc_configuration c = {0};
	confgenerator_set_defaults_mcconf(&c);
#ifdef HFI_LAB
	FILE *f = fopen(argv[1], "rb");
#ifdef FOC_FLUX_OBSERVER
	// Read the previous build's real profile, including its original CRC.
	assert(f && fread(&c, 1, sizeof(c), f) == sizeof(c) && fgetc(f) == EOF);
	fclose(f);
	assert(c.hfi_format == 1 && hfi_lab_unpack(&c, sizeof(c)));
	assert(c.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT && c.foc_hfi_sat_invert &&
			c.foc_hfi_sat_gain == .42f && c.foc_hfi_sat_mode == 1 && c.foc_flux_lq == 111);
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c.foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR;
	c.foc_sat_comp = .337f;
	c.foc_flux_lq = 121;
#else
	assert(f && fread(&c, 1, sizeof(c), f) == HFI_BASE_SIZE && feof(f));
	fclose(f);
	assert(hfi_lab_unpack(&c, HFI_BASE_SIZE) && c.l_current_max == 39.f);
	assert(c.foc_hfi_sat_mode == 0 && c.foc_hfi_sat_gain == .30f && c.foc_hfi_sat_scale == 1.f);
#endif
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c.foc_hfi_sat_mode = 1;
	c.foc_hfi_sat_invert = true;
	c.foc_hfi_sat_a = -.055321831f;
	c.foc_hfi_sat_b = .0001234f;
	c.foc_hfi_sat_current = 31.f;
	c.foc_hfi_sat_gain = .42f;
	c.foc_hfi_sat_scale = 1.125f;
	assert(confgenerator_serialize_mcconf(wire, &c) == HFI_MCCONF_LEN);
	assert(wire[492] == 1 && wire[493] == 1 && wire[153] == 10);
	mc_configuration copy = {0};
	assert(confgenerator_deserialize_mcconf(wire, &copy));
#ifdef FOC_FLUX_OBSERVER
	assert(HFI_MCCONF_LEN + 3 == sizeof(wire) && wire[508] == 121);
	assert(copy.foc_flux_lq == 121 && copy.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX &&
			copy.foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR && fabsf(copy.foc_sat_comp - .337f) < 1e-5f);
	wire[508] = 1;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[508] = 121;
#endif
	assert(copy.foc_sensor_mode == 10 && copy.foc_hfi_sat_invert &&
			copy.foc_hfi_sat_a == c.foc_hfi_sat_a && copy.foc_hfi_sat_b == c.foc_hfi_sat_b &&
			copy.foc_hfi_sat_current == c.foc_hfi_sat_current &&
			copy.foc_hfi_sat_gain == c.foc_hfi_sat_gain && copy.foc_hfi_sat_scale == c.foc_hfi_sat_scale);
	wire[0] ^= 1;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[0] ^= 1;
	wire[493] = 2;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	// Check actual quantized wire values on both sides of the limits.
	const int scales[] = {-1, 0, 9, 10, 250, 699, 1200, 1201};
	for (unsigned n = 0; n < sizeof(scales) / sizeof(scales[0]); n++) {
		c.foc_hfi_sat_scale = scales[n] * .001f;
		assert(confgenerator_serialize_mcconf(wire, &c) == HFI_MCCONF_LEN);
		bool valid = scales[n] >= 10 && scales[n] <= 1200;
		assert(confgenerator_deserialize_mcconf(wire, &copy) == valid);
		assert(!valid || fabsf(copy.foc_hfi_sat_scale - c.foc_hfi_sat_scale) < 1e-6f);
	}
	c.foc_hfi_sat_scale = 1.125f;
	hfi_lab_pack(&c);
	assert(c.foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS);
#ifdef FOC_FLUX_OBSERVER
	assert(c.foc_observer_type == FOC_OBSERVER_MXLEMMING_LAMBDA_COMP && c.foc_sat_comp_mode == SAT_COMP_DISABLED);
	copy = c;
	hfi_lab_restore(&copy);
	assert(copy.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX && copy.foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR);
#endif
	f = fopen(argv[1], "wb");
	assert(f && fwrite(&c, sizeof(c), 1, f) == 1 && !fclose(f));
	copy = c;
	assert(hfi_lab_unpack(&copy, sizeof(copy)) && copy.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT);
#ifdef FOC_FLUX_OBSERVER
	assert(copy.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX && copy.foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR &&
			copy.foc_flux_lq == 121);
#endif
	assert(copy.foc_hfi_sat_mode == 1 && copy.foc_hfi_sat_a == c.foc_hfi_sat_a);
	for (size_t n = 0; n < sizeof(copy); n++) {
		copy = c;
		assert(hfi_lab_unpack(&copy, n) == (n >= HFI_BASE_SIZE));
		assert(copy.foc_sensor_mode != FOC_SENSOR_MODE_HFI_SAT);
		if (n >= HFI_BASE_SIZE) {
			assert(!copy.foc_hfi_sat_mode && copy.l_current_max == 39.f);
		}
	}
	for (size_t n = 0; n < offsetof(mc_configuration, hfi_crc) + 2; n++) {
		copy = c;
		((uint8_t*)&copy)[n] ^= 1;
		assert(hfi_lab_unpack(&copy, sizeof(copy)) == (n >= HFI_BASE_SIZE));
		if (n >= HFI_BASE_SIZE) {
			assert(!copy.foc_hfi_sat_mode && copy.l_current_max == 39.f);
		}
	}
	copy = c;
	copy.l_current_max = 20.f;
	copy.crc = 0;
	copy.crc = crc16((uint8_t*)&copy, HFI_BASE_SIZE);
	assert(hfi_lab_unpack(&copy, sizeof(copy)) && !copy.foc_hfi_sat_mode);
	printf("Lab  %zu EEPROM bytes, %d wire bytes, signature %u. Corrupt and partial profile checks passed.\n",
			sizeof(c), HFI_MCCONF_LEN, (unsigned)MCCONF_SIGNATURE);
#else
	assert(MCCONF_SIGNATURE == 471314414 && confgenerator_serialize_mcconf(wire, &c) == 492);
	FILE *f = fopen(argv[1], "rb");
	if (f) {
		assert(fread(&c, sizeof(c), 1, f) == 1);
		fclose(f);
		uint16_t saved = c.crc;
		c.crc = 0;
		assert(saved == crc16((uint8_t*)&c, sizeof(c)));
		assert(c.foc_sensor_mode == FOC_SENSOR_MODE_SENSORLESS && c.l_current_max == 39.f);
		puts("Stock firmware can read the original limits after a lab write.");
	} else {
		c.foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
		c.l_current_max = 39.f;
		c.crc = crc16((uint8_t*)&c, sizeof(c));
		f = fopen(argv[1], "wb");
		assert(f && fwrite(&c, sizeof(c), 1, f) == 1 && !fclose(f));
		printf("Stock %zu EEPROM bytes, 492 wire bytes, signature %u.\n", sizeof(c), MCCONF_SIGNATURE);
	}
#endif
	return 0;
}
