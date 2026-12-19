// SPDX-License-Identifier: GPL-3.0-or-later
// Wire format of the motor configuration. Compile the same serializer
// once as stock and once as the HFI build. No controller or device access.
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

static uint8_t wire[520];

// Wire bytes of the stock configuration, where the HFI fields start.
#define STOCK_LEN 493

int main(void) {
	mc_configuration c = {0};
	confgenerator_set_defaults_mcconf(&c);
#ifdef HFI_SAT_FOC
	assert(!c.foc_hfi_sat_current && !c.foc_hfi_sat_load && c.foc_hfi_sat_scale == 100 &&
			c.foc_flux_lq == MCCONF_FOC_FLUX_LQ);
	c.foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c.foc_sat_comp_mode = SAT_COMP_LAMBDA_AND_FACTOR;
	c.foc_sat_comp = .337f;
	c.foc_flux_lq = 121;
	c.foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c.foc_hfi_sat_invert = true;
	memcpy(c.foc_hfi_sat_cross, (float[]){5.f, 11.25f, 18.5f, -26.75f}, sizeof(c.foc_hfi_sat_cross));
	c.foc_hfi_sat_bias = 60;
	c.foc_hfi_sat_current = 31.f;
	c.foc_hfi_sat_load = 48.5f;
	c.foc_hfi_sat_scale = 135;
	assert(confgenerator_serialize_mcconf(wire, &c) == HFI_MCCONF_LEN);
	assert(wire[STOCK_LEN] == 1 && wire[STOCK_LEN + 7] == 0xf5 && wire[STOCK_LEN + 8] == 0x8d && wire[STOCK_LEN + 9] == 60 && wire[149] == 10);
	assert(HFI_MCCONF_LEN + 3 <= sizeof(wire) && wire[HFI_MCCONF_LEN - 1] == 121);
	mc_configuration copy = {0};
	assert(confgenerator_deserialize_mcconf(wire, &copy));
	assert(copy.foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT && copy.foc_hfi_sat_invert &&
			!memcmp(copy.foc_hfi_sat_cross, c.foc_hfi_sat_cross, sizeof(c.foc_hfi_sat_cross)) &&
			copy.foc_hfi_sat_bias == 60 && copy.foc_hfi_sat_load == c.foc_hfi_sat_load &&
			copy.foc_hfi_sat_current == c.foc_hfi_sat_current && copy.foc_hfi_sat_scale == 135);
	assert(copy.foc_flux_lq == 121 && copy.foc_observer_type == FOC_OBSERVER_SATURATED_FLUX &&
			copy.foc_sat_comp_mode == SAT_COMP_LAMBDA_AND_FACTOR && fabsf(copy.foc_sat_comp - .337f) < 1e-5f);
	// Values outside their range are refused.
	wire[HFI_MCCONF_LEN - 1] = 1;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[HFI_MCCONF_LEN - 1] = 121;
	wire[0] ^= 1;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[0] ^= 1;
	wire[STOCK_LEN] = 2;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[STOCK_LEN] = 1;
	wire[STOCK_LEN + 9] = 101;
	assert(!confgenerator_deserialize_mcconf(wire, &copy));
	wire[STOCK_LEN + 9] = 60;
	// The carrier scale spans a factor of two each way.
	const int scales[] = {49, 50, 200, 201};
	for (unsigned n = 0; n < sizeof(scales) / sizeof(scales[0]); n++) {
		wire[HFI_MCCONF_LEN - 2] = scales[n];
		assert(confgenerator_deserialize_mcconf(wire, &copy) == (n == 1 || n == 2));
	}
	// The defaults hold no calibration.
	confgenerator_set_hfi_defaults(&c);
	assert(!c.foc_hfi_sat_bias && !c.foc_hfi_sat_invert && !c.foc_hfi_sat_current && !c.foc_hfi_sat_load &&
			!c.foc_hfi_sat_cross[0] && !c.foc_hfi_sat_cross[3] && c.foc_flux_lq == MCCONF_FOC_FLUX_LQ);
	printf("HFI   %d wire bytes, signature %u. Range checks passed.\n", HFI_MCCONF_LEN, (unsigned)MCCONF_SIGNATURE);
#else
	assert(MCCONF_SIGNATURE == 319406124 && confgenerator_serialize_mcconf(wire, &c) == STOCK_LEN);
	printf("Stock %d wire bytes, signature %u.\n", STOCK_LEN, MCCONF_SIGNATURE);
#endif
	return 0;
}
