// SPDX-License-Identifier: GPL-3.0-or-later
// Motor configuration record of the HFI firmware. It begins with the
// complete 8.00 record, including its CRC, so that stock firmware still
// reads it. A selected HFI sensor or saturated flux observer is stored as
// the sensorless setup that it extends. A second CRC covers the 8.00
// prefix and the appended profile, so that a change written by stock
// firmware cannot reactivate an old calibration.
#ifndef HFI_STORAGE_H_
#define HFI_STORAGE_H_

#include <stddef.h>
#include <string.h>
#include "confgenerator.h"
#include "crc.h"
#include "hfi_saturation.h"

// Unsaturated Lq in percent of the detected Lq. The stock measurement
// gives about 90 percent of it, so the default is 111.
#define HFI_FLUX_LQ_DEFAULT 111
#define HFI_FLUX_LQ_MIN 35

// The values that a received configuration can have.
static inline bool hfi_conf_valid(const mc_configuration *c) {
	return c->foc_sensor_mode <= FOC_SENSOR_MODE_HFI_SAT &&
			c->foc_observer_type <= FOC_OBSERVER_SATURATED_FLUX &&
			c->foc_sat_comp_mode <= SAT_COMP_LAMBDA_AND_FACTOR &&
			c->foc_hfi_sat_mode <= HFI_SAT_PROFILE_MAX && c->foc_hfi_sat_invert <= 1 &&
			hfi_sat_tuning_valid(c->foc_hfi_sat_gain, c->foc_hfi_sat_scale) &&
			c->foc_flux_lq >= HFI_FLUX_LQ_MIN;
}

#define HFI_BASE_SIZE offsetof(mc_configuration, foc_hfi_sat_a)
#define HFI_STORAGE_FORMAT 2

// These fields belong to the stored record, outside the wire format.
static inline void hfi_storage_clear(mc_configuration *c) {
	c->hfi_selected = 0;
	c->hfi_format = 0;
	c->flux_selected = 0;
	c->hfi_crc = 0;
}

// A new R, L and flux measurement may describe a different motor.
// Preserve other sensor and observer choices while dropping both fits.
static inline void hfi_reset_profile(mc_configuration *c) {
	if (c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	}
	if (c->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX) {
		c->foc_observer_type = MCCONF_FOC_OBSERVER_TYPE;
		c->foc_sat_comp_mode = MCCONF_FOC_SAT_COMP_MODE;
		c->foc_sat_comp = MCCONF_FOC_SAT_COMP;
	}
	confgenerator_set_hfi_defaults(c);
}

static inline void hfi_storage_restore(mc_configuration *c) {
	if (c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	}
	if (c->flux_selected) {
		c->foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
		c->foc_sat_comp_mode = c->flux_selected - 1;
	}
}

static inline void hfi_storage_pack(mc_configuration *c) {
	c->hfi_selected = c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT;
	if (c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	}
	c->flux_selected = 0;
	if (c->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX) {
		c->flux_selected = 1 + c->foc_sat_comp_mode;
		c->foc_observer_type = FOC_OBSERVER_MXLEMMING_LAMBDA_COMP;
		c->foc_sat_comp_mode = SAT_COMP_DISABLED;
	}
	c->hfi_format = HFI_STORAGE_FORMAT;
	c->crc = 0;
	c->hfi_crc = crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc));
	c->crc = crc16((uint8_t*)c, HFI_BASE_SIZE);
}

// bytes is the length of the record read from storage. A valid 8.00
// prefix without a valid profile loads with the default HFI settings.
static inline bool hfi_storage_unpack(mc_configuration *c, size_t bytes) {
	if (bytes < HFI_BASE_SIZE) {
		return false;
	}
	uint16_t saved = c->crc;
	c->crc = 0;
	bool valid = saved == crc16((uint8_t*)c, HFI_BASE_SIZE);
	bool profile = bytes == sizeof(*c);
	// Format 1 has its CRC two bytes earlier followed by two bytes of
	// padding. Format 2 uses this space without growing the EEPROM record.
	if (profile && c->hfi_format == 1) {
		uint16_t legacy;
		memcpy(&legacy, &c->foc_flux_lq, sizeof(legacy));
		profile = legacy == crc16((uint8_t*)c, offsetof(mc_configuration, foc_flux_lq));
		c->foc_flux_lq = HFI_FLUX_LQ_DEFAULT;
		c->flux_selected = 0;
	} else {
		profile = profile && c->hfi_format == HFI_STORAGE_FORMAT &&
				c->hfi_crc == crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc));
	}
	if (!profile) {
		confgenerator_set_hfi_defaults(c);
	} else if (valid) {
		hfi_storage_restore(c);
	}
	c->crc = saved;
	return valid;
}

#endif
