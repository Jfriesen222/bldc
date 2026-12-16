// SPDX-License-Identifier: GPL-3.0-or-later
// The existing motor record must remain readable in both directions.
// Keep a sensorless 8.00 prefix when the experimental sensor is selected.
// Cover both the prefix and the appended profile with a second CRC so a
// change by stock firmware cannot silently reactivate an old calibration.
#ifndef HFI_LAB_STORAGE_H_
#define HFI_LAB_STORAGE_H_

#include <stddef.h>
#include <string.h>
#include "confgenerator.h"
#include "crc.h"

#define HFI_BASE_SIZE offsetof(mc_configuration, foc_hfi_sat_a)

static inline void hfi_lab_restore(mc_configuration *c) {
	if (c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	}
#ifdef FOC_FLUX_OBSERVER
	if (c->flux_selected) {
		c->foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
		c->foc_sat_comp_mode = c->flux_selected - 1;
	}
#endif
}

static inline void hfi_lab_pack(mc_configuration *c) {
	c->hfi_selected = c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT;
	if (c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	}
#ifdef FOC_FLUX_OBSERVER
	c->flux_selected = 0;
	if (c->foc_observer_type == FOC_OBSERVER_SATURATED_FLUX) {
		c->flux_selected = 1 + c->foc_sat_comp_mode;
		c->foc_observer_type = FOC_OBSERVER_MXLEMMING_LAMBDA_COMP;
		c->foc_sat_comp_mode = SAT_COMP_DISABLED;
	}
	c->hfi_format = 2;
#else
	c->hfi_format = 1;
#endif
	c->crc = 0;
	c->hfi_crc = crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc));
	c->crc = crc16((uint8_t*)c, HFI_BASE_SIZE);
}

static inline bool hfi_lab_unpack(mc_configuration *c, size_t bytes) {
	if (bytes < HFI_BASE_SIZE) {
		return false;
	}
	uint16_t saved = c->crc;
	c->crc = 0;
	bool valid = saved == crc16((uint8_t*)c, HFI_BASE_SIZE);
	bool profile = bytes == sizeof(*c);
#ifdef FOC_FLUX_OBSERVER
	// Format 1 has its CRC two bytes earlier followed by two bytes of
	// padding. Format 2 uses this space without growing the EEPROM record.
	if (profile && c->hfi_format == 1) {
		uint16_t legacy;
		memcpy(&legacy, &c->foc_flux_lq, sizeof(legacy));
		profile = legacy == crc16((uint8_t*)c, offsetof(mc_configuration, foc_flux_lq));
		c->foc_flux_lq = 111;
		c->flux_selected = 0;
	} else {
		profile = profile && c->hfi_format == 2 &&
				c->hfi_crc == crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc));
	}
#else
	profile = profile && c->hfi_format == 1 &&
			c->hfi_crc == crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc));
#endif
	if (!profile) {
		confgenerator_set_hfi_defaults(c);
	} else if (valid) {
		hfi_lab_restore(c);
	}
	c->crc = saved;
	return valid;
}

#endif
