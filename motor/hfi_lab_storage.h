// SPDX-License-Identifier: GPL-3.0-or-later
// The existing motor record must remain readable in both directions.
// Keep a sensorless 8.00 prefix when the experimental sensor is selected.
// Cover both the prefix and the appended profile with a second CRC so a
// change by stock firmware cannot silently reactivate an old calibration.
#ifndef HFI_LAB_STORAGE_H_
#define HFI_LAB_STORAGE_H_

#include <stddef.h>
#include "confgenerator.h"
#include "crc.h"

#define HFI_BASE_SIZE offsetof(mc_configuration, foc_hfi_sat_a)

static inline void hfi_lab_pack(mc_configuration *c) {
	c->hfi_selected = c->foc_sensor_mode == FOC_SENSOR_MODE_HFI_SAT;
	if (c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
	}
	c->hfi_format = 1;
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
	if (bytes != sizeof(*c) || c->hfi_format != 1 ||
			c->hfi_crc != crc16((uint8_t*)c, offsetof(mc_configuration, hfi_crc))) {
		confgenerator_set_hfi_defaults(c);
	} else if (valid && c->hfi_selected) {
		c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	}
	c->crc = saved;
	return valid;
}

#endif
