// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef NDEBUG
#error The motor replay requires the controller and plant assertions.
#endif
// Wire format comes from VESC Tool. Feed the next step a profile restored from storage.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "hfi_foc.h"
#include "mcconf_default.h"
#include "appconf_default.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "confgenerator.c"
#include "hfi_storage.h"

static int nibble(char c) {
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

static bool read_record(mc_configuration *c, const char *record) {
	uint8_t wire[HFI_MCCONF_LEN];
	if (strcspn(record, "\r\n") != sizeof(wire) * 2)
		return false;
	for (unsigned i = 0; i < sizeof(wire); i++) {
		int a = nibble(record[2 * i]);
		int b = nibble(record[2 * i + 1]);
		if (a < 0 || b < 0)
			return false;
		wire[i] = 16 * a + b;
	}
	*c = (mc_configuration){0};
	if (!confgenerator_deserialize_mcconf(wire, c))
		return false;
	hfi_storage_pack(c);
	if (!hfi_storage_unpack(c, sizeof(*c)))
		return false;
	uint8_t out[HFI_MCCONF_LEN];
	if (confgenerator_serialize_mcconf(out, c) != sizeof(out))
		return false;
	// Firmware returns truncated F16 values. Verify a second write of
	// the canonical packet is stable. The client checks the first against
	// the requested parameters using Utility's actual comparison.
	if (memcmp(wire, out, sizeof(out))) {
		mc_configuration reread = {0};
		if (!confgenerator_deserialize_mcconf(out, &reread) ||
		    confgenerator_serialize_mcconf(wire, &reread) != sizeof(wire) ||
		    memcmp(wire, out, sizeof(out)))
			return false;
	}
	c->lo_current_max = c->l_current_max * c->l_current_max_scale;
	c->lo_current_min = c->l_current_min * c->l_current_min_scale;
	c->lo_in_current_max = c->l_in_current_max * c->l_in_current_max_scale;
	c->lo_in_current_min = c->l_in_current_min * c->l_in_current_min_scale;
	return true;
}
