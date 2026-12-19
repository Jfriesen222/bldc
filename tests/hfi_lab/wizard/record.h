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
#include "comm/packet.h"
#define CONF_GENERAL_H_
#define HW_DEFAULT_ID 0
#include "confgenerator.c"

static int nibble(char c) {
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

// Serialized length of the motor configuration, the same for all values
static int wire_len(void) {
	uint8_t wire[PACKET_MAX_PL_LEN];
	mc_configuration c = {0};
	return confgenerator_serialize_mcconf(wire, &c);
}

static bool read_record(mc_configuration *c, const char *record) {
	uint8_t wire[PACKET_MAX_PL_LEN];
	const int len = wire_len();
	if (strcspn(record, "\r\n") != 2 * (size_t)len)
		return false;
	for (int i = 0; i < len; i++) {
		int a = nibble(record[2 * i]);
		int b = nibble(record[2 * i + 1]);
		if (a < 0 || b < 0)
			return false;
		wire[i] = 16 * a + b;
	}
	*c = (mc_configuration){0};
	if (!confgenerator_deserialize_mcconf(wire, c))
		return false;
	uint8_t out[PACKET_MAX_PL_LEN];
	if (confgenerator_serialize_mcconf(out, c) != len)
		return false;
	// Firmware returns truncated F16 values. Verify a second write of
	// the canonical packet is stable. The client checks the first against
	// the requested parameters using Utility's actual comparison.
	if (memcmp(wire, out, len)) {
		mc_configuration reread = {0};
		if (!confgenerator_deserialize_mcconf(out, &reread) ||
		    confgenerator_serialize_mcconf(wire, &reread) != len ||
		    memcmp(wire, out, len))
			return false;
	}
	c->lo_current_max = c->l_current_max * c->l_current_max_scale;
	c->lo_current_min = c->l_current_min * c->l_current_min_scale;
	c->lo_in_current_max = c->l_in_current_max * c->l_in_current_max_scale;
	c->lo_in_current_min = c->l_in_current_min * c->l_in_current_min_scale;
	return true;
}
