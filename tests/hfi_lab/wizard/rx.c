// SPDX-License-Identifier: GPL-3.0-or-later
#include "record.h"

// Model a SET followed by GET. VESC Tool rounds scaled replies to the nearest
// integer. The stock firmware casts to an integer after float multiplication.
int main(void) {
	char line[1380];
	while (fgets(line, sizeof(line), stdin)) {
		uint8_t wire[PACKET_MAX_PL_LEN];
		mc_configuration c;
		if (!read_record(&c, line))
			return 2;
		const int len = confgenerator_serialize_mcconf(wire, &c);
		if (len != wire_len())
			return 4;
		for (int i = 0; i < len; i++)
			printf("%02x", wire[i]);
		putchar('\n');
	}
	return ferror(stdin) || ferror(stdout);
}
