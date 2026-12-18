// SPDX-License-Identifier: GPL-3.0-or-later
#include "record.h"

// Model a SET followed by GET. VESC Tool rounds scaled replies to the nearest
// integer. The stock firmware casts to an integer after float multiplication.
int main(void) {
	char line[1380];
	while (fgets(line, sizeof(line), stdin)) {
		uint8_t wire[HFI_MCCONF_LEN];
		mc_configuration c;
		if (!read_record(&c, line))
			return 2;
		if (confgenerator_serialize_mcconf(wire, &c) != sizeof(wire))
			return 4;
		for (unsigned i = 0; i < sizeof(wire); i++)
			printf("%02x", wire[i]);
		putchar('\n');
	}
	return ferror(stdin) || ferror(stdout);
}
