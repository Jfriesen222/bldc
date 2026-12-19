# SPDX-License-Identifier: GPL-3.0-or-later
# Extract the parts of the firmware that settings.c checks.
# Usage: awk -v part=sanitize -f settings.awk motor/mc_interface.c
#        awk -v part=fields -f settings.awk confgenerator.c
part == "sanitize" && /^static void clamp_setting\(/ { on = 1; print "#line " FNR " \"" FILENAME "\"" }
part == "sanitize" && on { print }
part == "sanitize" && on && /^void mc_interface_sanitize_configuration\(/ { last = 1 }
part == "sanitize" && last && /^}$/ { found = 1; exit }
# One line for each field that the motor configuration parser reads, with
# the scale of the float16 ones.
part == "fields" && /^bool confgenerator_deserialize_mcconf\(/ { on = 1 }
part == "fields" && on && /^}$/ { exit }
part == "fields" && on && /^\tconf->/ {
	name = $1
	sub(/^conf->/, "", name)
	if (split($0, a, /buffer_get_float16\(buffer, |, &ind/) == 3) {
		print "F16(" name ", " a[2] ")"
	} else {
		print "SAME(" name ")"
	}
	found++
}
END {
	if (!found) {
		print "settings.awk: no " part " in " FILENAME > "/dev/stderr"
		exit 1
	}
}
