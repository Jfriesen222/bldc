# SPDX-License-Identifier: GPL-3.0-or-later
# Extract the production shared PWM rate rules for the host test in rate.c.
# Usage: awk -v part=store|init|live|limits|write -f rate.awk <source>
function body() {
	sub(/^__attribute__\(\(section\("\.text2"\)\)\) /, "")
	print "#line " FNR " \"" FILENAME "\""
	do { print } while ($0 != "}" && getline > 0)
	found++
}
part == "store" && /^static float stored_f_zv/ { print; found++ }
part == "store" && /void conf_general_read_mc_configuration\(/ { body() }
part == "store" && /bool (write|conf_general_store)_mc_configuration\(/ { body() }
part == "init" && /^void mcpwm_foc_init\(/ { init = 1 }
part == "init" && init && /^\tconf_m2->foc_f_zv = / { print; found++; init = 0 }
part == "live" && /^\t\ttimer_reinit\(\(int\)configuration->foc_f_zv\);$/ {
	do { print } while ($0 !~ /foc_precalc_values\(.*m_motor_2\);$/ && getline > 0)
	found++
}
part == "limits" && /^HFI_COLD_OS bool hfi_foc_supported\(/ { body() }
part == "write" && /Both motors share the PWM timer/ {
	do { print } while (getline > 0 && $0 != "#endif")
	found++
}
END {
	want = part == "store" ? 4 : 1
	if (found != want) {
		print "Shared rate source changed: " part > "/dev/stderr"
		exit 1
	}
}
