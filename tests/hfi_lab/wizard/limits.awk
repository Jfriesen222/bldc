# Host replay of the production SET_MCCONF normalization. Pull the three
# hardware defaults that aren't normally overridden by these board headers.
/^#ifndef (HW_LIM_FOC_CTRL_LOOP_FREQ|HW_FOC_CURRENT_FILTER_LIM|HW_LIM_FOC_OVERMOD)$/ {
	# Keep the board selection inside the PWM limit.
	do {
		print
		if (/^#if/) depth++
		if (/^#endif/) depth--
	} while (depth && getline > 0)
	if (!depth) defaults++
}
/^inline static float hw_lim_upper\(/ { print; upper++ }
/^void commands_apply_mcconf_hw_limits\(.*\) \{$/ {
	print "#line " FNR " \"" FILENAME "\""
	do { print } while ($0 != "}" && getline > 0)
	if ($0 == "}") limits++
}
END {
	if (defaults != 3 || upper != 1 || limits != 1) {
		print "Unexpected motor configuration limits" > "/dev/stderr"
		exit 1
	}
}
