# Host replay of the production SET_MCCONF normalization. Pull the two
# hardware defaults that aren't normally overridden by these board headers.
/^#define (HW_LIM_FOC_CTRL_LOOP_FREQ|HW_FOC_CURRENT_FILTER_LIM)[[:space:]]/ {
	print "#ifndef " $2
	print
	print "#endif"
	defaults++
}
/^inline static float hw_lim_upper\(/ { print; upper++ }
/^void commands_apply_mcconf_hw_limits\(.*\) \{$/ {
	print "#line " FNR " \"" FILENAME "\""
	do { print } while ($0 != "}" && getline > 0)
	if ($0 == "}") limits++
}
END {
	if (defaults != 2 || upper != 1 || limits != 1) {
		print "Unexpected motor configuration limits" > "/dev/stderr"
		exit 1
	}
}
