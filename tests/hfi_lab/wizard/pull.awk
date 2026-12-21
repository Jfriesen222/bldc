# Extract complete firmware functions, to keep the harness in sync with the detector.
BEGIN {
	n = split("mcpwm_foc_measure_resistance mcpwm_foc_measure_inductance " \
			"mcpwm_foc_measure_inductance_current measure_coasting_flux conf_general_measure_flux_linkage_openloop " \
			"conf_general_calc_apply_foc_cc_kp_ki_gain measure_r_l_imax flux_test_current hfi_reset_profile configure_detection apply_detection conf_general_detect_apply_all_foc", name)
}
function die(msg) { print msg > "/dev/stderr"; failed=1; exit 1 }
/^(int |void |static |__attribute__)/ {
	for (i=1;i<=n;i++) {
		if (!index($0, " " name[i] "(")) continue
		sub(/^__attribute__\(\(section\("\.text2"\)\)\) /,"")
		s = "#line " FNR " \"" FILENAME "\"\n" $0 "\n"
		while ($0 !~ /[;{]/ && getline > 0) s=s $0 "\n"
		if ($0 !~ /\) \{$/) next
		while (getline > 0) {
			s = s $0 "\n"
			if ($0 == "}") break
		}
		if ($0 != "}" || ++matches[i] != 1) die("Unexpected body for " name[i])
		# Simulate each motor independently. Keep the dual firmware's spin frequency.
		if (i == n && sub(/#ifdef HW_HAS_DUAL_MOTORS\n\tmcconf->foc_f_zv = 25000\.0;/,"#if HFI_SAT_LOW_SIDE\n\tmcconf->foc_f_zv = 25000.0;",s) != 1)
			die("Unexpected dual controller spin setup")
		body[i]=s
		next
	}
}
END {
	if (failed) exit 1
	for (i=1;i<=n;i++) {
		if (!matches[i]) die("Missing firmware function " name[i])
		printf "%s", body[i]
	}
}
