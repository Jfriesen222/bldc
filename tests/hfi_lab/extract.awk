# Pull complete definitions from this checkout, in dependency order.
# Require a unique body and the stock shunt-selection markers so that a
# firmware refactor cannot silently change which controller is compared.
BEGIN {
	n = split("foc_overmod_radius foc_precalc_duty foc_precalc_values foc_precalc_live_values foc_precalc_svm " \
		"update_hfi_samples hfi_update hfi_inject_v1 hfi_inject " \
		"control_current_legacy_hfi control_current_pwm_mode control_current_pf_fault " \
		"control_current_hfi_sat_out control_current_clear_hfi " \
		"update_valpha_vbeta_pf_slow update_valpha_vbeta control_2dof_dt_taper control_2dof " \
		"foc_limit_in_current set_current_targets set_current_targets_after_1dof " \
		"control_current control_loop_tacho_step control_loop_off", name, " ")
}

function origin(   path) {
	path = FILENAME
	sub(/^.*\/motor\//, "motor/", path)
	return sprintf("#line %d \"%s\"\n", FNR, path)
}

/^#define [A-Za-z0-9_]+_CUTOFF_HZ/ { constants = constants $0 "\n" }
/^#define SHUNT_PICK_THR / { threshold = $0; thresholds++ }
/else if \(conf_now->foc_current_sample_mode == FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO\) \{$/ {
	pick = origin() "\n"
	starts++
	copying = 1
	next
}
copying && /} else if \(conf_now->foc_current_sample_mode == FOC_CURRENT_SAMPLE_MODE_BEST_SENSOR\)/ {
	copying = 0
	stops++
}
copying { pick = pick $0 "\n" }

/^(void |float |static |FOC_ICODERAM |FOC_AUX )/ {
	for (i = 1; i <= n; i++) {
		if (!index($0, " " name[i] "(")) continue
		definition = origin() $0 "\n"
		while ($0 !~ /[;{]/ && getline > 0) definition = definition $0 "\n"
		if ($0 !~ /\) \{$/) next
		while (getline > 0) {
			definition = definition $0 "\n"
			if ($0 == "}") break
		}
		if ($0 == "}") {
			body[i] = definition
			found[i]++
		}
		next
	}
}

END {
	if (thresholds != 1 || starts != 1 || stops != 1 || copying) {
		print "Unexpected FOC shunt-selection block" > "/dev/stderr"
		exit 1
	}
	print "#ifdef HFI_PICK_SHUNTS"
	print threshold
	printf "%s", pick
	print "#else"
	printf "%s", constants
	for (i = 1; i <= n; i++) {
		if (found[i] != 1) {
			print "Expected one definition of " name[i] > "/dev/stderr"
			exit 1
		}
		if (name[i] == "control_current_hfi_sat_out") print "#ifdef HFI_SAT_FOC"
		if (name[i] == "control_loop_off") print "#ifdef HFI_SAT_FOC"
		if (name[i] == "control_2dof_dt_taper") print "#ifdef FOC_FLUX_OBSERVER"
		# dual/extract.awk has these for control_loop too. The first copy is used.
		if (name[i] == "foc_limit_in_current") print "#ifndef HFI_TARGETS_0\n#define HFI_TARGETS_0"
		if (name[i] == "set_current_targets") print "#ifndef HFI_TARGETS_1\n#define HFI_TARGETS_1"
		if (name[i] == "set_current_targets_after_1dof") print "#ifndef HFI_TARGETS_2\n#define HFI_TARGETS_2"
		if (name[i] == "control_loop_tacho_step") print "#ifndef HFI_TARGETS_3\n#define HFI_TARGETS_3"
		if (name[i] == "control_current_pf_fault" || name[i] == "update_valpha_vbeta_pf_slow") print "#ifdef HW_HAS_PHASE_FILTERS"
		printf "%s", body[i]
		if (name[i] == "control_loop_off" || name[i] == "control_current_pf_fault" || name[i] == "update_valpha_vbeta_pf_slow" ||
				name[i] == "control_current_hfi_sat_out" || name[i] == "control_loop_tacho_step" ||
				name[i] == "control_2dof_dt_taper" || name[i] == "foc_limit_in_current" ||
				index(name[i], "set_current_targets")) print "#endif"
	}
	print "#endif"
}
