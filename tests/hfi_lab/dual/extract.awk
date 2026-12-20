# Capture the dual state, register writes, COM/ADC handlers,
# control loop and start/stop paths. production.inc supplies control_current.
function origin() { print "#line " FNR " \"" FILENAME "\"" }

(phase ? /^FOC_CCMRAM static hfi_foc_t m_sat;/ : /^FOC_CCMRAM static hfi_foc_t m_sat\[2\];/) { state++; copy = 1; origin() }
# Both register write variants. Two-shunt boards write phase b to channel 3.
/^#define TIMER_UPDATE_DUTY_M1\(/ && !pwm { pwm++; pcopy = 1; print "#ifdef HW_HAS_3_SHUNTS"; origin() }
pcopy && /^#else/ { print; pcopy = 2; next }
pcopy && /^#endif/ { print; pcopy = 0; next }
pcopy { print; next }
copy && (/^#else/ || (phase && /^#endif/)) { copy = 0 }
copy { print; next }

/^#define M_MOTOR\(is_second_motor\)/ && (phase ? /void.*m_motor_1/ : /m_motor_2/) { motor++; print }

/^void mcpwm_foc_tim_sample_int_handler\(void\) {/ { irq++; block = 1; origin() }
block && /^#pragma GCC pop_options/ { block = 0; stop++ }
!wizard && block && /sat_now->stagger =/ {
	stagger++; print
	print "if (replay_stagger >= 0) sat_now->stagger = replay_stagger;"
	next
}
# production.inc has these for control_current too. The first copy is used.
block && /^static .*float foc_limit_in_current\(/ {
	print "#ifndef HFI_TARGETS_0\n#define HFI_TARGETS_0"
	print
	while ($0 != "}" && getline > 0) print
	print "#endif"
	next
}
block && /^static .*void set_current_targets(_after_1dof)?\(/ {
	targets++
	print "#ifndef HFI_TARGETS_" targets "\n#define HFI_TARGETS_" targets
	print
	while ($0 != "}" && getline > 0) print
	print "#endif"
	next
}
block && /^static inline .*void control_loop_tacho_step\(/ {
	print "#ifndef HFI_TARGETS_3\n#define HFI_TARGETS_3"
	print
	while ($0 != "}" && getline > 0) print
	print "#endif"
	next
}
block { print; next }

/^void (mcpwm_foc_stop_pwm|mcpwm_foc_set_current)\(.*\) {$/ ||
(!wizard && /^void configure\(.*\) {$/) ||
/^FOC_AUX .*void set_bridge\(/ ||
/^static void (stop_pwm_hw|start_pwm_hw)\(.*\) {$/ {
	count++; origin()
	do { print } while ($0 != "}" && getline > 0)
}

# Run the firmware brake path and its 1 kHz update on a free shaft.
wizard && (/^void mcpwm_foc_set_brake_current\(/ ||
	/^static void (start_motor_if_needed|start_motor_for_current|full_brake_hw|timer_update)\(.*\) {$/ ||
	/^FOC_AUX .*float control_mode_cold\(/ ||
	/^static float (control_mode_other|sensor_openloop_assist)\(/) {
	brake++; origin()
	do { print } while ($0 != "}" && getline > 0)
}
END {
	if (wizard && brake != 8) {
		print "Unexpected brake extraction markers" > "/dev/stderr"
		exit 1
	}
	if (targets != 2 || state != 1 || pwm != 1 || motor != 1 || irq != 1 || stop != 1 || count != (wizard ? 5 : 6) || (!wizard && stagger != 1)) {
		print "Unexpected dual FOC extraction markers" > "/dev/stderr"
		exit 1
	}
}
