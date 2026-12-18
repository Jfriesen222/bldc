// SPDX-License-Identifier: GPL-3.0-or-later
// Find a physical V0 with no callback on an unmodified run. Replay to
// that edge for each probe. Full-rate controls use an ordinary V0.
static int replay(fit_t f[2], int target, int edge) {
	int hz = f[0].hz;
	axis_t x[2] = {0};
	trace_t trace[2];
	memset(m_sat, 0, sizeof(m_sat));
	for (int i = 0; i < 2; i++) setup(x + i, i, f[i], i ? -1 : 1);
	for (int k = 0; k < hz / 20; k++) {
		for (int i = 0; i < 2; i++) command(x + i, i, k, hz, i ? -1 : 1, HOLD);
		if (k == edge) {
			for (int i = 0; i < 2; i++) timers[i].CR1 = i == target ? TIM_CR1_DIR : 0;
			mcpwm_foc_tim_sample_int_handler();
			for (int i = 0; i < 2; i++) sample(i, &x[i].p, i != target);
			return k;
		}
		tick(x, k, hz, 3, trace);
		if (edge < 0 && k >= hz / 25 && (k & 1) == target && !loop_dt) return k;
	}
	return -1;
}

static bool trip_test(fit_t f[2], int i) {
	int hz = f[i].hz;
	int edge = replay(f, i, -1);
	bool skipped = edge >= 0;
	if (!skipped) {
		assert(!hfi_foc_pair_pi(&drive[i].motor));
		edge = hz / 25 + i;
	}
	// A missed sample must release just this motor without posting a fault, even
	// on a V0 where the PI and its normal fault checks are skipped.
	assert(replay(f, i, edge) == edge);
	m_sat[i].sat.next = 255;
	fault_code = FAULT_CODE_NONE;
	posted = 0;
	loop_dt = 0;
	mcpwm_foc_adc_int_handler(NULL, 0);
	assert(fault_code == FAULT_CODE_NONE && !posted);
	assert(drive[i].motor.m_state == MC_STATE_OFF && !timers[i].enabled);
	assert(drive[!i].motor.m_state == MC_STATE_RUNNING && timers[!i].enabled);
	bool pass = true;
	for (int slow = 0; slow < 2; slow++) {
		for (int test = 0; test < 5; test++) {
			int at = replay(f, i, edge);
			assert(at == edge && m_sat[i].locked && m_sat[i].injecting);
			motor_all_state_t *m = &drive[i].motor;
			m->m_conf->l_slow_abs_current = slow;
			float limit = m->m_conf->l_abs_current_max;
			const float ratio[] = {.80f, .95f, .95f, 1.05f, .95f};
			float count = roundf(ratio[test] * limit / FAC_CURRENT1);
			// Balanced vectors on two axes and a common-mode negative control.
			const float pattern[][3] = {{0, 1, -1}, {0, 1, -1}, {1, -1, 0}, {0, 1, -1}, {1, 1, 1}};
			for (int j = 0; j < 3; j++) {
				assert(isnan(adc[!i][j])); // The other motor is at V7.
				adc[i][j] = 2048.f + pattern[test][j] * count;
			}
			posted = 0;
			fault_code = FAULT_CODE_NONE;
			loop_dt = 0;
			mcpwm_foc_adc_int_handler(NULL, 0);
			assert(!m_isr_motor && (!loop_dt == skipped));
			assert(drive[!i].motor.m_state == MC_STATE_RUNNING && timers[!i].enabled);
			const motor_state_t *s = &m->m_motor_state;
			bool callback_over = loop_dt && (slow ? s->i_abs_filter : s->i_abs) > limit;
			bool stopped = m->m_state == MC_STATE_OFF;
			bool fast = !slow && test >= 1 && test <= 3;
			// Phase-overlimit samples consumed by HFI also stop independently.
			bool invalid = test == 3 && (!skipped || hz == 30000);
			bool trip = (skipped && fast) || invalid;
			bool ok = posted == (trip ? i + 1 : 0) &&
					fault_code == (trip ? FAULT_CODE_ABS_OVER_CURRENT : FAULT_CODE_NONE) &&
					callback_over == (!skipped && fast && !invalid) &&
					stopped == (invalid || (skipped && fast)) && stopped != timers[i].enabled;
			printf("%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", hz, i + 1, skipped, slow, test,
					limit, count * FAC_CURRENT1, test == 4 ? 0. : count * FAC_CURRENT1 * TWO_BY_SQRT3,
					callback_over, posted, stopped, ok);
			pass &= ok;
		}
	}
	return pass;
}
