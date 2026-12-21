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

// A V0 of motor target eight V0s into its scan from rest.
static int scan_edge(fit_t f[2], int target) {
	int hz = f[0].hz;
	axis_t x[2] = {0};
	trace_t trace[2];
	memset(m_sat, 0, sizeof(m_sat));
	for (int i = 0; i < 2; i++) setup(x + i, i, f[i], i ? -1 : 1);
	int seen = 0;
	for (int k = 0; k < hz / 20; k++) {
		for (int i = 0; i < 2; i++) command(x + i, i, k, hz, i ? -1 : 1, HOLD);
		const hfi_foc_t *h = &m_sat[target];
		if ((k & 1) == target && h->injecting && !h->locked && h->sat.status == HFI_ACQUIRING && ++seen == 8) {
			return k;
		}
		tick(x, k, hz, 3, trace);
	}
	return -1;
}

static bool trip_test(fit_t f[2], int i) {
	int hz = f[i].hz;
	int edge = replay(f, i, -1);
	bool skipped = edge >= 0;
	if (!skipped) {
		edge = hz / 25 + i;
	}
	// A missed sample must release just this motor without posting a fault, even
	// on a V0 where the PI and its normal fault checks are skipped.
	assert(replay(f, i, edge) == edge);
	m_sat[i].sat.status = HFI_NO_RESPONSE;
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
			// While tracking the callback checks the current, filtered or not, as without LC-HFI.
			bool fast = !slow && test >= 1 && test <= 3;
			bool trip = skipped && fast;
			bool ok = posted == (trip ? i + 1 : 0) &&
					fault_code == (trip ? FAULT_CODE_ABS_OVER_CURRENT : FAULT_CODE_NONE) &&
					callback_over == (!skipped && fast) && stopped == trip && stopped != timers[i].enabled;
			printf("%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", hz, i + 1, skipped, slow, test,
					limit, count * FAC_CURRENT1, test == 4 ? 0. : count * FAC_CURRENT1 * TWO_BY_SQRT3,
					callback_over, posted, stopped, ok);
			pass &= ok;
		}
	}
	// Tests 5 and 6 are in the scan, below and above the limit. The current
	// controller and the filtered check see no current there. A pulse above
	// the limit stops the motor with the overcurrent fault in both modes.
	int scan = scan_edge(f, i);
	assert(scan >= 0);
	for (int slow = 0; slow < 2; slow++) {
		for (int test = 5; test < 7; test++) {
			assert(replay(f, i, scan) == scan && m_sat[i].injecting && !m_sat[i].locked);
			motor_all_state_t *m = &drive[i].motor;
			m->m_conf->l_slow_abs_current = slow;
			float limit = m->m_conf->l_abs_current_max;
			float count = roundf((test == 5 ? .80f : .95f) * limit / FAC_CURRENT1);
			const float pattern[3] = {0, 1, -1};
			for (int j = 0; j < 3; j++) {
				assert(isnan(adc[!i][j]));
				adc[i][j] = 2048.f + pattern[j] * count;
			}
			// The other motor can still be in its coast check.
			mc_state other = drive[!i].motor.m_state;
			bool other_on = timers[!i].enabled;
			posted = 0;
			fault_code = FAULT_CODE_NONE;
			loop_dt = 0;
			mcpwm_foc_adc_int_handler(NULL, 0);
			assert(!m_isr_motor && loop_dt);
			assert(drive[!i].motor.m_state == other && timers[!i].enabled == other_on);
			const motor_state_t *s = &m->m_motor_state;
			bool callback_over = (slow ? s->i_abs_filter : s->i_abs) > limit;
			bool stopped = m->m_state == MC_STATE_OFF;
			bool trip = test == 6;
			bool ok = posted == (trip ? i + 1 : 0) &&
					fault_code == (trip ? FAULT_CODE_ABS_OVER_CURRENT : FAULT_CODE_NONE) &&
					!callback_over && stopped == trip && stopped != timers[i].enabled;
			printf("%d,%d,0,%d,%d,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", hz, i + 1, slow, test,
					limit, count * FAC_CURRENT1, count * FAC_CURRENT1 * TWO_BY_SQRT3,
					callback_over, posted, stopped, ok);
			pass &= ok;
		}
	}
	return pass;
}
