// SPDX-License-Identifier: GPL-3.0-or-later
// Host substitutes for an interleaved dual low-side board.
_Static_assert(sizeof(1.0) == sizeof(float), "Use firmware precision");

typedef struct {
	uint32_t CR1, CCR1, CCR2, CCR3, ARR;
	uint32_t CCER, CCMR1, CCMR2;
	bool enabled;
} TIM_TypeDef;

static TIM_TypeDef timers[2];
#define TIM1 (&timers[0])
#define TIM8 (&timers[1])
#define TIM_CR1_DIR 16u
#define TIM_CR1_UDIS 2u
#define TIM_OCMode_PWM1 0x60u
#define TIM_ForcedAction_InActive 0x40u
#define TIM_CCMR1_OC1M 0x70u
#define TIM_CCMR1_OC2M 0x7000u
#define TIM_CCMR2_OC3M 0x70u
#define TIM_CCER_CC1E 1u
#define TIM_CCER_CC1NE 4u
#define TIM_CCER_CC2E 16u
#define TIM_CCER_CC2NE 64u
#define TIM_CCER_CC3E 256u
#define TIM_CCER_CC3NE 1024u

static bool pwm_pending(const TIM_TypeDef *t) {
	bool pwm = (t->CCMR1 & TIM_CCMR1_OC1M) == TIM_OCMode_PWM1;
	assert(pwm == ((t->CCMR1 & TIM_CCMR1_OC2M) == (TIM_OCMode_PWM1 << 8)));
	assert(pwm == ((t->CCMR2 & TIM_CCMR2_OC3M) == TIM_OCMode_PWM1));
	if (pwm) assert((t->CCER & 0x555u) == 0x555u);
	// Forced inactive high sides with all three low sides on is a short,
	// not a floating bridge.
	return pwm || (t->CCER & 0x444u) == 0x444u;
}
#define TIM_GenerateEvent(t, ev) ((t)->enabled = pwm_pending(t))
#define FOC_AUX

static controller_t drive[2];
#define m_motor_1 drive[0].motor
#define m_motor_2 drive[1].motor
static int selected;
#ifdef HW_HAS_DUAL_MOTORS
static int m_isr_motor;
#endif
#define get_motor_now() (&drive[selected].motor)
#define m_init_done true
static float ADC_curr_norm_value[6], ADC_curr_raw[6];
static float adc[2][3], phase[2][3], bus;
static float read_shunt(int bridge, int phase) {
	float value = adc[bridge][phase];
	assert(isfinite(value));
	return value;
}

#define GET_CURRENT1() read_shunt(0, 0)
#define GET_CURRENT2() read_shunt(0, 1)
#define GET_CURRENT3() read_shunt(0, 2)
#define GET_CURRENT1_M2() read_shunt(1, 0)
#define GET_CURRENT2_M2() read_shunt(1, 1)
#define GET_CURRENT3_M2() read_shunt(1, 2)
#ifdef HFI_WIZARD_TEST
static float shunt_step;
#define FAC_CURRENT1 shunt_step
#else
#define FAC_CURRENT1 (3.3f / 4095.f / .005f)
#endif
#define FAC_CURRENT FAC_CURRENT1
#define FAC_CURRENT2 FAC_CURRENT1
#define FAC_CURRENT3 FAC_CURRENT1
#define FAC_CURRENT1_M2 FAC_CURRENT1
#define FAC_CURRENT2_M2 FAC_CURRENT1
#define FAC_CURRENT3_M2 FAC_CURRENT1
#define GET_INPUT_VOLTAGE() bus
// Two-shunt boards wire phase b to timer and voltage channel 3, and phase c
// to channel 2. Their firmware swaps the two back.
#ifdef HW_HAS_3_SHUNTS
#define CHANNEL_2 1
#define CHANNEL_3 2
#define TIMER_PHASES(t) ((pwm_t){(t)->CCR1, (t)->CCR2, (t)->CCR3})
#else
#define CHANNEL_2 2
#define CHANNEL_3 1
#define TIMER_PHASES(t) ((pwm_t){(t)->CCR1, (t)->CCR3, (t)->CCR2})
#endif
#define ADC_V_L1_VOLTS phase[0][0]
#define ADC_V_L2_VOLTS phase[0][CHANNEL_2]
#define ADC_V_L3_VOLTS phase[0][CHANNEL_3]
#define ADC_V_L4_VOLTS phase[1][0]
#define ADC_V_L5_VOLTS phase[1][CHANNEL_2]
#define ADC_V_L6_VOLTS phase[1][CHANNEL_3]
#define ADC_VOLTS_PH_FACTOR 1
#define VIN_R1 0
#define VIN_R2 1
#ifdef HFI_WIZARD_TEST
static float blank_ns;
#define HW_DEAD_TIME_NSEC blank_ns
#else
#define HW_DEAD_TIME_NSEC 300.f
#endif
#define FOC_ICODERAM
#define FOC_CCMRAM
#define FOC_PROFILE_BEGIN() ((void)0)
#define FOC_PROFILE_LINE() ((void)0)
#define FOC_PROFILE_LINE_FINE() ((void)0)
#define PHASE_FILTER_ON() ((void)0)
#define PHASE_FILTER_ON_M2() ((void)0)
#define PHASE_FILTER_OFF() ((void)0)
#define PHASE_FILTER_OFF_M2() ((void)0)
#define CURRENT_FILTER_ON() ((void)0)
#define CURRENT_FILTER_ON_M2() ((void)0)
#define CURRENT_FILTER_OFF() ((void)0)
#define CURRENT_FILTER_OFF_M2() ((void)0)
#define utils_sys_lock_cnt() ((void)0)
#define utils_sys_unlock_cnt() ((void)0)
#define timeout_feed_WDT(...) ((void)0)
#define virtual_motor_is_connected() false
#define virtual_motor_int_handler(...) ((void)0)
typedef enum { ENCODER_TYPE_NONE = 0, ENCODER_TYPE_SINCOS = 5 } encoder_type_t;
#define encoder_is_configured() ENCODER_TYPE_NONE
#define enc_sincos_read_phase_fast(...) abort()
#define read_encoder_phase_other(...) abort()
#define encoder_index_found_fast() (abort(), false)
#define read_encoder_phase(...) abort()
#define encoder_read_deg_multiturn() (abort(), 0.f)
#define update_pos_pid_div(...) abort()
#define foc_correct_hall(phase, dt, motor, hall) ((void)(hall), abort(), 0.f)
static int utils_read_hall_hw(bool second, int samples) {
	(void)second;
	(void)samples;
	abort();
}
static int (*const utils_read_hall_fun)(bool, int) = utils_read_hall_hw;
#define utils_read_hall(...) (abort(), 0)
#define sensor_mode_other(...) (abort(), 0.f)
#define foc_run_fw(...) abort()
#ifdef HFI_WIZARD_TEST
#define mc_interface_temp_motor_filtered() (-50.f)
static float control_mode_other(motor_all_state_t *, const mc_configuration *, mc_control_mode, float, float);
static float sensor_openloop_assist(motor_all_state_t *, const mc_configuration *, float);
static void full_brake_hw(motor_all_state_t *);
#else
#define control_mode_other(...) (abort(), 0.f)
#define sensor_openloop_assist(...) (abort(), 0.f)
#define full_brake_hw(...) abort()
#endif
#define audio_inject(...) abort()
static void commands_plot_set_graph(int n) { (void)n; }
static void commands_send_plot_points(float x, float y) { (void)x; (void)y; }

static int posted;
static mc_fault_code fault_code;
static void mc_interface_set_fault_info(const char *info, int n, float a, float b) {
	(void)info; (void)n; (void)a; (void)b;
}
static void mc_interface_fault_stop(mc_fault_code code, bool second, bool isr) {
	assert(isr);
#ifndef HFI_WIZARD_TEST
	assert(code == FAULT_CODE_ABS_OVER_CURRENT);
#endif
	fault_code = code;
	posted = 1 + second;
}
static float loop_dt;
static void mc_interface_mc_timer_isr_foc(bool second, float dt, float input_voltage) {
	(void)input_voltage;
	assert(!loop_dt && dt > 0.f);
#ifdef HW_HAS_DUAL_MOTORS
	assert(m_isr_motor == 1 + second);
#endif
	assert(timers[second].CR1 & TIM_CR1_DIR);
	loop_dt = dt;
#ifdef HFI_WIZARD_TEST
	motor_all_state_t *m = &drive[second].motor;
	const motor_state_t *s = &m->m_motor_state;
	float val = m->m_conf->l_slow_abs_current ? s->i_abs_filter : s->i_abs;
	if (fabsf(val) > m->m_conf->l_abs_current_max) {
		mc_interface_fault_stop(FAULT_CODE_ABS_OVER_CURRENT, second, true);
	}
#endif
}
static void control_loop(motor_all_state_t *, bool, bool);
static void control_current(motor_all_state_t *, float);
static float control_loop_off(motor_all_state_t *, float, bool);
static void stop_pwm_hw(motor_all_state_t *);
static void update_hfi_samples(foc_hfi_samples, volatile motor_all_state_t *);
// V7 must receive no shunt data on a low-side board.
static void check_seven(hfi_foc_t *h, motor_all_state_t *m, const float *abc) {
	assert((abc == NULL) == HFI_SAT_LOW_SIDE);
	hfi_foc_seven(h, m, abc);
}

// Calibration is run separately, before the saved configuration is replayed.
static const motor_all_state_t *foc_calibration_motor;
static void foc_calibration_adc(bool v7, const float *currents) {
	(void)v7;
	(void)currents;
	abort();
}

#define hfi_foc_seven check_seven
#ifdef HFI_WIZARD_TEST
#include "wizard-isr.inc"
#else
static int replay_stagger = -1;
#include "dual.inc"
#endif
#undef hfi_foc_seven
#ifdef HFI_WIZARD_TEST
#include "production.inc"
#else
#include "dual-production.inc"
#endif
