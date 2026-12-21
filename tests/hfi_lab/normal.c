// SPDX-License-Identifier: GPL-3.0-or-later
// Native V0 PI and V7 preload path. The plant alone sees true rotor angle.
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "hfi_foc.h"
static hfi_foc_t m_sat;
static bool stopped;
static float deadtime = 360e-9f;
static float duty_cap = 1.f; // set by the duty and brake modes
static void hfi_stop(bool second) {
	(void)second;
	stopped = true;
}
#include "firmware.c"
#include "cases.h"

static controller_t d;
static plant_t plant;

typedef struct {
	float current, ld, lq, r, dead, drop, reference, a, b;
	float gain, pm;
	int ratio, mode, invert;
} calibration_t;

static calibration_t measured[3][2];
static float loaded_gain;

// Six independent assemblies from sensorless pair. Read the applied
// settings only. The mechanical plant retains its original parameters.
static void read_calibration(void) {
	const char *noise[] = {"adc5", "adc10", "bench"};
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 2; j++) {
			int rate;
			char name[16];
			calibration_t *p = &measured[i][j];
			int n = scanf("%15s %d %f %f %f %f %f %d %f %f %d %d %f %f", name, &rate,
					&p->current, &p->ld, &p->lq, &p->r, &p->dead, &p->ratio, &p->drop,
					&p->reference, &p->mode, &p->invert, &p->a, &p->b);
			if (n != 14 || strcmp(name, noise[i]) || rate != 30000 + 10000 * j ||
					p->current != 100.f || p->mode != 1 || p->invert) {
				fprintf(stderr, "Bad 6374 calibration for %s, rate %d\n", noise[i], j);
				exit(2);
			}
		}
	}
}

// A cross saturation a is the q response to a d pulse per unit of q
// current at the reference current, which is what the table holds. It
// spans the current limit, as after a calibration under load.
static void set_cross(mc_configuration *c, float a) {
	float top = a * c->l_current_max / c->foc_lc_hfi_current;
	c->foc_lc_hfi_cross[0] = 100.f * top;
	c->foc_lc_hfi_cross[1] = 0.f;
	c->foc_lc_hfi_load = c->l_current_max;
}

static void setup(float angle, int rate, int observer) {
	configure(&d, (setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
			.pm = .00245f, .max_current = loaded_gain ? 100.f : 60.f, .f_zv = rate, .bus = 24.4f, .bandwidth = 2500.f,
			.start_count = 32}, 0.f);
	d.adc_step = .0805860758f;
	mc_configuration *c = &d.conf;
	c->foc_sensor_mode = FOC_SENSOR_MODE_LC_HFI;
	c->foc_lc_hfi_current = 31.f;
	set_cross(c, .055321831f);
	c->foc_current_kp = .03f;
	c->foc_current_ki = 50.f;
	c->foc_sl_erpm_hfi = 3000;
	c->foc_observer_type = observer;
	if (loaded_gain || getenv("FLUX")) {
		c->foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
		c->foc_observer_gain = 1e3f / SQ(c->foc_motor_flux_linkage);
		c->foc_flux_drop = .106f;
		c->foc_cc_decoupling = FOC_CC_DECOUPLING_CROSS_BEMF;
	}
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
	// The dead time of the plant below, as the detection measures it. LC-HFI sizes its carrier from it.
	c->foc_dt_us = .36f;
	foc_precalc_values(&d.motor);
	d.motor.m_gamma_now = 4.f * MCCONF_FOC_OBSERVER_GAIN * MCCONF_FOC_OBSERVER_GAIN_SLOW;
	d.motor.m_pwm_mode = FOC_PWM_ENABLED;
	hfi_foc_reset(&m_sat);
	plant = (plant_t){.m = {.r = .023315, .ld = 9.07e-6, .lq = 14.77e-6, .pm = .00245,
			.pairs = 7, .rated = 31, .inertia = .00026, .a30 = .027, .a12 = .0276,
			.a40 = .007, .a22 = .012, .a04 = .006, .damper = .035, .tau = 90e-6},
			.inv = {.bus = 24.4, .low_side = HFI_SAT_LOW_SIDE, .adc_step = .0805860758, .noise = .010, .dead = 360e-9,
			.diode = .75, .ron = .0018, .filter = 1.2e-6, .substeps = 2, .sample_delay = .37e-6,
			.slices = 5}, .friction = .00015, .coulomb = .003, .rng = 991};
	init_poles(&plant.inv, 1.);
	initialize(&plant, angle, 0);
}

// The Park angle belongs to the V0 ADC sample. By the time tick()
// returns, the plant has already advanced to the next timer extremum.
static double sample_theta;

static bool tick(bool v7, float target) {
	if (!v7) {
		sample_theta = plant.x.theta;
	}
	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = &d.conf;
	pwm_t preload = d.write;
	double raw[3];
	sample_adc(&plant, v7, raw);
	float abc[3] = {raw[0], raw[1], raw[2]};
	if (v7) {
		if (m_sat.observer) {
			if (!hfi_foc_reenter(&m_sat, m)) {
				return false;
			}
		} else if (m_sat.injecting) {
			uint32_t duty[3];
			hfi_foc_voltage_v7(&m_sat, m, duty);
			hfi_foc_seven(&m_sat, m, HFI_SAT_LOW_SIDE ? NULL : abc);
			d.write = (pwm_t){duty[0], duty[1], duty[2]};
		}
	} else {
		longest_zero(m, preload, false, abc[0], abc[1], abc[2]);
		if (!hfi_foc_sample(&m_sat, m, hfi_sat_clarke(abc[0], abc[1], abc[2]))) {
			return false;
		}
		if (!m_sat.injecting) {
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta, m->p_dt,
					&m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_phase_now_observer += m->m_pll_speed * m->p_dt * (.5f + c->foc_observer_offset);
			utils_norm_angle_rad(&m->m_phase_now_observer);
		} else {
			m->m_flux.tracking = false;
		}
		st->phase = m->m_phase_now_observer;
		utils_fast_sincos_better(st->phase, &st->phase_sin, &st->phase_cos);
		st->id_target = 0;
		st->iq_target = target;
		m->m_was_control_duty = duty_cap < c->l_max_duty;
		st->max_duty = fminf(c->l_max_duty, duty_cap);
		if (m_sat.injecting) {
			hfi_foc_limits(&m_sat, m, &st->id_target, &st->iq_target);
			assert(m_sat.locked || (!st->iq_target && !st->id_target));
		}
		control_current(m, m->p_dt);
		speed_update(m, st->phase);
	}
	if (m->m_pwm_mode == FOC_PWM_DISABLED) {
		// A COM event enables the bridge only at the next timer edge.
		assert(!v7 && plant.driven);
		initialize(&plant, plant.x.theta + plant.x.speed / c->foc_f_zv, plant.x.speed);
		m->m_pwm_mode = FOC_PWM_ENABLED;
	} else {
		switch_half(&plant, preload, m->p_svm_top, v7, 1. / c->foc_f_zv);
	}
	return !stopped;
}

static double error(void) {
	return remainder(d.motor.m_motor_state.phase - sample_theta, 2.0 * M_PI) * 180. / M_PI;
}

static void check_reconfigure(void) {
	// A CAN limit write must not interrupt torque. Replacing a
	// measured motor parameter or profile must stop this carrier.
	mc_configuration *c = &d.conf;
	float limit = c->l_in_current_max;
	c->l_in_current_max -= 1.f;
	foc_precalc_values(&d.motor);
	assert(hfi_foc_reconfigure(&m_sat, &d.motor));
	assert(m_sat.scanned && m_sat.injecting);
	hfi_foc_t probe = m_sat;
	c->foc_lc_hfi_invert = !c->foc_lc_hfi_invert;
	assert(!hfi_foc_reconfigure(&probe, &d.motor) && !probe.scanned);
	c->foc_lc_hfi_invert = !c->foc_lc_hfi_invert;
	probe = m_sat;
	c->foc_lc_hfi_slot += 1.f;
	assert(!hfi_foc_reconfigure(&probe, &d.motor) && !probe.scanned);
	c->foc_lc_hfi_slot -= 1.f;
	c->foc_motor_l *= 2.f;
	foc_precalc_values(&d.motor);
	assert(!hfi_foc_reconfigure(&probe, &d.motor));
	c->foc_motor_l *= .5f;
	c->l_in_current_max = limit;
	foc_precalc_values(&d.motor);
}

static void run(int rate, int direction, bool ramp, int observer) {
	setup(.81f * direction, rate, observer);
	plant.driven = true;
	int up = 0, down = 0, lock = 0;
	bool was = false;
	double worst = 0., rms = 0., crossing = 0.;
	int count = 0;
	for (int n = 0; n < (ramp ? rate * 3 / 5 : rate * 6 / 5); n++) {
		if (ramp) {
			plant.acceleration = n < rate / 20 ? 0 : n < rate / 4 ? 2500 * direction :
					n < rate * 7 / 20 ? 0 : n < rate * 11 / 20 ? -2500 * direction : 0;
		}
		float demand = n < rate * 3 / 10 ? 8.f : n < rate * 4 / 5 ? -9.f : 12.f;
		if (!tick(n & 1, demand * direction)) {
			fprintf(stderr, "halt %d s=%.6f status=%d err=%f\n", n, plant.time, m_sat.sat.status, error());
			abort();
		}
		if (!lock && m_sat.locked) {
			lock = n;
			assert(m_sat.scanned);
			check_reconfigure();
		}
		if (lock) {
			assert(m_sat.scanned);
		}
		if (m_sat.observer != was) {
			if (was) down++; else up++;
			was = m_sat.observer;
			crossing = fmax(crossing, fabs(error()));
		}
		if (n > rate / 40 && !(n & 1)) {
			worst = fmax(worst, fabs(error()));
			rms += error() * error();
			count++;
		}
	}
	rms = sqrt(rms / count);
	printf("%dHz %s %d obs%d lock %.2fms switches %d/%d RMS %.2f worst %.2f crossing %.2f peak %.2f final iq %.2f\n",
			rate, ramp ? "ramp" : "hold", direction, observer, 1e3 * lock / rate, up, down,
			rms, worst, crossing, plant.max_current, plant.at.iq);
	fflush(stdout);
	assert(lock > 0 && lock < rate / 40);
	assert(!plant.outside && !plant.inv.early && plant.max_current < 35);
	if (ramp) {
		assert(up == 1 && down == 1 && crossing < 25 && worst < 40);
	} else {
		assert(!up && !down && worst < 15 && rms < 6 && direction * plant.at.iq > 9.);
	}
	hfi_foc_stop(&m_sat, &d.motor);
	assert(m_sat.scanned && !m_sat.injecting && !m_sat.locked);
	hfi_foc_reset(&m_sat);
	assert(!m_sat.scanned);
}

// No imposed motion. Torque must accelerate the inertia, carry the
// observer across a reversal, and restart HFI on the way through zero.
static double free_shaft(int rate, int direction, int trial) {
	float angle = trial ? trial * .40915f : 1.71f;
	setup(angle * direction, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	plant.rng += trial * 10123;
	int changes = 0;
	double forward = 0., worst = 0.;
	for (int n = 0; n < rate * 3 / 5; n++) {
		bool was = m_sat.observer;
		assert(tick(n & 1, (n < rate / 5 ? 4.f : -4.f) * direction));
		changes += was != m_sat.observer;
		forward = fmax(forward, direction * plant.x.speed);
		if (n > rate / 40 && !(n & 1)) {
			worst = fmax(worst, fabs(error()));
		}
	}
	if (!trial || changes != 3 || worst >= 35) {
		printf("%dHz free %d trial %d switches %d speed %.1f to %.1f rad/s worst %.2f peak %.2f\n",
				rate, direction, trial, changes, forward, direction * plant.x.speed, worst, plant.max_current);
		fflush(stdout);
	}
	assert(!plant.outside && !plant.inv.early && plant.max_current < 35);
	assert(changes == 3 && forward > 350 && direction * plant.x.speed < -350 && worst < 35);
	return worst;
}

// A high-current command can accelerate the free rotor all the way
// through the observer handover in a few milliseconds. Exercise both
// directions and catch repeated transitions near the hysteresis band.
static void pulses(int rate, bool free_rotor) {
	const float coupling[] = {.055321831f, .0416261f};
	double worst = 0, peak = 0, rms = 0;
	int trials = 0;
	for (unsigned j = 0; j < sizeof(coupling) / sizeof(*coupling); j++) {
		for (int k = 0; k < 24; k++) {
			setup(.119f + (k / 2) * (float)(M_PI / 6.), rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			set_cross(&d.conf, coupling[j]);
			plant.driven = !free_rotor;
			int dir = (k & 1) ? 1 : -1;
			int start = 0, changes = 0, count = 0;
			double sum = 0, speed = 0, reverse = 0, iq = 0;
			for (int n = 0; n < rate * 12 / 100; n++) {
				bool before = m_sat.observer;
				int ms = start ? (n - start) * 1000 / rate : 0;
				float amps = ms < 21 ? 40 : ms < 25 ? 0 : ms < 67 ? -40 : ms < 71 ? 0 : ms < 92 ? 40 : 0;
				assert(tick(n & 1, dir * amps));
				if (!start && m_sat.locked) start = n;
				changes += before != m_sat.observer;
				if (!start || (n & 1)) continue;
				double e = error();
				sum += e * e;
				count++;
				worst = fmax(worst, fabs(e));
				speed = fmax(speed, dir * plant.x.speed);
				reverse = fmin(reverse, dir * plant.x.speed);
				if (ms >= 5 && ms < 19) iq += dir * plant.at.iq;
			}
			assert(start && start < rate / 40 && count && !plant.outside && !plant.inv.early);
			assert(changes == (free_rotor ? 4 : 0) && iq / (.007 * rate) > 35.);
			assert(!free_rotor || (speed > 400. && reverse < -400.));
			peak = fmax(peak, plant.max_current);
			rms += sqrt(sum / count);
			trials++;
		}
	}
	printf("%dHz 40A %s %d cases mean RMS %.2f worst %.2f peak %.2f A\n",
			rate, free_rotor ? "free" : "held", trials, rms / trials, worst, peak);
	fflush(stdout);
	// The one-carrier tracker lags a 40 A step on a held rotor by up to 6.5 degrees.
	assert(peak < 50. && worst < (free_rotor ? 25. : 7.));
}


// Exercise the response to an immediate current reversal. Only the
// simulated test operator sees speed, to decide when to reverse the
// request. The PI, observer and HFI receive just the two current steps.
static void motor_6374(double theta, int rate, int model, bool stress, int seed) {
	setup(theta, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	// Window dependence of the free-shaft fit, in A s² per radian.
	const double inertia[] = {.000400, .001047, .001518};
	double kt = 1.5 * plant.m.pairs * plant.m.pm;
	plant.m.inertia = kt * plant.m.pairs * inertia[model];
	plant.friction = 0.;
	plant.coulomb = kt * 2.235127;
	// Approximate the 1 ms settings calculated by motor detection.
	mc_configuration *c = &d.conf;
	if (loaded_gain) {
		const calibration_t *p = &measured[stress ? 2 : seed % 2][rate == 40000];
		c->foc_lc_hfi_current = p->reference;
		c->foc_lc_hfi_invert = p->invert;
		c->foc_motor_l = .5f * (p->ld + p->lq);
		c->foc_motor_ld_lq_diff = p->lq - p->ld;
		c->foc_motor_r = p->r;
		c->foc_dt_us = p->dead;
		c->foc_flux_lq = p->ratio;
		c->foc_flux_drop = p->drop;
		plant.inv.noise = seed % 2 ? .010 : .005;
	}
	c->foc_current_kp = c->foc_motor_l * 1000.f;
	c->foc_current_ki = c->foc_motor_r * 1000.f;
	c->foc_observer_gain = 1e3f / SQ(c->foc_motor_flux_linkage);
	c->foc_observer_gain_slow = .05f;
	foc_precalc_values(&d.motor);
	if (stress) {
		plant.rng = 6261 + seed * 321;
		plant.inv.noise = .062;
		plant.inv.filter = 1.6e-6;
		plant.inv.gain[1] = .008;
		plant.inv.gain[2] = -.006;
		plant.m.pm *= seed % 2 ? .89 : 1.07;
		plant.m.r *= seed % 3 == 0 ? 1.3 : 1.03;
		plant.m.ld *= 1. + .05 * sin(seed);
		plant.m.lq *= 1. + .05 * cos(seed);
	}
	initialize(&plant, theta, 0);
}

// Same duty dependence as the 1 kHz observer gain update.
static void observer_gain(void) {
	const motor_state_t *st = &d.motor.m_motor_state;
	float duty = NORM2_f(st->mod_d, st->mod_q) * d.motor.p_duty_norm;
	d.motor.m_gamma_now = 4.f * d.conf.foc_observer_gain *
			fmaxf(d.conf.foc_observer_gain_slow, duty * st->v_bus / 40.f);
}

typedef struct {
	int count, missed, slips, chatter;
	double sum, worst, peak;
} summary_t;

static void reverse_current(summary_t *p, int rate, int model, int load, int dir, double theta,
		double goal, bool stress, int seed) {
	motor_6374(theta, rate, model, stress, seed);
	float current = loaded_gain ? 100.f : 40.f;
	double kt = 1.5 * plant.m.pairs * d.conf.foc_motor_flux_linkage;
	int lock = 0, reverse = 0, done = 0, changes = 0, samples = 0;
	double worst = 0., sum = 0.;
	for (int n = 0; n < rate * 35 / 100; n++) {
		double speed = dir * plant.x.speed;
		if (!reverse && speed > goal) reverse = n;
		if (reverse && !done && speed < -goal) done = n;
		if (done && n - done > rate / 500) break;
		if (reverse && n - reverse > rate / 5) break;
		double a = 2. * plant.x.theta;
		plant.load = -kt * (1.747357 * sin(a) + .841846 * cos(a));
		if (load == 1) plant.stiction = kt * 14.;
		if (load == 2) plant.stiction = lock && n - lock >= rate / 50 ? 0. : kt * 1.3 * current;
		if (n % (rate / 1000) == 0) observer_gain();
		bool was = m_sat.observer;
		if (!tick(n & 1, dir * (reverse ? -current : current))) {
			done = 0;
			break;
		}
		if (!lock && m_sat.locked) lock = n;
		changes += was != m_sat.observer;
		if ((n & 1) || !lock) continue;
		double e = error();
		worst = fmax(worst, fabs(e));
		sum += e * e;
		samples++;
	}
	p->count++;
	p->missed += !lock || !reverse || !done || !samples || plant.outside || plant.inv.early;
	p->slips += worst > 90.;
	p->chatter += changes > 3;
	p->peak = fmax(p->peak, plant.max_current);
	p->worst = fmax(p->worst, worst);
	p->sum += sqrt(sum / fmax(1, samples));
}

static bool reversals(int rate, bool stress, bool full) {
	const double normal[] = {160., 295., 360., 520., 800., 1350.};
	const double loaded[] = {160., 520., 970., 1350., 1830., 2400.};
	const double *goal = loaded_gain ? loaded : normal;
	summary_t p = {0};
	int id = 0;
	for (int m = 0; m < 3; m++) {
		for (int k = 0; k < 6; k++) {
			for (int l = 0; l < 3; l++) {
				for (int i = 0; i < 6; i++) {
					id++;
					if (!full && (k > 1 || i != 2 * m + (k & 1))) continue;
					reverse_current(&p, rate, m, l, k & 1 ? 1 : -1, k * 1.07 + .222, goal[i], stress, id);
				}
			}
		}
	}
	printf("%dHz %s reversal %s %d cases %d missed %d slips %d repeated handoffs, mean RMS %.2f worst %.2f peak %.2f A\n",
			rate, HFI_SAT_LOW_SIDE ? "low" : "phase", stress ? "perturbed" : "nominal",
			p.count, p.missed, p.slips, p.chatter, p.sum / p.count, p.worst, p.peak);
	fflush(stdout);
	double ceiling = loaded_gain ? 45. : (stress ? 65. : 25.);
	return !p.missed && !p.slips && !p.chatter && p.peak < (loaded_gain ? 120. : 50.) && p.worst < ceiling;
}


// Measure only unpowered terminal voltages during a coast. A single
// low-clamped phase is common on a floating star. Sweep the zero-sequence
// voltage, quantize and add a fixed offset and ADC noise before Clarke.
static void terminal_sample(vec_t voltage, double step, bool clipped, double lag) {
	motor_all_state_t *m = &d.motor;
	double v[3], drop = clipped ? .38 : .18;
	phase_currents(voltage, v);
	double floor_v = fmin(v[0], fmin(v[1], v[2]));
	for (int i = 0; i < 3; i++) {
		double offset = (.5 - .5 * i + random_signed(&plant.rng)) * (clipped ? 2.5 : 1.);
		double value = step * fmax(0., fmin(4095., round((v[i] - fmin(0., floor_v + drop)) / step + offset)));
		phase_voltage[i] += (value - phase_voltage[i]) * (lag > 0. ? 1. - exp(-m->p_dt / lag) : 1.);
	}
	control_loop_off(m, m->p_dt, false);
	speed_update(m, m->m_motor_state.phase);
}

// Include power-up into a spinning rotor, release from HFI and release
// from the observer. The torque request always opposes the shaft here.
static bool restarts(int rate, bool full) {
	const double speed[] = {0., 45., 120., 210., 305., 360., 520., 900., 1650., 3000.};
	const int gap_us[] = {200, 1000, 4000, 10000, 50000};
	int count = 0, missed = 0, scans = 0, slips = 0;
	double worst = 0., peak = 0.;
	for (int trial = 0; trial < 900; trial++) {
		int k = trial % 6;
		int warm = trial / 6 % 3;
		int i = trial / 18 % 10;
		int gap = trial / 180;
		if (!full && (k != (warm + i) % 6 || gap != (warm + i) % 5)) continue;
		int dir = k & 1 ? 1 : -1;
		double w = speed[i] * dir;
		double theta = .139 + k * 1.0472;
		motor_6374(theta, rate, 1, false, 0);
		plant.driven = true;
		motor_all_state_t *m = &d.motor;
		bool ok = true;
		if (warm) {
			int begin = rate / 60;
			int ramp = ceil(speed[i] * rate / (warm == 2 ? 80000. : 10000.));
			int end = (begin + ramp + (warm == 2 ? 3 : rate / 100 + 1)) & ~1;
			for (int n = 0; n < end; n++) {
				plant.acceleration = n >= begin && n < begin + ramp ? w * rate / ramp : 0;
				if (n % (rate / 1000) == 0) observer_gain();
				float amps = n < end - rate / 1000 ? dir * (warm == 2 ? 35 : 10) : 0;
				if (!tick(n & 1, amps)) {
					ok = false;
					break;
				}
			}
			theta = plant.x.theta;
		}
		hfi_foc_stop(&m_sat, m);
		m->m_state = MC_STATE_OFF;
		m->m_control_mode = CONTROL_MODE_NONE;
		m->m_pwm_mode = FOC_PWM_DISABLED;
		int samples = round(gap_us[gap] * 1e-6 / m->p_dt);
		for (int n = 0; n < samples || m_sat.coast_time < HFI_COAST_TIME; n++) {
			if (n > rate / 20) abort();
			theta += w * m->p_dt;
			double emf = plant.m.pm * w;
			terminal_sample((vec_t){-sin(theta) * emf, cos(theta) * emf},
					(3.3 * 41200.) / (2200. * 4095.), (k + i + warm + gap) & 1, 0.);
		}
		// The rotor is externally driven at constant speed. Ignore any
		// transient from the imposed run-up when scoring the restart.
		initialize(&plant, theta + w * m->p_dt, w);
		plant.max_current = plant.acceleration = 0.;
		uint32_t mid = m->p_svm_top / 2;
		d.write = (pwm_t){mid, mid, mid};
		m->m_state = MC_STATE_RUNNING;
		m->m_control_mode = CONTROL_MODE_CURRENT;
		double err = 0.;
		// A scan that begins quiet can take three levels of sweeps, 26 ms at 30 kHz.
		for (int n = 0; ok && n < rate / 30; n++) {
			if (n % (rate / 1000) == 0) observer_gain();
			ok = tick(n & 1, -25.f * dir);
			if (!n && speed[i] >= 360. && m_sat.injecting && !m_sat.locked) scans++;
			if (!(n & 1) && (m_sat.locked || m_sat.observer)) err = fmax(err, fabs(error()));
		}
		slips += err > 90.;
		missed += !ok || !(m_sat.locked || m_sat.observer) || dir * plant.at.iq > -12.;
		peak = fmax(peak, plant.max_current);
		worst = fmax(worst, err);
		count++;
	}
	printf("%dHz %s restart %d cases %d missed %d slips %d scans at speed, worst %.2f peak %.2f A\n",
			rate, HFI_SAT_LOW_SIDE ? "low" : "phase", count, missed, slips, scans, worst, peak);
	fflush(stdout);
	return !missed && !slips && !scans && worst < 40. && peak < 50.;
}

// A falling speed crossing provides a pole and keeps the torque request.
static void reenter(int rate, int direction) {
	setup(.8f, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	d.motor.m_speed_est_fast = direction * 340.f;
	d.motor.m_phase_now_observer = .8f;
	assert(hfi_foc_sample(&m_sat, &d.motor, (hfi_vec_t){0}));
	assert(m_sat.observer && !m_sat.injecting);
	d.motor.m_speed_est_fast = direction * 150.f;
	assert(tick(true, direction * 5.f));
	assert(tick(false, direction * 5.f));
	assert(!m_sat.observer && m_sat.injecting);
	assert(m_sat.sat.status == HFI_TRACKING && m_sat.locked);
	assert(d.motor.m_motor_state.iq_target == direction * 5.f);
}

// Duty control and braking short the phases near standstill, with the
// current limit as target. Turn the shaft back and forth in that state.
static void slow_motor(void) {
	mc_configuration *c = &d.conf;
	plant.m.r = .05;
	plant.m.ld = 60e-6;
	plant.m.lq = 150e-6;
	plant.m.pm = .012;
	plant.m.rated = 60.;
	c->foc_motor_r = plant.m.r;
	c->foc_motor_l = .5f * (plant.m.ld + plant.m.lq);
	c->foc_motor_ld_lq_diff = plant.m.lq - plant.m.ld;
	c->foc_motor_flux_linkage = plant.m.pm;
	c->foc_current_kp = c->foc_motor_l * 1000.f;
	c->foc_current_ki = c->foc_motor_r * 1000.f;
	c->foc_lc_hfi_current = 40.f;
	c->l_current_max = c->lo_current_max = 80.f;
	c->l_current_min = c->lo_current_min = -80.f;
	foc_precalc_values(&d.motor);
}

static void shorted(int rate, int direction) {
	setup(.8f * direction, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	slow_motor();
	plant.driven = true;
	initialize(&plant, .8 * direction, 0.);
	double worst = 0.;
	int start = 0;
	for (int n = 0; n < rate * 4 / 5; n++) {
		if (m_sat.locked && !start) {
			start = n;
			duty_cap = 0.f;
		}
		double t = (double)(n - start) / rate;
		plant.acceleration = start ? direction * 1500. * cos(25. * t) : 0.;
		assert(tick(n & 1, start ? direction * 80.f : 0.f));
		if (start && !(n & 1)) worst = fmax(worst, fabs(error()));
	}
	duty_cap = 1.f;
	printf("%dHz shorted %d worst %.1f deg at up to 60 rad/s\n", rate, direction, worst);
	assert(start && worst < 20.);
}

// Duty control from rest on a free shaft. The current limit is only a
// placeholder target; the duty sets the voltage. The phases are not shorted.
static void duty_drive(int rate, int direction) {
	setup(.6f * direction, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	slow_motor();
	plant.m.inertia = .002;
	plant.driven = false;
	initialize(&plant, .6 * direction, 0.);
	const float duty = .05f;
	double worst = 0., mag = 0., speed = 0.;
	int start = 0;
	for (int n = 0; n < rate / 2; n++) {
		if (m_sat.locked && !start) {
			start = n;
			duty_cap = duty;
		}
		assert(tick(n & 1, start ? direction * 80.f : 0.f));
		if (!start || (n & 1) || !m_sat.injecting) continue;
		worst = fmax(worst, fabs(error()));
		mag = fmax(mag, m_sat.mod_mag);
		speed = fmax(speed, direction * plant.x.speed);
	}
	duty_cap = 1.f;
	printf("%dHz duty %.2f %d worst %.1f deg, V0 modulation up to %.3f, %.0f rad/s, peak %.1f A\n",
			rate, duty, direction, worst, mag, speed, plant.max_current);
	assert(start && !plant.outside && worst < 20.);
	assert(mag < 1.05f * duty * g_foc_k.sqrt3_by_2);
}

// Duty control at the current limit, as on a start up a hill. The shaft
// is held and turned slowly; the current, not the duty, is the limit.
static void duty_limited(int rate, int direction) {
	setup(.8f * direction, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	slow_motor();
	mc_configuration *c = &d.conf;
	c->l_current_max = c->lo_current_max = 20.f;
	// A motor that needs d current for its saliency
	c->foc_lc_hfi_bias = 15.f;
	c->foc_lc_hfi_floor = 20.f;
	plant.driven = true;
	initialize(&plant, .8 * direction, 0.);
	double worst = 0., id = 0., target = 1e9, iq = 0.;
	int start = 0, count = 0;
	for (int n = 0; n < rate * 4 / 5; n++) {
		if (m_sat.locked && !start) {
			start = n;
			duty_cap = .3f;
		}
		double t = (double)(n - start) / rate;
		plant.acceleration = start ? direction * 300. * cos(10. * t) : 0.;
		assert(tick(n & 1, start ? direction * c->lo_current_max : 0.f));
		if (!start || (n & 1) || t < .05) continue;
		worst = fmax(worst, fabs(error()));
		id += plant.at.id;
		count++;
		target = fmin(target, d.motor.m_motor_state.id_target);
		iq = fmax(iq, direction * plant.at.iq);
	}
	duty_cap = 1.f;
	id /= count;
	printf("%dHz duty at the current limit %d worst %.1f deg, d current %.1f A mean, target down to %.1f A, q up to %.1f A\n",
			rate, direction, worst, id, target, iq);
	assert(start && worst < 20. && target > 1. && id > 1.);
}

// Start without an angle, demand torque, then reverse current. In the
// free case only motor torque, inertia and mechanical load set the speed.
enum { DYNO, FREE, STALL };

// Differentiate open-circuit flux in the stationary frame so the pickup
// sees the motor's spatial harmonics as well as the fundamental.
static vec_t terminal_flux(double angle) {
	plant_t copy = plant;
	initialize(&copy, angle, 0.);
	double c = cos(angle), s = sin(angle);
	return (vec_t){c * copy.x.d - s * copy.x.q, s * copy.x.d + c * copy.x.q};
}

static const double pickup_speed[] = {25., 35., 48., 70., 95., 125., 145., 162., 185., 215., 245.};
#define SLOW_COUNT ((int)(sizeof(pickup_speed) / sizeof(*pickup_speed)))

static void pickup(const job_t *job, const setup_t *s, double angle, float load, int dir, int level) {
	motor_all_state_t *m = &d.motor;
	bool fast = level >= SLOW_COUNT;
	double hz = s->f_zv, amps = load * s->max_current;
	double ceiling = s->bus / hypot(s->pm, s->lq * amps);
	double speed = dir * (fast ? fmin(.205 * hz, .485 * ceiling) * (.40 + .28 * (level - SLOW_COUNT)) : pickup_speed[level]);
	if (!fast && fabs(speed) > .465 * ceiling) return;

	m->m_state = MC_STATE_OFF;
	m->m_control_mode = CONTROL_MODE_NONE;
	m->m_pwm_mode = FOC_PWM_DISABLED;
	plant.driven = true;
	double dt = .18 * m->p_dt;
	double step = fmax(3.3 * 41.2 / 2.2, 1.18 * plant.inv.bus) / 4095.;
	double lag = getenv("PICKUP_LAG") ? atof(getenv("PICKUP_LAG")) : 0.;
	for (int i = 0; i < 3; i++) phase_voltage[i] = 0.;
	for (int i = ceil(.012 / m->p_dt); i > 0; i--) {
		double theta = angle - speed * i * m->p_dt;
		vec_t a = terminal_flux(theta - speed * dt * .5);
		vec_t b = terminal_flux(theta + speed * dt * .5);
		terminal_sample((vec_t){(b.x - a.x) / dt, (b.y - a.y) / dt}, step, false, lag);
	}

	initialize(&plant, angle, speed);
	plant.acceleration = plant.max_current = 0.;
	uint32_t mid = m->p_svm_top / 2;
	d.write = (pwm_t){mid, mid, mid};
	m->m_state = MC_STATE_RUNNING;
	m->m_control_mode = CONTROL_MODE_CURRENT;
	if (getenv("PICKUP_STALE")) {
		m->m_motor_state.mod_alpha_raw = .27f;
		m->m_motor_state.mod_beta_raw = -.43f;
	}

	// Request braking after 1 ms and score once the angle source is live.
	int stop = 0, valid = 0;
	bool caught = false;
	double peak = 0., sum = 0., current = 0.;
	for (int n = 0; n < (fast ? .025 : .095) * hz || (!caught && n < (fast ? .12 : .10) * hz); n++) {
		double t = n / hz;
		if (n % (int)round(hz / 1000.) == 0) observer_gain();
		if (!tick(n & 1, -dir * amps * fmin(1., fmax(0., (t - .001) / .003)))) {
			stop = 1;
			break;
		}
		if (!n) caught = m_sat.observer;
		if (plant.outside) stop = 3;
		if (plant.inv.clipped || plant.inv.early) stop = 4;
		if (stop) break;
		if (!n || (n & 1) || (!m_sat.observer && !m_sat.locked)) continue;
		double e = fabs(error());
		if (t > .004) {
			valid++;
			sum += e * e;
			current += -dir * plant.at.iq / s->max_current;
		}
		peak = fmax(peak, e);
		if (!isfinite(e) || e > 90.) stop = 2;
		else if (plant.max_current > 1.5 * s->max_current) stop = 5;
		if (stop) break;
	}
	if (!stop && !valid) stop = 6;
	printf("%s,%d,%d,%.0f,%d,%.4f,%.2f,%d,%d,%.5g,%.5g,%.5g,%.5g\n", job->motor, job->board,
			HFI_SAT_LOW_SIDE, hz, fast, speed, load, stop, caught, peak, sqrt(sum / fmax(valid, 1)),
			plant.max_current / s->max_current, current / fmax(valid, 1));
}

static void handover_test(job_t job, calibration_t cal, float load, int dir, int profile, bool rolling) {
	setup_t s;
	job.seed += 49 + dir;
	prepare(&job, &plant, &s);
	deadtime = s.deadtime;
	bool commissioned = cal.current > 0.f;
	if (commissioned) {
		// Carry the two independent current limits from the adapter. The
		// estimator only knows the measured motor, not the rotor state.
		s.max_current = cal.current;
		s.reference = cal.reference;
		assert(fabs(cal.pm / s.pm - 1.) < 1.e-5);
		plant.inv.dead = s.deadtime * (getenv("DEAD_ERR") ? atof(getenv("DEAD_ERR")) : 1.);
	}
	float hz = s.f_zv;
	float amps = load * s.max_current;
	s.r = cal.r;
	configure(&d, s, 0.f);
	d.adc_step = plant.inv.adc_step;
	mc_configuration *c = &d.conf;
	c->foc_sensor_mode = FOC_SENSOR_MODE_LC_HFI;
	c->foc_lc_hfi_current = s.reference;
	set_cross(c, cal.a);
	c->foc_lc_hfi_invert = cal.invert;
	c->foc_observer_type = FOC_OBSERVER_SATURATED_FLUX;
	c->foc_observer_gain = 1e3f / SQ(s.pm);
	c->foc_observer_gain_slow = MCCONF_FOC_OBSERVER_GAIN_SLOW;
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
	c->foc_flux_lq = cal.ratio;
	c->foc_dt_us = cal.dead;
	c->foc_flux_drop = cal.drop;
	c->foc_cc_decoupling = FOC_CC_DECOUPLING_CROSS_BEMF;
	double goal = fmin(840., fmin(.075 * hz, .39 * s.bus / hypot(s.pm, s.lq * amps)));
	double cross = commissioned ? 3000. * M_PI / 30. : fmin(285., .48 * goal);
	c->foc_sl_erpm_hfi = cross * 30. / M_PI;
	if (commissioned) {
		c->motor_type = MOTOR_TYPE_FOC;
		c->l_current_min = c->lo_current_min = -s.max_current;
		c->lo_current_max = s.max_current;
		c->l_current_max_scale = c->l_current_min_scale = 1.f;
		assert(hfi_foc_config_ok(c, d.adc_step));
	}
	foc_precalc_values(&d.motor);
	d.motor.m_gamma_now = 4.f * c->foc_observer_gain * c->foc_observer_gain_slow;
	d.motor.m_pwm_mode = FOC_PWM_ENABLED;
	hfi_foc_reset(&m_sat);
	stopped = false;
	double angle = (job.angle + 73.427 * dir) * M_PI / 180.;
	if (rolling) {
		pickup(&job, &s, angle, load, dir, profile);
		return;
	}
	plant.driven = profile != FREE;
	initialize(&plant, angle, 0.);

	float lock = 0, rev = 0, done = 0;
	int changes = 0, samples = 0, code = 0;
	double sum = 0, peak = 0, max_speed = 0, hfi = 0, flux = 0, observer_ms = 0;
	// Large wheels can take several seconds to accelerate and reverse.
	// Break as soon as the rotor has reached both targets.
	for (int n = 0; n < 4.70 * hz; n++) {
		float t = n / hz;
		float elapsed = lock ? t - lock : 0.f;
		if (profile == FREE) {
			double speed = dir * plant.x.speed;
			if (!rev && speed > goal) rev = t;
			if (rev && !done && speed < -goal) done = t;
			if ((done && t - done > .002f) || elapsed > 4.5f) break;
		} else {
			bool stall = profile == STALL;
			if (elapsed >= (stall ? .189f : .253f)) {
				done = t;
				break;
			}
			if (!rev && elapsed > (stall ? .083f : .114f)) rev = t;
			// Accelerate for 70 ms and apply reverse torque 8 ms before
			// the dynamometer begins the 110 ms ramp through zero.
			if (!stall) {
				plant.acceleration = dir * goal * (elapsed < .025f ? 0. : elapsed < .095f ? 1. / .070 :
						elapsed < .122f ? 0. : elapsed < .232f ? -2. / .110 : 0.);
			}
		}
		if (n % (int)round(hz / 1000.) == 0) observer_gain();
		bool was = m_sat.observer;
		if (!tick(n & 1, dir * (rev ? -amps : amps))) {
			code = 1;
			break;
		}
		if (!lock && m_sat.locked) lock = t;
		changes += was != m_sat.observer;
		if (plant.outside || plant.inv.clipped || plant.inv.early) {
			code = plant.outside ? 3 : 4;
			break;
		}
		if ((n & 1) || !lock) continue;
		max_speed = fmax(max_speed, fabs(plant.x.speed));
		double e = fabs(error());
		if (m_sat.observer) {
			observer_ms += 2000. / hz;
			flux = fmax(flux, e);
		} else {
			hfi = fmax(hfi, e);
		}
		peak = fmax(peak, e);
		sum += e * e;
		samples++;
		if (!isfinite(e) || e > 90. || plant.max_current > 1.5 * s.max_current) {
			code = !isfinite(e) || e > 90. ? 2 : 5;
			break;
		}
	}
	printf("%s,%d,%.0f,%d,%d,%.3f,%d,%d,%d,%.5g,%d,%.6g,%.6g,%.6g,%.6g,%.6g,"
			"%.5g,%.6g,%.5g,%.5g,%.5g,%.5g,%d,%.6g,%.6g\n",
			job.motor, job.board, hz, HFI_SAT_LOW_SIDE, cal.mode, load, dir, profile, samples, goal, code,
			sqrt(sum / fmax(samples, 1)), peak, hfi, flux, plant.max_current / s.max_current,
			lock, max_speed, rev, done, observer_ms, cross, changes, s.max_current, s.reference);
}

static int handovers(bool rolling, bool commissioned) {
	load_noise();
	load_map("data/lrk.bin");
	if (rolling) {
		puts("motor,board,low,hz,fast,speed,load,stop,caught,peak,rms,current_pu,brake_iq");
	} else {
		puts("motor,board,hz,low,mode,load,dir,profile,samples,goal,stop,rms,peak,hfi,flux,current_pu,"
				"lock,speed,reverse,done,observer_ms,crossover,transitions,limit,reference");
	}
	char line[512];
	while (fgets(line, sizeof(line), stdin)) {
		job_t j = {.method = "new", .profile = "hold", .gain = .30, .volts = 1.};
		calibration_t cal = {0};
		int used = 0;
		if (sscanf(line, "%31s %31s %d %d %lf %lf %lf %lf %f %f %d %f %d %d %f %f%n",
				j.motor, j.env, &j.seed, &j.board, &j.angle, &j.freq, &j.ld, &j.lq, &cal.r,
				&cal.dead, &cal.ratio, &cal.drop, &cal.mode, &cal.invert, &cal.a, &cal.b, &used) != 16) {
			fprintf(stderr, "Invalid handover input %s", line);
			return 2;
		}
		j.cal = (hfi_cal_t){.invert = cal.invert};
		if (commissioned) {
			int dir, profile;
			float load;
			if (sscanf(line + used, "%f %f %f %f %d %d %f", &cal.current, &cal.reference,
					&cal.gain, &cal.pm, &dir, &profile, &load) != 7 ||
					!(cal.current > 0.f && cal.reference > 0.f && load > 0.f) ||
					abs(dir) != 1 || profile < DYNO || profile > STALL) {
				fprintf(stderr, "Invalid calibration input %s", line);
				return 2;
			}
			handover_test(j, cal, load, dir, profile, false);
			continue;
		}
		const float normal[] = {.25f, .65f, 1.f}, slow[] = {.25f, .6f}, fast[] = {.35f, .7f};
		int last = rolling ? SLOW_COUNT + 2 : STALL;
		for (int profile = 0; profile <= last; profile++) {
			const float *levels = rolling ? (profile < SLOW_COUNT ? slow : fast) : normal;
			for (int dir = -1; dir <= 1; dir += 2) {
				for (int i = 0; i < (rolling ? 2 : 3); i++) {
					handover_test(j, cal, levels[i], dir, profile, rolling);
				}
			}
		}
	}
	return ferror(stdin) ? 2 : 0;
}

// The 1 kHz worker maintains the sensorless open-loop timer in every
// sensor mode. HFI has its own angle source and never applies that
// override. Exercise both a running handover and a catch after release.
static void observer_entry(int rate) {
	for (int coasting = 0; coasting < 2; coasting++) {
		setup(.3f, rate, FOC_OBSERVER_SATURATED_FLUX);
		motor_all_state_t *m = &d.motor;
		m->m_phase_observer_override = true;
		m->m_cc_was_hfi = true;
		m->m_speed_est_fast = 400.f;
		m->m_phase_now_observer = .3f;
		if (!coasting) {
			m_sat.locked = m_sat.injecting = m_sat.transfer = true;
			m_sat.sat.speed = 400.f;
		}
		assert(tick(false, 0.f));
		assert(m_sat.observer && m->m_flux.tracking);
		// An actual sensorless override must still release the observer.
		d.conf.foc_sensor_mode = FOC_SENSOR_MODE_SENSORLESS;
		foc_observer_update(0.f, 0.f, 0.f, 0.f, m->p_dt, &m->m_observer_state,
				&m->m_phase_now_observer, m);
		assert(!m->m_flux.tracking);
	}
}

int main(int argc, char **argv) {
	if (argc == 2 && (!strcmp(argv[1], "handover") || !strcmp(argv[1], "pickup") ||
			!strcmp(argv[1], "commissioned"))) {
		return handovers(!strcmp(argv[1], "pickup"), !strcmp(argv[1], "commissioned"));
	}
	if (argc == 2 && !strcmp(argv[1], "loaded")) {
		read_calibration();
		bool ok = true;
		loaded_gain = HFI_SAT_GAIN;
		printf("100 A\n");
		for (int rate = 30000; rate <= 40000; rate += 10000) {
			ok &= reversals(rate, false, true);
			ok &= reversals(rate, true, true);
		}
		return ok ? 0 : 1;
	}
	if (argc == 2 && !strcmp(argv[1], "duty")) {
		for (int rate = 30000; rate <= 40000; rate += 10000) {
			for (int dir = -1; dir <= 1; dir += 2) {
				shorted(rate, dir);
				duty_drive(rate, dir);
				duty_limited(rate, dir);
			}
		}
		return 0;
	}
	bool full = argc == 2 && !strcmp(argv[1], "reversals");
	if (argc != 1 && !full) return 2;
	bool ok = true;
	for (int rate = 30000; rate <= 40000; rate += 10000) {
		ok &= reversals(rate, false, full);
		ok &= reversals(rate, true, full);
		ok &= restarts(rate, full);
		double worst = 0.;
		for (int i = 0; i < (full ? 60 : 1); i++) {
			for (int dir = -1; dir <= 1; dir += 2) {
				worst = fmax(worst, free_shaft(rate, dir, i));
			}
		}
		if (full) printf("%dHz 120 free reversals, worst %.2f deg\n", rate, worst);
		if (full) continue;
		observer_entry(rate);
		pulses(rate, false);
		pulses(rate, true);
		for (int dir = -1; dir <= 1; dir += 2) {
			shorted(rate, dir);
			duty_drive(rate, dir);
			duty_limited(rate, dir);
			reenter(rate, dir);
			run(rate, dir, false, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXV);
		}
	}
	if (!ok || full) return !ok;
	// An old record can load at the peer's PWM rate without having
	// passed the write-time checks. Reject it before the first pulse.
	setup(1.f, 15000, FOC_OBSERVER_MXV);
	assert(!tick(false, 5.f));
	assert(!m_sat.injecting && m_sat.sat.status == HFI_BAD_CONFIG);
	setup(1.f, 30000, FOC_OBSERVER_MXV);
	d.conf.foc_lc_hfi_current = 0.f;
	assert(!tick(false, 5.f));
	setup(.4f, 30000, FOC_OBSERVER_MXV);
	for (int i = 0; i < 40; i++) assert(tick(i & 1, 5.f));
	assert(!tick(false, 5.f) || !tick(false, 5.f));
	puts("Normal FOC HFI tests passed");
	return 0;
}
