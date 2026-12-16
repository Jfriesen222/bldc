// SPDX-License-Identifier: GPL-3.0-or-later
// Native V0 PI and V7 preload path. The plant alone sees true rotor angle.
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "hfi_foc.h"
static hfi_foc_t m_sat;
static bool hfi_lab_active;
static void mcpwm_foc_stop_pwm(bool second) {
	(void)second;
	fprintf(stderr, "Stopped, status %d\n", (int)m_sat.sat.status);
	abort();
}
#include "firmware.c"

static controller_t d;
static plant_t plant;

static void setup(float angle, int rate, int observer) {
	configure(&d, (setup_t){.algo = RESEARCH, .r = .023315f, .ld = 9.07e-6f, .lq = 14.77e-6f,
			.pm = .00245f, .max_current = 60.f, .f_zv = rate, .bus = 24.4f, .bandwidth = 2500.f,
			.start_count = 32}, 0.f);
	mc_configuration *c = &d.conf;
	c->foc_sensor_mode = FOC_SENSOR_MODE_HFI_SAT;
	c->foc_hfi_sat_mode = HFI_AXIS + 1;
	c->foc_hfi_sat_current = 31.f;
	c->foc_hfi_sat_a = .055321831f;
	c->foc_hfi_sat_gain = .30f;
	c->foc_hfi_sat_scale = 1.f;
	c->foc_current_kp = .03f;
	c->foc_current_ki = 50.f;
	c->foc_sl_erpm_hfi = 3000;
	c->foc_observer_type = observer;
	c->foc_observer_offset = MCCONF_FOC_OBSERVER_OFFSET;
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

static bool tick(bool v7, float target) {
	motor_all_state_t *m = &d.motor;
	motor_state_t *st = &m->m_motor_state;
	mc_configuration *c = &d.conf;
	pwm_t preload = d.write;
	double raw[3];
	sample_adc(&plant, v7, raw);
	float abc[3] = {raw[0], raw[1], raw[2]};
	if (v7) {
		if (m_sat.injecting) {
			uint32_t duty[3];
			if (!hfi_foc_voltage(&m_sat, m, true, duty) ||
					!hfi_foc_seven(&m_sat, HFI_SAT_LOW_SIDE ? NULL : abc, st->v_bus, duty)) {
				return false;
			}
			d.write = (pwm_t){duty[0], duty[1], duty[2]};
		}
	} else {
		longest_zero(m, preload, false, abc[0], abc[1], abc[2]);
		if (!hfi_foc_sample(&m_sat, m, abc, st->v_bus, 360e-9f)) {
			return false;
		}
		if (!m_sat.injecting) {
			foc_observer_update(st->v_alpha, st->v_beta, st->i_alpha, st->i_beta, m->p_dt,
					&m->m_observer_state, &m->m_phase_now_observer, m);
			m->m_phase_now_observer += m->m_pll_speed * m->p_dt * (.5f + c->foc_observer_offset);
			utils_norm_angle_rad(&m->m_phase_now_observer);
		}
		st->phase = m->m_phase_now_observer;
		utils_fast_sincos_better(st->phase, &st->phase_sin, &st->phase_cos);
		st->id_target = 0;
		st->iq_target = target;
		st->max_duty = c->l_max_duty;
		if (m_sat.injecting) {
			hfi_foc_limits(&m_sat, st, &st->id_target, &st->iq_target);
			assert(m_sat.locked || (!st->iq_target && !st->id_target));
		}
		control_current(m, m->p_dt);
		speed_update(m, st->phase);
	}
	switch_half(&plant, preload, m->p_svm_top, v7, 1. / c->foc_f_zv);
	return true;
}

static double error(void) {
	return remainder(d.motor.m_motor_state.phase - plant.x.theta, 2.0 * M_PI) * 180. / M_PI;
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
		if (!lock && m_sat.locked) lock = n;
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
			d.conf.foc_hfi_sat_a = coupling[j];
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
	assert(peak < 50. && worst < (free_rotor ? 25. : 5.));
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
		if (load == 2) plant.stiction = lock && n - lock >= rate / 50 ? 0. : kt * 52.;
		if (n % (rate / 1000) == 0) observer_gain();
		bool was = m_sat.observer;
		if (!tick(n & 1, dir * (reverse ? -40.f : 40.f))) {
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
	const double goal[] = {160., 295., 360., 520., 800., 1350.};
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
	return !p.missed && !p.slips && !p.chatter && p.peak < 50. && p.worst < (stress ? 65. : 25.);
}


// Measure only unpowered terminal voltages during a coast. A single
// low-clamped phase is common on a floating star. Sweep the zero-sequence
// voltage, quantize and add a fixed offset and ADC noise before Clarke.
static void undriven_sample(double theta, double speed, bool clipped) {
	motor_all_state_t *m = &d.motor;
	double v[3], emf = plant.m.pm * speed;
	phase_currents((vec_t){-sin(theta) * emf, cos(theta) * emf}, v);
	double drop = clipped ? .38 : .18;
	double floor_v = fmin(v[0], fmin(v[1], v[2]));
	double step = (3.3 * 41200.) / (2200. * 4095.);
	for (int i = 0; i < 3; i++) {
		double offset = (.5 - .5 * i + random_signed(&plant.rng)) * (clipped ? 2.5 : 1.);
		phase_voltage[i] = step * fmax(0., round((v[i] - fmin(0., floor_v + drop)) / step + offset));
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
			undriven_sample(theta, w, (k + i + warm + gap) & 1);
		}
		// The rotor is externally driven at constant speed. Ignore any
		// transient from the imposed run-up when scoring the restart.
		initialize(&plant, theta + w * m->p_dt, w);
		plant.max_current = plant.acceleration = 0.;
		uint32_t mid = m->p_svm_top / 2;
		d.write = (pwm_t){mid, mid, mid};
		m->m_state = MC_STATE_RUNNING;
		m->m_control_mode = CONTROL_MODE_CURRENT;
		m->m_pwm_mode = FOC_PWM_ENABLED;
		double err = 0.;
		for (int n = 0; ok && n < rate / 60; n++) {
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

// A falling speed crossing provides a pole. Slots and Curvature still
// have to measure their own reference before applying the torque request.
static void reenter(int rate, hfi_response_t mode, int direction) {
	setup(.8f, rate, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
	d.conf.foc_hfi_sat_mode = mode + 1;
	d.conf.foc_hfi_sat_b = .025f;
	d.motor.m_speed_est_fast = direction * 340.f;
	d.motor.m_phase_now_observer = .8f;
	assert(hfi_foc_sample(&m_sat, &d.motor, NULL, 24.4f, 360e-9f));
	assert(m_sat.observer && !m_sat.injecting);
	d.motor.m_speed_est_fast = direction * 200.f;
	if (!HFI_SAT_EXTENDED && mode != HFI_AXIS && mode != HFI_AXIS_SIX && mode != HFI_ECHO) {
		assert(!tick(false, direction * 5.f));
		return;
	}
	assert(tick(false, direction * 5.f));
	assert(!m_sat.observer && m_sat.injecting);
	bool settle = mode == HFI_SLOTS || mode == HFI_CURVATURE;
	assert(m_sat.sat.status == (settle ? HFI_SETTLING : HFI_TRACKING));
	assert(m_sat.locked == !settle);
	assert(d.motor.m_motor_state.iq_target == (settle ? 0.f : direction * 5.f));
}

int main(int argc, char **argv) {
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
		pulses(rate, false);
		pulses(rate, true);
		for (int dir = -1; dir <= 1; dir += 2) {
			for (int mode = HFI_AXIS; mode <= HFI_AXIS_SIX; mode++) {
				reenter(rate, mode, dir);
			}
			run(rate, dir, false, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXLEMMING_LAMBDA_COMP);
			run(rate, dir, true, FOC_OBSERVER_MXV);
		}
	}
	if (!ok || full) return !ok;
	setup(1.f, 30000, FOC_OBSERVER_MXV);
	d.conf.foc_hfi_sat_mode = 0;
	assert(!tick(false, 5.f));
	setup(.4f, 30000, FOC_OBSERVER_MXV);
	for (int i = 0; i < 40; i++) assert(tick(i & 1, 5.f));
	assert(!tick(false, 5.f) || !tick(false, 5.f));
	puts("Normal FOC HFI tests passed");
	return 0;
}
