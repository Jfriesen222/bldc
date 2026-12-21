// Command-line and batch runner. A job is motor, method, motion, drive, seed,
// initial electrical angle (deg), load current (fraction), speed (ERPM),
// injection voltage multiplier, gain and sampling frequency multiplier.
#include "cases.h"
#include "gearbox.h"
#include "tmotor/prop.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum {
	HOLD,
	STEP,
	CRAWL,
	REVERSE,
	SHAFT,
	BLIND,
	LAUNCH,
	ACQUIRE,
	IDENTIFY,
	IMMEDIATE,
	ROLL,
	CREEP,
	CHIRP,
	HILL,
	PROP,
	WAKE
} profile_t;

typedef struct {
	profile_t profile;
	double duration, evaluate, start, offset;
} motion_t;

static motion_t motion(const char *name) {
	if (!strncmp(name, "warm_", 5)) {
		name += 5;
	}
	if (!strcmp(name, "tone")) {
		return (motion_t){HOLD, .480, .08, .01, 0};
	} else if (!strcmp(name, "hold")) {
		return (motion_t){HOLD, .085, .040, .01, 0};
	} else if (!strcmp(name, "prop")) {
		return (motion_t){PROP, .150, .025, .025, 0};
	} else if (!strcmp(name, "wake")) {
		return (motion_t){WAKE, .400, .164, .250, 0};
	} else if (!strcmp(name, "hill")) {
		return (motion_t){HILL, 2.2, .04, .04, 0};
	} else if (!strcmp(name, "step")) {
		return (motion_t){STEP, .180, .020, .025, 0};
	} else if (!strcmp(name, "crawl")) {
		return (motion_t){CRAWL, .235, .045, .025, 0};
	} else if (!strcmp(name, "reverse")) {
		return (motion_t){REVERSE, .34, .030, .025, 0};
	} else if (!strcmp(name, "shaft")) {
		return (motion_t){SHAFT, .220, .030, .025, 0};
	} else if (!strcmp(name, "identify")) {
		// Dedicated acquisition test. No commanded torque. Report the
		// very first position, before tracking can correct an error.
		return (motion_t){IDENTIFY, .15, 0., .15, 0.};
	} else if (!strcmp(name, "blind")) {
		return (motion_t){BLIND, .145, .130, .150, 0};
	} else if (!strcmp(name, "immediate")) {
		return (motion_t){IMMEDIATE, .205, .0, .0, 0};
	} else if (!strcmp(name, "launch")) {
		return (motion_t){LAUNCH, .175, .045, .035, 0};
	} else if (!strcmp(name, "roll") || !strcmp(name, "catch")) {
		return (motion_t){ROLL, .18, .025, .01, 0};
	} else if (!strcmp(name, "creep")) {
		return (motion_t){CREEP, .80, .01, .01, 0};
	} else if (!strcmp(name, "chirp")) {
		return (motion_t){CHIRP, .75, .03, .01, 0};
	} else if (!strcmp(name, "acquire")) {
		return (motion_t){ACQUIRE, .065, .030, .100, 0};
	}
	fprintf(stderr, "Unknown profile %s\n", name);
	exit(2);
}

static double ramp(double t, double len) {
	return fmin(1., fmax(0., t / len));
}

static double input(plant_t *p, const job_t *j, motion_t motion, double limit) {
	double t = p->time - motion.offset;
	double amp = limit * j->amps;
	double u = motion.profile == IMMEDIATE ? 1. : ramp(p->time - motion.start, .012);
	double velocity = j->erpm * M_PI / 30.;
	double period = .055;
	p->acceleration = 0.;
	if (motion.profile == CRAWL || motion.profile == REVERSE) {
		if (t > .035 && t < .035 + period) {
			p->acceleration = velocity / period;
		}
		if (motion.profile == REVERSE) {
			if (t > .138 && t < .138 + 2 * period) {
				p->acceleration = -velocity / period;
			}
			if (t > .282 && t < .282 + period) {
				p->acceleration = velocity / period;
			}
			u -= 2 * ramp(t - .17, .022);
		}
	} else if (motion.profile == WAKE) {
		// Move an idling shaft externally before requesting torque. A
		// second variant (zero ERPM) asks for torque from quiet standby.
		double start = .182 + .017 * (j->seed % 1001) / 1000.;
		if (t > start && t < start + .036) {
			p->acceleration = velocity / .036;
		}
		u = ramp(t - .250 - (start - .182), .004);
	} else if (motion.profile == CHIRP) {
		// Linear chirp from 1 to 15 Hz. The drive current and speed
		// reverse at independent times.
		if (t > 0) {
			double a = 2 * M_PI * t * (1. + .5 * (14. / .75) * t);
			p->acceleration = 2 * M_PI * (1. + 14 * t / .75) * velocity * cos(a);
			u *= sin(2 * M_PI * t * 6.3 + .56);
		}
	} else if (motion.profile == CREEP) {
		// Continuous low speed through zero with long loaded dwells.
		if (t > .1 && t < .15) {
			p->acceleration = velocity / .05;
		}
		if (t > .3 && t < .4) {
			p->acceleration = -velocity / .05;
		}
		if (t > .6 && t < .65) {
			p->acceleration = velocity / .05;
		}
		u *= 1. - 2. * ramp(t - .47, .035);
	} else if (motion.profile == STEP) {
		u = (p->time >= motion.start) - 2 * (t > .072) + (t > .117) + .6 * (t > .146);
	} else if (motion.profile == PROP) {
		// Accelerate the rotor and propeller against quadratic drag.
		if (!tmotor_prop(p)) {
			if (p->driven) {
				p->m.inertia += .00038;
			}
			p->driven = false;
			p->friction = .00015 + .000021 * fabs(p->x.speed / p->m.pairs);
		}
		u -= 2 * ramp(t - .068, .012);
	} else if (motion.profile == SHAFT || motion.profile == LAUNCH) {
		// A viscous dynamometer. Speed is an outcome of rotor torque,
		// external load, cogging, inertia and losses. No kinematic override.
		double nominal = 1.5 * p->m.pairs * p->m.pm * amp;
		p->driven = false;
		p->friction = fabs(nominal) * p->m.pairs / fmax(fabs(velocity), 5.);
		if (p->gear.inertia && motion.profile == LAUNCH && !qsj165_motor(p->m.model)) {
			p->friction = .00015;
			if (p->time == 0.) {
				if (geared_hub(p->m.model)) {
					g310_launch(p);
				} else {
					bbshd_launch(p);
				}
			}
		}
		if (motion.profile == SHAFT) {
			p->load = nominal * .48 * (ramp(t - .065, .008) - ramp(t - .135, .008));
			u -= 2 * ramp(t - .12, .024);
		}
	}
	return u * amp;
}

static double angle_error(double phase, double theta) {
	return remainder(phase - theta, 2 * M_PI) * (180. / M_PI);
}

// Skateboard on a constant grade. The wheel is restrained until release.
// A speed PI running from the drive's estimated angle then holds the grade,
// traverses zero twice and stops again. No correction from true speed.
typedef struct {
	bool active;
	double last_angle, speed, integral, command, reference;
	double origin, rollback, error, stopped, distance;
	int n, end;
} vehicle_t;

static double hill(
		plant_t *p, const job_t *j, motion_t move, vehicle_t *v, const controller_t *drive, double dt) {
	const double mass = 95., ratio = .048 / 2.6;
	const double grade = j->amps;
	const double t = p->time - move.offset;
	const double electrical = ratio / p->m.pairs;
	if (t < .04) {
		return 0.;
	}
	if (!v->active) {
		v->active = true;
		v->origin = p->x.theta;
		v->last_angle = drive->motor.m_motor_state.phase;
		p->m.inertia += mass * ratio * ratio;
		p->driven = false;
		p->friction = .0004;
		p->load = mass * 9.81 * ratio * grade / sqrt(1. + grade * grade);
	}
	double target = j->erpm * M_PI / 30. * (ramp(t - .52, .18) - 2 * ramp(t - .93, .30) + ramp(t - 1.48, .18));
	v->reference = target;
	double angle = drive->motor.m_motor_state.phase;
	double step = remainder(angle - v->last_angle, 2 * M_PI);
	v->last_angle = angle;
	v->speed += (step - v->speed * dt) / (.027 + dt);
	double error = target - v->speed;
	double ff = .042 * error;
	double u = ff + v->integral;
	if (fabs(u) < .80 || error * u < 0.) {
		v->integral += .33 * dt * error;
	}
	v->command = fmax(-.8, fmin(u, .8)) * drive->cfg.current;
	// Only scoring below this point sees mechanical truth.
	double dx = electrical * (p->x.theta - v->origin);
	if (t < .52) {
		v->rollback = fmax(v->rollback, -dx * copysign(1., grade));
	}
	v->error += SQ(target - p->x.speed);
	v->n++;
	if (t >= 1.9) {
		v->stopped += SQ(p->x.speed);
		v->end++;
	}
	v->distance = dx;
	return v->command;
}

typedef struct {
	double sum, square, peak, large, reverse;
	double pulse2, speed2, max_speed;

	int n;
} score_t;

typedef enum { SUMMARY, TRACE, RIDE, SPECTRUM, TONES } output_t;

static void run(const job_t *j, output_t output, trial_t *trial) {
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	motion_t move = motion(j->profile);
	if (output == TONES) {
		double length = tones_begin(&p, 1. / s.f_zv);
		if (move.profile != IDENTIFY) {
			move = (motion_t){CRAWL, .135 + length, .135, .010, 0};
		}
	}
	double theta = j->angle * M_PI / 180.;
	initialize(&p, theta, (move.profile == ROLL || move.profile == IDENTIFY) ? j->erpm * M_PI / 30. : 0.);
	controller_t d;
	bool blind = s.start_count != 0;
	double initial = blind ? 0. : theta + (move.profile == ACQUIRE ? .7 : 0.);
	configure(&d, s, remainder(initial, 2 * M_PI));
	double dt = 1. / s.f_zv;
	// Give every controller the same zero-current acquisition window.
	// Allow for a 386-period scan, plus at most 96 reference periods.
	if (move.profile != BLIND && move.profile != ACQUIRE && move.profile != IMMEDIATE &&
			move.profile != IDENTIFY && strncmp(j->profile, "warm_", 5)) {
		double wait = fmax(.04, 1000. / s.f_zv);
		move.duration += wait;
		move.evaluate += wait;
		move.start += wait;
		move.offset = wait;
	}
	const unsigned top = d.motor.p_svm_top;
	pwm_t command = {top / 2, top / 2, top / 2};
	double bus = p.inv.bus;
	bool stress = stress_supply(j);
	hfi_launch_t launch = HFI_USE_SCAN;
	if (!strcmp(j->profile, "catch") && blind) {
		launch = coast(&d, &p, stress);
		command = d.write;
		if (launch == HFI_USE_EMF && move.profile == ROLL) {
			move.duration -= move.offset;
			move.start -= move.offset;
			move.evaluate -= move.offset;
			move.offset = 0.;
		}
	}
	double start_time = -1, start_err = 180, iq_request = 0;
	double pole_dc_snr = 0, pole_ac_snr = 0, scan_erpm = 0;
	double peak_start = 0, start_torque = 0, start_drift = 0;
	score_t r = {0};
	vehicle_t vehicle = {0};
	const int n = (int)lrint(move.duration * s.f_zv);
	waveform_t *w = &p.wave;
	w->running = true;
	double vbase_a = 0, vbase_b = 0;
	int bad = launch == HFI_WAIT;
	double request_max = 0;
	if (output == TRACE) {
		puts("time,v7,angle,estimate,error,erpm,id,iq,target,torque,ia,ib,ic,"
			 "hfi,ready,va,vb,est_id,est_iq,phase_speed,rx,ry,dx,dy,fresh,status,snr,confidence,g,"
			 "tref,gx,gy,"
			 "da,db,dc,bus,room,cmd,theta,upx,upy,downx,downy,dt,current,ld,lq,flux,resistance,deadtime,"
			 "startup,run,gain,top");
	}
	for (int k = 0; k < n && !bad; k++) {
		double t = k * dt;
		bool v7 = k % 2 != 0;
		p.inv.bus = bus * (stress ? supply_ripple(t) : 1);
		double abc[3];
		sample_adc(&p, v7, abc);
		iq_request = move.profile == HILL ? hill(&p, j, move, &vehicle, &d, dt) : input(&p, j, move, s.max_current);
		if (launch == HFI_USE_EMF) {
			iq_request = fmax(-d.available, fmin(iq_request, d.available));
		}
		request_max = fmax(request_max, fabs(iq_request));
		// Only the explicit encoder reference experiment can see rotor truth.
		float ref = s.algo == REFERENCE ? remainder(p.x.theta, 2 * M_PI) : 0.f;
		pwm_t applied = d.applied;
		pwm_t next = interrupt_step(&d, v7, abc, p.inv.bus, iq_request, ref);
		motor_state_t *state = &d.motor.m_motor_state;
		if (d.sat.snr && pole_ac_snr == 0 && pole_dc_snr == 0) {
			pole_dc_snr = d.sat.lag;
			pole_ac_snr = d.sat.axial;
			scan_erpm = d.sat.speed * 30 / M_PI;
		}
		double err = angle_error(state->phase, p.x.theta);
		double va = p.inv.bus * (2.0 * next.a - next.b - next.c) / (3.0 * top);
		double vb = p.inv.bus * ((double)next.b - next.c) / (sqrt(3.) * top);
		if (!v7 || s.both_zero) {
			// Pre-injection PI command, expressed as volts.
			vbase_a =
					(state->phase_cos * state->mod_d - state->phase_sin * state->mod_q) * p.inv.bus * (2. / 3.);
			vbase_b =
					(state->phase_cos * state->mod_q + state->phase_sin * state->mod_d) * p.inv.bus * (2. / 3.);
			if (d.resolved && start_time < 0) {
				start_time = t;
				start_err = err;
			}
		}
		if (start_time < 0 && blind) {
			peak_start = fmax(peak_start, p.max_current);
			start_torque = fmax(start_torque, fabs(p.at.torque));
			start_drift = fmax(start_drift, fabs(angle_error(theta, p.x.theta)));
		}
		if (output == TRACE) {
			const hfi_settings_t *cfg = &d.cfg;
			const hfi_carrier_t idle = {0};
			const hfi_carrier_t *h =
					d.sat.status == HFI_TRACKING || d.sat.status == HFI_SETTLING ? &d.sat.carrier : &idle;
			float inv = 1.f / top;
			double channels[] = {t, v7, remainder(p.x.theta, 2 * M_PI) * 180 / M_PI, state->phase * 180 / M_PI,
					err, p.x.speed * 30 / M_PI, p.at.id, p.at.iq, iq_request, p.at.torque, abc[0], abc[1],
					abc[2], d.motor.m_hfi.angle * 180 / M_PI, d.resolved, va, vb, state->id, state->iq,
					d.motor.m_speed_est_fast * 30 / M_PI, h->rho.x, h->rho.y, h->operating.x, h->operating.y,
					h->fresh, d.sat.status, d.sat.snr, d.sat.confidence, h->g, h->tref, d.sat.correction.x,
					d.sat.correction.y, applied.a * inv, applied.b * inv, applied.c * inv, (float)p.inv.bus,
					d.room, d.sat.target, d.sat.angle, d.up.x, d.up.y, d.down.x, d.down.y, cfg->dt,
					cfg->current, cfg->ld, cfg->lq, cfg->flux, cfg->resistance, cfg->deadtime, cfg->startup,
					cfg->run, cfg->gain, top};
			for (size_t i = 0; i < sizeof(channels) / sizeof(channels[0]); i++) {
				// Round trip the raw sensor doubles before converting to the
				// exact float values presented to the Cortex-M4F replay.
				printf(i ? ",%.17g" : "%.17g", channels[i]);
			}
			putchar('\n');
		}
		if (output == RIDE && move.profile == PROP && k == lrint((move.offset + .068) * s.f_zv)) {
			printf("#prop,%.8g\n", p.x.speed * 30 / M_PI);
		}
		// Compact mechanical traces for the hill viewer. The ordinary result
		// still follows, so the viewer can verify each replay against the
		// scored batch. Include the last point even on a speed abort.
		if (output == RIDE && vehicle.active && (k % 80 == 0 || fabs(p.x.speed) > 400.)) {
			printf("#%.8g,%.8g,%.8g,%.8g,%.8g,%.12g\n", t - move.offset - .04, vehicle.reference * 30 / M_PI,
					p.x.speed * 30 / M_PI, vehicle.distance * 1e3, err, w->torque);
		}
		if ((d.algo == RESEARCH && !hfi_sat_active(&d.sat)) || !isfinite(err) || !isfinite(va) ||
				!isfinite(vb) || p.outside || p.max_current > 3 * s.max_current ||
				(move.profile == HILL && fabs(p.x.speed) > 400.)) {
			bad = 1;
			break;
		}
		w->target = iq_request;
		w->score = (t >= move.evaluate && (move.profile != IMMEDIATE || d.resolved));
		if (move.profile == IDENTIFY) {
			w->score = output == TONES || d.resolved;
		}
		if (w->score) {
			r.n++;
			// Score the phase applied by FOC, including sample-and-hold on V7.
			r.sum += err;
			r.square += err * err;
			r.peak = fmax(r.peak, fabs(err));
			r.large += fabs(err) >= 45;
			r.reverse += fabs(err) >= 90;
			r.pulse2 += SQ(va - vbase_a) + SQ(vb - vbase_b);
			r.speed2 += SQ(d.motor.m_speed_est_fast - p.x.speed);
			r.max_speed = fmax(r.max_speed, fabs(p.x.speed));
		}
		// Center-aligned CCRs latch at the *next* extremum. While the ISR
		// runs, the previously written duty is already active.
		double t0 = w->torque, d0 = w->id, q0 = w->iq;
		switch_half(&p, command, top, v7, dt);
		if (output == SPECTRUM && w->score) {
			printf("%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", t + .5 * dt, (w->torque - t0) / dt, (w->id - d0) / dt,
					(w->iq - q0) / dt, err, dt);
		}
		command = next;
		if (move.profile == IDENTIFY && d.resolved) {
			break;
		}
	}
	if (output == TONES) {
		double e = move.profile == IDENTIFY ? fabs(start_err) : sqrt(r.square / fmax(1., r.n));
		tones_report(j, e, bad || !d.resolved, start_time, p.max_current / s.max_current);
		return;
	}
	if (output == TRACE || output == SPECTRUM) {
		return;
	}
	if (!d.resolved || r.n == 0) {
		bad = 1;
	}
	double count = fmax(r.n, 1);

	double weight = 1. / fmax(w->duration, dt);
	double copper = 1.5 * (w->id2 + w->iq2 + w->iz2) * p.m.r * weight;
	double fet = 1.5 * (w->id2 + w->iq2) * p.inv.ron * weight;
	if (trial) {
		*trial = (trial_t){.rms = bad ? 180. : sqrt(r.square / count),
				.peak = p.max_current / s.max_current,
				.watts = copper + fet + w->loss * weight,
				.ripple = sqrt(w->i_hp2 * weight) / s.max_current,
				.ready_ms = start_time * 1e3,
				.max_error = r.peak,
				.wrong = r.reverse > 0,
				.copper = copper,
				.iq = w->iq * weight,
				.iq_error = sqrt(w->iq_err * weight),
				.torque = w->torque * weight,
				.request = request_max,
				.reference = s.reference,
				.outside = p.outside,
				.early = p.inv.early,
				.clipped = p.inv.clipped,
				.aborted = bad};
		return;
	}
	printf("%s,%s,%s,%s,%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d", j->motor, j->method, j->profile, j->env, j->seed,
			j->angle, j->amps, j->erpm, j->volts, j->gain, j->freq, bad);
	double values[] = {start_time * 1e3, start_err, bad ? 180. : sqrt(r.square / count), r.sum / count, r.peak,
			r.large / count, r.reverse / count, w->iq * weight, sqrt(w->id2 * weight), sqrt(w->iq_err * weight),
			w->torque * weight, sqrt(w->i_hp2 * weight), sqrt(w->t_hp2 * weight), sqrt(r.pulse2 / count),
			copper + fet + w->loss * weight, sqrt(r.speed2 / count) * 30 / M_PI, r.max_speed * 30 / M_PI,
			p.max_current, peak_start, start_torque, start_drift, d.sat.saliency, d.sat.cross, d.sat.saturation,
			d.sat.confidence, d.sat.snr, d.sat.status, d.sat.cal.mode, d.sat.cal.invert, d.sat.cal.a,
			d.sat.cal.b, p.outside, s.v_start, s.v_run, s.ld, s.lq, w->id * weight, sqrt(w->iq2 * weight),
			sqrt(w->torque2 * weight), w->max_torque, w->max_current, copper, fet, w->loss * weight,
			angle_error(d.sat.pole, theta), d.sat.spatial.x, d.sat.spatial.y, pole_dc_snr, pole_ac_snr,
			scan_erpm, w->turn_on * weight, w->diode * weight, p.inv.early, p.inv.clipped, s.v_max,
			s.start_count, s.max_current, w->duration, d.sat.sweep.delta, d.sat.sweep.emf.x, d.sat.sweep.emf.y,
			sqrt(w->iz2 * weight / 6.), j->board, j->ambiguity, s.samples, launch, request_max,
			vehicle.rollback * 1e3, vehicle.distance * 1e3,
			sqrt(vehicle.error / fmax(vehicle.n, 1)) * 30 / M_PI,
			sqrt(vehicle.stopped / fmax(vehicle.end, 1)) * 30 / M_PI, p.x.speed * 30 / M_PI};
	for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
		printf(",%.8g", values[i]);
	}
	putchar('\n');
}

trial_t evaluate(const job_t *j) {
	trial_t result = {0};
	run(j, SUMMARY, &result);
	return result;
}

// Voltage-driven FE in a separate process. The controller gets zero initial
// angle, measured phase currents and a q-current request. Return the CCRs
// already latched for this half cycle, not the freshly queued comparison.
// The optional shadow mode replays those CCRs on the reduced C plant alone.
static int external_field(const job_t *j, bool shadow) {
	plant_t p;
	setup_t s;
	prepare(j, &p, &s);
	if (!s.start_count || s.algo == REFERENCE || strcmp(j->env, "ideal")) {
		return 2;
	}
	controller_t d;
	configure(&d, s, 0.f);
	unsigned top = d.motor.p_svm_top;
	if (shadow) {
		initialize(&p, j->angle * M_PI / 180., 0.);
	}
	printf("%u %.9g %.9g %.9g %.9g\n", top, s.bus, s.f_zv, p.m.r, s.max_current);
	fflush(stdout);
	char line[256];
	bool v7 = false;
	while (fgets(line, sizeof(line), stdin)) {
		if (shadow) {
			pwm_t pwm;
			if (sscanf(line, "%u %u %u", &pwm.a, &pwm.b, &pwm.c) != 3 || pwm.a > top || pwm.b > top ||
					pwm.c > top) {
				return 2;
			}
			printf("%.10g %.10g %.10g %d\n", p.at.id, p.at.iq, p.at.torque, p.outside);
			switch_half(&p, pwm, top, v7, 1. / s.f_zv);
		} else {
			float abc[3], iq;
			if (sscanf(line, "%f %f %f %f", &iq, &abc[0], &abc[1], &abc[2]) != 4) {
				return 2;
			}
			if (v7 && d.cfg.low_side) {
				abc[0] = abc[1] = abc[2] = NAN;
			}
			current_tick(&d, v7, abc, s.bus, iq, 0.f);
			printf("%u %u %u %d %d %.10g %.10g %.10g\n", d.applied.a, d.applied.b, d.applied.c, d.resolved,
					d.sat.status, d.motor.m_motor_state.phase, d.sat.snr, d.sat.cross);
			fflush(stdout);
		}
		v7 = !v7;
	}
	return 0;
}

int main(int argc, char **argv) {
	if (argc == 2 && !strcmp(argv[1], "limits")) {
		limits();
		return 0;
	}
	const char *map = getenv("HFI_LRK_MAP");
	load_noise();
	load_map(map ? map : "data/lrk.bin");
	if (argc == 2 && !strcmp(argv[1], "study")) {
		return campaign(false);
	}
	if (argc == 2 && !strcmp(argv[1], "margin") && getenv("WIZARD")) {
		return campaign(true);
	}
	if (argc == 2 && !strcmp(argv[1], "check")) {
		check_physics();
		tones_check();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "convergence")) {
		convergence();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "material")) {
		return material_replay();
	}
	if (argc == 2 && !strcmp(argv[1], "admittance")) {
		return admittance();
	}
	if (argc == 2 && !strcmp(argv[1], "delta")) {
		return delta_replay();
	}
	bool shadow = argc == 2 && !strcmp(argv[1], "shadow");
	bool field = shadow || (argc == 2 && !strcmp(argv[1], "field"));
	bool detection = argc == 2 && !strcmp(argv[1], "detect");
	bool calibration = argc == 2 && !strncmp(argv[1], "cal", 3);
	output_t output = SUMMARY;
	if (argc == 2) {
		if (!strcmp(argv[1], "trace")) output = TRACE;
		if (!strcmp(argv[1], "ride")) output = RIDE;
		if (!strcmp(argv[1], "tones")) output = TONES;
		if (!strcmp(argv[1], "spectrum")) output = SPECTRUM;
	}
	if (argc > 2 ||
			(argc == 2 &&
					!(field || detection || output != SUMMARY || !strcmp(argv[1], "cal") ||
							!strcmp(argv[1], "caltrace")))) {
		fprintf(stderr, "Unknown simulation command\n");
		return 2;
	}
	if (output == TONES) {
		puts("motor,method,env,seed,mode,load,erpm,rate,rms,failed,i_band,i_line,i_freq,i_upper,i_carrier,"
			 "t_band,t_line,t_freq,t_upper,t_carrier,p_band,p_line,p_freq,p_upper,p_carrier,"
			 "i_bass,i_width,t_bass,t_width,p_bass,p_width,ready_ms,peak_pu,scan,"
			 "i_a,i_a_line,i_a_erb,i_a_freq,t_a,t_a_line,t_a_erb,t_a_freq,p_a,p_a_line,p_a_erb,p_a_freq");
	} else if (output == SPECTRUM) {
		puts("time,torque,id,iq,error,dt");
	} else if (detection) {
		puts("motor,env,seed,angle,duty,mean,peak,ld,lq,rd,rq,bus,rated,zv");
	} else if (calibration && !strcmp(argv[1], "caltrace")) {
		puts("time,stage,target,angle,speed,id,iq,peak,status,fresh,dx,dy,rx,ry,"
			 "estimate,snr,gx,gy,cross,gap,lag,g,reference,bias,reduction,axial");
	} else if (calibration) {
		puts("motor,env,seed,angle,code,mode,invert,a,b,elapsed,adc_peak,true_peak,travel,peak_erpm,outside");
	} else if (output != TRACE && !field) {
		puts("motor,method,profile,env,seed,angle,load,erpm,volts,gain,freq,bad,"
			 "ready_ms,start_error,rms,bias,peak,over45,wrong,iq,id_rms,iq_err,"
			 "torque,i_hp,t_hp,v_rms,heat_w,speed_err,peak_erpm,imax,"
			 "start_imax,start_torque,start_drift,gap,cross,sat,confidence,snr,status,mode,invert,a,b,outside,"
			 "vstart,vrun,ld,lq,"
			 "id,iq_rms,torque_rms,tmax,run_imax,copper_w,fet_w,damper_w,pole_error,gx,gy,pole_dc_snr,pole_ac_"
			 "snr,scan_erpm,turn_on,diode,early,clipped,vmax,scans,rated,scored_s,delta,emfx,emfy,loop_rms,"
			 "board,ambiguity,samples,launch,request_max,rollback_mm,distance_mm,hill_err,stop_rms,last_erpm");
	}
	job_t j;
	char line[512];
	while (fgets(line, sizeof(line), stdin)) {
		int mode = 0, invert = 0;
		j = (job_t){0};
		int fields = sscanf(line,
				"%31s %31s %31s %31s %d %lf %lf %lf %lf %lf %lf %d %d %f %f %lf %lf %lf %lf %lf %d %d %d %d",
				j.motor, j.method, j.profile, j.env, &j.seed, &j.angle, &j.amps, &j.erpm, &j.volts, &j.gain,
				&j.freq, &mode, &invert, &j.cal.a, &j.cal.b, &j.ld, &j.lq, &j.startup, &j.running, &j.maximum,
				&j.scans, &j.board, &j.ambiguity, &j.samples);
		if ((fields != 11 && fields != 15 && fields != 17 && fields != 21 && fields != 24) || mode < 0 ||
				mode > HFI_AXIS_SIX || j.ambiguity < 0 || j.ambiguity > 2 ||
				(j.samples && j.samples != 8 && j.samples != 16 && j.samples != 32) ||
				!valid_rate(j.freq) || !isfinite(j.angle) || !isfinite(j.amps) || !isfinite(j.erpm)) {
			fprintf(stderr, "Expected a job with optional calibration, got %s", line);
			return 2;
		}
		j.cal.mode = mode;
		j.cal.invert = invert != 0;
		if (field) {
			return external_field(&j, shadow);
		}
		if (detection) {
			detect(&j, true);
		} else if (calibration) {
			commission(&j, true, !strcmp(argv[1], "caltrace"));
		} else {
			run(&j, output, NULL);
		}
	}
	return 0;
}
