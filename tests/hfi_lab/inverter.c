// Switching times, charge during non-overlap, shunt conduction and the ADC.
// Only the plant sees these parameters. The controller gets nominal dead
// time, applied CCRs and simultaneous ADC samples at permitted extrema.
#include "plant.h"
#include "recordings.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define SQRT3 1.7320508075688772935

static double clamp(double x, double lo, double hi) {
	return fmin(hi, fmax(x, lo));
}

static int8_t codes[RECORDINGS][RECORD_SAMPLES][3];

void load_noise(void) {
	for (int i = 0; i < RECORDINGS; i++) {
		FILE *f = fopen(recordings[i].path, "rb");
		if (!f || fread(codes[i], sizeof(codes[i]), 1, f) != 1 || fgetc(f) != EOF) {
			fprintf(stderr, "Cannot read three-shunt recording %s\n", recordings[i].path);
			exit(2);
		}
		fclose(f);
	}
}

static vec_t clarke(const double abc[3]) {
	return (vec_t){(2 * abc[0] - abc[1] - abc[2]) / 3, (abc[1] - abc[2]) / SQRT3};
}

void phase_currents(vec_t ab, double i[3]) {
	i[0] = ab.x;
	i[1] = (-ab.x + SQRT3 * ab.y) * 0.5;
	i[2] = (-ab.x - SQRT3 * ab.y) * 0.5;
}

// An example low-voltage power stage. Fit the integral of
// C(v) = a + b (1 + v/c)^(-d) to the Infineon IRF7759L2 data sheet,
// page 2. Coss at 1, 25, 60 V and Qoss at 16 V are the four constraints.
// This is an illustrative device, not a component identification.
static double charge(double v) {
	return 1.e-9 *
			(.66849152 * v - 8.67760362 * 4.88772811 / .31895734 * expm1(-.31895734 * log1p(v / 4.88772811)));
}

void init_poles(inverter_t *inv, double scale) {
	pole_curve_t *c = &inv->pole;
	double bus = inv->bus;
	double full = charge(bus);
	c->bus = bus;
	c->pair = 2. * full * scale;
	c->slope = 2. * scale * 1.e-9 * (.66849152 + 8.67760362 * pow(1. + bus / 4.88772811, -1.31895734));
	c->q[0] = c->area[0] = 0;
	for (int i = 1; i <= CHARGE_BINS; i++) {
		double v = bus * i / CHARGE_BINS;
		c->q[i] = (charge(v) - charge(bus - v) + full) / (2. * full);
		c->area[i] = c->area[i - 1] + (i - .5) / CHARGE_BINS * (c->q[i] - c->q[i - 1]);
	}
}

// Integral of normalized voltage against normalized charge. A clamped
// body diode carries any charge beyond a rail. The lookup is piecewise
// linear in V(Q), so its primitive is piecewise quadratic.
static double primitive(const pole_curve_t *c, double x, double drop, bool point) {
	if (x <= 0.) {
		return point ? 0. : -drop * x;
	}
	if (x >= 1.) {
		return point ? 1. : .5 + (x - 1.) * (1. + drop);
	}
	int i = 0, j = CHARGE_BINS;
	while (j - i > 1) {
		int m = (i + j) / 2;
		if (x < c->q[m]) {
			j = m;
		} else {
			i = m;
		}
	}
	double u = x - c->q[i];
	double t = u / (c->q[j] - c->q[i]);
	return point ? (i + t) / CHARGE_BINS : c->area[i] + (i + .5 * t) * u / CHARGE_BINS;
}

double slew(const pole_curve_t *c, double *fraction, double step, double drop) {
	double a = *fraction;
	double b = a + step;
	*fraction = clamp(b, 0., 1.);
	if (fabs(step) < 1.e-9) {
		return primitive(c, .5 * (a + b), drop, true);
	}
	return (primitive(c, b, drop, false) - primitive(c, a, drop, false)) / step;
}

// Charge conservation in each floating leg. The closed-form voltage
// integral assumes fixed current over one slice. Resolve current reversal
// near a rail with extra time slices. No output charge model is assumed
// for the generic industrial bridge.
static void floating(plant_t *p, double u[3], double node[3], unsigned mask, double dt) {
	inverter_t *inv = &p->inv;
	pole_curve_t *c = &inv->pole;
	double pair = c->pair + (inv->bus - c->bus) * c->slope;
	double i[3];
	phase_currents(p->at.i, i);
	int n = 1;
	double di = 1.4 * dt * inv->bus / fmin(p->m.ld, p->m.lq);
	for (int k = 0; k < 3; k++) {
		if ((mask & (1u << k)) && fabs(i[k]) < di + pair / dt) {
			n = inv->slices;
			if (pair == 0 && n < 20) {
				n = 20;
			}
		}
	}
	dt /= n;
	for (int j = 0; j < n; j++) {
		if (j) {
			phase_currents(p->at.i, i);
		}
		if (n > 1 && pair > 0) {
			double v[3];
			for (int k = 0; k < 3; k++) {
				v[k] = u[k];
				if (mask & (1u << k)) {
					double q = node[k];
					v[k] = inv->bus * slew(c, &q, -.5 * dt * i[k] / pair, inv->diode / inv->bus);
				}
			}
			phase_currents(predict_current(p, clarke(v), .5 * dt), i);
		}
		for (int k = 0; k < 3; k++) {
			if (!(mask & (1u << k))) {
				continue;
			}
			double drop = inv->diode * fmin(1., fabs(i[k]) / .1);
			double conducting = 1;
			if (pair > 0) {
				double dq = -dt * i[k] / pair;
				double prev = node[k];
				double v = slew(c, node + k, dq, drop / inv->bus);
				u[k] = inv->bus * v;
				conducting = fabs(dq) > 1e-9 ? fmax(0., 1. - fabs((node[k] - prev) / dq)) : 0.;
			} else {
				double sign = clamp(i[k] / (.002 * p->m.rated), -1., 1.);
				u[k] = .5 * inv->bus - (.5 * inv->bus + drop) * sign;
			}
			// A low-side shunt can also see its body diode. Displacement
			// current and turn-on spikes inside the front end are omitted.
			inv->conducting[k] = i[k] > 0 && conducting > .5;
			if (p->wave.score) {
				p->wave.diode += conducting * dt * drop * fabs(i[k]);
			}
		}
		apply_voltage(p, clarke(u), dt);
	}
}

typedef struct {
	double t;
	int leg;
	bool on, up;
} edge_t;

void switch_half(plant_t *p, pwm_t pwm, unsigned top, bool up, double dt) {
	switch_to_sample(p, pwm, top, up, dt, NULL);
}

void switch_to_sample(plant_t *p, pwm_t pwm, unsigned top, bool up, double dt, const pwm_t *next) {
	inverter_t *inv = &p->inv;
	double bus = inv->bus;
	unsigned advanced = inv->advanced;
	inv->advanced = 0;
	for (int j = 0; j < 3; j++) {
		inv->kick[j] = 0;
	}
	if (!(pwm.a || pwm.b || pwm.c)) {
		for (int j = 0; j < 3; j++) {
			inv->conducting[j] = true;
		}
		apply_voltage(p, (vec_t){0}, dt);
		inv->window = dt;
		return;
	}
	unsigned count[3] = {pwm.a, pwm.b, pwm.c};
	double u[3], node[3];
	if (inv->average) {
		for (int j = 0; j < 3; j++) {
			u[j] = bus * count[j] / top;
		}
		apply_voltage(p, clarke(u), dt);
		return;
	}

	// Time zero is the sample. On the second ADC rank a leg can already
	// be in dead time or conducting. Resume it at its actual charge.
	edge_t edge[12];
	int n = 0;
	unsigned mask = 0;
	for (int j = 0; j < 3; j++) {
		u[j] = up ? bus : 0;
		node[j] = up ? 1. : 0.;
		inv->conducting[j] = !up;
		double t = dt * (up ? count[j] : top - count[j]) / top - inv->sample_delay;
		if (t < 0 && (advanced & (1u << j))) {
			if (t + inv->dead <= 0) {
				u[j] = up ? 0 : bus;
				inv->conducting[j] = up;
				continue;
			}
			node[j] = inv->charge_at_sample[j];
			mask |= 1u << j;
		} else {
			if (t < 0 || t + inv->dead > dt) {
				inv->early++;
			}
			edge[n++] = (edge_t){clamp(t, 0, dt), j, false, up};
		}
		edge[n++] = (edge_t){clamp(t + inv->dead, 0, dt), j, true, up};
	}
	// The ISR has filled the preloads for the next extremum. Include
	// switching between that extremum and the next sample exactly once.
	if (next && (next->a || next->b || next->c)) {
		unsigned preload[3] = {next->a, next->b, next->c};
		for (int j = 0; j < 3; j++) {
			double t = dt * (up ? top - preload[j] : preload[j]) / top - inv->sample_delay;
			if (t < 0) {
				inv->advanced |= 1u << j;
				inv->crossings[!up]++;
				edge[n++] = (edge_t){dt + t, j, false, !up};
				if (t + inv->dead <= 0) {
					edge[n++] = (edge_t){dt + (t + inv->dead), j, true, !up};
				}
			}
		}
	}
	for (int j = 1; j < n; j++) {
		edge_t x = edge[j];
		int k = j;
		while (k && edge[k - 1].t > x.t) {
			edge[k] = edge[k - 1];
			k--;
		}
		edge[k] = x;
	}
	double last = 0;
	for (int j = 0; j < n; j++) {
		int leg = edge[j].leg;
		double time = edge[j].t - last;
		if (mask && time > 0) {
			floating(p, u, node, mask, time);
		} else if (time > 0) {
			apply_voltage(p, clarke(u), time);
		}
		last = edge[j].t;
		if (edge[j].on) {
			bool falling = edge[j].up;
			if (inv->ring) {
				// Independent channel phases, plus common-mode coupling.
				// This is a sensitivity test of the aperture. Model only
				// the last half period since decay is much faster than PWM.
				double age = dt - last;
				double envelope = inv->ring * exp(-age / inv->decay_time) * (falling ? -1. : 1.);
				for (int k = 0; k < 3; k++) {
					double coupling = k == leg ? 1. : .28;
					inv->kick[k] += coupling * envelope * sin(inv->ring_omega * age + inv->ring_phase[k]);
				}
			}
			mask &= ~(1u << leg);
			if (p->wave.score && inv->pole.pair > 0) {
				double remaining = falling ? node[leg] : 1. - node[leg];
				double q = inv->pole.pair + (bus - inv->pole.bus) * inv->pole.slope;
				p->wave.turn_on += bus * q * primitive(&inv->pole, remaining, 0., false);
			}
			node[leg] = falling ? 0. : 1.;
			u[leg] = falling ? 0 : bus;
			inv->conducting[leg] = falling;
		} else {
			mask |= 1u << leg;
		}
	}
	if (mask) {
		floating(p, u, node, mask, dt - last);
		for (int j = 0; j < 3; j++) {
			inv->charge_at_sample[j] = node[j];
		}
	} else {
		apply_voltage(p, clarke(u), dt - last);
	}
	if (up) {
		inv->window = dt - last;
	}
}

double random_signed(uint32_t *state) {
	uint32_t x = *state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return (double)x / 2147483648.0 - 1.0;
}

void sample_adc(plant_t *p, bool v7, double currents[3]) {
	const inverter_t *inv = &p->inv;
	phase_currents(p->sensed, currents);
	if (inv->low_side && !inv->average) {
		for (int i = 0; i < 3; i++) {
			currents[i] = inv->shunt[i];
		}
	}
	// Measured V0 scans. V7 was not recorded. On phase shunts, draw
	// another section at the same rate, preserving inter-channel covariance.
	// A uniform sub-count dither lets nonintegral signals change a code, yet
	// exactly reproduces the captured codes at zero input.
	const int8_t *record = codes[inv->recording][p->inv.sample[v7]++ % RECORD_SAMPLES];
	const double *offset = recordings[inv->recording].offset;
	for (int j = 0; j < 3; j++) {
		// Six uniforms give unit variance after scaling, with bounded tails.
		double noise = 0;
		for (int k = 0; k < 6; k++) {
			noise += random_signed(&p->rng);
		}
		double x = currents[j] * (1.0 + inv->gain[j] + inv->quadratic[j] * currents[j]) + inv->offset[j] + inv->kick[j] +
				noise * 0.7071067811865475 * inv->noise + (v7 ? inv->pedestal[j] : 0);
		if (inv->supply &&
				(!getenv("CUTOFF") || (p->time < atof(getenv("CUTOFF"))) == (getenv("REVERSE_CUT") != NULL))) {
			// Coherent common and differential tones. A rotating sequence
			// survives three-shunt common-mode rejection. The switching
			// rate is randomized once per realization, not per sample.
			double a = 2 * M_PI * p->time * inv->tone + inv->tone_phase;
			x += inv->adc_step * (3. * sin(a) + 1.5 * sin(a - 2 * M_PI * j / 3.));
		}
		if (inv->adc_step > 0) {
			double code = x / inv->adc_step;
			if ((!v7 || !inv->low_side) && (code < -2048 || code > 2047)) {
				p->inv.clipped++;
			}
			if (inv->replay) {
				code = round(code + 0.49999 * random_signed(&p->rng)) + record[j];
				x = inv->adc_step * (clamp(code, -2048, 2047) - offset[j]);
			} else {
				x = inv->adc_step * clamp(inv->continuous ? code : nearbyint(code), -2048, 2047);
			}
		}
		// Poison unreadable conversions, including in calibration and detection.
		currents[j] = v7 && inv->low_side ? NAN : x;
	}
#ifndef HW_HAS_3_SHUNTS
	// No third shunt, the firmware derives it. The draws above are kept, so
	// a run sees the same noise on a and b as with three shunts.
	currents[2] = -(currents[0] + currents[1]);
#endif
}
