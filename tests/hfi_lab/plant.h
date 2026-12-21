// Host-only plant. All angles and angular speeds are electrical, in SI units.
#ifndef HFI_LAB_PLANT_H_
#define HFI_LAB_PLANT_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	double x, y;
} vec_t;

typedef enum {
	RADIUM = -1,
	ANALYTIC,
	SMOOTH,
	STEEP,
	BIASED,
	SIXTH,
	QS138,
	HAIRPIN,
	HAIRPIN_THIN,
	HAIRPIN_WEAK,
	HAIRPIN_DC,
	QSJ165,
	QSJ165_BIAS,
	QSJ165_LIGHT,
	LRK,
	TEN,
	SKATE,
	WIDE,
	SHORT_STACK,
	FADED,
	QS90,
	QS90_BIAS,
	QS90_LIGHT,
	SUPERFLUX_DC,
	QS205_4T_DC,
	QS205_WIDE_DC,
	QS205_THIN_DC,
	BBSHD_DC,
	BBSHD_7T_DC,
	FOIL_DC,
	FOIL_THIN_DC,
	FOIL_HIGH_DC,
	G310_DC,
	G310_8T_DC,
	RC_DC,
	RC_THIN_DC,
	G30_DC,
	G30_WIDE_DC,
	G30_FAST_DC,
	TM_U8_DC,
	TM_U8LITE_DC,
	TM_P80_DC,
	TM_MN1018_DC,
	TM_U15II_DC,
	TM_MN1330_DC,
	TM_U15XXL_DC,
	// AC variants refer to their underlying field map in relaxation.c.
	LRK_AC,
	TEN_AC,
	SKATE_AC,
	WIDE_AC,
	SHORT_STACK_AC,
	FADED_AC,
	SKATE_DELTA,
	SUPERFLUX_AC,
	QS205_4T,
	QS205_WIDE,
	QS205_THIN,
	QS205_3T,
	QS205_5T,
	BBSHD_MAP,
	BBSHD_7T,
	FOIL,
	FOIL_THIN,
	FOIL_HIGH,
	G310_MAP,
	G310_8T,
	RC_INRUNNER,
	RC_THIN,
	G30,
	G30_WIDE,
	G30_FAST,
	TM_U8,
	TM_U8LITE,
	TM_P80,
	TM_MN1018,
	TM_U15II,
	TM_MN1330,
	TM_U15XXL,
	BALDOR,
	BRUSA,
#include "traction/types.inc"
} model_t;

static inline bool traction_motor(model_t m) {
	return m >= TRACTION_BEGIN && m < TRACTION_END;
}

static inline bool hairpin_motor(model_t m) {
	return m >= HAIRPIN && m <= HAIRPIN_DC;
}

static inline bool qsj165_motor(model_t m) {
	return m >= QSJ165 && m <= QSJ165_LIGHT;
}

static inline bool qs_motor(model_t m) {
	return m == QS138 || (m >= QS90 && m <= QS90_LIGHT) || qsj165_motor(m);
}

static inline bool rc_motor(model_t m) {
	return m == RC_INRUNNER || m == RC_THIN;
}

static inline bool geared_hub(model_t m) {
	return m == G310_MAP || m == G310_8T;
}

#define STOPS 3

typedef struct {
	double radius, rate, gain;
} stop_t;

typedef struct {
	const char *name;
	double r, ld, lq, pm, rated, inertia;
	int pairs;
	// Normalized cubic and quartic energy coefficients.
	double a30, a12, a40, a22, a04;
	double pm_cos, pm_sin, slot;
	double damper, tau;
	model_t model;
	const stop_t *stops;
} machine_t;

#define CHARGE_BINS 32

typedef struct {
	// Charge relative to the bottom rail, and its voltage integral.
	double q[CHARGE_BINS + 1], area[CHARGE_BINS + 1];
	double bus, pair, slope;
} pole_curve_t;

typedef struct {
	double bus, dead, diode, ron, adc_step, noise, filter;
	double offset[3], gain[3], pedestal[3], quadratic[3];
	int substeps;
	bool average, replay, low_side, continuous, supply;
	uint8_t recording;
	double tone, tone_phase;
	double ring, ring_omega, decay_time, kick[3], ring_phase[3];
	double shunt[3];
	bool conducting[3];
	double window, sample_delay;
	// State of legs that began switching before the next ADC sample.
	double charge_at_sample[3];
	unsigned advanced, crossings[2];
	pole_curve_t pole;
	int slices, early;
	unsigned clipped;
	unsigned sample[2];
} inverter_t;

#define RELAXATION_POLES 8

typedef struct {
	// d,q are flux linkage states, including magnets.
	double d, q, z, zd, zq, theta, speed;
	vec_t lag[RELAXATION_POLES]; // rotor lag flux, or stationary winding currents for hairpin
	double lag_z[RELAXATION_POLES];
	vec_t memory[STOPS];
} state_t;

typedef struct {
	double id, iq, iz, torque, loss, energy, ac_loss;
	vec_t i;
	double pd, pq, gdd, gdq, gqq, static_d, static_q;
	bool invalid;
} field_t;

// Simulator-only waveform integrals over the scoring window.
typedef struct {
	bool running, score;
	void (*capture)(double dt, const field_t *a, const field_t *b, const field_t *c);
	double target;
	double d_mean, q_mean, t_mean, turn_on, diode;
	double id, iq, id2, iq2, iz2, iq_err, torque, torque2;
	double i_hp2, t_hp2, loss, max_current, max_torque, duration;
} waveform_t;

typedef struct {
	double inertia, drag, stiffness, slack, twist, speed, viscous;
} gearbox_t;

typedef struct {
	waveform_t wave;
	gearbox_t gear;
	machine_t m;
	inverter_t inv;
	state_t x;
	field_t at;
	vec_t sensed;
	// Optional RC voltage divider on each phase terminal, in Clarke coordinates.
	double voltage_tau;
	vec_t terminal;
	double load, friction, coulomb, stiction, acceleration;
	bool driven, outside;
	uint32_t rng;
	double time, work, heat, shaft_work, max_current;
} plant_t;

typedef struct {
	uint32_t a, b, c;
} pwm_t;

void load_delta(void);
double delta_energy(state_t s, field_t *f, double *dtheta);
void load_noise(void);
void load_map(const char *path);
void stop_field(const machine_t *m, const state_t *x, field_t *f);
double stop_advance(const machine_t *m, const state_t *a, state_t *b, double dt);
bool static_flux(machine_t m, double theta, double iq, vec_t *flux);
field_t magnetic_field(const machine_t *m, state_t x);
void initialize(plant_t *p, double theta, double speed);
void open_circuit_ms(plant_t *p);
vec_t predict_current(const plant_t *p, vec_t v, double dt);
void apply_voltage(plant_t *p, vec_t v, double dt);
void phase_currents(vec_t ab, double abc[3]);
void init_poles(inverter_t *inv, double scale);
double slew(const pole_curve_t *c, double *fraction, double step, double diode);
void switch_half(plant_t *p, pwm_t pwm, unsigned top, bool up, double dt);
void switch_to_sample(plant_t *p, pwm_t pwm, unsigned top, bool up, double dt, const pwm_t *next);
void sample_adc(plant_t *p, bool v7, double currents[3]);
double random_signed(uint32_t *state);

#endif
