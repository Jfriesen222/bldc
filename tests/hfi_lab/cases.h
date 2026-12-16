#ifndef HFI_LAB_CASES_H_
#define HFI_LAB_CASES_H_
#include "controller.h"

// One line per paired experiment, also usable from the command line.
typedef struct {
	char motor[32], method[32], profile[32], env[32];
	int seed, board; // Noise realization and (optional) persistent hardware seed.
	double angle, amps, erpm, volts, gain, freq, ld, lq;
	// Optional explicit stock voltage settings and ambiguity count.
	double startup, running, maximum;
	int scans, ambiguity, samples;
	hfi_cal_t cal;
} job_t;

typedef struct {
	machine_t motor;
	double bus, adc, zv;
} spec_t;

double tones_begin(plant_t *p, double dt);
void tones_report(const job_t *j, double rms, bool failed, double ready, double peak);
void tones_check(void);
bool stress_supply(const job_t *job);
void prepare(const job_t *job, plant_t *p, setup_t *s);
void convergence(void);
int admittance(void);
int delta_replay(void);
int material_replay(void);
void check_physics(void);
typedef struct {
	double ld, lq, bus, rated, zv;
} measurement_t;

typedef struct {
	double rms, peak, watts, ripple, ready_ms;
	bool aborted;
} trial_t;

measurement_t detect(const job_t *j, bool report);
int commission(job_t *j, bool report, bool detail);
trial_t evaluate(const job_t *j);
int campaign(void);
#endif
