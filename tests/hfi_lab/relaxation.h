// Rotor-frame excess inverse inductance from the incremental AC field solves.
#ifndef HFI_LAB_RELAXATION_H_
#define HFI_LAB_RELAXATION_H_

#include "plant.h"

typedef struct {
	model_t base;
	const char *file;
	double scale, turns;
} ac_map_t;
extern const ac_map_t ac_maps[BALDOR - LRK_AC];

typedef struct {
	double dd, qq, dq, dz, qz, zz;
} tensor_t;

typedef struct {
	double tau;
	double d[15], q[15], cross[13];
	double loop[15], dz[18], qz[18];
} branch_t;

typedef struct {
	const state_t *mid;
	vec_t sensor, curvature, mean;
	double mean_z, response[RELAXATION_POLES];
} quadrature_t;

void load_spectra(void);
const branch_t *spectrum(model_t model);
double ac_energy(const machine_t *m, const state_t *s, field_t *f, tensor_t *k);
double relax(const branch_t *ac, const state_t *start, state_t *end, double dt, const tensor_t *k,
		quadrature_t *quad, double tau, double sensor_decay, double ramp);

#endif
