// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef HFI_LAB_TMOTOR_PROP_H_
#define HFI_LAB_TMOTOR_PROP_H_

#include "../plant.h"
#include <math.h>

// Vendor static-thrust endpoints, including DC supply measurements.
// The earlier U8 uses a separate power fit at 1000 rpm, no DC endpoint.
typedef struct {
	double inches, grams, rpm, torque, bus, dc_amps;
} tmotor_prop_t;

static const tmotor_prop_t tmotor_props[] = {
	[TM_U8 - TM_U8] = {28, 55, 1000, .18388126, 0, 0},
	[TM_U8LITE - TM_U8] = {28, 85, 3709, 2.73, 48, 29.30},
	[TM_P80 - TM_U8] = {32, 107, 3545, 5.98, 46.96, 58.51},
	[TM_MN1018 - TM_U8] = {36, 193, 4174, 13.20, 87.26, 78.93},
	[TM_U15II - TM_U8] = {40, 237, 3546, 18, 60, 143},
	[TM_MN1330 - TM_U8] = {52, 430, 2744, 46.25, 91.9, 177.03},
	[TM_U15XXL - TM_U8] = {62, 920, 2203, 76.97, 96, 209.09}
};

static inline bool tmotor_prop(plant_t *p) {
	if (p->m.model < TM_U8 || p->m.model > TM_U15XXL) {
		return false;
	}
	const tmotor_prop_t *prop = &tmotor_props[p->m.model - TM_U8];
	if (p->driven) {
		// Approximate the radial mass distribution by a uniform rod.
		double radius = .0127 * prop->inches;
		p->m.inertia += .001 * prop->grams * radius * radius / 3.;
		p->driven = false;
	}
	double speed = prop->rpm * M_PI / 30.;
	p->friction = .00015 + prop->torque / (speed * speed) * fabs(p->x.speed / p->m.pairs);
	return true;
}

#endif
