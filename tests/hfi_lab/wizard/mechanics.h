// SPDX-License-Identifier: GPL-3.0-or-later
// Unloaded shaft, shared by identification, calibration and the free-rotor tests.
// The mechanical model must never supply any controller configuration.
static void shaft_load(plant_t *p, const char *name) {
	int model = p->m.model;
	if (model == LRK || model == TEN || model == LRK_AC || model == TEN_AC) {
		p->friction = .000012;
	} else if (rc_motor(model)) {
		p->friction = 4.7e-6;
	} else if (!strcmp(name, "ec4_30")) {
		// Maxon 309756 at 24 V. Allocate the remaining no-load torque
		// to viscous drag after the fixture's Coulomb contribution.
		double drag = .0131 * .379 - p->coulomb;
		p->friction = fmax(0., drag) / (17500. * M_PI / 30.);
	} else {
		p->friction = .00015;
	}
}
