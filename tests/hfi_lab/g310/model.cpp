// SPDX-License-Identifier: GPL-3.0-or-later
#include "../fem/base.h"

static constexpr Topology topology{18, 16, 2, 288, true};
// 18-slot, 16-pole inrunner. Dimensions in mm except length and sheet.
struct Config {
	double rotor = 29.5, gap = .55, rem = 1.23, arc = 32./36., thick = 3.5;
	double tooth = 5.4, tip = .9, flank = .8, mouth = 1.7, heel = 42., outer = 47.;
	double length = 15 * mm, turns = 10, leak = 15e-6, fill = .95;
	int n = 2;
	double pm = .00735, scale = .0036, sheet = .35e-3;
} cfg;

static Vec winding(int side, double angle) {
	double t = (side / 2 + .5) * 8 * Pi / 9;
	double alpha = round(t / (Pi / 3)) * Pi / 3;
	return unit(alpha - angle) * ((side & 1 ? 1 : -1) * cfg.turns);
}

#include "../fem/solver.h"
#include "../fem/ac.h"

void Mesh::build() {
	const double R = cfg.rotor;
	auto steel = [](double) { return iron; };
	uniform(9., iron, true);
	for (int i = 1; i <= 9 * n; i++) uniform(9. + (R - cfg.thick - 9.) * i / (9 * n), iron);
	for (int i = 1; i <= 4 * n; i++) {
		ring([&](int j) { return Vec{R - cfg.thick + cfg.thick * i / (4 * n), j * Pi / m}; },
		     [&](double j) {
			     double k = (j - shift) / (36 * n);
			     int p = round(k);
			     if (abs(k - p) > .5 * cfg.arc) return air;
			     Vec br = unit((p * Pi + angle) / 8) * (p % 2 ? -cfg.rem : cfg.rem);
			     return Material{1 / (1.055 * mu0), br, 0};
		     });
	}
	double bore = R + cfg.gap;
	for (int i = 1; i <= 2 * n; i++) uniform(R + cfg.gap * i / (2 * n), air);
	// Stator. Opening, flared tooth tip, parallel-sided teeth,
	// winding split at the centreline, and a continuous yoke.
	const int mouth = n, slot = 9 * n;
	auto local = [&](double j) { return abs(remainder(j, 32. * n)); };
	auto slice = [&](double u, double r) {
		double w = asin(.5 * cfg.mouth / bore);
		double t = Pi / 18 - asin(.5 * cfg.tooth / r);
		if (u <= mouth) return w * u / mouth;
		if (u < slot) return w + (t - w) * (u - mouth) / (slot - mouth);
		return t + (Pi / 18 - t) * (u - slot) / (16 * n - slot);
	};
	auto lip = [&](double u) {
		return bore + cfg.tip + cfg.flank * clamp((u - mouth) / (slot - mouth), 0., 1.);
	};
	auto toAngle = [&](int j, double u, double r, double f) {
		double z = remainder(j, 32. * n);
		return j * Pi / m + f * (copysign(slice(u, r), z) - z * Pi / m);
	};
	for (int l = 1; l <= 2 * n; l++) {
		double f = double(l) / (2 * n);
		ring(
		    [&](int j) {
			    double u = local(j), r = lip(u);
			    return Vec{bore + f * (r - bore), toAngle(j, u, r, f)};
		    },
		    [&](double j) { return local(j) < mouth ? air : iron; });
	}
	for (int l = 1; l <= 9 * n; l++) {
		double f = double(l) / (9 * n);
		ring(
		    [&](int j) {
			    double u = local(j), r = lip(u) * (1 - f) + cfg.heel * f;
			    return Vec{r, toAngle(j, u, r, 1)};
		    },
		    [&](double j) { return local(j) < slot ? Material{1 / mu0, {}, 1 + int(j / (16 * n))} : iron; });
	}
	for (int l = 1; l <= 6 * n; l++) {
		double f = double(l) / (6 * n);
		ring(
		    [&](int j) {
			    return Vec{cfg.heel + f * (cfg.outer - cfg.heel), toAngle(j, local(j), cfg.heel, 1 - f)};
		    },
		    steel, l == 6 * n);
	}
}

// Central differences at the mid-gap, independent of coenergy.
static double stress(const FEM &f) {
	int m = f.mesh.m, k = (14 * cfg.n - 1) * m;
	double sum = 0, dr = cfg.gap * mm / (2 * cfg.n);
	for (int j = 0; j < m; j++) {
		double a = f.a[k + (j + 1) % m] - f.a[k + (j + m - 1) % m];
		double b = f.a[k + j + m] - f.a[k + j - m];
		sum += a * b;
	}
	return -.25 * sum * (cfg.rotor + .5 * cfg.gap) * mm * sectors * cfg.length / (mu0 * dr);
}

static void ac_field(FEM &f, bool train, bool wire) {
	Eddy ac(f, 8, cfg.sheet, .67e6, 5.8e6, 3.e6, false);
	ac.strandRadius = .25e-3;
	ac.slotFill = cfg.turns * (cfg.turns == 10 ? 6 : 7) * Pi * pow(ac.strandRadius, 2) / f.mesh.area[1];
	if (wire) {
		double w = 2 * Pi * 10.;
		double limit = .25 * ac.slotFill * w * 58.e6 * pow(ac.strandRadius, 2);
		assert(abs(ac.windingNu(w).imag() / limit - 1.) < 1e-6);
		Result r = f.solve(0, 0);
		for (double hz : {3750., 15000., 30000.}) {
			ac.strandRadius = 0;
			assert(ac.windingNu(2 * Pi * hz) == 1. / mu0);
			ac.report(r, hz);
			ac.strandRadius = .25e-3;
			ac.report(r, hz);
		}
	} else if (train) {
		for (double d : {0., -10., 10., -20., 20.})
			for (double q : {0., 14., -14., 32., -32.}) {
				Result r = f.solve(d, q);
				for (double hz : {0., 100., 250., 550., 1100., 2400., 5100., 10500., 21000., 43000.,
				                  90000., 190000., 400000., 900000., 1800000.}) ac.report(r, hz);
			}
	} else {
		for (Vec p : vector<Vec>{{0, 0}, {-5, 0}, {5, 0}, {0, 5}, {0, -5}, {-12, 26}, {14, -24}, {0, 31}, {-24, -25}}) {
			Result r = f.solve(p.x, p.y);
			for (double hz : {0., 375., 3750., 7500., 15000., 30000.}) ac.report(r, hz);
		}
	}
}

int main(int argc, char **argv) {
	if (argc != 4) return 1;
	if (!strcmp(argv[1], "g310_8t")) {
		cfg.turns = 8;
		cfg.leak *= .64;
		cfg.pm *= .8;
		cfg.scale *= .8;
	} else if (strcmp(argv[1], "g310")) return 1;
	bool check = !strcmp(argv[2], "validate"), ac = !strcmp(argv[2], "ac"), test = !strcmp(argv[2], "held");
	bool wire = !strcmp(argv[2], "wire");
	if (!wire && !check && !ac && !test && strcmp(argv[2], "grid")) return 1;
	int k = atoi(argv[3]);
	if (check) cfg.n = 3;
	if (k < 0 || k > 6 * cfg.n) return 1;
	FEM f(k);
	fprintf(stderr, "%s %d: nodes %d, elements %zu, slot %.3f mm2\n", argv[1], k, f.n, f.mesh.elems.size(),
	        2e6 * f.mesh.area[1]);
	if (ac || test || wire) {
		ac_field(f, ac, wire);
	} else if (check) {
		puts("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it,torque");
		for (Vec p : vector<Vec>{{0, 0}, {0, 5}, {0, -5}, {-5, 0}, {5, 0}, {-19, 1.5}, {22, -16},
		                         {7, 24}, {-12, 30}, {0, 32}, {0, -32}, {-20, -25}, {25, 12}}) {
			Result r = f.solve(p.x, p.y);
			printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
			       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy,
			       r.recip, r.rel, r.steps, stress(f));
		}
	} else {
		puts("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it");
		f.solve(0, 0);
		for (int ix = 0; ix < 24; ix++)
			for (int j = 0; j < 25; j++) {
				int iy = (ix % 2) ? 24 - j : j;
				report(f.mesh.angle, f.link(cfg.pm + cfg.scale * .15 * (ix - 14), cfg.scale * .15 * (iy - 12)));
			}
	}
	return ferror(stdout) != 0;
}
