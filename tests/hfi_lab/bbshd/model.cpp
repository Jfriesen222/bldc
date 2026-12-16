// SPDX-License-Identifier: GPL-3.0-or-later
#include "../fem/base.h"

static constexpr Topology topology{12, 8, 4, 72, true};
// 12-slot, 8-pole IPM. Dimensions in mm except axial length.
struct Config {
	double rotor = 28.5, gap = .45, rem = 1.24, width = 18., thick = 2.5, bridge = .6;
	double tooth = 8.5, tip = 1., flank = 1., mouth = 1.8, heel = 41., outer = 47.;
	double length = 48 * mm, turns = 8, leak = 8e-6, fill = .95;
	int n = 2;
	double pm = .01935, scale = .012, sheet = .35e-3;
} cfg;

static Vec winding(int side, double angle) {
	return unit((side / 2 + .5) * 2 * Pi / 3 - angle) * ((side & 1 ? 1 : -1) * cfg.turns);
}

#include "../fem/solver.h"
#include "../fem/ac.h"

void Mesh::build() {
	// A pole consists of one tangential bar with short air pockets.
	// Morph the transverse grid to rectangular faces under the bridge.
	double R = cfg.rotor, w = .5 * cfg.width, edge = w + .5;
	double T = sqrt(pow(R - cfg.bridge, 2) - edge * edge), I = T - cfg.thick;
	auto steel = [](double) { return iron; };
	auto localPole = [&](double j) { return remainder(j - shift, 36. * n); };
	auto face = [&](int j, double r, double f, double round) {
		double v = localPole(j), u = abs(v) / n;
		double t = j * Pi / (2 * m), a = v * Pi / (2 * m);
		double y = u < 14 ? u * w / 14 : w + (edge - w) * min(1., u - 14);
		double s = max(0., (u - 15) / 3);
		double b = copysign((1 - s) * atan2(y, r) + s * Pi / 8, v);
		double h = (1 - s) * hypot(r, y) + s * (r - T + R - cfg.bridge);
		return Vec{(1 - f) * round + f * h, t + f * (b - a)};
	};
	uniform(.4, iron, true);
	for (int i = 1; i <= 10 * n; i++)
		ring([&](int j) { return face(j, I, i / (10. * n), .4); }, steel);
	for (int i = 1; i <= 4 * n; i++) {
		ring([&](int j) { return face(j, I + cfg.thick * i / (4 * n), 1, 0); },
		     [&](double j) {
			     if (abs(localPole(j)) > 15 * n) return iron;
			     if (abs(localPole(j)) > 14 * n) return air;
			     int pole = round((j - shift) / (36 * n));
			     Vec br = unit(shift * Pi / (2 * m) + pole * Pi / 4) * (pole % 2 ? -cfg.rem : cfg.rem);
			     return Material{1 / (1.055 * mu0), br, 0};
		     });
	}
	for (int i = 1; i <= 4 * n; i++)
		ring([&](int j) { return face(j, T, 1 - i / (4. * n), R); }, steel);
	double bore = R + cfg.gap;
	for (int i = 1; i <= 2 * n; i++) uniform(R + cfg.gap * i / (2 * n), air);
	// Stator. Opening, flared tooth tip, parallel-sided teeth,
	// winding split at the centreline, and a continuous yoke.
	const int mouth = n, slot = 8 * n;
	auto local = [&](double j) { return abs(remainder(j, 24. * n)); };
	auto slice = [&](double u, double r) {
		double w = asin(.5 * cfg.mouth / bore);
		double t = Pi / 12 - asin(.5 * cfg.tooth / r);
		if (u <= mouth) return w * u / mouth;
		if (u < slot) return w + (t - w) * (u - mouth) / (slot - mouth);
		return t + (Pi / 12 - t) * (u - slot) / (12 * n - slot);
	};
	auto lip = [&](double u) {
		return bore + cfg.tip + cfg.flank * clamp((u - mouth) / (slot - mouth), 0., 1.);
	};
	auto toAngle = [&](int j, double u, double r, double f) {
		double z = remainder(j, 24. * n);
		return j * Pi / (2 * m) + f * (copysign(slice(u, r), z) - z * Pi / (2 * m));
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
		    [&](double j) { return local(j) < slot ? Material{1 / mu0, {}, 1 + int(j / (12 * n))} : iron; });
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
	int m = f.mesh.m, k = (19 * cfg.n - 1) * m;
	double sum = 0, dr = cfg.gap * mm / (2 * cfg.n);
	for (int j = 0; j < m; j++) {
		double a = f.a[k + (j + 1) % m] - f.a[k + (j + m - 1) % m];
		double b = f.a[k + j + m] - f.a[k + j - m];
		sum += a * b;
	}
	return -.25 * sum * (cfg.rotor + .5 * cfg.gap) * mm * sectors * cfg.length / (mu0 * dr);
}

static void ac_field(FEM &f, bool train, bool wire) {
	Eddy ac(f, 4, cfg.sheet, .67e6, 5.8e6, 3.e6, false);
	ac.strandRadius = .25e-3;
	ac.slotFill = cfg.turns * (cfg.turns == 8 ? 10 : 12) * Pi * pow(ac.strandRadius, 2) / f.mesh.area[1];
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
		for (double d : {0., -10., 10., -35., 35.})
			for (double q : {0., 14., -14., 35., -35., 60., -60.}) {
				Result r = f.solve(d, q);
				for (double hz : {0., 100., 250., 550., 1100., 2400., 5100., 10500., 21000., 43000.,
				                  90000., 190000., 400000., 900000., 1800000.}) ac.report(r, hz);
			}
	} else {
		for (Vec p : vector<Vec>{{0, 0}, {-5, 0}, {5, 0}, {0, 5}, {0, -5}, {-17, 35}, {14, -34}, {0, 39}, {-24, -25}}) {
			Result r = f.solve(p.x, p.y);
			for (double hz : {0., 375., 3750., 7500., 15000., 30000.}) ac.report(r, hz);
		}
	}
}

int main(int argc, char **argv) {
	if (argc != 4) return 1;
	if (!strcmp(argv[1], "bbshd_7t")) {
		cfg.rem = 1.35;
		cfg.turns = 7;
		cfg.leak *= 49. / 64;
		cfg.gap = .6;
		cfg.tooth = 9.;
		cfg.width = 18.4;
		cfg.bridge = .45;
		cfg.length = 52 * mm;
		cfg.tip = .8;
		cfg.mouth = 1.5;
		cfg.pm = .0195;
		cfg.scale = .0105;
		cfg.sheet = .50e-3;
	} else if (strcmp(argv[1], "bbshd")) return 1;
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
		                         {7, 45}, {-25, 55}, {0, 60}, {0, -60}, {-40, -42}, {50, 25}}) {
			Result r = f.solve(p.x, p.y);
			printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
			       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy,
			       r.recip, r.rel, r.steps, stress(f));
		}
	} else {
		puts("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it");
		f.solve(0, 0);
		for (int ix = 0; ix < 24; ix++)
			for (int j = 0; j < 37; j++) {
				int iy = (ix % 2) ? 36 - j : j;
				report(f.mesh.angle, f.link(cfg.pm + cfg.scale * .15 * (ix - 14), cfg.scale * .15 * (iy - 18)));
			}
	}
	return ferror(stdout) != 0;
}
