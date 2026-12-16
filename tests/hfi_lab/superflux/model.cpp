// SPDX-License-Identifier: GPL-3.0-or-later
#include "../fem/base.h"

static constexpr Topology topology{27, 30, 3, 180, false, 10};
// 27 concentrated coils and 30 surface magnets. Periodic 120 degree sector.
struct Config {
	double rem = 1.20, rotor = 57.5, gap = .82, thick = 2.55, back = 4.5;
	double tip = .8, flank = .9, heel = 41, inner = 36;
	double mouth = 1.6, tooth = 3.6;
	double length = 90 * mm, turns = 5, leak = 4e-6, fill = .95;
	int n = 4, radial = 3;
} cfg;

static Vec winding(int side, double angle) {
	double theta = (side / 2) * 2 * Pi / 27;
	double alpha = round(theta * 15 / (Pi / 3)) * Pi / 3;
	return unit(alpha - angle) * ((side & 1 ? 1 : -1) * cfg.turns);
}

#include "../fem/solver.h"
#include "../fem/ac.h"

void Mesh::build() {
	// Slot zero straddles the left side of the first wound tooth.
	const double pitch = Pi / 27, step = 2 * Pi / (3 * m);
	const double R = cfg.rotor, M = R + cfg.gap;
	const double opening = asin(.5 * cfg.mouth / R);
	const int mouth = n, slot = 4 * n;
	auto local = [&](double j) { return abs(remainder(j, 20. * n)); };
	auto point = [&](int j, double r, double blend) {
		double z = remainder(j, 20. * n), u = abs(z);
		double edge = pitch - asin(.5 * cfg.tooth / max(r, cfg.heel));
		double a = u <= mouth ? opening * u / mouth
		         : u <= slot ? opening + (edge - opening) * (u - mouth) / (slot - mouth)
		                     : edge + (pitch - edge) * (u - slot) / (10 * n - slot);
		return Vec{r, j * step - pitch + blend * (copysign(a, z) - z * step)};
	};
	auto tip = [&](int j) {
		return R - cfg.tip - cfg.flank * clamp((local(j) - mouth) / (slot - mouth), 0., 1.);
	};
	auto steel = [](double) { return iron; };
	for (int i = 0; i <= 4 * cfg.radial; i++) {
		double f = double(i) / (4 * cfg.radial);
		ring([&](int j) { return point(j, cfg.inner + f * (cfg.heel - cfg.inner), f); }, steel, i == 0);
	}
	for (int i = 1; i <= 10 * cfg.radial; i++) {
		double f = double(i) / (10 * cfg.radial);
		ring([&](int j) { return point(j, cfg.heel + f * (tip(j) - cfg.heel), 1); },
		     [&](double j) { return local(j) < slot ? Material{1 / mu0, {}, 1 + int(j / (10 * n))} : iron; });
	}
	for (int i = 1; i <= 3 * cfg.radial; i++) {
		double f = double(i) / (3 * cfg.radial);
		ring([&](int j) { return point(j, tip(j) + f * (R - tip(j)), 1 - f); },
		     [&](double j) { return local(j) < mouth ? air : iron; });
	}
	for (int i = 1; i <= 2 * cfg.radial; i++)
		ring([&](int j) { return point(j, R + cfg.gap * i / (2 * cfg.radial), 0); }, [](double) { return air; });
	// Parallel magnetization in each alternating pole, 8/9 coverage.
	auto magnet = [&](double j) {
		double t = j * step - pitch - angle / 15;
		int k = round(t * 15 / Pi);
		if (abs(t - k * Pi / 15) > 8 * Pi / 270) return air;
		Vec br = unit(k * Pi / 15 + angle / 15) * (k % 2 ? -cfg.rem : cfg.rem);
		return Material{1 / (1.055 * mu0), br, 0};
	};
	for (int i = 1; i <= 4 * cfg.radial; i++)
		ring([&](int j) { return point(j, M + cfg.thick * i / (4 * cfg.radial), 0); }, magnet);
	// Resolve the skin layer on the inside of the steel bell.
	for (int i = 1; i <= 6 * cfg.radial; i++) {
		double f = double(i) / (6 * cfg.radial);
		ring([&](int j) { return point(j, M + cfg.thick + cfg.back * f * f, 0); }, steel, i == 6 * cfg.radial);
	}
}

// Samples in electrical degrees. The fitting grid uses 5-degree increments,
// the held-out points use odd multiples of 2.5 degrees and different currents.
static void sweep(FEM &f, bool check) {
	Eddy ac(f, 15, .35e-3);
	if (check) {
		for (Vec p : vector<Vec>{{0, 0}, {9, -7}, {-17, 3}, {6, 62}, {-21, -89}, {0, 97}}) {
			Result r = f.solve(p.x, p.y);
			for (double hz : {0., 375., 3750., 7500., 15000., 30000., 60000.}) ac.report(r, hz);
		}
	} else {
		for (double d : {0., -14., -40., 14., 40.})
			for (double q : {0., 30., 65., 100., -30., -65., -100.}) {
				Result r = f.solve(d, q);
				for (double hz : {0., 100., 250., 550., 1100., 2400., 5100., 10500., 21000., 43000.,
				                  90000., 190000., 400000., 900000., 1800000.})
					ac.report(r, hz);
			}
	}
}

// Independent Maxwell-stress torque from the middle of the air gap.
static double stress(const FEM &f) {
	const int m = f.mesh.m, center = (18 * cfg.radial - 1) * m;
	double r = (cfg.rotor + .5 * cfg.gap) * mm, dr = cfg.gap * mm / (2 * cfg.radial);
	double sum = 0;
	for (int j = 0; j < m; j++) {
		double a = f.a[center + (j + 1) % m] - f.a[center + (j + m - 1) % m];
		double b = f.a[center + j + m] - f.a[center + j - m];
		sum += a * b;
	}
	return .25 * sum * r * sectors * cfg.length / (mu0 * dr);
}

static void validate(FEM &f) {
	for (Vec p : vector<Vec>{{0, 0}, {0, 5}, {0, -5}, {-19, 1.5}, {22, -16}, {7, 75},
	                         {-25, 90}, {0, 100}, {0, -97}, {-65, -70}, {50, 45}}) {
		Result r = f.solve(p.x, p.y);
		printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
		       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy,
		       r.recip, r.rel, r.steps, stress(f));
	}
}

// Opposed static excursions test the small even term independently.
// Format matches the AC checker at DC, with the bias row before each pair.
static void probe(FEM &f) {
	Eddy e(f, 15, .35e-3);
	for (double q : {0., 70.}) {
		auto r = f.solve(0., q);
		for (Vec dp : vector<Vec>{{.0005, 0}, {0, .0005}}) {
			e.report(r, 0);
			e.report(f.link(r.psi_d + dp.x, r.psi_q + dp.y), 0);
			e.report(f.link(r.psi_d - dp.x, r.psi_q - dp.y), 0);
		}
	}
}

int main(int argc, char **argv) {
	if (argc != 3) {
		fprintf(stderr, "usage: superflux-fem grid|validate|ac|check-ac|probe|sensitivity index\n");
		return 1;
	}
	bool check = !strcmp(argv[1], "validate"), ac = !strcmp(argv[1], "ac");
	bool holdout = !strcmp(argv[1], "check-ac"), sensitivity = !strcmp(argv[1], "sensitivity");
	bool pulse = !strcmp(argv[1], "probe");
	if (!pulse && !check && !ac && !holdout && !sensitivity && strcmp(argv[1], "grid")) return 1;
	if (ac || sensitivity) cfg.n = cfg.radial = 2;
	if (pulse || check) cfg.n = cfg.radial = 5;
	int k = atoi(argv[2]);
	if (k < 0 || k > 3 * cfg.n) return 1;
	if (check || (!pulse && !ac && !holdout && !sensitivity))
		printf("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it%s\n", check ? ",torque" : "");
	if (sensitivity) {
		for (double tip : {.7, .8, .9}) {
			cfg.tip = tip;
			FEM f(k);
			Result r = f.solve(0, 0);
			for (double sheet : {.2, .35, .5}) {
				Eddy e(f, 15, sheet * mm);
				printf("%.1f,%.2f,", tip, sheet);
				e.report(r, 15000);
			}
		}
		return ferror(stdout) != 0;
	}
	FEM f(k);
	fprintf(stderr, "%s %d: nodes %d, elements %zu, slot %.3f mm2\n", argv[1], k, f.n, f.mesh.elems.size(),
	        2e6 * f.mesh.area[1]);
	if (pulse)
		probe(f);
	else if (ac || holdout)
		sweep(f, holdout);
	else if (check)
		validate(f);
	else {
		f.solve(0, 0);
		for (int ix = 0; ix < 24; ix++)
			for (int j = 0; j < 25; j++) {
				int iy = (ix % 2) ? 24 - j : j;
				report(f.mesh.angle, f.link(.02409 + .015 * .15 * (ix - 14), .015 * .15 * (iy - 12)));
			}
	}
	return ferror(stdout) != 0;
}
