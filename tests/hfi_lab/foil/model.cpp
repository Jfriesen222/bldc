// SPDX-License-Identifier: GPL-3.0-or-later
#include "../fem/base.h"

static constexpr Topology topology{18, 6, 3, 72, true};
struct Config {
	double rotor = 14., gap = .75, thick = 4., arc = 62. / 72., rem = 1.32;
	double tip = .7, flank = .65, mouth = .8, tooth = 3.3, heel = 25., outer = 30.;
	double length = .111, turns = 4, leak = 3e-6, fill = .95;
	double pm = .0153, scale = 150 * 51e-6;
	int n = 2;
} cfg;

static Vec winding(int side, double angle) {
	return unit((side - 1) * Pi / 3 - angle) * cfg.turns;
}

#include "../fem/solver.h"
#include "../fem/ac.h"

// Two poles, six slots. The d axis bisects a tooth at zero.
void Mesh::build() {
	const double r = cfg.rotor, b = r + cfg.gap;
	const int half = 6 * n, mouth = n, slot = 3 * n;
	auto pole = [&](double j) {
		double v = (j - shift) / (m * .5);
		int k = round(v);
		if (abs(v - k) > .5 * cfg.arc) return air;
		Vec br = unit((k * Pi + angle) / 3) * (k % 2 ? -cfg.rem : cfg.rem);
		return Material{1 / (1.055 * mu0), br, 0};
	};
	uniform(.4, iron, true);
	for (int i = 6 * n - 1; i >= 0; i--)
		uniform(r - cfg.thick - (r - cfg.thick - .4) * pow(i / (6. * n), 2), iron);
	for (int i = 1; i <= 4 * n; i++)
		ring([&](int j) { return Vec{r - cfg.thick * (1 - i / (4. * n)), j * Pi / (3 * m / 2)}; }, pole);
	for (int i = 1; i <= 2 * n; i++) uniform(r + cfg.gap * i / (2 * n), air);
	auto local = [&](double j) { return abs(remainder(j - half, 2. * half)); };
	auto lip = [&](double u) {
		return b + cfg.tip + cfg.flank * clamp((u - mouth) / (slot - mouth), 0., 1.);
	};
	auto pos = [&](int j, double h, double blend) {
		double v = remainder(j - half, 2. * half), u = abs(v);
		double a = asin(.5 * cfg.mouth / b), z = Pi / 18 - asin(.5 * cfg.tooth / h);
		double t = u <= mouth ? a * u / mouth : u < slot ? a + (z - a) * (u - mouth) / (slot - mouth)
		                                                   : z + (Pi / 18 - z) * (u - slot) / (half - slot);
		return Vec{h, j * Pi / (3 * m / 2) + blend * (copysign(t, v) - v * Pi / (3 * m / 2))};
	};
	for (int i = 1; i <= 2 * n; i++) {
		double f = i / (2. * n);
		ring([&](int j) { return pos(j, b + f * (lip(local(j)) - b), f); },
		     [&](double j) { return local(j) < mouth ? air : iron; });
	}
	for (int i = 1; i <= 7 * n; i++) {
		double f = i / (7. * n);
		ring([&](int j) { return pos(j, lip(local(j)) * (1 - f) + cfg.heel * f, 1); },
		     [&](double j) { return local(j) < slot ? Material{1 / mu0, {}, 1 + int(j / (2 * half))} : iron; });
	}
	for (int i = 1; i <= 4 * n; i++) {
		double f = i / (4. * n);
		ring([&](int j) { return pos(j, cfg.heel + f * (cfg.outer - cfg.heel), 1 - f); },
		     [](double) { return iron; }, i == 4 * n);
	}
}

static bool geometry(const char *name) {
	if (!strcmp(name, "foil")) return true;
	if (!strcmp(name, "foil_high")) {
		cfg.length = .096;
		cfg.thick = 2.5;
		cfg.arc = 60. / 72.;
		cfg.turns = 5;
		cfg.leak = 4.7e-6;
		cfg.pm = .0153;
		cfg.scale = 150 * 85e-6;
		return true;
	}
	if (!strcmp(name, "foil_thin")) {
		cfg.thick = 3.;
		cfg.arc = 66. / 72.;
		cfg.gap = .65;
		cfg.tooth = 3.;
		cfg.heel = 25.5;
		cfg.pm = .015;
		cfg.scale = 150 * 55e-6;
		return true;
	}
	return false;
}
static void ac_field(int i, bool train, bool spot) {
	FEM f(i);
	Eddy e(f, 3, .2e-3);
	if (spot) {
		Result r = f.solve(0, 0);
		for (double hz : {0., 1000., 3750., 15000., 30000., 100000.}) e.report(r, hz);
	} else if (train) {
		for (double d : {-100., -40., 0., 40., 100.}) {
			for (double q : {0., 60., -60., 130., -130.}) {
				if (hypot(d, q) > 155) continue;
				Result r = f.solve(d, q);
				for (double hz : {0., 80., 220., 600., 1200., 2400., 5000., 9600., 18000.,
				                  36000., 70000., 130000., 250000., 500000.}) e.report(r, hz);
			}
		}
	} else {
		for (Vec p : vector<Vec>{{0, 0}, {-5, 0}, {5, 0}, {0, 5}, {0, -5}, {-17, 35}, {14, -80},
		                         {0, 147}, {-32, -120}}) {
			Result r = f.solve(p.x, p.y);
			for (double hz : {0., 375., 3750., 7500., 15000., 30000.}) e.report(r, hz);
		}
	}
}

int main(int argc, char **argv) {
	if (argc < 3 || argc > 4 || !geometry(argv[1])) return 1;
	bool check = !strcmp(argv[2], "validate");
	bool train = !strcmp(argv[2], "ac"), test = !strcmp(argv[2], "holdout"), spot = !strcmp(argv[2], "spot");
	if (argc == 4 && !train && !test) cfg.n = atoi(argv[3]);
	if (cfg.n < 1 || cfg.n > 4) return 1;
	if (spot || train || test) {
		if (!spot && argc != 4) return 1;
		int i = spot ? 0 : atoi(argv[3]);
		if (i < 0 || i > 12 || (train && i % 2) || (test && !(i % 2))) return 1;
		ac_field(i, train, spot);
		return ferror(stdout) != 0;
	}
	printf("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it%s\n", check ? ",torque" : "");
	char *end;
	int k = strtol(argv[2], &end, 10);
	if (!check && (*end || k < 0 || k > 12 || argc != 3)) return 1;
	for (int i = k; i <= (check ? 6 * cfg.n : k); i++) {
		FEM f(i);
		if (i == k)
			fprintf(stderr, "%s: nodes %d, triangles %zu, slot %.2f mm2\n", argv[1], f.n,
			        f.mesh.elems.size(), 1e6 * f.mesh.area[1]);
		if (check) {
			for (Vec p : vector<Vec>{{0, 0}, {0, 5}, {0, -5}, {-18.5, 1.5}, {21.4, -15}, {7, 75}, {-25, 110},
			                         {0, 150}, {0, -147}, {-70, -70}, {50, 45}}) {
				auto r = f.solve(p.x, p.y);
				printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
				       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq,
				       r.energy, r.recip, r.rel, r.steps, f.torque());
			}
		} else {
			f.solve(0, 0);
			for (int x = 0; x < 24; x++)
				for (int j = 0; j < 25; j++) {
					int y = x % 2 ? 24 - j : j;
					report(f.mesh.angle, f.link(cfg.pm + cfg.scale * .15 * (x - 14), cfg.scale * .15 * (y - 12)));
				}
		}
	}
	return ferror(stdout) != 0;
}
