// SPDX-License-Identifier: GPL-3.0-or-later
#include "../fem/base.h"

static constexpr Topology topology{36, 32, 4, 288, false};
// SI except transverse dimensions in mm.
struct Config {
	double rotor = 102.5, rem = 1.2, gap = .65, thick = 3., arc = 64. / 72., rim = 6.;
	double length = 50 * mm, tooth = 9, heel = 83., back = 7., tip = .9, lip = 1.2;
	double turns = 4, leak = 4e-6, fill = .95;
	double pm = .030, scale = .015;
	int n = 2;
	bool bare = false;
} cfg;

static Vec winding(int side, double angle) {
	int tooth = (side + 1) / 2;
	double theta = tooth * (8 * Pi / 9);
	double alpha = round(theta / (Pi / 3)) * Pi / 3;
	return unit(alpha - angle) * ((side % 2 ? -1 : 1) * cfg.turns);
}

#include "../fem/solver.h"
#include "../fem/ac.h"

// External rotor, 9 wound teeth and 8 PMs per periodic quadrant.
// The +d axis bisects a tooth at zero angle.
void Mesh::build() {
	const double R = cfg.rotor;
	const int slot = 8 * n, lip = 13 * n, half = 16 * n;
	auto local = [&](double j) { return abs(remainder(j, 2. * half)); };
	auto top = [&](double u) { return R - cfg.tip - cfg.lip * clamp((lip - u) / (lip - slot), 0., 1.); };
	auto position = [&](int j, double r, double blend) {
		double v = remainder(j, 2. * half), u = abs(v);
		double a = asin(.5 * cfg.tooth / r), b = Pi / 36;
		double t = u < slot ? a * u / slot : a + (b - a) * (u - slot) / (half - slot);
		return Vec{r, j * Pi / (2 * m) + blend * (copysign(t, v) - v * Pi / (2 * m))};
	};
	auto steel = [](double) { return iron; };
	uniform(cfg.heel - cfg.back, air, true);
	for (int i = 1; i <= 4 * n; i++) {
		double f = double(i) / (4 * n);
		ring([&](int j) { return position(j, cfg.heel - cfg.back * (1 - f), f); }, steel);
	}
	for (int i = 1; i <= 10 * n; i++) {
		double f = double(i) / (10 * n);
		ring([&](int j) { return position(j, cfg.heel * (1 - f) + top(local(j)) * f, 1); },
		     [&](double j) { return local(j) < slot ? iron : Material{1 / mu0, {}, 1 + int(j / half)}; });
	}
	for (int i = 1; i <= 2 * n; i++) {
		double f = double(i) / (2 * n);
		ring([&](int j) { return position(j, R * f + top(local(j)) * (1 - f), 1 - f); },
		     [&](double j) { return local(j) < lip ? iron : air; });
	}
	if (cfg.bare) {
		for (int i = 1; i <= 12 * n; i++) uniform(R + 200 * pow(i / (12. * n), 2.), air, i == 12 * n);
		return;
	}
	double r = R + cfg.gap;
	for (int i = 1; i <= 2 * n; i++) uniform(R + cfg.gap * i / (2 * n), air);
	auto pole = [&](double j) {
		double k = (j - shift) / (36 * n);
		int p = round(k);
		if (abs(k - p) > .5 * cfg.arc) return air;
		Vec br = unit((p * Pi + angle) / 16) * (p % 2 ? -cfg.rem : cfg.rem);
		return Material{1 / (1.055 * mu0), br, 0};
	};
	for (int i = 1; i <= 3 * n; i++)
		ring([&](int j) { return Vec{r + cfg.thick * i / (3 * n), j * Pi / (2 * m)}; }, pole);
	for (int i = 1; i <= 6 * n; i++) uniform(r + cfg.thick + cfg.rim * pow(i / (6. * n), 2.), iron, i == 6 * n);
}

// Maxwell stress through the mid-gap circle. Center both gradients on the
// same nodes to avoid handedness from triangle diagonals in the air gap.
static double stress(const FEM &f) {
	const int n = cfg.n, m = f.mesh.m, k = (17 * n - 1) * m;
	const double r = (cfg.rotor + .5 * cfg.gap) * mm;
	const double step = cfg.gap * mm / (2 * n);
	double te = 0;
	for (int j = 0; j < m; j++) {
		double dtheta = .5 * (f.a[k + (j + 1) % m] - f.a[k + (j + m - 1) % m]);
		double dr = .5 * (f.a[k + m + j] - f.a[k - m + j]) / step;
		te += dtheta * dr;
	}
	return te * r * sectors * cfg.length / mu0;
}

static bool geometry(const char *name) {
	if (!strcmp(name, "qs205_4t") || !strcmp(name, "qs205_3t") || !strcmp(name, "qs205_5t")) {
		cfg.turns = name[6] - '0';
		cfg.leak *= pow(cfg.turns / 4., 2.);
		cfg.pm = .03225;
		cfg.scale = 150 * 95e-6;
	} else if (!strcmp(name, "qs205_wide")) {
		cfg.tooth = 10.5;
		cfg.rem = 1.14;
		cfg.rim = 7;
		cfg.heel = 84;
		cfg.gap = .8;
		cfg.arc = 30. / 36.;
		cfg.pm = .0305;
		cfg.scale = 150 * 125e-6;
	} else if (!strcmp(name, "qs205_thin")) {
		cfg.tooth = 8.5;
		cfg.rem = 1.26;
		cfg.rim = 5.5;
		cfg.heel = 81;
		cfg.gap = .5;
		cfg.thick = 3.5;
		cfg.pm = .0335;
		cfg.scale = 150 * 80e-6;
	} else {
		return false;
	}
	return true;
}

static void ac_field(int i, bool train, bool spot) {
	FEM f(i);
	Eddy e(f, 16, .35e-3);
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
	cfg.bare = !strcmp(argv[2], "bare");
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
	if (!cfg.bare && !check && (*end || k < 0 || k > 12 || argc != 3 || cfg.turns != 4)) return 1;
	for (int i = k; i <= (check ? 6 * cfg.n : k); i++) {
		FEM f(i);
		if (i == k)
			fprintf(stderr, "%s: nodes %d, triangles %zu, slot %.2f mm2\n", argv[1], f.n,
			        f.mesh.elems.size(), 2e6 * f.mesh.area[1]);
		if (cfg.bare) {
			report(0, f.solve(0, 0));
		} else if (check) {
			for (Vec p : vector<Vec>{{0, 0}, {0, 5}, {0, -5}, {-18.5, 1.5}, {21.4, -15}, {7, 75}, {-25, 110},
			                         {0, 150}, {0, -147}, {-70, -70}, {50, 45}}) {
				auto r = f.solve(p.x, p.y);
				printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
				       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq,
				       r.energy, r.recip, r.rel, r.steps, stress(f));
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
