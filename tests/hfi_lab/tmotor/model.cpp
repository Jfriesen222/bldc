// SPDX-License-Identifier: GPL-3.0-or-later
// Offline 36-slot, 42-pole external rotors. See README.md for sources.
#include "../fem/base.h"

#ifdef TMOTOR_AC
// Complete periods for the conductive bodies in the eddy-current solver.
static constexpr Topology topology{36, 42, 3, 504, false};
#else
// Six teeth, seven alternating poles, antiperiodic boundary.
static constexpr Topology topology{36, 42, 6, 504, false};
#endif

struct Geometry {
	const char *name;
	double rotor, stack, bore, floor, tooth, mouth, lip, flare;
	double gap, magnet, arc, rim, br, turns, leak_uH;
	double pm_mWb, scale_mWb, field_amps;
};
static const Geometry designs[] = {
	{"tm_u8", 40.5, 8, 29.25, 31.75, 2.6, 1.55, 1., .52,
	 .30, 1.45, 30./36, 1.30, 1.155, 7.68, 3.8, 2.751, 1.95, 30},
	{"tm_u8lite", 40.5, 8, 29.25, 31.75, 2.6, 1.55, 1., .52,
	 .30, 1.45, 30./36, 1.30, 1.40, 6.70, 1.6, 2.615, 1.50, 34},
	{"tm_p80", 41.614, 18, 29, 31.51, 2.4, 1.9, .69, .52,
	 .28, 2., 28./36, 1.9, 1.26, 3.15, .8, 2.625, 1.35, 75},
	{"tm_mn1018", 54, 18, 39, 41.5, 3.45, 2.7, 1., .95,
	 .37, 2.7, 28./36, 2.2, 1.34, 3., 1., 3.645, 1.95, 115},
	// Cover the 221 A wizard margin as well as the 180 A base drive.
	{"tm_u15ii", 67, 17.5, 48, 51, 4.3, 3.8, .91, 1.85,
	 .45, 3.2, 28./36, 2.7, 1.19, 2.4, .8, 3.282, 2.70, 225},
	{"tm_mn1330", 68.8, 30, 50, 53, 4.5, 4.0, 1.02, 1.99,
	 .4, 3.3, 28./36, 2.5, 1.28, 2.56, .8, 6.563, 4.50, 230},
	{"tm_u15xxl", 68.8, 48, 50, 53, 4.5, 4.4, .71, 1.8,
	 .55, 3.85, 28./36, 2.55, 1.28, 2.29, .8, 9.053, 6.30, 280}
};
struct Config : Geometry {
	double length, leak;
	double fill = .95;
	int n = 1;
} cfg;

// Each slot is split into two conductor regions. A coil closes through
// the next slot. The first tooth is 105 electrical degrees from the first
// slot, on the 120 degree phase belt. Its return side has opposite sign.
static Vec winding(int side, double angle) {
	double coil = (side / 2 + .5) * 7. * Pi / 6.;
	double alpha = round(coil * 3. / Pi) * Pi / 3.;
	return unit(alpha - angle) * ((side % 2 ? 1. : -1.) * cfg.turns);
}

#include "../fem/solver.h"
#ifdef TMOTOR_AC
#include "../fem/ac.h"
#endif

void Mesh::build() {
	const int half = m * sectors / 72, pitch = m * sectors / 42;

	double step = 2 * Pi / (m * sectors), R = cfg.rotor;
	double top = R - cfg.lip, base = top - cfg.flare;
	auto neck = [&](double r) { return Pi / 36 - asin(.5 * cfg.tooth / r); };
	double mouth = asin(.5 * cfg.mouth / R);
	// Keep slot mouths and magnet edges at the same angle on all meshes.
	const int unit_cells = pitch / 36;
	const int flank = unit_cells * lround(mouth / (step * unit_cells));
	auto pos = [&](int j, double r, double edge) {
		double x = remainder(j, 2. * half), u = abs(x);
		double phi = u < flank ? u * edge / flank :
			edge + (Pi / 36 - edge) * (u - flank) / (half - flank);
		return Vec{r, step * (j - x) + copysign(phi, x)};
	};
	auto slot = [&](double j) { return abs(remainder(j, 2. * half)) < flank; };
	auto copper = [&](double j) {
		return slot(j) ? Material{1 / mu0, {}, 1 + int(j / half)} : iron;
	};
	uniform(cfg.bore, air, true);
	for (int i = 1; i <= 3 * n; i++) {
		double t = double(i) / (3 * n);
		ring([&](int j) { return pos(j, cfg.bore + t * (cfg.floor - cfg.bore),
			(1 - t) * flank * step + t * neck(cfg.floor)); }, [](double) { return iron; });
	}
	for (int i = 1; i <= 9 * n; i++) {
		double r = cfg.floor + (base - cfg.floor) * i / (9 * n);
		ring([&](int j) { return pos(j, r, neck(r)); }, copper);
	}
	for (int i = 1; i <= 2 * n; i++) {
		double t = double(i) / (2 * n);
		ring([&](int j) { return pos(j, base + t * cfg.flare,
			(1 - t) * neck(base) + t * mouth); }, copper);
	}
	for (int i = 1; i <= 2 * n; i++) {
		double t = double(i) / (2 * n);
		ring([&](int j) { return pos(j, top + t * cfg.lip, (1 - t) * mouth + t * flank * step); },
			[&](double j) { return slot(j) ? air : iron; });
	}
	for (int i = 1; i <= 2 * n; i++) {
		double t = double(i) / (2 * n);
		uniform(R + t * cfg.gap, air);
	}
	auto pole = [&](double j) {
		double x = (j - shift) / pitch;
		int k = lround(x);
		if (abs(x - k) > .5 * cfg.arc) return air;
		Vec br = unit((Pi * k + angle) / 21) * (k % 2 ? -cfg.br : cfg.br);
		return Material{1 / (1.055 * mu0), br, 0};
	};
	double r = R + cfg.gap;
	for (int i = 1; i <= 3 * n; i++) {
		ring([&](int j) { return Vec{r + cfg.magnet * i / (3 * n), step * j}; }, pole);
	}
	for (int i = 1; i <= 5 * n; i++) {
		double t = double(i) / (5 * n);
		uniform(r + cfg.magnet + cfg.rim * t * t, iron, i == 5 * n);
	}
}

#ifdef TMOTOR_AC
// Isolating the uncertainty in saliency at effectively fixed Kv. At no
// load, the air-gap field is independent of the number of winding turns.
static void sensitivity() {
	const double nominal = cfg.br, turns = cfg.turns;
	const double target = FEM(0).solve(0, 0).psi_d;
	puts("case,br,turns,sheet_mm,degrees,id,iq,hz,ld,ldq,lq,im_d,im_dq,im_q,pd,pq");
	for (int j = 0; j < 5; j++) {
		cfg.br = j == 1 ? .92 * nominal : j == 2 ? min(1.44, 1.08 * nominal) : nominal;
		double sheet = j == 3 ? .10 : j == 4 ? .35 : .20;
		cfg.turns = turns;
		cfg.turns *= target / FEM(0).solve(0, 0).psi_d;
		for (int k : {1, 3, 5}) {
			FEM motor(k);
			Eddy eddy(motor, 21, sheet * mm);
			for (double d : {0., -5., 5., -.2 * cfg.field_amps, .2 * cfg.field_amps}) {
				Result r = motor.solve(d, 0.);
				for (double f : {0., 7500., 15000.}) {
					printf("%d,%g,%.9g,%g,", j, cfg.br, cfg.turns, sheet);
					eddy.report(r, f);
				}
			}
		}
	}
}

static void ac(int k, bool train) {
	FEM motor(k);
	Eddy eddy(motor, 21, .20e-3);
	const double i = cfg.field_amps;
	if (train) {
		for (double d : {-.70, -.30, 0., .3, .70}) {
			for (double q : {0., .50, -.50, 1., -1.}) {
				if (hypot(d, q) > 1.10) continue;
				Result r = motor.solve(d * i, q * i);
				for (double f : {0., 80., 220., 600., 1200., 2400., 5000., 9600., 18000.,
						36000., 70000., 130000., 250000., 500000.}) eddy.report(r, f);
			}
		}
	} else {
		// fem/admittance.c compares all 270 frequency points and the signed
		// Ldd contrast for equal 5 A biases across windings.
		for (Vec p : vector<Vec>{{0, 0}, {-5., 0}, {5., 0}, {0, .1*i}, {0, -.1*i},
				{-.2*i, 0}, {.2*i, 0}, {-.4*i, 0}, {.4*i, 0},
				{.1*i, .7*i}, {-.2*i, -.9*i}, {0, 1.06*i}, {0, -.83*i}, {0, .38*i},
				{.6*i, .15*i}, {-.5*i, .64*i}, {-.32*i, -.55*i}, {.35*i, -.2*i}}) {
			Result r = motor.solve(p.x, p.y);
			for (double f : {0., 375., 3750., 7500., 15000., 30000.}) eddy.report(r, f);
		}
	}
}
#else
static void grid(int k) {
	FEM motor(k);
	motor.solve(0, 0);
	for (int x = 0; x < 24; x++) {
		for (int j = 0; j < 25; j++) {
			int y = x % 2 ? 24 - j : j;
			double step = cfg.scale_mWb * .15e-3;
			report(motor.mesh.angle, motor.link(cfg.pm_mWb * 1.e-3 + step * (x - 14), step * (y - 12)));
		}
	}
}

// Integrate Maxwell stress at the center of the air gap. Both angular
// neighbors change sign at the antiperiodic sector boundary.
static double torque(const FEM &f) {
	const int m = f.mesh.m, k = (17 * cfg.n - 1) * m;
	double radius = (cfg.rotor + .5 * cfg.gap) * mm, step = cfg.gap * mm / (2 * cfg.n);
	double stress = 0;
	for (int j = 0; j < m; j++) {
		double left = j ? f.a[k + j - 1] : -f.a[k + m - 1];
		double right = j + 1 < m ? f.a[k + j + 1] : -f.a[k];
		double dr = .5 * (f.a[k + m + j] - f.a[k - m + j]) / step;
		stress += .5 * (right - left) * dr;
	}
	return stress * radius * sectors * cfg.length / mu0;
}

static void validate(int k) {
	FEM motor(k);
	if (!k) fprintf(stderr, "%s: %d nodes, %zu triangles, slot %.3f mm2\n", cfg.name,
		motor.n, motor.mesh.elems.size(), 2.e6 * motor.mesh.area[1]);
	for (Vec p : vector<Vec>{{0, 0}, {-.12, 0}, {.12, 0}, {0, .1}, {0, -.1}, {-.67, .18}, {.31, -.53},
			{-.34, .91}, {.1, -.84}, {0, .5}, {0, 1.}, {0, -1.08}}) {
		Result r = motor.solve(cfg.field_amps * p.x, cfg.field_amps * p.y);
		printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
			motor.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy,
			r.recip, r.rel, r.steps, torque(motor));
	}
}
#endif

int main(int argc, char **argv) {
	if (argc < 3 || argc > 4) return 1;
	for (auto &g : designs) if (!strcmp(argv[1], g.name)) static_cast<Geometry &>(cfg) = g;
	if (!cfg.name) return 1;
	cfg.length = cfg.stack * mm;
	cfg.leak = cfg.leak_uH * 1.e-6;
	if (!strcmp(argv[2], "params")) {
		// PM flux and reference inductance for pack, flux scale for acfit.
		printf("%.9g %.9g %.9g\n", cfg.pm_mWb * 1.e-3, cfg.scale_mWb / 150000., cfg.scale_mWb * 1.e-3);
		return 0;
	}
#ifdef TMOTOR_AC
	if (argc != 3) return 1;
	if (!strcmp(argv[2], "sensitivity")) {
		sensitivity();
	} else {
		bool train = !strcmp(argv[2], "ac");
		if (!train && strcmp(argv[2], "holdout")) return 1;
		for (int i = train ? 0 : 1; i <= 6; i += 2) ac(i, train);
	}
#else
	bool check = !strcmp(argv[2], "validate");
	printf("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it%s\n", check ? ",torque" : "");
	if (check) {
		if (argc == 4) cfg.n = atoi(argv[3]);
		if (cfg.n < 1 || cfg.n > 2) return 1;
		for (int k = cfg.n == 1 ? 0 : 1; k <= 12 * cfg.n; k += cfg.n) validate(k);
	} else {
		char *end;
		long k = strtol(argv[2], &end, 10);
		if (argc != 3 || end == argv[2] || *end || k < 0 || k > 12) return 1;
		grid(static_cast<int>(k));
	}
#endif
	return ferror(stdout) != 0;
}
