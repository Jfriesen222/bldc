// SPDX-License-Identifier: GPL-3.0-or-later
// 2-D magnetostatics for a 12-slot 10-pole spoke / V IPM.
#include "../fem/base.h"

static constexpr Topology topology{12, 10, 2, 180, true, 0, false};
// All transverse dimensions are in mm. Same electrical winding
// and iron law across the three hypotheses. No dimensions were
// fitted to HFI outcomes. See ../QS138.md for provenance.
struct Config {
	double rem, gap, bridge, thick, angle, depth, pm, scale;
	double length = 90 * mm, rotor = 33.5;
	double tip = 1.0, flank = 1.15, heel = 48.5, outer = 57.5;
	double mouth = 1.55, tooth = 12.5, web = .75;
	double turns = 4, leak = 1.2e-6, fill = .95;
	int n = 2;
} cfg;

// Double-layer tooth winding with two parallel paths.
static Vec winding(int side, double angle) {
	double theta = (side / 2 + .5) * Pi / 6;
	double alpha = round(theta * 5 / (Pi / 3)) * Pi / 3;
	return unit(alpha - angle) * ((side & 1 ? 1 : -1) * cfg.turns * .5);
}

#include "../fem/solver.h"
void Mesh::build() {
	assert(n > 0);
	double R = cfg.rotor, T = R - cfg.bridge, I = T - cfg.depth;
	const int web = 1 * n, block = 7 * n;
	// Each half-plane contains five poles. Both bars visible at
	// each q axis point their outer ends towards the same bridge.
	auto rotor = [&](double radius, double blend, int j) {
		double a = j * Pi / m;
		double v = remainder((j - shift) * Pi / m - Pi / 10, Pi / 5);
		double u = abs(v) * m / Pi;
		double r = clamp(radius, I, T);
		double ap = cfg.angle;
		double off = (.5 * cfg.web * cos(ap) + T * sin(ap)) / r;
		double lo = asin(off) - ap, hi = asin(off + cfg.thick / r) - ap;
		assert(lo > 0 && hi < Pi / 10);
		double t = u <= web     ? lo * u / web
		           : u <= block ? lo + (hi - lo) * (u - web) / (block - web)
		                        : hi + (Pi / 10 - hi) * (u - block) / (18 * n - block);
		return Vec{radius, a + blend * (copysign(t, v) - v)};
	};
	auto pole = [&](double j) {
		double t = (j - shift) * Pi / m;
		int k = floor(t * 5 / Pi);
		double q = (k + .5) * Pi / 5, v = t - q;
		double u = abs(v) * m / Pi;
		if (u < web || u > block) return iron;
		double sign = (k % 2 ? -1 : 1) * (v < 0 ? 1 : -1);
		Vec br = unit(q + shift * Pi / m + copysign(Pi / 2 - cfg.angle, v)) * (sign * cfg.rem);
		return Material{1 / (1.055 * mu0), br, 0};
	};
	auto steel = [](double) { return iron; };
	uniform(.4, iron, true);
	for (int i = 1; i <= 9 * n; i++) {
		double f = double(i) / (9 * n);
		ring([&](int j) { return rotor(.4 + f * (I - .4), f, j); }, steel);
	}
	for (int i = 1; i <= 12 * n; i++) {
		double f = double(i) / (12 * n);
		ring([&](int j) { return rotor(I + f * (T - I), 1, j); }, pole);
	}
	for (int i = 1; i <= 2 * n; i++) {
		double f = double(i) / (2 * n);
		ring([&](int j) { return rotor(T + f * cfg.bridge, 1 - f, j); }, steel);
	}
	double bore = R + cfg.gap;
	for (int i = 1; i <= 2 * n; i++) uniform(R + cfg.gap * i / (2 * n), air);
	// Stator. Opening, flared tooth tip, parallel-sided teeth,
	// winding split at the centreline, and a continuous yoke.
	const int mouth = n, slot = 8 * n;
	auto local = [&](double j) { return abs(remainder(j, 30. * n)); };
	auto slice = [&](double u, double r) {
		double w = asin(.5 * cfg.mouth / bore);
		double t = Pi / 12 - asin(.5 * cfg.tooth / r);
		if (u <= mouth) return w * u / mouth;
		if (u < slot) return w + (t - w) * (u - mouth) / (slot - mouth);
		return t + (Pi / 12 - t) * (u - slot) / (15 * n - slot);
	};
	auto lip = [&](double u) {
		return bore + cfg.tip + cfg.flank * clamp((u - mouth) / (slot - mouth), 0., 1.);
	};
	auto toAngle = [&](int j, double u, double r, double f) {
		double z = remainder(j, 30. * n);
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
		    [&](double j) { return local(j) < slot ? Material{1 / mu0, {}, 1 + int(j / (15 * n))} : iron; });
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

int main(int argc, char **argv) {
	if (argc != 3 && argc != 4) {
		fprintf(stderr, "usage: ipm qs90[_light|_bias] <index 0..12 | validate [mesh 1..3]>\n");
		return 1;
	}
	if (!strcmp(argv[1], "qs90"))
		cfg = {1.24, .6, .8, 2.9, 10.7 * Pi / 180, 12, .01145, .0042};
	else if (!strcmp(argv[1], "qs90_light"))
		cfg = {1.18, .7, 1., 2.7, 10. * Pi / 180, 12, .00902, .00465};
	else if (!strcmp(argv[1], "qs90_bias"))
		cfg = {1.28, .5, .65, 3., 10.5 * Pi / 180, 12.5, .01350, .0036};
	else
		return 1;
	bool validate = !strcmp(argv[2], "validate");
	if (argc == 4) cfg.n = atoi(argv[3]);
	int start = validate ? 0 : atoi(argv[2]), count = validate ? 6 * cfg.n + 1 : 1;
	if (cfg.n < 1 || cfg.n > 3 || start < 0 || start > 12 || (!validate && argc != 3)) return 1;
	printf("angle,id,iq,pd,pq,ld,lq,ldq,H,recip,residual,it%s\n", validate ? ",torque" : "");
	for (int i = start; i < start + count; i++) {
		FEM f(i);
		if (i == start)
			fprintf(stderr, "nodes %d, elements %zu, slot %.3f mm2\n", f.n, f.mesh.elems.size(),
			        2e6 * f.mesh.area[1]);
		if (validate) {
			for (Vec p : vector<Vec>{{0, 0},
			                         {0, 5},
			                         {0, -5},
			                         {-18.5, 1.5},
			                         {21.4, -15},
			                         {7, 75},
			                         {-25, 110},
			                         {0, 150},
			                         {0, 210}, {0, 300}, {0, 400}, {0, 450}, {0, 500}, {-160, 400},
			                         {125, 365}, {-100, -450}, {-320, 100}, {280, 0}, {30, -375},
			                         {0, -147},
			                         {-70, -70},
			                         {50, 45}}) {
				auto r = f.solve(p.x, p.y);
				double te = f.torque();
				printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d,%.12g\n",
				       f.mesh.angle * 180 / Pi, r.d, r.q, r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy,
				       r.recip, r.rel, r.steps, te);
			}
		} else {
			double pm = cfg.pm, scale = cfg.scale;
			f.solve(0, 0);
			for (int ix = 0; ix < 40; ix++)
				for (int j = 0; j < 61; j++) {
					int iy = (ix % 2) ? 60 - j : j;
					report(f.mesh.angle, f.link(pm + scale * .15 * (ix - 22), scale * .15 * (iy - 30)));
				}
		}
	}
	return ferror(stdout) != 0;
}
