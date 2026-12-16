// SPDX-License-Identifier: GPL-3.0-or-later
// Independent three-axis FE check for the 6374, including circulating current.
#include "base.h"
static constexpr Topology topology{12, 14, 2, 504, false};
// 45 mm active length, 0.3 mm gap, dimensions of the reversible skate map.
struct Config {
	double rotor = 26.5, gap = .30, fill = .95, leak = .4e-6, length = .045;
	int n = 4;
} cfg;

// The balanced transformation accounts for the delta and maps
// current from the terminals to branches. iz / sqrt(6) circulates in
// all three branches with the same sign and zero line current.
static char phase(int side) {
	return "AabBCcaABbcC"[side / 2];
}
static double turns(int side) {
	return (phase(side) < 'a' ? 1 : -1) * ((side & 1) ? -1 : 1) * 5. / sqrt(3.);
}
static Vec winding(int side, double mechanical) {
	char coil = phase(side);
	int k = (coil == 'B' || coil == 'b') ? 0 : (coil == 'C' || coil == 'c') ? 1 : 2;
	return unit(k * 2 * Pi / 3 + mechanical) * turns(side);
}
static double zero_coil(int side) {
	return turns(side) / sqrt(2.);
}
#include "solver.h"

void Mesh::build() {
	const double R = cfg.rotor, mouth = asin(1.4 / R), pitch = Pi / 6, step = Pi / m, tip = R - 1.05,
				 shoulder = tip - .85;
	const int half = 42 * n, flank = 9 * n;
	auto steel = [](double) { return iron; };
	auto point = [&](int j, double r, double neck, double blend) {
		double v = remainder(double(j), 2. * half), u = abs(v);
		double phi = u < flank ? u * neck / flank : neck + (.5 * pitch - neck) * (u - flank) / (half - flank);
		return Vec{r, j * step + blend * (copysign(phi, v) - step * v)};
	};
	auto neck = [&](double r) { return .5 * pitch - asin(2.5 / r); };
	uniform(12, air, true);
	for (int i = 1; i <= 6 * n; i++) {
		double f = i / (6. * n);
		ring([&](int j) { return point(j, 12 + 4 * f, neck(16), f); }, steel);
	}
	auto slot = [&](double j) {
		return abs(remainder(j, 2. * half)) < flank ? Material{1 / mu0, {}, 1 + int(j / half)} : iron;
	};
	for (int i = 1; i <= 15 * n; i++) {
		double r = 16 + (shoulder - 16) * i / (15 * n);
		ring([&](int j) { return point(j, r, neck(r), 1); }, slot);
	}
	// Line from the copper shoulder to the shoe.
	for (int i = 1; i <= 4 * n; i++) {
		double f = i / (4. * n);
		ring(
			[&](int j) {
				double v = remainder(double(j), 2. * half);
				double a = abs(v) < flank
							   ? mouth * v / flank
							   : copysign(mouth + (.5 * pitch - mouth) * (abs(v) - flank) / (half - flank), v);
				auto p = point(j, shoulder, neck(shoulder), 1);
				double r = abs(v) < flank ? tip * cos(mouth) / cos(a) : tip;
				Vec xy = unit(p.y) * (shoulder * (1 - f)) + unit(j * step + a - v * step) * (r * f);
				return Vec{sqrt(xy.dot(xy)), atan2(xy.y, xy.x)};
			},
			slot);
	}
	for (int i = 1; i <= 5 * n; i++) {
		double f = i / (5. * n);
		ring(
			[&](int j) {
				double v = remainder(double(j), 2. * half);
				double a = abs(v) < flank
							   ? mouth * v / flank
							   : copysign(mouth + (.5 * pitch - mouth) * (abs(v) - flank) / (half - flank), v);
				double r = (abs(v) < flank ? tip * cos(mouth) / cos(a) : tip) * (1 - f) + R * f;
				return Vec{r, j * step + a - v * step};
			},
			[&](double j) { return abs(remainder(j, 2. * half)) < flank ? air : iron; });
	}
	// Two millimetre magnets, glue gap and a solid steel rotor bell.
	double r = R + cfg.gap;
	for (int i = 1; i <= 4 * n; i++) {
		double f = i / (4. * n);
		ring([&](int j) { return point(j, R + cfg.gap * f, mouth, 1 - f); }, [](double) { return air; });
	}
	auto pole = [&](double j) {
		int p = lround((j - shift) / (72. * n));
		if (abs(j - shift - p * 72 * n) > 31 * n)
			return air;
		Vec br = unit((p * Pi + angle) / 7) * (p % 2 ? 1.32 : -1.32);
		return Material{1 / (1.049 * mu0), br, 0};
	};
	for (int i = 1; i <= 6 * n; i++)
		ring([&](int j) { return Vec{r + 2. * i / (6 * n), j * step}; }, pole);
	uniform(r + 2.1, air);
	for (int i = 1; i <= 7 * n; i++)
		uniform(r + 2.1 + (31.5 - r - 2.1) * i / (7 * n), Material{-1, {}, 0}, i == 7 * n);
}

// Repeat groups at fixed angle to reuse the geometry and matrix factorization.
static void group(double angle, const double (*points)[3], int count, bool zero) {
	const int shift = lround(-angle * cfg.n / 2.5);
	FEM motor(shift, zero_coil);
	for (int j = 0; j < count; ++j) {
		double d = points[j][0], q = points[j][1], peak = points[j][2];
		for (double z : {0., peak, -peak}) {
			if (z == 0. && !zero)
				continue;
			auto b = motor.solve(d, q, z);
			double flux = sectors * cfg.length / 1.5 * dot(motor.a, motor.rhsZ) + cfg.leak * z;
			printf("%.5f,%g,%g,%g,%.12g,%.12g,%.12g,%.12g\n", angle, d, q, z, b.psi_d, b.psi_q, flux,
				   -motor.torque());
		}
	}
	fflush(stdout);
}

int main() {
	const double drive[][3] = {{0, 0, 38}, {0, 50, 38}, {-15, 103, 38}, {0, 106, 38}, {-62, 84, 38}};
	const double brake[][3] = {{-5, -20, 38},  {15, -77, 36}, {-15, -102, 32},
							   {-65, -81, 38}, {0, -106, 36}, {12, 99, 32}};
	puts("deg,id,iq,iz,psi_d,psi_q,psi_z,torque");
	for (int j = 0; j < 7; j++)
		group(5 * j, drive, 5, true);
	for (int j = 0; j < 10; j++)
		group(.625 * (5 + 18 * j), brake, 6, false);
}
