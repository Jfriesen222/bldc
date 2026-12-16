// SPDX-License-Identifier: GPL-3.0-or-later
// Convert the fixed-flux FE solutions to the periodic energy spline
// evaluated by plant.c. Image order is angle, d, q (q fastest).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace std;
static void check(bool ok) {
	if (!ok) {
		fprintf(stderr, "Missing or invalid FE data\n");
		exit(2);
	}
}
constexpr int nt = 24, max_nx = 40, max_ny = 61;
static int nx, ny;
static double field[nt][max_nx][max_ny];
static float packed[nt * max_nx * max_ny];

// At an integer knot the cardinal cubic weights are (1,4,1)/6.
// Make angle periodic and continue the boundary polynomials in flux.
template <class Line> void prefilter(int n, bool periodic, Line y) {
	double a[max_ny][max_ny + 1]{};
	for (int i = 0; i < n; i++) {
		a[i][i] = 4;
		a[i][(i + n - 1) % n] = 1;
		a[i][(i + 1) % n] = 1;
		a[i][n] = 6 * y(i);
	}
	if (!periodic) {
		for (int i : {0, n - 1}) {
			int s = i ? -1 : 1;
			a[i][n - 1 - i] = 0;
			a[i][i] = 8;
			a[i][i + s] = -5;
			a[i][i + 2 * s] = 4;
			a[i][i + 3 * s] = -1;
		}
	}
	for (int k = 0; k < n; k++) {
		double t = 1 / a[k][k];
		for (int j = k; j <= n; j++) a[k][j] *= t;
		for (int i = 0; i < n; i++)
			if (i != k && a[i][k]) {
				double w = a[i][k];
				for (int j = k; j <= n; j++) a[i][j] -= w * a[k][j];
			}
	}
	for (int i = 0; i < n; i++) y(i) = a[i][n];
}

int main(int argc, char **argv) {
	if (argc != 5 && argc != 6) {
		fprintf(stderr, "usage: pack prefix psi0 Lref output.bin [q_points]\n");
		return 1;
	}
	ny = argc == 6 ? atoi(argv[5]) : 25;
	check(ny == 25 || ny == 37 || ny == 61);
	nx = ny == 61 ? 40 : 24;
	const int center = nx / 2 + 2;
	const double pm = atof(argv[2]), l = atof(argv[3]), ir = 150, scale = ir * l;
	if (!(l > 0 && pm > 0)) return 1;
	double zero = 0, maxResidual = 0, maxRecip = 0;
	for (int k = 0; k <= nt / 2; k++) {
		string path = string(argv[1]) + "-" + to_string(k) + "-grid.csv";
		FILE *f = fopen(path.c_str(), "r");
		if (!f) {
			perror(path.c_str());
			return 2;
		}
		char line[512];
		check(fgets(line, sizeof(line), f));
		for (int i = 0; i < nx; i++)
			for (int j = 0; j < ny; j++) {
				double a, d, q, pd, pq, ld, lq, xq, h, recip, err;
				int it;
				check(fgets(line, sizeof(line), f));
				int r = sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%d", &a, &d, &q, &pd, &pq,
				               &ld, &lq, &xq, &h, &recip, &err, &it);
				int t = i % 2 ? ny - 1 - j : j;
				double x = .15 * (i - center), y = .15 * (t - ny / 2);
				check(r == 12 && fabs(a - k * 2.5) < 1e-5 && fabs(pd - pm - scale * x) < 1e-11 &&
				      fabs(pq - scale * y) < 1e-11);
				check(isfinite(h) && ld > 0 && ld * lq > xq * xq && fabs(recip) < 1e-12 && err >= 0 &&
				      err < 1e-13);
				if (i == 0 && j == 0 && k == 0) zero = h;
				maxResidual = max(maxResidual, err);
				maxRecip = max(maxRecip, fabs(recip));
				field[k][i][t] = (h - zero) / (scale * ir) - .5 * (x * x + y * y);
			}
		check(!fgets(line, sizeof(line), f) && !ferror(f));
		fclose(f);
	}
	// Reflection across a pole maps (theta,d,q) to (-theta,d,-q).
	for (int k = 0; k <= nt / 2; k++)
		for (int i = 0; i < nx; i++)
			for (int j = 0; j < ny; j++) {
				double &u = field[k][i][j], &v = field[(nt - k) % nt][i][ny - 1 - j];
				if (k == 0 || k == nt / 2)
					u = v = .5 * (u + v);
				else
					v = u;
			}
	// A constant energy offset is immaterial. Center it at zero current
	// so float storage does not lose small angular or saturation terms.
	double mid = field[0][center][ny / 2];
	for (auto &plane : field)
		for (auto &row : plane)
			for (int j = 0; j < ny; j++) row[j] -= mid;
	for (auto &plane : field) {
		for (auto &row : plane) prefilter(ny, false, [&](int j) -> double & { return row[j]; });
		for (int j = 0; j < ny; j++) prefilter(nx, false, [&](int i) -> double & { return plane[i][j]; });
	}
	for (int i = 0; i < nx; i++)
		for (int j = 0; j < ny; j++) prefilter(nt, true, [&](int k) -> double & { return field[k][i][j]; });
	for (int k = 0; k < nt; k++)
		for (int i = 0; i < nx; i++)
			for (int j = 0; j < ny; j++) packed[(k * nx + i) * ny + j] = field[k][i][j];
	fprintf(stderr, "%s: %d solves, max Newton decrement^2 %.3g, reciprocity %.3g H\n", argv[1],
	        (nt / 2 + 1) * nx * ny, maxResidual, maxRecip);
	FILE *out = fopen(argv[4], "wb");
	if (!out || fwrite(packed, nt * nx * ny * sizeof(float), 1, out) != 1 || fclose(out)) {
		perror(argv[4]);
		return 2;
	}
}
