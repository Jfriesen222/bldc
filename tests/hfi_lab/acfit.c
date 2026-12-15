// Host-only fit of symmetric, passive residues for the two-axis field models.
// Input columns: degrees,id,iq,Hz,Ldd,Ldq,Lqq,Im_dd,Im_dq,Im_qq,pd,pq.
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { POLES = 8, N = 15 };
static const double rates[] = {120., 450., 1600., 5100., 17200., 61000., 205000., 1300000.};
typedef struct {
	double x[N][N], y[N][POLES];
} equations_t;

static void solve(equations_t *p, int n, int cols) {
	for (int i = 0; i < n; i++) {
		double pivot = p->x[i][i];
		if (!(pivot > 1e-13)) {
			exit(2);
		}
		for (int j = i; j < n; j++) {
			p->x[i][j] /= pivot;
		}
		for (int j = 0; j < cols; j++) {
			p->y[i][j] /= pivot;
		}
		for (int k = 0; k < n; k++) {
			if (k == i) {
				continue;
			}
			double a = p->x[k][i];
			for (int j = i; j < n; j++) {
				p->x[k][j] -= a * p->x[i][j];
			}
			for (int j = 0; j < cols; j++) {
				p->y[k][j] -= a * p->y[i][j];
			}
		}
	}
}

// Spectral projection on the PSD cone, then optionally take the
// positive square root. The 2x2 eigenvectors need no trigonometry.
static void project(double v[3], int root) {
	double m = .5 * (v[0] + v[2]), x = .5 * (v[0] - v[2]), r = hypot(x, v[1]);
	double hi = fmax(m + r, 0), lo = fmax(m - r, 0);
	if (root) {
		hi = sqrt(hi);
		lo = sqrt(lo);
	}
	double k = r > 0 ? .5 * (hi - lo) / r : 0;
	v[0] = .5 * (hi + lo) + k * x;
	v[1] *= k;
	v[2] = .5 * (hi + lo) - k * x;
}

static void fit(const equations_t *p, equations_t *reg, double a, double x, double y) {
	equations_t h = *p;
	solve(&h, POLES, 3);
	for (int i = 0; i < POLES; i++) {
		project(h.y[i], 0);
	}
	for (int step = 0; step < 1024; step++) {
		double diff = 0, norm = 0;
		for (int i = 0; i < POLES; i++) {
			double v[3];
			for (int k = 0; k < 3; k++) {
				v[k] = p->y[i][k];
				for (int j = 0; j < POLES; j++) {
					if (i != j) {
						v[k] -= p->x[i][j] * h.y[j][k];
					}
				}
				v[k] /= p->x[i][i];
			}
			project(v, 0);
			for (int k = 0; k < 3; k++) {
				double d = v[k] - h.y[i][k];
				diff += (k == 1 ? 2 : 1) * d * d;
				norm += (k == 1 ? 2 : 1) * v[k] * v[k];
				h.y[i][k] = v[k];
			}
		}
		if (diff < 1e-16 * norm) {
			break;
		}
	}
	for (int i = 0; i < POLES; i++) {
		project(h.y[i], 1);
	}
	x /= sqrt(1 + .65 * x * x);
	y /= sqrt(1 + .30 * y * y);
	double c = cos(a), s = sin(a), u = cos(2 * a), v = sin(2 * a);
	double even[] = {1, x, x * x, y * y, x * y * y, y * y * y * y, c, c * x, c * y * y, s * y, s * y * x, u,
			u * x, u * y * y, v * y};
	double odd[] = {
			y, x * y, y * y * y, s, s * x, s * y * y, c * y, c * y * x, v, v * x, v * y * y, u * y, u * y * x};
	for (int k = 0; k < 3; k++) {
		double *b = k == 1 ? odd : even;
		int n = k == 1 ? 13 : 15;
		for (int i = 0; i < n; i++) {
			for (int j = 0; j < n; j++) {
				reg[k].x[i][j] += b[i] * b[j];
			}
			for (int j = 0; j < POLES; j++) {
				reg[k].y[i][j] += b[i] * h.y[j][k];
			}
		}
	}
}

int main(int argc, char **argv) {
	if (argc != 3) {
		return 2;
	}
	double center = atof(argv[1]), scale = atof(argv[2]);
	if (!(center > 0 && scale > 0)) {
		return 2;
	}
	equations_t p = {0}, reg[3] = {0};
	double complex dc[3] = {0};
	double a = 0, x = 0, y = 0;
	char line[1024];
	int count = 0;
	while (fgets(line, sizeof(line), stdin)) {
		if (line[0] == '#') {
			continue;
		}
		double v[12];
		char *s = line;
		for (int i = 0; i < 12; i++) {
			char *end;
			v[i] = strtod(s, &end);
			if (end == s || !isfinite(v[i]) || (i < 11 && *end != ',')) {
				return 2;
			}
			s = end + 1;
		}
		double f = v[3];
		double complex d = v[4] + I * v[7], b = v[5] + I * v[8], q = v[6] + I * v[9], det = d * q - b * b;
		double complex g[] = {q / det, -b / det, d / det};
		if (f == 0) {
			if (count) {
				fit(&p, reg, a, x, y);
			}
			p = (equations_t){0};
			a = v[0] * M_PI / 30;
			x = (v[10] - center) / scale;
			y = v[11] / scale;
			count++;
			memcpy(dc, g, sizeof(dc));
		} else {
			if (!count) {
				return 2;
			}
			double complex h[POLES];
			double w = pow(1 + f / 60000., -1.30);
			for (int i = 0; i < POLES; i++) {
				h[i] = I * f / (rates[i] + I * f);
			}
			for (int i = 0; i < POLES; i++) {
				for (int j = 0; j < POLES; j++) {
					p.x[i][j] += w * creal(conj(h[i]) * h[j]);
				}
				for (int j = 0; j < 3; j++) {
					p.y[i][j] += w * creal(conj(h[i]) * (g[j] - dc[j]));
				}
			}
		}
	}
	if (!count || !feof(stdin)) {
		return 2;
	}
	fit(&p, reg, a, x, y);
	int order[] = {0, 2, 1};
	for (int k = 0; k < 3; k++) {
		for (int j = 0; j < N; j++) {
			reg[k].x[j][j] += .0009;
		}
		solve(&reg[k], k == 1 ? 13 : 15, POLES);
	}
	for (int i = 0; i < POLES; i++) {
		printf("%.12g", 1 / (2 * M_PI * rates[i]));
		for (int k = 0; k < 3; k++) {
			for (int j = 0; j < (k == 2 ? 13 : 15); j++) {
				printf(" %.12g", reg[order[k]].y[j][i]);
			}
		}
		puts("");
	}
	fprintf(stderr, "%d bias points\n", count);
	return 0;
}
