// SPDX-License-Identifier: GPL-3.0-or-later
// Small, full-rank normal equations used by the two offline fits.
#ifndef HFI_FIT_H_
#define HFI_FIT_H_
#include <stdlib.h>

enum { FIT_TERMS = 15, FIT_OUTPUTS = 8 };
typedef struct {
	double x[FIT_TERMS][FIT_TERMS], y[FIT_TERMS][FIT_OUTPUTS];
} equations_t;

static void solve(equations_t *p, int n, int cols) {
	if (n > FIT_TERMS || cols > FIT_OUTPUTS) {
		exit(2);
	}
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

#endif
