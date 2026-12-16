// SPDX-License-Identifier: GPL-3.0-or-later
// Locked-rotor incremental impedance around a converged nonlinear FEM
// solution. Isolated magnet blocks and an optional solid rotor yoke.
// The periodic magnetic sector must also be periodic for the conductors.
#include <complex>
using Cx = complex<double>;
using CV = vector<Cx>;

struct Eddy {
	FEM &f;
	int poles;
	double sheet, sigmaPM, sigmaRim, sigmaSheet;
	double strandRadius = 0., slotFill = 0.;
	Matrix P;
	CV K;
	vector<int> body;
	Eddy(FEM &f, int pairs, double sheet, double sigmaPM = .67e6,
	     double sigmaRim = 5.8e6, double sigmaSheet = 3.e6, bool solidRim = true)
	    : f(f), poles(2 * pairs / sectors), sheet(sheet), sigmaPM(sigmaPM),
	      sigmaRim(sigmaRim), sigmaSheet(sigmaSheet), P(f.n + poles + solidRim) {
		assert(seam == 1 && poles * sectors == 2 * pairs);
		// One additional constant potential gradient per isolated body
		// enforces zero net axial eddy current, including across the seam.
		vector<vector<int>> cols(P.n);
		for (auto &e : f.mesh.elems) {
			int k = -1;
			if (e.rem.dot(e.rem) > 0) {
				double t = atan2(e.center.y, e.center.x);
				int p = round((t * pairs - f.mesh.angle) / Pi);
				k = (p % poles + poles) % poles;
			} else if (solidRim && !e.nu && (e.center.dot(e.center) < pow(cfg.rotor * mm, 2.)) == topology.innerRotor) {
				k = poles;
			}
			body.push_back(k);
			for (int u : e.nd) {
				if (u == f.n) continue;
				for (int v : e.nd)
					if (u <= v && v < f.n) cols[u].push_back(v);
				if (k >= 0) cols[u].push_back(f.n + k);
			}
		}
		for (int k = f.n; k < P.n; k++) cols[k].push_back(k);
		P.init(cols);
		K.resize(P.v.size());
	}
	Cx laminated(double nu, double w) const {
		// Homogeneous steel sheet in parallel with the insulation.
		double air = (1. - cfg.fill) * mu0;
		double mu = (1. / nu - air) / cfg.fill;
		Cx z = Cx(1., 1.) * (.5 * sheet * sqrt(.5 * w * mu * sigmaSheet));
		return 1. / (air + cfg.fill * mu * tanh(z) / z);
	}
	// Optional transverse proximity loss of round copper strands.
	// Meeker (2012), equations 8, 9, 14 and 19. SI radius.
	Cx windingNu(double w) const {
		if (!(strandRadius > 0 && slotFill > 0 && w > 0)) return 1. / mu0;
		double x = slotFill;
		double c1 = ((-.0714373 * x + .0684158) * x + .687385) * x + .775607;
		double c2 = 1.5 * x / c1;
		Cx z = sqrt(Cx(0., c1 * .5 * w * mu0 * 58.e6 * strandRadius * strandRadius));
		return 1. / (mu0 * (1. - c2 + c2 * tanh(z) / z));
	}
	void assemble(double hz) {
		fill(K.begin(), K.end(), 0.);
		double w = 2 * Pi * hz;
		Cx slot = windingNu(w);
		for (size_t h = 0; h < body.size(); h++) {
			auto &e = f.mesh.elems[h];
			int k = body[h];
			Vec b{};
			Cx nu = e.source && strandRadius > 0 ? slot : Cx(e.nu), dn = 0;
			if (!e.nu) {
				for (int i = 0; i < 3; i++) b = b + e.g[i] * f.a[e.nd[i]];
				double b2 = b.dot(b), v, d;
				steel.law(b2, v, d);
				nu = k < 0 ? laminated(v, w) : Cx(v);
				if (b2 > 1e-18) dn = k < 0 ? (laminated(v + b2 * d, w) - nu) / b2 : Cx(d);
			}
			Cx m(0., k < 0 ? 0. : w * e.area * (k == poles ? sigmaRim : sigmaPM));
			if (k >= 0) K[P.index(f.n + k, f.n + k)] += m;
			for (int i = 0; i < 3; i++) {
				int a = e.nd[i];
				if (a == f.n) continue;
				if (k >= 0) K[P.index(a, f.n + k)] -= m / 3.;
				for (int j = 0; j <= i; j++) {
					if (e.nd[j] == f.n) continue;
					K[P.index(a, e.nd[j])] += e.area * (nu * e.g[i].dot(e.g[j]) +
					    dn * b.dot(e.g[i]) * b.dot(e.g[j])) + m / (i == j ? 6. : 12.);
				}
			}
		}
		for (size_t j = 0; j < K.size(); j++) P.v[j] = K[j].real() + K[j].imag();
		P.factor();
	}
	// Complex symmetric CG with real SPD preconditioner Re(K)+Im(K).
	// Use the transpose bilinear form, not the Hermitian inner product.
	static Cx inner(const CV &x, const CV &y) {
		return inner_product(x.begin(), x.end(), y.begin(), Cx{});
	}
	CV solve(const Vector &rhs) {
		int n = P.n;
		CV x(n), r(n), z(n), p(n), q(n);
		copy_n(rhs.begin(), f.n, r.begin());
		Vector a(n + 1), b(n + 1);
		Cx prev{};
		for (int it = 0; it < 80; it++) {
			for (int i = 0; i < n; i++) {
				a[i] = r[i].real();
				b[i] = r[i].imag();
			}
			P.solve(a);
			P.solve(b);
			for (int i = 0; i < n; i++) z[i] = Cx(a[i], b[i]);
			Cx rho = inner(z, r), beta = it ? rho / prev : Cx{};
			for (int i = 0; i < n; i++) p[i] = z[i] + beta * p[i];
			fill(q.begin(), q.end(), Cx{});
			for (int i = 0; i < n; i++) {
				for (int j = P.c[i]; j < P.c[i+1]; j++) {
					int row = P.r[j];
					q[row] += K[j] * p[i];
					if (row != i) q[i] += K[j] * p[row];
				}
			}
			Cx alpha = rho / inner(p, q);
			double residual = 0;
			for (int i = 0; i < n; i++) {
				x[i] += alpha * p[i];
				r[i] -= alpha * q[i];
				residual += norm(r[i]);
			}
			if (residual < 1e-16) return x;
			prev = rho;
		}
		fprintf(stderr, "AC solve failed at angle %.6g\n", f.mesh.angle);
		exit(2);
	}
	void report(Result r, double hz) {
		Cx d = r.ld, q = r.lq, dq = r.ldq;
		if (hz > 0) {
			assemble(hz);
			CV u = solve(f.rhsD), v = solve(f.rhsQ);
			auto linkage = [&](const CV &x, const Vector &src) {
				double scale = sectors * cfg.length / 1.5;
				return scale * inner_product(x.begin(), x.begin() + f.n, src.begin(), Cx{});
			};
			d = linkage(u, f.rhsD) + cfg.leak;
			q = linkage(v, f.rhsQ) + cfg.leak;
			dq = linkage(u, f.rhsQ);
			assert(abs(dq - linkage(v, f.rhsD)) < 1e-12);
			assert(d.imag() <= 0 && q.imag() <= 0 && d.imag() * q.imag() >= pow(dq.imag(), 2.));
		}
		printf("%.9g,%.9g,%.9g,%.9g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
		       f.mesh.angle * 180 / Pi, r.d, r.q, hz, d.real(), dq.real(), q.real(),
		       d.imag(), dq.imag(), q.imag(), r.psi_d, r.psi_q);
	}
};
