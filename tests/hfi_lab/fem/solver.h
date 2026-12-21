// SPDX-License-Identifier: GPL-3.0-or-later
// Include after the geometry's topology, dimensions and winding function.
#pragma once
constexpr int sectors = topology.sectors;
static_assert(topology.poles % sectors == 0 && topology.slots % sectors == 0);
constexpr double seam = (topology.poles / sectors) % 2 ? -1. : 1.;
using Vector = vector<double>;
static double dot(const Vector &x, const Vector &y) { return inner_product(x.begin(), x.end(), y.begin(), 0.); }

// H(B), its derivative and exact integral of a piecewise-linear table.
// Resample M-19 with shape-preserving Hermite interpolation. Apply
// the stacking factor to the parallel fluxes in the steel and insulation.
struct Steel {
	static constexpr int count = 12000;
	double h[count + 1], energy[count + 1];
	static constexpr double step = .0002;
	Steel(bool yoke = false) {
		double b[] = {0, .3, .8, 1.12, 1.32, 1.46, 1.54, 1.61875, 1.74, 1.87, 1.99, 2.045964, 2.08, 2.6};
		double y[] = {0,        39.78875, 79.5775, 159.155, 318.31,   795.775, 1591.55,
		              3376.667, 7957.75,  15915.5, 31831.,  55102.04, 79577.5, 79577.5 + .52 / mu0};
		if (yoke) {
			// Solid 1018 steel rotor bell. The stator still uses M-19.
			double field[] = {0, .2503, .925, 1.25, 1.39, 1.525, 1.71, 1.87, 1.955, 2.02, 2.11, 2.225, 2.43, 2.6};
			double h0[] = {0, 238.7325, 795.775, 1591.55, 2387.325, 3978.875, 7957.75, 15915.5,
				23873.25, 39788.75, 79577.5, 159155, 318310, 318310 + .17 / mu0};
			copy(field, field + 14, b);
			copy(h0, h0 + 14, y);
		}
		double slope[14], s[13];
		if (!yoke) {
			for (int i = 0; i < 14; i++) b[i] = b[i] * cfg.fill + (1 - cfg.fill) * mu0 * y[i];
		}
		for (int i = 0; i < 13; i++) s[i] = (y[i + 1] - y[i]) / (b[i + 1] - b[i]);
		slope[0] = s[0];
		slope[13] = s[12];
		for (int i = 1; i < 13; i++) slope[i] = 2 * s[i - 1] * s[i] / (s[i - 1] + s[i]);
		int k = 0;
		energy[0] = 0;
		for (int i = 0; i <= count; i++) {
			while (k < 12 && i * step > b[k + 1]) k++;
			double d = b[k + 1] - b[k], t = (i * step - b[k]) / d, u = 1 - t;
			h[i] = u * u * (1 + 2 * t) * y[k] + t * t * (1 + 2 * u) * y[k + 1] +
			       t * u * d * (slope[k] * u - slope[k + 1] * t);
			if (i) energy[i] = energy[i - 1] + .5 * step * (h[i - 1] + h[i]);
		}
	}
	double law(double b2, double &nu, double &dn) const {
		double b = sqrt(b2);
		int i = min((int)(b / step), count);
		double db = b - i * step, k = i == count ? 1 / mu0 : (h[i + 1] - h[i]) / step;
		double H = h[i] + db * k;
		nu = i ? H / b : k;
		dn = i ? (k - nu) / b2 : 0;
		return energy[i] + db * (h[i] + .5 * k * db);
	}
};
const Steel steel, yoke(true);

// Symmetric lower triangle in compressed column storage. Every element
// reuses its index list and the symbolic ordering across Newton iterations.
struct Matrix {
	int n;
	vector<long> c;
	vector<int> r;
	Vector v;
	SparseOpaqueFactorization_Double fact{};
	bool fresh = true;
	Matrix(int n) : n(n), c(n + 1) {}
	void init(vector<vector<int>> &cols) {
		for (int j = 0; j < n; j++) {
			auto &x = cols[j];
			sort(x.begin(), x.end());
			x.erase(unique(x.begin(), x.end()), x.end());
			r.insert(r.end(), x.begin(), x.end());
			c[j + 1] = r.size();
		}
		v.resize(r.size() + 1);
	}
	int index(int a, int b) {
		if (a == n || b == n) return (int)r.size();
		if (a < b) swap(a, b);
		for (int i = c[b]; i < c[b + 1]; i++)
			if (r[i] == a) return i;
		abort();
	}
	void factor() {
		SparseAttributes_t att{};
		att.triangle = SparseLowerTriangle;
		att.kind = SparseSymmetric;
		SparseMatrix_Double K = {{n, n, c.data(), r.data(), att, 1}, v.data()};
		if (fresh)
			fact = SparseFactor(SparseFactorizationCholesky, K);
		else
			SparseRefactor(K, &fact);
		fresh = false;
		if (fact.status != SparseStatusOK) {
			fprintf(stderr, "factor %d\n", fact.status);
			exit(1);
		}
	}
	void solve(Vector &b) {
		DenseVector_Double B = {n, b.data()};
		SparseSolve(fact, B);
		b[n] = 0;
	}
	~Matrix() {
		if (!fresh) SparseCleanup(fact);
	}
};

struct Material {
	double nu;
	Vec rem;
	int source;
};
static constexpr Material iron = {0, {}, 0}, air = {1 / mu0, {}, 0};
struct Element {
	int nd[3], ij[6];
	Vec center;
	bool gap;
	double sign[3];
	Vec g[3]; // curl of the piecewise linear basis functions
	double area, nu;
	Vec rem;
	int source;
};
struct Node {
	Vec xy;
	int id;
	double sign;
};
struct Mesh {
	int n, m, shift;
	double angle;
	vector<Element> elems;
	vector<Node> prev;
	int nodes = 0;
	double area[2 * topology.slots / sectors + 1]{};
	Mesh(int sh) : n(cfg.n), m(topology.nodesPerRing * n), shift(sh),
			angle(sh * (topology.poles / sectors) * Pi / m) {
		build();
	}
	void triangle(Node a, Node b, Node c, Material material) {
		Element e{};
		double t = (b.xy - a.xy).cross(c.xy - a.xy);
		if (t <= 0.) {
			fprintf(stderr, "inverted triangle %d t=%.5g x=%.5g y=%.5g\n", (int)elems.size(), t, a.xy.x,
			        a.xy.y);
			exit(2);
		}
		e.area = .5 * t;
		e.center = (a.xy + b.xy + c.xy) * (1. / 3);
		double r = sqrt(e.center.dot(e.center)) / mm;
		e.gap = r > cfg.rotor && r < cfg.rotor + cfg.gap;
		Node p[] = {a, b, c, a, b};
		for (int i = 0; i < 3; i++) {
			Vec edge = p[i + 2].xy - p[i + 1].xy;
			e.nd[i] = p[i].id;
			e.g[i] = edge * (p[i].sign / t);
			e.sign[i] = p[i].sign;
		}
		e.nu = material.nu;
		e.rem = material.rem;
		e.source = material.source;
		assert(e.source >= 0 && e.source <= 2 * topology.slots / sectors);
		area[e.source] += e.area;
		elems.push_back(e);
	}
	template <class Coord, class Mat> void ring(Coord position, Mat mat, bool boundary = false) {
		vector<Node> next(m + 1);
		int base = nodes;
		for (int j = 0; j <= m; j++) {
			auto [r, t] = position(j);
			next[j] = {unit(t) * (mm * r), boundary ? -1 : base + j % m, j == m ? seam : 1.};
		}
		if (!boundary) nodes += m;
		if (!prev.empty())
			for (int j = 0; j < m; j++) {
				auto a = prev[j], b = next[j], c = next[j + 1], d = prev[j + 1];
				Material h = mat(j + .5);
				// Mirrored diagonals in each sector avoid a handed mesh.
				double delta = (b.xy - d.xy).dot(b.xy - d.xy) - (a.xy - c.xy).dot(a.xy - c.xy);
				if (topology.mirrorTies && abs(delta) < 1e-15) {
					double r = sqrt(a.xy.dot(a.xy)) / mm;
					if (r >= cfg.rotor - 1e-8 && r < cfg.rotor + cfg.gap - 1e-8) {
						delta = base / m % 2 ? 1 : -1;
					} else {
						bool rotor = (r < cfg.rotor - 1e-8) == topology.innerRotor;
						int count = rotor ? topology.poles : topology.slots;
						double x = j + .5 - (rotor ? shift + topology.rotorOffset * n : 0);
						delta = remainder(x, double(m * sectors) / count);
					}
				}
				if (delta < 0) {
					triangle(a, b, d, h);
					triangle(b, c, d, h);
				} else {
					triangle(a, b, c, h);
					triangle(a, c, d, h);
				}
			}
		prev = std::move(next);
	}
	void uniform(double r, Material mat, bool boundary = false) {
		ring([&](int j) { return Vec{r, j * (2 * Pi / sectors) / m}; }, [&](double) { return mat; }, boundary);
	}
	void build();
};

struct Result {
	double d, q, psi_d, psi_q, ld, lq, ldq, energy, recip, rel;
	int steps;
};
struct FEM {
	Mesh mesh;
	int n;
	Matrix K;
	Vector rhsZ, rhsD, rhsQ, source, a, res;
	FEM(int k, double (*common)(int) = nullptr) : mesh(k), n(mesh.nodes), K(n), rhsD(n + 1),
			rhsQ(n + 1), source(n + 1), a(n + 1), res(n + 1) {
		if (common) rhsZ.resize(n + 1);
		vector<vector<int>> cols(n);
		auto &els = mesh.elems;
		for (auto &e : els) {
			for (int &u : e.nd)
				if (u < 0) u = n;
			for (int u : e.nd)
				for (int v : e.nd)
					if (u <= v && v < n) cols[u].push_back(v);
			if (e.source) {
				double weight = e.area / (3 * mesh.area[e.source]);
				Vec w = winding(e.source - 1, mesh.angle) * weight;
				for (int i = 0; i < 3; i++) {
					if (common) rhsZ[e.nd[i]] += common(e.source - 1) * weight * e.sign[i];
					rhsD[e.nd[i]] += w.x * e.sign[i];
					rhsQ[e.nd[i]] += w.y * e.sign[i];
				}
			}
		}
		K.init(cols);
		for (auto &e : els) {
			int k = 0;
			for (int i = 0; i < 3; i++)
				for (int j = 0; j <= i; j++) e.ij[k++] = K.index(e.nd[i], e.nd[j]);
		}
		if (common) rhsZ[n] = 0;
		rhsD[n] = rhsQ[n] = 0;
	}
	double assemble(const Vector &x, bool jac) {
		double cost = -dot(source, x);
		if (jac) {
			res = source;
			fill(K.v.begin(), K.v.end(), 0.);
		}
		for (auto &e : mesh.elems) {
			Vec b = e.g[0] * x[e.nd[0]] + e.g[1] * x[e.nd[1]] + e.g[2] * x[e.nd[2]] - e.rem;
			double nu = e.nu, dn = 0, b2 = b.dot(b);
			cost += e.area * (nu > 0 ? .5 * nu * b2 : (nu < 0 ? yoke : steel).law(b2, nu, dn));
			if (jac) {
				double gb[3];
				int k = 0;
				for (int i = 0; i < 3; i++) {
					gb[i] = e.g[i].dot(b);
					res[e.nd[i]] -= e.area * nu * gb[i];
					for (int j = 0; j <= i; j++) {
						K.v[e.ij[k++]] += e.area * (nu * e.g[i].dot(e.g[j]) + dn * gb[i] * gb[j]);
					}
				}
			}
		}
		res[n] = 0;
		return cost;
	}
	// Integrate Maxwell stress through the air gap, separately
	// from the current and coenergy derivatives in the plant.
	double torque() const {
		double stress = 0;
		for (auto &e : mesh.elems)
			if (e.gap) {
				Vec b = e.g[0] * a[e.nd[0]] + e.g[1] * a[e.nd[1]] + e.g[2] * a[e.nd[2]];
				stress += e.area * e.center.dot(b) * e.center.cross(b) / sqrt(e.center.dot(e.center));
			}
		return (topology.innerRotor ? sectors : -sectors) * cfg.length * stress / (cfg.gap * mm * mu0);
	}
	Result solve(double d, double q, double iz = 0.) {
		for (int i = 0; i < n; i++) source[i] = d * rhsD[i] + q * rhsQ[i];
		if (iz != 0.) {
			assert(!rhsZ.empty());
			for (int i = 0; i < n; i++) source[i] += iz * rhsZ[i];
		}
		Vector p(n + 1), y(n + 1);
		double cost = 0, work = 0;
		int it = 0;
		for (;; it++) {
			cost = assemble(a, true);
			K.factor();
			p = res;
			K.solve(p);
			work = dot(res, p);
			if (work < 1e-15) break;
			if (it >= 65) {
				fprintf(stderr, "no convergence %g %g %g %g\n", mesh.angle, d, q, work);
				exit(3);
			}
			double f = 1.;
			for (;; f *= .5) {
				for (int i = 0; i < n; i++) y[i] = a[i] + f * p[i];
				if (work < 1e-8 || assemble(y, false) <= cost - .03 * f * work + 1e-11) break;
				if (f < 1e-7) {
					fprintf(stderr, "line search failed\n");
					exit(4);
				}
			}
			a.swap(y);
		}
		Vector u = rhsD, v = rhsQ;
		K.solve(u);
		K.solve(v);
		// The solve covers one sector. Convert the total
		// energy and its derivatives to amplitude-invariant d/q.
		double x = sectors * cfg.length / 1.5;
		double pd = x * dot(a, rhsD) + d * cfg.leak, pq = x * dot(a, rhsQ) + q * cfg.leak;
		double ld = x * dot(u, rhsD) + cfg.leak, lq = x * dot(v, rhsQ) + cfg.leak, ldq = x * dot(u, rhsQ);
		double H = x * cost - .5 * cfg.leak * (d * d + q * q) + d * pd + q * pq;
		return {d, q, pd, pq, ld, lq, ldq, H, ldq - x * dot(v, rhsD), work, it};
	}
	// Fix both flux linkages. Eliminating the two unknown currents
	// gives a positive rank-two update to the field Hessian. Use the
	// existing sparse factor twice more rather than making it dense.
	Result link(double pd, double pq) {
		const double scale = sectors * cfg.length / 1.5;
		double work = 0, h = 0;
		Vector p(n + 1), y(n + 1);
		for (int it = 0;; it++) {
			double d = (pd - scale * dot(a, rhsD)) / cfg.leak;
			double q = (pq - scale * dot(a, rhsQ)) / cfg.leak;
			for (int i = 0; i < n; i++) source[i] = d * rhsD[i] + q * rhsQ[i];
			h = scale * assemble(a, true) + pd * d + pq * q - .5 * cfg.leak * (d * d + q * q);
			K.factor();
			Vector u = rhsD, v = rhsQ;
			p = res;
			K.solve(p);
			K.solve(u);
			K.solve(v);
			double dd = scale * dot(u, rhsD) + cfg.leak, qq = scale * dot(v, rhsQ) + cfg.leak,
			       dq = scale * dot(v, rhsD);
			double x = scale * dot(p, rhsD), z = scale * dot(p, rhsQ);
			double det = dd * qq - dq * dq;
			assert(det > 0);
			double nd = (dq * z - qq * x) / det, nq = (dq * x - dd * z) / det;
			for (int i = 0; i < n; i++) p[i] += nd * u[i] + nq * v[i];
			work = dot(res, p);
			if (work < 1e-14) return {d, q, pd, pq, dd, qq, dq, h, dq - scale * dot(u, rhsQ), work, it};
			if (it > 60) {
				fprintf(stderr, "flux solve failed %g %g %g %g\n", mesh.angle, pd, pq, work);
				exit(2);
			}
			for (double f = 1;; f *= .5) {
				for (int i = 0; i < n; i++) y[i] = a[i] + f * p[i];
				// Complete the square around i(a) during the line search.
				double b = scale * assemble(y, false) + pd * d + pq * q - .5 * cfg.leak * (d * d + q * q) +
				           .5 * f * f * cfg.leak * (nd * nd + nq * nq);
				if (work < 1e-8 || b <= h - .02 * f * scale * work + 1e-12) break;
				if (f < 1.e-8) {
					fprintf(stderr, "flux line search failed\n");
					exit(4);
				}
			}
			a.swap(y);
		}
	}
};
[[maybe_unused]] static void report(double angle, Result r) {
	printf("%.9f,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g,%.12g,%.16g,%.5g,%.5g,%d\n", angle * 180 / Pi, r.d, r.q,
	       r.psi_d, r.psi_q, r.ld, r.lq, r.ldq, r.energy, r.recip, r.rel, r.steps);
	fflush(stdout);
}
