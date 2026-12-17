// Offline cubic B-spline reduction. W = step * sum c_ij B_i(Id/step) B_j(Iq/step).
// c is in Wb. The q-even extension is exact, including in the normal equations.
function basis(t) {
	const u = 1 - t;
	return [
		[u*u*u/6, (4 - 6*t*t + 3*t*t*t)/6, (4 - 6*u*u + 3*u*u*u)/6, t*t*t/6],
		[-u*u/2, t*(1.5*t - 2), u*(2 - 1.5*u), t*t/2],
		[u, 3*t - 2, 1 - 3*t, t]
	];
}

// Express each Hessian component on a cell in a common bicubic Bernstein
// basis. Derivatives in Bernstein form follow from the endpoint values and
// endpoint slopes for each polynomial, including degree-elevated pieces.
function controls() {
	const a = basis(0), b = basis(1);
	a.push([-1, 3, -3, 1]);
	b.push(a[3]);
	return [a, a.slice(0, 3).map((v, j) => v.map((x, i) => x + a[j+1][i]/3)),
		b.slice(0, 3).map((v, j) => v.map((x, i) => x - b[j+1][i]/3)), b];
}
const bernstein = controls();

export class Surface {
	constructor(model) {
		this.m = model.cells;
		this.step = model.limit / this.m;
		this.width = this.m + 2;
		this.size = (2*this.m + 3) * this.width;
		this.band = 3*this.width + 3;
		this.g = Array.from({length: this.size}, () => new Float64Array(this.band + 1));
		this.b = new Float64Array(this.size);
		this.row([this.index(0, 0)], [1], 0, 1); // fix arbitrary additive constant
	}
	index(i, j) {
		return (i + this.m + 1) * this.width + Math.abs(j);
	}
	row(idx, v, y, weight) {
		for (let i = 0; i < idx.length; i++) {
			const k = idx[i], s = v[i] * weight;
			this.b[k] += s * y;
			for (let j = 0; j < idx.length; j++) {
				const d = k - idx[j];
				if (d >= 0) this.g[k][d] += s * v[j];
			}
		}
	}
	// Penalize third differences in d and q, including combinations.
	// The null space includes all constant-inductance machines.
	smooth(weight) {
		const diff = [[1], [1,-1], [1,-2,1], [1,-3,3,-1]];
		const m = this.m + 1;
		for (let k = 0; k <= 3; k++) {
			for (let i = -m; i <= m-k; i++) for (let j = -m; j <= m-3+k; j++) {
				const idx = [], v = [];
				for (let x = 0; x <= k; x++) for (let y = 0; y <= 3-k; y++) {
					idx.push(this.index(i+x, j+y));
					v.push(diff[k][x] * diff[3-k][y]);
				}
				this.row(idx, v, 0, weight * [1,3,3,1][k] / 2);
			}
		}
	}
	stencil(d, q, callback) {
		const x = d / this.step, y = q / this.step;
		if (Math.max(Math.abs(x), Math.abs(y)) > this.m + 1e-8) throw Error('Outside fit');
		const i = Math.min(this.m-1, Math.max(-this.m, Math.floor(x)));
		const j = Math.min(this.m-1, Math.max(-this.m, Math.floor(y)));
		const a = basis(x-i), b = basis(y-j);
		for (let r = 0; r < 4; r++) for (let s = 0; s < 4; s++) {
			callback(this.index(i+r-1, j+s-1), a[1][r]*b[0][s], a[0][r]*b[1][s],
				a[2][r]*b[0][s], a[1][r]*b[1][s], a[0][r]*b[2][s]);
		}
	}
	anchor(ld, lq) {
		const idx = [], u = [], v = [];
		this.stencil(0, 0, (k,a,b,dd,dq,qq) => { idx.push(k); u.push(dd); v.push(qq); });
		this.row(idx, u, ld*this.step, 100);
		this.row(idx, v, lq*this.step, 100);
	}
	add({d,q,fd,fq,T,torqueOnly,weight=1}, p) {
		const idx = [], u = [], v = [];
		this.stencil(d, q, (k,a,b) => { idx.push(k); u.push(a); v.push(b); });
		if (torqueOnly) {
			const amp = Math.hypot(d,q);
			const t = u.map((a,i) => (q*a - d*v[i]) / amp);
			this.row(idx, t, T/(1.5*p*amp), weight);
			return;
		}
		this.row(idx, u, fd, weight);
		this.row(idx, v, fq, weight);
	}
	at(d, q) {
		let fd = 0, fq = 0, dd = 0, dq = 0, qq = 0;
		this.stencil(d, q, (k,a,b,c,e,f) => {
			const v = this.c[k];
			fd += v*a; fq += v*b; dd += v*c; dq += v*e; qq += v*f;
		});
		return { fd, fq, dd: dd / this.step, dq: dq / this.step, qq: qq / this.step };
	}
	// The B-spline normal matrix is banded with half-bandwidth 3*width + 3.
	// Factor a copy so derivative constraints can be added and fitted again.
	solve() {
		const l = this.g.map(row => row.slice());
		const b = this.b.slice();
		for (let i = 0; i < l.length; i++) {
			const first = Math.max(0, i-this.band);
			for (let j = first; j <= i; j++) {
				let sum = l[i][i-j];
				for (let k = first; k < j; k++) sum -= l[i][i-k] * l[j][j-k];
				l[i][i-j] = (i === j) ? Math.sqrt(sum) : sum / l[j][0];
			}
			for (let k = first; k < i; k++) b[i] -= l[i][i-k] * b[k];
			b[i] /= l[i][0];
		}
		for (let i = l.length - 1; i >= 0; i--) {
			for (let j = i + 1; j < l.length && j <= i+this.band; j++) b[i] -= l[j][j-i]*b[j];
			b[i] /= l[i][0];
		}
		if (!b.every(Number.isFinite)) throw Error('Singular normal equations');
		this.c = Float32Array.from(b);
	}
	// The basis is a partition of unity with nonnegative coefficients. All
	// matrices positive definite => the whole Hessian is positive definite,
	// including between knots. Strengthen deficient directions before refit.
	bound(floor, weight) {
		let min = Infinity;
		const idx = [], dd = [], dq = [], qq = [];
		for (let i = -this.m; i < this.m; i++) for (let j = 0; j < this.m; j++) {
			for (const a of bernstein) for (const b of bernstein) {
				let u = 0, v = 0, w = 0;
				for (let r = 0; r < 4; r++) for (let s = 0; s < 4; s++) {
					const k = 4*r+s;
					idx[k] = this.index(i+r-1, j+s-1);
					const c = this.c[idx[k]];
					u += c * (dd[k] = a[2][r] * b[0][s]);
					v += c * (dq[k] = a[1][r] * b[1][s]);
					w += c * (qq[k] = a[0][r] * b[2][s]);
				}
				const e = .5 * (u + w - Math.hypot(u-w, 2*v)) / this.step;
				min = Math.min(min, e);
				if (e < floor) {
					const angle = .5 * Math.atan2(-2*v, w-u);
					const x = Math.cos(angle), y = Math.sin(angle);
					const dir = dd.map((d,k) => x*x*d + 2*x*y*dq[k] + y*y*qq[k]);
					this.row(idx, dir, floor * this.step * 1.1, weight);
				}
			}
		}
		return min;
	}
	coefficients() {
		const n = this.m + 1;
		const out = [];
		for (let i = -n; i <= n; i++) for (let j = -n; j <= n; j++) out.push(this.c[this.index(i,j)]);
		return out;
	}
}

export function fit(model, held) {
	const s = new Surface(model);
	s.smooth(model.smoothing);
	if (model.anchor) s.anchor(...model.anchor);
	for (const row of model.rows) if (!(held && row.hold)) s.add(row, model.p);
	for (let i = 0; i < 16; i++) {
		s.solve();
		s.lower = s.bound(model.floor, .25 * Math.pow(2, i));
		if (s.lower > .95 * model.floor) return s;
	}
	throw Error(model.name + ' insufficient inductance floor');
}
