// SI phase peak inputs. No measured traces or downloaded .mat files are part
// of the plant. Source details, licenses and unsupported quadrants in README.
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { inflateSync } from 'node:zlib';
import { readMat } from './mat.mjs';

const sha256 = {
	prius: '2ec9f3c2a989beb746699fdede7a033d62c4bf2d014fc3750d764a7cb8b29b62',
	ornl: '6deb52671abb9cafc1d1195d95e620bddd6236fbb7d1bc4fa868357d1d282d07',
	Tesla3D6: '50ba30a3ab1669f99f9345f7b13d89504da7d406b277fb91aaeb625bc9e6b91b',
	TeslaModel3: '382819bd75300d734e5721f8b44d053de5eea8c151f922238a0cdd17bab4b15a',
	ICEM24: '490f380ef01329baa5496553698976f3b9975f0708a68437c2386eab52b6676c',
	THOR: '821ec6bf7e7663afaaa4cbbb9acf39114d1beb839a20b4462a64f853fe8ca980',
	PEIC_PM_V12: 'b1946064df601a4059189c555c19414686d0f29cc17fce2c3888f1931d33d87b',
	measures_v2: '78f3d150f0f2ad9c5dc7ff24dd12c00d386ad530f48c1589ad24fcd88867d3ad'
};

function verified(dir, file) {
	const path = dir + '/' + file;
	if (createHash('sha256').update(readFileSync(path)).digest('hex') !== sha256[file.split('.')[0]])
		throw Error('Input checksum mismatch: ' + path);
	return path;
}

export function syre(dir, source, name) {
	const fields = readMat(verified(dir, source + '.mat'), k => k === 'motorModel' ||
		/^motorModel\.(data|FluxMap_dq)(\.|$)/.test(k));
	const param = k => fields['motorModel.data.' + k];
	const map = k => fields['motorModel.FluxMap_dq.' + k].value;
	const n = param('n3phase'), p = param('p'), sr = param('axisType') === 'SR';
	if (param('motorType') !== 'PM' || n !== (source === 'PEIC_PM_V12' ? 4 : 1) ||
			sr !== (source === 'THOR')) throw Error('Unexpected winding or axis definition');
	const id = map('Id'), iq = map('Iq'), pd = map('Fd'), pq = map('Fq'), T = map('T');
	const r = param('Rs') / n;
	const rated = n * param('Imax'), base = n * param('i0');
	const limit = Math.min(1.5 * rated, n * Math.max(...iq));
	const rows = [];
	const count = fields['motorModel.FluxMap_dq.Id'].dims[0];
	for (let k = 0; k < id.length; k++) {
		// THOR magnets point along negative original q. Rotate both vectors
		// by +90 degrees. Multi-set case uses the total fundamental current.
		const d = n * (sr ? -iq[k] : id[k]), q = n * (sr ? id[k] : iq[k]);
		const fd = sr ? -pq[k] : pd[k], fq = sr ? pd[k] : pq[k];
		if (Math.max(Math.abs(d), Math.abs(q)) > limit) continue;
		const hold = (k % count) % 3 === 1 && Math.floor(k / count) % 3 === 1;
		const weight = 1 + 5 * Math.exp(-25 * (d*d + q*q) / (rated*rated));
		rows.push({d,q,fd,fq,weight,hold,T:T[k]});
	}
	return { name, rows, p, rated, r, limit, base, grid: true, J: param('J'), bus: param('Vdc'),
		cells: 20, smoothing: .025, floor: source === 'THOR' || n > 1 ? 60e-6 : 6e-6 };
}

// Gierczynski & Grzesiak (CC BY 4.0), Energies 14(9), 2343.
// Tables A4, A5 and A6, rows at -600..0 A d, columns at 0..600 A q.
export function bmw() {
	const table = [
		[1,1.3,2,2.7,3.2,3.4,3.6], [7.7,8,8.6,9,9.1,9,8.8],
		[14.5,14.8,15.3,15.4,15.1,14.6,14.1], [21.5,21.8,22.3,22.2,21.3,20.3,19.4],
		[28.6,29,29.5,29,27.6,26,24.6], [35.9,36.5,37,35.6,33.6,31.5,29.8],
		[43.6,44.4,44,41.5,39,36.6,34.5],
		[0,18.8,35.2,47.4,55.4,60,62.7], [0,19.8,36.8,48.9,56.3,60.3,62.8],
		[0,20.8,38.2,49.9,56.6,60.2,62.5], [0,21.8,39.4,50.2,56.3,59.6,61.8],
		[0,22.8,40.3,49.9,55.2,58.5,60.8], [0,23.9,40.8,48.9,53.4,56.9,59.3],
		[0,24.9,40.1,46.7,51.3,54.8,57.6],
		[-1.4,100.6,190.2,259.5,307.8,337.7,357.1], [-1.1,94.2,177.7,241,283.8,310.5,329.5],
		[-.9,86.3,162.1,218.6,256.3,281.3,300.3], [-.6,76.8,144.1,193.3,227,251.2,270.9],
		[-.3,65.9,123.9,166.6,197.3,221.4,241.8], [-.1,53.7,101.9,138.8,167.9,192.3,213.4],
		[0,39.7,78.1,110.9,139.4,164,185.7]
	];
	const rows = [];
	for (let i = 0; i < 7; i++) for (let j = 0; j < 7; j++) {
		const d = 100*(i-6), q = 100*j;
		rows.push({ d, q, fd: table[i][j]*.001, fq: table[i+7][j]*.001, T: table[i+14][j],
			weight: d || q ? 1 : 50, hold: i%2 === 1 && j%2 === 1 });
	}
	// Weak continuation prior at unobserved positive Id. Always distinguish
	// these synthetic rows from the source when reporting fit quality.
	for (let d = 100; d <= 600; d += 100) for (let q = 0; q <= 600; q += 100) {
		rows.push({ d, q, fd: table[6][q/100]*.001 + 70e-6*d,
			fq: table[13][q/100]*.001, weight: .015, prior: true });
	}
	return { name: 'bmw_i3', rows, p: 6, rated: 565.7, base: 565.7, r: .0053,
		limit: 600, J: .028, bus: 300, cells: 6, smoothing: .004, floor: 8e-6 };
}

// The two pinned editions use Flate-compressed PDF text objects. Read
// numeric literals, joining split signs and decimal points in these tables.
function tableNumbers(dir, file, object) {
	const doc = readFileSync(verified(dir,file), 'latin1');
	const objectAt = doc.search(new RegExp('[\\r\\n]' + object + ' 0 obj'));
	if (objectAt === -1) throw Error('Missing PDF object');
	const pos = doc.indexOf('stream', objectAt) + 6;
	const start = doc[pos] === '\r' ? pos+2 : pos+1;
	const data = Buffer.from(doc.slice(start,doc.indexOf('endstream',start)), 'latin1');
	const text = inflateSync(data).toString('latin1');
	const literals = Array.from(text.matchAll(/\(([-\d. ]+)\)/g), m => m[1]);
	return literals.join(' ').replace(/- +/g,'-').replace(/ +\./g,'.').trim().split(/\s+/);
}

// ORNL/TM-2007/247, revised test setup, Table 3.2. Torque determines
// the angular coenergy derivative only. Static d and q measurements anchor
// the center and the weak priors below set the unobserved radial part.
export function prius(dir) {
	const t = tableNumbers(dir,'prius.pdf',94).map(Number);
	if (t.length !== 192 || t[0] !== 21 || t[7] !== 250 || t[151] !== 332)
		throw Error('Unexpected locked-rotor table');
	const rows = [], p = 4, pm = .214 * Math.sqrt(2/3);
	for (let k = 8; k < t.length; k += 8) {
		if (t[k] !== k-8) throw Error('Unexpected rotor angle');
		const a = t[k] * Math.PI / 180;
		for (let j = 1; j <= 7; j++) {
			const d = t[j]*Math.cos(a), q = t[j]*Math.sin(a);
			rows.push({d,q,T:t[k+j], hold: j === 2 || j === 5, torqueOnly:true});
		}
	}
	rows.push({ d: 0, q: 0, fd: pm, fq: 0, weight: 100, prior: true });
	for (let d = -250; d <= 250; d += 25) for (let q = 0; q <= 250; q += 25) {
		const fd = pm + .0008*d + .16*Math.tanh(d/144);
		const fq = .00045*q + .32*Math.tanh(q/70);
		rows.push({ d, q, fd, fq, weight: .012, prior: true });
	}
	return { name: 'prius04', rows, p, rated: 250, base: 250, r: .065, bus: 500, J: .023,
		limit: 250, cells: 8, smoothing: .03, floor: .00025, anchor: [.001916, .005] };
}

// ORNL FY 2011 Progress Report, Fig. 2 and Table 4. The published secants
// at a given total current do not define two independent surface partials.
// Use them on their inferred maximum-torque-per-ampere locus only.
export function ornl(dir) {
	const rows = [];
	const pm = .121;
	const t = tableNumbers(dir,'ornl.pdf',736);
	t.splice(7,2,t[7]+t[8]); // First Ld is split at a font change.
	if (t.length !== 47 || t[7] !== '0.93' || t[43] !== '1.035') throw Error('Unexpected secant table');
	for (let j = 4; j < 44; j += 5) {
		const [i,measured,,ld,lq] = t.slice(j,j+5).map(Number);
		const gap = (lq - ld) * .001;
		const d = (pm - Math.sqrt(pm*pm + 8*gap*gap*i*i)) / (4*gap);
		const q = Math.sqrt(i*i - d*d);
		rows.push({ d, q, fd: pm + .001*ld*d, fq: .001*lq*q, T: measured, weight: 1,
			hold: i === 75 || i === 150 });
	}
	rows.push({ d: 0, q: 0, fd: pm, fq: 0, weight: 50, prior: true });
	// Explicit priors away from that locus. Saturating axes with 170 uH
	// minimum (the source leakage estimate), no imposed sign of pole bias.
	for (let d = -250; d <= 250; d += 25) for (let q = 0; q <= 250; q += 25) {
		const fd = pm + .00017*d + .089*Math.tanh(d/114);
		const fq = .00017*q + .196*Math.tanh(q/41);
		rows.push({ d, q, fd, fq, weight: .01, prior: true });
	}
	return { name: 'ornl_ipm', rows, p: 4, rated: 250, base: 43*Math.SQRT2, r: .066, J: .012, bus: 650,
		limit: 250, cells: 12, smoothing: .001, floor: .00015 };
}

// Recover effective steady-state flux from Paderborn terminal recordings.
// Keep train and validation sessions separate even when they share a bin.
export function paderborn(dir) {
	const source = verified(dir, 'measures_v2.csv');
	const groups = new Map();
	const p = 8, r = .022;
	let prev = null;
	for (const line of readFileSync(source, 'utf8').split('\n')) {
		const [uq,,winding,ud,,rpm,d,q,pm,,,T,id] = line.split(',').map(Number);
		const steady = prev && id === prev.id && Math.abs(rpm - prev.rpm) < 5 &&
			Math.hypot(d-prev.d, q-prev.q) < 1;
		prev = {rpm,d,q,id};
		if (!steady || pm < 35 || pm > 65 || rpm < 1000) continue;
		const w = p * rpm * Math.PI / 30;
		const re = r * (1 + .0039*(winding-60)) + 1.35/Math.max(10, Math.hypot(d,q));
		const fd = (uq - re*q) / w, fq = (re*d - ud) / w;
		const sign = q < 0 ? -1 : 1, hold = id % 4 === 0;
		const key = [hold,Math.round(d/10),Math.round(Math.abs(q)/10)].join(',');
		const a = groups.get(key) || {hold, n:0, d:0, q:0, fd:0, fq:0, T:0};
		a.n++;
		a.d += d; a.q += sign*q;
		a.fd += fd; a.fq += sign*fq;
		a.T += sign*T;
		groups.set(key,a);
	}
	const rows = [];
	for (const a of groups.values()) {
		if (a.n < 30) continue;
		for (const k of ['d','q','fd','fq','T']) a[k] /= a.n;
		rows.push(a);
	}
	// Positive d and large pure q have little or no data. Give missing
	// points an explicit, weak, smooth saturation prior.
	for (let d = -350; d <= 350; d+=50) for (let q = 0; q <= 350; q+=50) {
		const fd = .057 + .00012*d + .044*Math.tanh(d/285);
		const fq = .00016*q + .047*Math.tanh(q/176);
		rows.push({ d, q, fd, fq, weight: .015, prior: true });
	}
	return { name: 'upb52', rows, p, rated: 350, base: 110*Math.SQRT2, r,
		limit: 350, bus: 300, J: .025, cells: 7, smoothing: .03, floor: 30e-6 };
}
