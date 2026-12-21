import { writeFileSync } from 'node:fs';
import { fit } from './fit.mjs';
import { syre, ornl, prius, bmw, paderborn } from './sources.mjs';

function score(s, m, held) {
	let n = 0, nr = 0, nf = 0, flux = 0, tor = 0, ref = 0;
	for (const {d,q,fd,fq,T,hold,prior,torqueOnly,n:count} of m.rows) {
		if (prior || (held && !hold)) continue;
		const f = s.at(d,q);
		if (!torqueOnly) {
			flux += (f.fd-fd)**2 + (f.fq-fq)**2;
			ref += (1.5*m.p*(q*fd-d*fq)-T)**2;
			nf++;
		}
		tor += (1.5*m.p*(q*f.fd-d*f.fq)-T)**2;
		n++; nr += count || 1;
	}
	if (!Number.isFinite(flux + tor + ref) || !n) throw Error('Bad input');
	return [n, nr, nf ? 1000*Math.sqrt(flux/nf) : null, Math.sqrt(tor/n), nf ? Math.sqrt(ref/nf) : null];
}

const source = process.argv[2], dest = process.argv[3];
if (!source || !dest) throw Error('node generate.mjs INPUT_DIRECTORY OUTPUT_DIRECTORY');
const coeff = [], scales = [], cases = [], types = [];
const report = ['motor,n_held,samples_held,flux_mWb_held,torque_Nm_held,raw_Nm_held,n_all,samples_all,' +
	'flux_mWb_all,torque_Nm_all,raw_Nm_all,min_uH,Ld_uH,Lq_uH,Lq_at_base_uH,pm_mWb,d_even_mWb,q_cross_mWb'];
const tilt = ['motor,q_fraction,q_A,Ldd_uH,Ldq_uH,Lqq_uH,axis_deg,relative_gap'];
const direct = ['motor,q_fraction,q_A,window_A,fd_mWb,fq_mWb,Ldd_uH,Ldq_uH,Lqd_uH,Lqq_uH,axis_deg'];
const polarity = ['motor,test_A,raw_d_mWb,fit_d_mWb,raw_cross_mWb,fit_cross_mWb'];
function numbers(row) {
	return row.map(x => x === null ? '' : +x.toPrecision(7)).join(',');
}

// Bilinear interpolation of the published SyR-e arrays, with no fitted
// coenergy terms, for an independent check on the small polarity signal.
function interpolate(rows, key, x, value) {
	let a = -Infinity, b = Infinity;
	for (const r of rows) {
		if (r[key] <= x) a = Math.max(a,r[key]);
		if (r[key] >= x) b = Math.min(b,r[key]);
	}
	if (!Number.isFinite(a+b)) throw Error('Missing grid data');
	const left = value(rows.filter(r => r[key] === a));
	if (a === b) return left;
	const right = value(rows.filter(r => r[key] === b));
	return left + (x-a) * (right-left) / (b-a);
}

function add(m) {
	const held = score(fit(m,true),m,true);
	// Refit on every sample before export. The runtime uses the same float32
	// coefficients whose convexity was just checked.
	const s = fit(m,false), all = score(s,m,false);
	const {name,r,p,rated,base,bus,J,limit} = m;
	const {dd,qq,fd} = s.at(0,0);
	const tag = 'TRACTION_' + name.toUpperCase(), amp = .1 * rated;
	const even = s.at(-amp,0).fd + s.at(amp,0).fd - 2*fd;
	const cross = s.at(0,amp).fd - fd;
	const stats = [...held,...all,1e6*s.lower,1e6*dd,1e6*qq,1e6*s.at(0,base).qq,1000*fd,1000*even,1000*cross];
	report.push(name + ',' + numbers(stats));
	console.log(report.at(-1));
	for (const load of [0,.1,.25,.5,.75,1]) {
		const {dd,dq,qq} = s.at(0,load*rated);
		const axis = .5 * Math.atan2(-2*dq, qq-dd) * 180 / Math.PI;
		const gap = Math.hypot(dd-qq,2*dq)/(dd+qq);
		tilt.push(name + ',' + numbers([load,load*rated,dd*1e6,dq*1e6,qq*1e6,axis,gap]));
	}
	if (m.grid) {
		const flux = (d,q,key='fd') => interpolate(m.rows,'d',d,col =>
			interpolate(col,'q',q,point => point[0][key]));
		// Finite differences of the input arrays, independent of the fitted
		// spline. Retain both off-diagonal entries to show non-reciprocity.
		for (const fraction of [0,.1,.25,.5,.75]) {
			const q = rated*fraction, h = .05*rated;
			const dd = (flux(h,q) - flux(-h,q))/(2*h);
			const qd = (flux(h,q,'fq') - flux(-h,q,'fq'))/(2*h);
			const dq = q ? (flux(0,q+h)-flux(0,q-h))/(2*h) : 0;
			const qq = q ? (flux(0,q+h,'fq')-flux(0,q-h,'fq'))/(2*h) : flux(0,h,'fq')/h;
			const a = .5*Math.atan2(-dq-qd,qq-dd)*180/Math.PI;
			direct.push(name + ',' + numbers([fraction,q,h,1e3*flux(0,q),1e3*flux(0,q,'fq'),
				1e6*dd,1e6*dq,1e6*qd,1e6*qq,a]));
		}
		for (const fraction of [.05,.1,.2]) {
			const i = rated*fraction;
			const observedD = flux(i,0) + flux(-i,0) - 2*flux(0,0);
			const observedQ = flux(0,i) - flux(0,0);
			const fitD = s.at(i,0).fd + s.at(-i,0).fd - 2*fd;
			const fitQ = s.at(0,i).fd - fd;
			polarity.push(name + ',' + numbers([i,1e3*observedD,1e3*fitD,1e3*observedQ,1e3*fitQ]));
		}
	}
	types.push('\t' + tag + (types.length ? ',' : ' = TRACTION_BEGIN,'));
	scales.push('\t[' + tag + ' - TRACTION_BEGIN] = {' +
		[2*m.cells+3,coeff.length,limit].join(', ') + '},');
	coeff.push(...s.coefficients());
	const num = x => +x.toPrecision(11);
	const loss = 1.5*r*base*base;
	const quantum = 2*rated/2048;
	cases.push('\t\t{{.name = "' + name + '", .r = ' + num(r) + ', .ld = ' + num(dd) + ', .lq = ' + num(qq) +
		', .pm = ' + num(fd) + ',\n\t\t\t\t .rated = ' + rated + ', .inertia = ' + num(J) +
		', .pairs = ' + p + ', .model = ' + tag + '},\n\t\t\t\t' +
		[bus,num(quantum),16000,num(loss)].join(', ') + '},');
}
console.log(report[0]);
for (const [file,name] of [['TeslaModel3','model3_21'],['Tesla3D6','model3_3d6'],
	['ICEM24','icem24'],['THOR','thor'],['PEIC_PM_V12','peic_v12']]) add(syre(source,file,name));
add(bmw());
add(ornl(source));
add(prius(source));
add(paderborn(source));

const generated = '// Generated by traction/generate.mjs. See traction/README.md for sources.\n';
function save(name, content) { writeFileSync(dest + '/' + name, content); }
save('cases.inc', generated + cases.join('\n') + '\n');
save('types.inc', generated + '\tTRACTION_BEGIN,\n' + types.join('\n') + '\n\tTRACTION_END,\n');
save('table.h', generated + 'static float traction_data[' + coeff.length + '];\n' +
	'static const struct {\n\tint n, offset;\n\tdouble limit;\n} traction_scale[TRACTION_END - TRACTION_BEGIN] = {\n' +
	scales.join('\n') + '\n};\n');
save('fit.csv', report.join('\n') + '\n');
save('tilt.csv', tilt.join('\n') + '\n');
save('direct.csv', direct.join('\n') + '\n');
save('polarity.csv', polarity.join('\n') + '\n');
const bytes = Buffer.alloc(4*coeff.length);
coeff.forEach((v,i) => bytes.writeFloatLE(v,4*i));
save('traction.bin', bytes);
