// SPDX-License-Identifier: GPL-3.0-or-later
'use strict';
const { read } = require('./validation.cjs');
const wr = (x, p) => Number(x).toFixed(p),
	mean = (a) => a.reduce((sum, v) => sum + v, 0) / a.length;
const by = (a, k) => {
	const d = new Map();
	for (const q of a) {
		const name = q[k];
		if (!d.has(name)) d.set(name, []);
		d.get(name).push(q);
	}
	return [...d];
};
function reason(r, type) {
	const h = type == 'drives' || type == 'pair',
		roll = type == 'rolling',
		road = type == 'road';
	if (r.stop)
		return (
			[
				'',
				'controller',
				'slip',
				'map',
				h || roll || road ? 'adc' : 'current',
				h || roll || road ? 'current' : 'adc',
				'no samples',
				'configuration',
				'early',
			][r.stop] || 'fault'
		);
	if ((h && (!r.samples || !r.done)) || (!h && !roll && !r.n)) return 'incomplete';
	if (r.peak > 60 || r.rms > 15) return 'angle';
	if ((r.current_pu ?? r.pu) > 1.2) return 'high';
	if (
		(road && (r.torque <= 0 || r.reverse <= 0)) ||
		r.wrong ||
		(roll && r.brake_iq <= 0) ||
		(h && (r.forward <= 0 || r.reverse_torque <= 0))
	)
		return 'torque';
	return 'ok';
}
const concise = (x) => x.map(([t, a]) => t + '=' + a.length).join(' ');
function report(d, mode) {
	let r = read(d + '/' + mode + '.csv');
	if (!r.length) {
		console.log(d, mode, 'no eligible setups');
		return;
	}
	if (process.env.FILTER) r = r.filter((x) => x.motor.match(process.env.FILTER));
	let c = r.filter((x) => !x.stop),
		er = c.map((x) => x.rms).sort((a, b) => a - b);
	for (let row of r) row.reason = reason(row, mode);
	let bad = r.filter((x) => x.reason != 'ok');
	console.log(
		d,
		mode,
		r.length - bad.length + '/' + r.length,
		'rms',
		er.length ? wr(mean(er), 2) : '—',
		'p95',
		er.length ? wr(er[Math.ceil(0.95 * er.length) - 1], 2) : '—',
		concise(by(bad, 'reason')),
	);
	if (process.env.BY)
		console.log(
			by(bad, process.env.BY)
				.sort((a, b) => b[1].length - a[1].length)
				.slice(0, 20)
				.map(([t, a]) => t + ' ' + concise(by(a, 'reason')))
				.join(', '),
		);
}
if (require.main === module)
	for (let d of process.argv.slice(2))
		for (let n of (process.env.TESTS || 'drives rolling observer fast road').split(' ')) report(d, n);
module.exports = { read, by, reason, report, mean };
