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
		road = type == 'road',
		brake = type == 'brake';
	if (r.stop)
		return (
			[
				'',
				'controller',
				'slip',
				'map',
				h || roll || road || brake ? 'adc' : 'current',
				h || roll || road || brake ? 'current' : 'adc',
				'no samples',
				'configuration',
				'early',
			][r.stop] || 'fault'
		);
	if ((h && (!r.samples || !r.done)) || (!h && !roll && !r.n)) return 'incomplete';
	if (brake) {
		if (!r.lock || r.start_speed <= 10) return 'no spin';
		if (r.retreat_deg > 90 || r.end_speed < -Math.max(10, r.start_speed * 0.1)) return 'rollback';
		if (r.end_speed > Math.max(10, r.start_speed * 0.5)) return 'still moving';
	}
	if (r.peak > 60 || r.rms > 15) return 'angle';
	if ((r.current_pu ?? r.pu) > 1.2) return 'high';
	if (
		(road && (r.torque <= 0 || r.reverse <= 0)) ||
		r.wrong ||
		(roll && r.brake_iq <= 0) ||
		(h && (r.forward <= 0 || r.reverse_torque <= 0 || r.opposing_10ms < -0.1))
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
	for (let row of r) row.reason = reason(row, mode);
	// A stopped run can have a partial RMS. An angle or ripple failure
	// that completed the exercise still belongs in the distribution.
	const er = r.filter((x) => !x.stop && x.reason !== 'incomplete' && x.reason !== 'no spin')
		.map((x) => x.rms).sort((a, b) => a - b);
	let bad = r.filter((x) => x.reason != 'ok');
	console.log(
		d,
		mode,
		r.length - bad.length + '/' + r.length,
		'rms n=' + er.length,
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
