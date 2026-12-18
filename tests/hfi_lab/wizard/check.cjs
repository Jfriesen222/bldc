// SPDX-License-Identifier: GPL-3.0-or-later
// Check the chain from each setup through every scheduled motor exercise.
// A failed drive is a result. A missing drive or a different configuration is not.
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { createHash } = require('node:crypto');
const { read, validateRows } = require('./validation.cjs');
const { reason } = require('./summary.cjs');

const repeats = { drives: 1, rolling: 10, road: 10, observer: 12, fast: 6, pair: 1, brake: 2, stress: 162 };
const digest = (f) => createHash('sha256').update(fs.readFileSync(f)).digest('hex');
function inventory(dir) {
	const files = fs
		.readdirSync(dir)
		.filter(
			(s) =>
				['run.json', 'setup.plan'].includes(s) || /\.(csv|settings|in|apply|readback|rounding)$/.test(s),
		);
	return Object.fromEntries(files.map((s) => [s, digest(path.join(dir, s))]));
}

function check(dir) {
	const file = (s) => path.join(dir, s);
	const lines = (s) => fs.readFileSync(file(s), 'utf8').trim().split(/\r?\n/).filter(Boolean);
	const run = JSON.parse(fs.readFileSync(file('run.json'), 'utf8'));
	const { hz, layout, bus, tests } = run;
	const rows = (kind, jobs, n = 1) => {
		const data = read(file(kind + '.csv'));
		validateRows(kind, data, jobs, n, hz, layout);
		return data;
	};
	const plan = lines('setup.plan');
	assert.ok(plan.length > 0 && plan.length === run.inputs, 'Wrong number of setups');
	assert.ok(['low', 'phase'].includes(layout) && ['fleet', 'pack', 'bench'].includes(run.suite), 'Unknown run');
	assert.ok(tests.length && new Set(tests).size === tests.length, 'Invalid test list');
	const detected = rows('detect', plan);
	const byBoard = new Map(detected.map((d) => [d.board, d]));
	assert.equal(byBoard.size, plan.length, 'Duplicate controller ID');
	for (const d of detected) {
		if (bus) assert.equal(d.bus, bus, 'Unexpected supply voltage');
		if (!d.error)
			assert.ok(
				d.pm > 0 && d.limit > 0 && d.r > 0 && d.ld > 0 && d.lq >= d.ld && !d.fault,
				'Invalid detection',
			);
	}
	const flux = new Map(),
		hfi = new Map();
	let previous = detected.filter((d) => !d.error);
	for (const stage of ['flux', 'hfi']) {
		const first = stage === 'flux';
		const jobs = lines(stage + '.in');
		const data = rows(stage, jobs);
		const settings = read(file(stage + '.settings'));
		const sent = lines(stage + '.apply'),
			got = lines(stage + '.readback');
		for (const list of [jobs, settings, sent, got])
			assert.equal(list.length, previous.length, stage + ' transaction count');
		for (let i = 0; i < previous.length; i++) {
			const id = previous[i].board,
				d = byBoard.get(id);
			const r = data[i],
				s = settings[i];
			const input = first ? d.wire : flux.get(id).wire;
			assert.equal(jobs[i].split(' ').at(-1), input, 'Wrong calibration input for ' + id);
			assert.ok(
				r.board === id && s.board === id && r.op === (first ? 6 : 1) && r.code === s.code,
				'Wrong calibration reply for ' + id,
			);
			const [board, status, wire] = sent[i].split(' '),
				[back, code, received] = got[i].split(' ');
			assert.ok(
				+board === id && +status === r.code && board === back && code === status,
				'Wrong write for ' + id,
			);
			for (const packet of [wire, received]) assert.match(packet, /^[0-9a-f]{1016}$/);
			if (r.code) {
				assert.equal(wire, input, 'Declined calibration changed stored settings');
				assert.equal(received, first ? d.wire : flux.get(id).received, 'Unexpected readback after refusal');
			}
			assert.ok(
				Math.abs(s.gain - d.tracking_gain) < 0.0011 && Math.abs(s.scale - d.scale) < 0.0011,
				'Tracking settings changed on ' + id,
			);
			if (!r.code && first) assert.equal(s.observer, 7, 'Missing fitted observer');
			if (!first && !r.code) {
				assert.ok(
					s.sensor === 10 && s.method === r.mode && r.mode >= 1 && r.mode <= 6 && r.current > 0,
					'Missing HFI profile for ' + id,
				);
			}
			(first ? flux : hfi).set(id, { ...s, wire, received, reference: r.current });
		}
		previous = settings.filter((r) => [0, 2, 3, 4, 5].includes(r.code));
	}
	const good = (m) => [...m.values()].filter((s) => !s.code);
	const usable = [...flux.values()].filter((s) => !s.code || hfi.get(s.board)?.code === 0);
	const results = {};
	for (const name of tests) {
		assert.ok(Object.hasOwn(repeats, name) && !(name === 'pair' && layout !== 'low'), 'Invalid exercise');
		const lowSpeed = ['drives', 'pair', 'rolling', 'brake'].includes(name);
		const each = name === 'pair' ? 14 : name === 'drives' ? 7 : name === 'brake' ? 3 : 1;
		const jobs = lines(name + '.in');
		const configs = name === 'road' || name === 'stress' ? usable : good(lowSpeed ? hfi : flux);
		assert.equal(jobs.length, configs.length * each, 'Wrong job count for ' + name);
		const data = rows(name, jobs, repeats[name]);
		for (let i = 0; i < jobs.length; i++) {
			const parts = jobs[i].split(' '),
				id = +parts[3],
				d = byBoard.get(id);
			const selected = configs[Math.floor(i / each)];
			assert.equal(selected.board, id, 'Wrong controller for ' + name);
			const applied = hfi.get(id)?.code === 0 ? hfi.get(id) : flux.get(id);
			assert.equal(parts.at(-1), applied.wire, 'Exercise changed saved settings for ' + id);
			if (name === 'brake') {
				assert.equal(+parts[7], [0.25, 0.65, 1][i % each], 'Brake coverage');
				for (const r of data.slice(2 * i, 2 * i + 2)) {
					assert.equal(r.mode, applied.method, 'Wrong brake profile');
					assert.ok(r.reverse_peak >= 0 && r.retreat_deg >= 0, 'Missing brake metrics');
				}
			}
			if (name === 'drives' || name === 'pair') {
				const r = data[i],
					k = Math.floor(((i % each) * 7) / each);
				assert.equal(r.load, [0.15, 0.5, 0.85, 1, 0.25, 0.65, 1][k], 'Load coverage');
				assert.equal(r.profile, k < 4 ? 2 : 0, 'Exercise coverage');
				const aperture = r.channel === 2 ? 2 / 168 + 42 / 42 : 0.37;
				assert.ok(Math.abs(r.aperture_us - aperture) < 0.00001, 'Wrong ADC rank');
				assert.ok(r.opposing_10ms <= 0, 'Missing or invalid opposing torque');
				assert.ok(
					r.mode === applied.method &&
						Math.abs(r.limit - d.limit) < 0.001 * d.limit &&
						Math.abs(r.reference - applied.reference) < 0.051,
					'Wrong drive profile for ' + id,
				);
			}
		}
		const n = data.filter((r) => (name === 'stress' ? !r.wrong : reason(r, name) === 'ok')).length;
		results[name] = [n, data.length];
	}
	return {
		setups: detected.length,
		identified: detected.filter((d) => !d.error).length,
		flux: good(flux).length,
		hfi: good(hfi).length,
		results,
	};
}
function verify(dir) {
	const saved = JSON.parse(fs.readFileSync(path.join(dir, 'complete.json'), 'utf8'));
	assert.deepEqual(saved, inventory(dir), 'Run changed or incomplete: ' + dir);
	return check(dir);
}
if (require.main === module) {
	const dirs = process.argv.slice(2);
	if (!dirs.length) throw Error('Usage: node wizard/check.cjs RUN ...');
	for (const d of dirs) console.log(d, JSON.stringify(verify(d)));
}
module.exports = { check, verify, inventory, repeats };
