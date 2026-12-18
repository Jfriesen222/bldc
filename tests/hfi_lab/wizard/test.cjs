// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise the scorer with a fresh small run. Corrupt only temporary copies.
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { check, verify } = require('./check.cjs');
const { reason } = require('./summary.cjs');

const source = process.argv[2];
if (!source) throw Error('Usage: node wizard/test.cjs SMOKE_RUN');
const stats = verify(source);
assert.equal(stats.setups, 3);
assert.equal(stats.identified, 3);
assert.equal(stats.flux, 3);
assert.equal(stats.hfi, 3);
assert.deepEqual(stats.results.drives, [21, 21]);
assert.deepEqual(stats.results.rolling, [30, 30]);
assert.deepEqual(stats.results.stress, [486, 486]);
if (stats.results.pair) assert.deepEqual(stats.results.pair, [42, 42]);

const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'wizard-check-'));
let probes = 0;
try {
	for (const name of fs.readdirSync(source)) fs.copyFileSync(path.join(source, name), path.join(dir, name));
	function corrupt(file, fn, expected) {
		const p = path.join(dir, file),
			data = fs.readFileSync(p, 'utf8');
		const lines = data.trimEnd().split('\n');
		fn(lines);
		fs.writeFileSync(p, lines.join('\n') + '\n');
		assert.throws(() => verify(dir), /Run changed/);
		assert.throws(() => check(dir), expected);
		fs.writeFileSync(p, data);
		probes++;
	}
	corrupt('drives.csv', (l) => l.pop(), /incomplete/);
	corrupt(
		'rolling.csv',
		(l) => {
			l[2] = l[1];
		},
		/duplicate trial/,
	);
	corrupt(
		'hfi.settings',
		(l) => {
			l[1] = l[1].replace(/^(\d+,\d+,)[^,]+/, '$10.62');
		},
		/Tracking settings/,
	);
	corrupt(
		'flux.in',
		(l) => {
			l[0] = l[0].slice(0, -1) + 'z';
		},
		/calibration input/,
	);
	corrupt(
		'drives.in',
		(l) => {
			l[0] = l[0].slice(0, -1) + 'z';
		},
		/saved settings/,
	);
	corrupt(
		'drives.csv',
		(l) => {
			const a = l[1].split(',');
			a[l[0].split(',').indexOf('rms')] = 'nan';
			l[1] = a.join(',');
		},
		/Invalid rms/,
	);
	assert.deepEqual(verify(dir), stats);
} finally {
	fs.rmSync(dir, { recursive: true, force: true });
}

// High switching ripple and a real current trip have different diagnoses.
const pass = { stop: 0, samples: 600, done: 1, rms: 1, peak: 5, current_pu: 0.8, forward: 1, reverse_torque: 1 };
for (const [change, expected] of [
	[{}, 'ok'],
	[{ rms: 16 }, 'angle'],
	[{ stop: 2 }, 'slip'],
	[{ stop: 3 }, 'map'],
	[{ stop: 5 }, 'current'],
	[{ current_pu: 1.21 }, 'high'],
	[{ reverse_torque: -0.1 }, 'torque'],
	[{ opposing_10ms: -0.2 }, 'torque'],
	[{ wrong_last: 0.1, opposing_10ms: -0.02 }, 'ok'],
	[{ done: 0 }, 'incomplete'],
]) {
	assert.equal(reason({ ...pass, ...change }, 'drives'), expected);
}
console.log('Wizard chain verified. Rejected ' + probes + ' damaged runs and checked 10 score outcomes.');
