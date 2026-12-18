// SPDX-License-Identifier: GPL-3.0-or-later
'use strict';
const fs = require('node:fs');

// Replay Generic usage and the existing preset for each loss class.
// Resolve the desktop table at run time so a change in the wizard is
// visible in the manifest. No motor name or plant parameter enters here.
function presets(file) {
	const qml = fs.readFileSync(file, 'utf8');
	const block = qml.match(/id:\s*motorModel\s+Component\.onCompleted:\s*\{\s*(\[[\s\S]*?\])\.forEach\(/);
	const generic = qml.match(/name:\s*"Generic"[^}]*?duty_start:\s*([\d.]+)\s*,\s*hfi_start:\s*(\w+)/);
	if (!block || !generic || !(+generic[1] > 0 && +generic[1] <= 1) || generic[2] !== 'false')
		throw Error('Review the motor and usage presets in ' + file);
	const list = JSON.parse(block[1]);
	const table = new Map();
	for (const row of list) {
		const [name, image, watts, open, closed, , poles] = row;
		const key = image.split('/').pop().split('.')[0];
		if (
			row.length !== 7 ||
			!name ||
			table.has(key) ||
			![watts, open, closed, poles].every((v) => Number.isInteger(v) && v > 0)
		)
			throw Error('Invalid wizard preset ' + name);
		table.set(key, { name, watts, open, closed, poles, duty: +generic[1] });
	}
	return (loss) => {
		// Resolve ties at 50 and 400 W consistently. The large inrunner
		// is also the starting point for a custom loss from the loss plan.
		const preset = list.find((r) => r[2] === loss && loss !== 400);
		const key = preset ? preset[1].split('/').pop().split('.')[0] : 'inrunner_large';
		const p = table.get(key);
		if (!p) throw Error('Missing custom-loss preset');
		return p;
	};
}
module.exports = presets;
