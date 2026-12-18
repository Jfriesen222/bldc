// SPDX-License-Identifier: GPL-3.0-or-later
'use strict';
const fs = require('node:fs');

// The harness emits plain comma-separated fields. Treat missing or non-finite
// metrics as a broken replay, so they cannot silently pass the score limits.
const words = new Set(['motor', 'env', 'shunts', 'test', 'method', 'wire']);
function read(file) {
	const [header, ...lines] = fs.readFileSync(file, 'utf8').trimEnd().split(/\r?\n/);
	const columns = header.split(',');
	if (!header || new Set(columns).size !== columns.length || columns.some((c) => !c))
		throw Error('Invalid header in ' + file);
	return lines.map((line, row) => {
		const parts = line.split(',');
		if (parts.length !== columns.length) throw Error('Wrong column count in ' + file + ' at ' + (row + 2));
		const item = {};
		for (let i = 0; i < columns.length; i++) {
			const key = columns[i],
				value = parts[i];
			const numeric = !words.has(key) || (key === 'method' && columns.includes('gain'));
			if (key === 'wire' && value === '' && item.error) {
				item[key] = '';
				continue;
			}
			if (!value.trim() || (numeric && !Number.isFinite(Number(value))))
				throw Error('Invalid ' + key + ' in ' + file + ' at ' + (row + 2));
			item[key] = numeric || (key === 'env' && Number.isFinite(Number(value))) ? Number(value) : value;
		}
		return item;
	});
}

function validateRows(name, rows, jobs, n, hz, layout) {
	if (rows.length !== jobs.length * n) throw Error(name + ' incomplete');
	for (let i = 0; i < jobs.length; i++) {
		const [motor, env, seed, board, angle, arg, profile, load] = jobs[i].split(/\s+/);
		const seen = new Set();
		for (let j = 0; j < n; j++) {
			const row = rows[n * i + j];
			if (
				name === 'detect' &&
				(row.seed !== +seed ||
					Math.abs(row.angle - Number(angle)) > 0.0001 ||
					Number(arg) !== row.hz ||
					Math.abs(row.loss - Number(profile)) > 0.01 ||
					(row.error === 0 && !row.wire))
			)
				throw Error('Wrong detection inputs for ' + motor + ' ' + board);
			if (
				row.motor !== motor ||
				row.board !== Number(board) ||
				row.hz !== hz ||
				('low' in row && row.low !== Number(layout === 'low')) ||
				('shunts' in row && row.shunts !== layout) ||
				(name !== 'stress' && 'env' in row && row.env !== env)
			)
				throw Error(name + ' wrong setup for ' + motor + ' ' + board);
			// Varying loads and directions share the same serial. Counting rows
			// alone would miss a replay of the same case in place of another one.
			if (
				(name === 'drives' || name === 'pair') &&
				(row.dir !== +arg ||
					row.profile !== +profile ||
					row.load !== +load ||
					row.channel !== (name === 'pair' ? (i % 2) + 1 : 1))
			)
				throw Error(name + ' wrong demand or motor channel');
			if (n > 1) {
				let key;
				if (name === 'brake') {
					if (row.load !== +load || Math.abs(row.dir) !== 1) throw Error('Wrong brake request');
					key = [row.dir];
				} else if (name === 'stress') key = [row.env, row.offset, row.angle, row.speed];
				else if (name === 'road') key = [row.level, row.dir];
				else if (name === 'rolling') key = [row.fast, row.speed];
				else key = [row.test, row.current, row.speed, row.heat];
				const signature = key.join('/');
				if (seen.has(signature)) throw Error(name + ' duplicate trial for ' + motor + ' ' + board);
				seen.add(signature);
			}
		}
	}
}
module.exports = { read, validateRows };
