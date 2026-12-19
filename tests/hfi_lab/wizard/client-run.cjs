// SPDX-License-Identifier: GPL-3.0-or-later
'use strict';
const fs = require('node:fs');
const { spawnSync } = require('node:child_process');
const path = require('node:path');
const { read } = require('./validation.cjs');

const fields = [
	'gain',
	'scale',
	'duty',
	'kp',
	'ki',
	'dead',
	'observer',
	'sensor',
	'method',
	'resistance',
	'input_min',
	'input_max',
	'gamma',
];
const validConfig = (s) => /^[a-f0-9]{1016}$/.test(s);
const lines = (text) => text.trim().split(/\r?\n/).filter(Boolean);

function run(exe, args, records) {
	const input = records.length ? records.join('\n') + '\n' : '';
	const r = spawnSync(exe, args, { input, encoding: 'utf8', maxBuffer: 4 * 1024 * 1024 });
	if (r.status !== 0)
		throw (
			r.error || Error(path.basename(exe) + ' failed ' + (r.signal || r.status) + ' ' + r.stderr.slice(-300))
		);
	return lines(r.stdout);
}

function result(line, id) {
	const [board, code, wire, ...values] = line.split(' ');
	if (
		+board !== id ||
		!Number.isInteger(+code) ||
		!validConfig(wire) ||
		values.length !== fields.length ||
		!values.every((v) => v && Number.isFinite(+v))
	)
		throw Error('Malformed VESC Tool output for board ' + id);
	return { board: id, code: +code, wire, values };
}

// A write and its readback may differ by one least significant bit.
// Firmware runs from the incoming SET packet restored through EEPROM.
// The next desktop edit starts from the GET packet it received.
function transaction(rows, client, rx, xml) {
	const request = rows.map(({ board, previous, reply }) => {
		if (!validConfig(previous) || !/^[a-f0-9]{120}$/.test(reply))
			throw Error('Invalid packets for board ' + board);
		return [board, previous, reply].join(' ');
	});
	const writes = run(client, [xml], request).map((line, i) => result(line, rows[i]?.board));
	// A declined measurement never sends SET. Retain the controller's
	// original configuration even when GET rounds a field differently.
	const accepted = writes.filter((r) => r.code === 0);
	const replies = run(rx, [], accepted.map((r) => r.wire));
	if (replies.length !== accepted.length) throw Error('Missing motor readback');
	let n = 0;
	const applied = writes.map((r, i) => r.code ? rows[i].previous : replies[n++]);
	const verified = run(
		client,
		[xml],
		request.map((row, i) => row + ' ' + applied[i]),
	);
	for (const group of [writes, applied, verified]) {
		if (group.length !== rows.length) throw Error('Motor configuration transaction count mismatch');
	}
	return rows.map(({ board, code, input }, i) => {
		const { code: status, wire, values } = result(verified[i], board);
		if (code !== status || status < 0 || !validConfig(applied[i]) || wire !== writes[i].wire)
			throw Error('Write or readback failed for board ' + board + ' (' + code + ', ' + status + ')');
		return { board, code, wire: code ? input : wire, values, received: applied[i] };
	});
}

function runClient(out, stage, { client, rx, xml }) {
	const file = (name) => path.join(out, name);
	const records = (name) => lines(fs.readFileSync(file(name), 'utf8'));
	const write = (name, rows) => fs.writeFileSync(file(name), rows.length ? rows.join('\n') + '\n' : '');
	const csv = (name) => read(file(name + '.csv'));
	function packets(name) {
		return new Map(
			records(name).map((line) => {
				const [board, code, wire] = line.split(' ');
				if (!validConfig(wire)) throw Error('Invalid configuration for board ' + board);
				return [+board, { code: +code, wire }];
			}),
		);
	}
	const initial = csv('detect');
	if (new Set(initial.map((x) => x.board)).size !== initial.length) throw Error('Duplicate board');
	const good = initial.filter((x) => x.error === 0);
	const job = (x, wire, offset = 0, retry = 0) =>
		[x.motor, x.env, x.seed + retry, x.board, x.angle + offset, wire].join(' ');
	if (stage === 'detect') {
		if (
			!good.every(
				(x) =>
					x.pm > 0 &&
					x.ld > 0 &&
					x.lq >= x.ld &&
					x.r > 0 &&
					x.limit > 0 &&
					x.observer_gain > 0 &&
					x.kp > 0 &&
					x.current_ki > 0 &&
					validConfig(x.wire),
			)
		)
			throw Error('Invalid detected motor parameters');
		write(
			'flux.in',
			good.map((x) => job(x, x.wire, 103)),
		);
		return;
	}
	if (stage !== 'flux' && stage !== 'hfi') throw Error('Unknown calibration stage');
	const previous = stage === 'flux' ? null : packets('flux.readback');
	const stored = stage === 'flux' ? null : packets('flux.apply');
	const entries = csv(stage);
	const byId = new Map(entries.map((x) => [x.board, x]));
	const eligible = good.filter((x) => byId.has(x.board));
	if (
		entries.length !== byId.size ||
		entries.length !== eligible.length ||
		eligible.length !== records(stage + '.in').length ||
		entries.some((x) => x.op !== (stage === 'flux' ? 6 : 1))
	)
		throw Error('Missing or mismatched ' + stage + ' replies');
	const rows = eligible.map((d) => {
		const r = byId.get(d.board);
		return {
			board: d.board,
			previous: previous ? previous.get(d.board).wire : d.wire,
			input: stored ? stored.get(d.board).wire : d.wire,
			reply: r.wire,
			code: r.code,
		};
	});
	const tx = transaction(rows, client, rx, xml);
	const byBoard = new Map(tx.map((r) => [r.board, r]));
	write(
		stage + '.apply',
		tx.map((r) => [r.board, r.code, r.wire, ...r.values].join(' ')),
	);
	write(
		stage + '.readback',
		tx.map((r) => [r.board, r.code, r.received].join(' ')),
	);
	write(
		stage + '.rounding',
		tx.filter((r) => !r.code && r.wire !== r.received).map((r) => [r.board, r.wire, r.received].join(' ')),
	);
	write(stage + '.settings', [
		['board', 'code', ...fields].join(','),
		...tx.map((r) => [r.board, r.code, ...r.values].join(',')),
	]);
	const ok = eligible.filter((x) => byBoard.get(x.board).code === 0);

	if (stage === 'flux') {
		// Utility still tries HFI on a weak, moving or ambiguous flux fit.
		const next = eligible.filter((x) => [0, 2, 3, 4, 5].includes(byBoard.get(x.board).code));
		write(
			'hfi.in',
			next.map((x) => job(x, byBoard.get(x.board).wire, 157, 1)),
		);
	} else {
		const observe = good.filter((x) => !stored.get(x.board).code);
		const usable = good.filter((x) => !stored.get(x.board).code || byBoard.get(x.board)?.code === 0);
		const savedJob = (x) => job(x, byBoard.get(x.board)?.wire ?? stored.get(x.board).wire);
		write('observer.in', observe.map(savedJob));
		write('ride.in', usable.map(savedJob));
		const loads = [0.15, 0.5, 0.85, 1, 0.25, 0.65, 1];
		write(
			'drives.in',
			ok.flatMap((x) =>
				loads.map((load, i) =>
					[
						x.motor,
						x.env,
						x.board + 410 + i,
						x.board,
						(x.board * 0.0381986 + i * 137.507764) % 360,
						(i + Math.floor(x.board / 1000)) % 2 ? 1 : -1,
						i < 4 ? 2 : 0,
						load,
						byBoard.get(x.board).wire,
					].join(' '),
				),
			),
		);
	}
	console.log(stage, ok.length + '/' + eligible.length);
}
module.exports = { runClient };
