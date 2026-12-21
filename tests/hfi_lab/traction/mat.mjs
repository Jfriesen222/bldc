// Reader for little-endian MATLAB v5 numeric arrays and structs in SyR-e files.
// Read just selected fields. Skip meshes, objects, cells and unrelated signals.
import { readFileSync } from 'node:fs';
import { inflateSync } from 'node:zlib';

function cursor(buf) {
	let offset = 0;
	return () => {
		if (offset === buf.length) return;
		const word = buf.readUInt32LE(offset);
		const type = word & 65535;
		const small = word >>> 16;
		const start = offset + (small ? 4 : 8);
		const size = small || buf.readUInt32LE(offset + 4);
		const end = start + size;
		if (end > buf.length) throw Error('Truncated MAT element');
		offset = type === 15 ? end : (end + 7) & ~7;
		return { type, data: buf.subarray(start, end) };
	};
}

function values(field) {
	const types = {
		1: Int8Array, 2: Uint8Array, 3: Int16Array, 4: Uint16Array, 5: Int32Array,
		6: Uint32Array, 7: Float32Array, 9: Float64Array, 16: Uint8Array, 17: Uint16Array
	};
	const type = types[field.type];
	if (!type) throw Error('Unknown MAT array type ' + field.type);
	const b = field.data;
	return new type(b.buffer.slice(b.byteOffset, b.byteOffset + b.length));
}

function matrix(element, select, key, fields) {
	if (element.type !== 14 || !element.data.length) return;
	const read = cursor(element.data);
	const flags = read().data.readUInt32LE(0);
	const dims = values(read());
	const name = read().data.toString();
	if (!key) key = name;
	if (!select(key)) return;
	const cls = flags & 255;
	if (cls === 2) {
		const width = values(read())[0];
		const buf = read().data;
		for (let i = 0; i < buf.length; i += width) {
			const field = buf.toString('utf8', i, i + width).split('\0')[0];
			const child = read();
			if (child) matrix(child, select, key + '.' + field, fields);
		}
	} else if (cls === 4 || (cls >= 6 && cls <= 15)) {
		const v = values(read());
		fields[key] = cls === 4 ? String.fromCharCode(...v) :
			v.length === 1 ? v[0] : { dims: Array.from(dims), value: v };
	}
}

export function readMat(path, select) {
	const buf = readFileSync(path);
	if (buf.toString('ascii', 126, 128) !== 'IM') throw Error('Expected LE MAT 5');
	const next = cursor(buf.subarray(128));
	const fields = {};
	for (let block; (block = next());) {
		if (block.type === 15) block = cursor(inflateSync(block.data))();
		matrix(block, select, null, fields);
	}
	return fields;
}
