// Optional cross-section audit of the specific STEP exports in SOURCES.md.
// Only inspect local solid coordinates. These are not assembled transforms.
import { readFileSync } from 'node:fs'
import { createHash } from 'node:crypto'

// [solid or face id, axial coordinate, transverse center u,v, angular window]
const sections = {
	'4c7f36f0b5a2': [[188378, 'y'], [173365, 'z', 0, 0, 360]],
	'750842b6368b': [[21477, 'x', .06364, .06364], [2218, 'x', 0, 0, 360], [40616, 'x', .06364, .06364]],
	'adb5568ae22e': [[72855, 'z'], [32322, 'z', 0, 0, 360], [77788, 'z']],
	'd3321aa0bcd2': [[4435, 'x', 127.8179], [4434, 'x', 127.8179],
		[8339, 'x', 127.8179], [7345, 'x', 127.8179]]
}

function inspect(path) {
	const input = readFileSync(path)
	const hash = createHash('sha256').update(input).digest('hex')
	console.log(path, hash)
	const list = sections[hash.slice(0, 12)]
	if (!list) throw Error('Unknown STEP revision or no internal section for this motor')
	const rows = []
	for (const [, id, type, body] of input.toString('latin1').matchAll(/#(\d+)\s*=\s*(\w+)\s*\(([^;]*?)\)\s*;/g)) {
		const refs = [...body.matchAll(/#(\d+)/g)].map(x => Number(x[1]))
		rows[id] = { type, body, refs }
	}
	for (const [id, axis, u = 0, v = 0, span = 10] of list) {
		const seen = new Set(), points = [], cylinders = new Map()
		function visit(key) {
			if (seen.has(key)) return
			seen.add(key)
			const row = rows[key]
			if (!row) return
			if (row.type === 'VERTEX_POINT') {
				const xyz = rows[row.refs[0]].body.split('(')[1].split(')')[0]
				points.push(xyz.split(',').map(Number))
			} else if (row.type === 'CYLINDRICAL_SURFACE') {
				const radius = +Number(row.body.split(',').at(-1)).toFixed(4)
				if (radius >= 25) cylinders.set(radius, 1 + (cylinders.get(radius) || 0))
			} else {
				for (const j of row.refs) visit(j)
			}
		}
		visit(id)
		if (!points.length) throw Error('Section has no vertices')
		const round = x => +x.toFixed(4)
		const dimensions = [0,1,2].map(i => {
			const x = points.map(p => p[i])
			return [round(Math.min(...x)), round(Math.max(...x))]
		})
		console.log('#' + id, 'xyz ranges (mm)', dimensions, 'cylinder radius -> count', cylinders)
		const i = 'xyz'.indexOf(axis)
		const plane = new Set()
		for (const p of points) {
			const x = p[(i+1)%3] - u, y = p[(i+2)%3] - v
			const theta = round(Math.atan2(y, x) * 180 / Math.PI)
			if (span < 360 && (theta < 0 || theta > span)) continue
			plane.add([theta, round(Math.hypot(x, y)), round(x), round(y)].join(' '))
		}
		console.log('degrees r u v (mm)')
		for (const p of [...plane].sort((a,b) => parseFloat(a) - parseFloat(b))) console.log(p)
	}
}
for (const path of process.argv.slice(2)) inspect(path)
