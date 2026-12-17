# Replay the measurement, flux calibration, HFI calibration and drive in
# separate processes. Only values available to a client cross those boundaries.
# In each pass the first file contains the wizard's motor measurement.
BEGIN {
	FS = ","
	OFMT = "%.12g"
	if (stage == "drive") {
		split(".15 .50 .85 1 .25 .65 1", load, " ")
	}
}

function check(ok) {
	if (!ok) {
		print "Invalid " stage " input at " FILENAME " line " FNR > "/dev/stderr"
		exit 1
	}
}

FNR == 1 { file++; next }
file == 1 {
	check(NF == 20 && $9 > 0 && $11 > 0 && $12 >= $11 && !($4 in motor))
	b = $4
	motor[b] = $1
	env[b] = $2
	hz[b] = $6
	seed[b] = $3
	a[b] = $5
	ld[b] = $11
	lq[b] = $12
	limit[b] = sqrt($7 / (1.5 * $9))
	if (current == "half") limit[b] *= .5
	else if (current == "margin") limit[b] = $8
	else if (current == "plus25") limit[b] *= 1.25
	else check(current == "wizard")
	if (stage == "flux") print $1, $2, $3, b, $5 + 103, $6, limit[b], $9, 0, $11, $12
	next
}

{
	b = $4
	check(NF == 33 && $2 == motor[b] && $3 == env[b] && $5 == hz[b])
}

file == 2 {
	check($6 == 6 && !(b in measured))
	measured[b] = 1
	if ($7) next
	check($30 > 0 && $31 > 0)
	fit[b] = $30
	dead[b] = $31
	ratio[b] = $10
	drop[b] = int(1000 * $11 + .5) / 1000
	if (stage == "hfi") print motor[b], env[b], seed[b] + 1, b, a[b] + 157, hz[b], limit[b], $30, $31, ld[b], lq[b]
	next
}

file == 3 {
	check(stage == "drive" && $6 == 1 && b in fit && !(b in probed))
	probed[b] = 1
	if ($7) next
	check($8 >= 1 && $8 <= 6 && $12 > 0 && $33 > 0)
	# The profile current is stored in tenths of an ampere. The drive
	# receives the configured current limit independently of that value.
	for (i = 0; i < 7; i++) {
		dir = (i + int(b / 1000)) % 2 ? 1 : -1
		angle = (b * .0381986 + i * 137.507764) % 360
		print $2, $3, b + 410 + i, b, angle, $5, $22, $23, fit[b], dead[b], ratio[b], drop[b], \
			$8 - 1, $9, $10, $11, $21, int(10 * $12 + .5) / 10, .30, $33, dir, (i < 4 ? 2 : 0), load[i + 1]
	}
}

END {
	if (!file) exit 1
	if (stage != "flux") for (b in motor) check(b in measured)
	if (stage == "drive") for (b in fit) check(b in probed)
}
