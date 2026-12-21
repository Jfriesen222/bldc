# Read the encoder and fitted runs for each layout first. Keep an exact
# record of the paired trials. Stopped runs do not contribute short traces
# to accuracy means. Score their stop reasons across the entire population.
BEGIN {
	FS = OFS = ","
	print "layout,motor,method,runs,pass,slips,map_exits,peak_gt_120,adc_stops,angle_flags,wrong_torque,completed,mean_rms_deg,worst_peak_deg,max_current_pu,paired,paired_rms_deg,paired_fitted_deg,lower_rms,mean_torque_abs_err_Nm,mean_iq_err_pu"
}

function fail(msg) {
	print FILENAME ":" FNR " " msg > "/dev/stderr"
	bad = 1
	exit 2
}

function count(side, motor,    k, diff) {
	k = side SUBSEP motor SUBSEP method
	if (!(k in n)) keys[++size] = k
	n[k]++
	pass[k] += ok
	slips[k] += $16 == 2
	exits[k] += $16 == 3
	amps[k] += $23 > 1.20
	adc[k] += $16 == 5
	angles[k] += angle
	wrong[k] += $30 > 0
	if ($23 > peak[k]) peak[k] = $23
	if (valid) {
		fin[k]++
		err[k] += $18
		if ($19 > worst[k]) worst[k] = $19
		iq[k] += $25
		if (fit[id]) {
			pairs[k]++
			ours[k] += fitted[id]
			theirs[k] += $18
			wins[k] += $18 < fitted[id]
		}
		if (ref[id]) {
			diff = $28 - torque[id]
			torque_err[k] += diff < 0 ? -diff : diff
			ref_n[k]++
		}
	}
}

FNR == 1 {
	if ($1 != "motor" || NF != 37 || $37 != "pm_fit") fail("bad header")
	next
}

{
	if (NF != 37 || $16 !~ /^[0-5]$/ || !($21 > 0)) fail("invalid run")
	method = $7
	id = $4 SUBSEP FNR
	signature = $1 FS $2 FS $3 FS $5 FS $6
	for (i = 8; i <= 15; i++) signature = signature FS $i
	if (method == "encoder") stimulus[id] = signature
	if (signature != stimulus[id]) fail("case does not match the encoder run")
	if (method != "encoder" && method != "fitted" && !(id in fit)) fail("missing fitted case")
	if (FNR == 2) {
		batch = $4 SUBSEP method
		if (++files[batch] != 1) fail("duplicate run")
		batches++
	}
	if (batch != $4 SUBSEP method) fail("mixed runs")
	rows[batch]++
	valid = $16 == 0 && $17 > 0
	angle = $18 > 15 || $19 > 60
	ok = valid && !angle && $23 <= 1.2 && !$30
	if (method == "encoder") {
		ref[id] = valid
		torque[id] = $28
	} else if (method == "fitted") {
		fit[id] = valid
		fitted[id] = $18
	}
	count($4, $1)
	count($4, "all")
	count("both", $1)
	count("both", "all")
}

function mean(x, d) { return d ? sprintf("%.6f", x/d) : "" }

END {
	if (bad) exit 2
	for (b in files) {
		split(b, s, SUBSEP)
		if (files[b] != 1 || rows[b] != rows[s[1],"encoder"]) fail("incomplete comparison")
	}
	if (!size || batches != ARGC - 1) fail("empty comparison or missing results")
	for (i = 1; i <= size; i++) {
		k = keys[i]
		split(k, p, SUBSEP)
		print p[1],p[2],p[3],n[k],pass[k]+0,slips[k]+0,exits[k]+0,amps[k]+0,adc[k]+0,angles[k]+0,wrong[k]+0,fin[k]+0,mean(err[k],fin[k]),worst[k]+0,peak[k]+0,pairs[k]+0,mean(theirs[k],pairs[k]),mean(ours[k],pairs[k]),wins[k]+0,mean(torque_err[k],ref_n[k]),mean(iq[k],fin[k])
	}
}
