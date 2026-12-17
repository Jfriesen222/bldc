# Read the two layouts together. Keep calibration refusal counts separate
# from map exits during drives. An accepted HFI calibration feeds eight starts.
BEGIN {
	FS = OFS = ","
	print "motor,detect_n,detect_ld_uH,detect_lq_uH,hfi_cal_ok,hfi_cal_n,hfi_pass,hfi_n,hfi_drive_exits,peak_new,peak_v4,peak_each_n,flux_cal_ok,flux_cal_n,fitted,matched,stock,encoder,per_method_n,fitted_exits"
}
FNR == 1 { next }
FILENAME ~ /-detect.csv$/ {
	if (!($8 > 0 && $9 >= $8)) { print "Invalid detector output" > "/dev/stderr"; bad = 1 }
	if (!det[$1]++) name[++count] = $1
	d[$1] += 1.e6 * $8
	q[$1] += 1.e6 * $9
}
FILENAME ~ /-hfi.csv$/ {
	n[$2]++
	valid[$2] += !$9
	pass[$2] += $32
	exits[$2] += $29
}
FILENAME ~ /-peak.csv$/ {
	peak[$2,$4] += $17
	if ($4 == "new") pn[$2]++
}
FILENAME ~ /-identify.csv$/ {
	accepted[$1] += !$13
	total[$1]++
}
FILENAME ~ /observer.csv$/ && $1 == "both" {
	nrun[$2] = $4
	score[$2,$3] = $5
	if ($3 == "fitted") outside[$2] = $7
}
END {
	for (i = 1; i <= count; i++) {
		m = name[i]
		if (n[m] != det[m]*8 || nrun[m]+0 != accepted[m]*12 || total[m] == 0 || pn[m] == 0) {
			print "Incomplete run for " m > "/dev/stderr"
			bad = 1
		}
		print m,det[m],d[m]/det[m],q[m]/det[m],valid[m]/8,n[m]/8,pass[m],n[m],exits[m],peak[m,"new"],peak[m,"v4"],pn[m],accepted[m],total[m],score[m,"fitted"]+0,score[m,"matched"]+0,score[m,"stock"]+0,score[m,"encoder"]+0,nrun[m]+0,outside[m]+0
	}
	if (!count || bad) exit 1
}
