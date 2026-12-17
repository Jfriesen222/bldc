# Include refused calibrations in the planned HFI and prop denominators.
# Observer trajectories are generated only after successful identification.
BEGIN {
	FS=OFS=","
	n=split(motors,names," ")
	print "layout,motor,mean_ld_uH,mean_lq_uH,peak_detect_pu,cal_ok,cal_exits,margin_ok,margin_exits,prop_new,prop_v4,prop_encoder,prop_exits,observer_fit_ok,observer_runs,fast_runs"
}
function fail() {
	print FILENAME,FNR,"incomplete or inconsistent study" > "/dev/stderr"
	bad=1
	exit 1
}
FNR==1 {
	if (stage=="prop") {
		for (i=1;i<=NF;i++) col[$i]=i
		if (!col["rated"] || !col["last_erpm"] || !col["before_erpm"] || !col["clipped"] || !col["early"]) fail()
	}
	next
}
stage=="detect" {
	if (NF!=14 || !($8>0 && $9>=$8 && $7>0)) fail()
	det[$1]++
	d[$1]+=$8
	q[$1]+=$9
	if ($7>peak[$1]) peak[$1]=$7
}
stage=="cal" {
	if (NF!=15) fail()
	seen[$1]++
	cal[$1]+=!$5
	refused[$3-2]=$5
	cal_out[$1]+=$15
}
stage=="prop" {
	runs[$1,$2]++
	outside[$1]+=$(col["outside"])
	if (!$12 && $15<=15 && !$19 && $30<=1.2*$(col["rated"]) && !$(col["early"]) && !$(col["clipped"]) &&
			$7*$(col["before_erpm"])>0 && $7*$(col["last_erpm"])<0) pass[$1,$2]++
}
stage=="margin" {
	id=$5-10-((FNR-2)%8)
	if (NF!=32 || !(id in refused) || $9!=refused[id] || $1!=side) fail()
	cases[$2]++
	margin[$2]+=$32
	exits[$2]+=$29
}
stage=="identify" {
	if (NF!=20) fail()
	id_runs[$1]++
	observer[$1]+=!$13
	if ($2=="adc10" && !$13) fast_id[$1]++
}
stage=="drive" {drive[$1]++}
stage=="fast" {fast[$1]++}
END {
	if (bad) exit 1
	for (i=1;i<=n;i++) {
		m=names[i]
		if (det[m]!=12 || seen[m]!=12 || cases[m]!=96 || runs[m,"new"]!=cal[m] || runs[m,"v4"]!=12 ||
				runs[m,"encoder"]!=12 || id_runs[m]!=6 || drive[m]!=12*observer[m] || fast[m]!=6*fast_id[m]) fail()
		print side,m,1e6*d[m]/det[m],1e6*q[m]/det[m],peak[m],cal[m],cal_out[m],margin[m],exits[m], \
			pass[m,"new"]+0,pass[m,"v4"]+0,pass[m,"encoder"]+0,outside[m],observer[m],drive[m]+0,fast[m]+0
	}
}
