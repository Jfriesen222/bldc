BEGIN {
	FS = OFS = ","
	print "layout,motor,planned,pass,blocked,aborted,peak_ge_90,peak_gt_120,adc_stops,completed,mean_rms_deg,max_current_pu"
}
function add(side,motor,    key) {
	key=side SUBSEP motor
	if (!(key in planned)) keys[++n]=key
	planned[key]++
	pass[key]+=$32
	blocked[key]+=($9!=0)
	aborted[key]+=$28
	slip[key]+=($18>=90)
	peak[key]+=($19>1.2)
	adc[key]+=($30 || $31)
	if (!$9 && !$28) {
		complete[key]++
		rms[key]+=$17
	}
	if ($19>high[key]) high[key]=$19
}
FNR==1 {
	if ($1!="shunts" || $32!="pass") {bad=1; exit 2}
	next
}
{
	if (NF!=32 || $29 || ($1!="phase" && $1!="low") || seen[$1,$2,$5]++) {bad=1; exit 2}
	add($1,$2)
	add($1,"all")
	add("both",$2)
	add("both","all")
}
END {
	if (bad || !n) exit 2
	for(i=1;i<=n;i++) {
		k=keys[i]
		split(k,p,SUBSEP)
		print p[1],p[2],planned[k],pass[k],blocked[k],aborted[k],slip[k],peak[k],adc[k],complete[k]+0, \
			complete[k]?sprintf("%.6f",rms[k]/complete[k]):"",high[k]+0
	}
}
