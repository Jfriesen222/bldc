# Average over three angles, retaining signs. Full spectra in *-spread.csv.
BEGIN {
	OFS=","
	print "motor,case,br,turns,sheet_mm,pm_mWb,ld_uH,lq_uH,gap_uH,bias5_uH,bias20pct_uH"
}
FNR==1 {
	if (NR>1 && rows!=225) bad=1
	rows=0
	name=FILENAME
	sub(/^.*\//,"",name)
	sub(/-spread.csv$/,"",name)
	next
}
{
	if (NF!=16 || !($9>0 && $11>0)) bad=1
	rows++
}
$8==15000 {
	k=name SUBSEP $1
	if (!(k in count)) {
		order[++n]=k
		input[k]=name OFS $1 OFS $2 OFS $3 OFS $4
	}
	count[k]++
	if (!$6) {
		pm[k]+=1e3*$15/3
		d[k]+=1e6*$9/3
		q[k]+=1e6*$11/3
	} else {
		v=($6<0?1:-1)*1e6*$9/3
		if ($6==5 || $6==-5) small[k]+=v
		else large[k]+=v
	}
}
END {
	if (bad || rows!=225 || n!=5*(ARGC-1)) exit 1
	for (i=1;i<=n;i++) {
		k=order[i]
		if (count[k]!=15) exit 1
		print input[k],pm[k],d[k],q[k],q[k]-d[k],small[k],large[k]
	}
}
