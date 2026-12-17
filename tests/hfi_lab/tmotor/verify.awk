# Reduction error, separate from the uncertainty in the physical machines.
function summarize(   i, ir, lr, tr) {
	if (!n) { bad=1; return }
	if (ac) {
		if (n!=270 || nb!=15) { bad=1; return }
		printf "%s  Y RMS %.3f%%, peak %.3f%%, gap RMS %.3f uH (%d/%d sign changes), bias RMS %.3f uH (%d/%d sign changes)\n", \
			name,100*sqrt(y/n),100*peak,sqrt(gap/n),flips,n,sqrt(bias/nb),wrong,nb
		# Use the G30 matrix tolerances and require correct signed bias.
		if (y/n>.015^2 || peak>.03 || wrong) bad=1
	} else {
		if (n!=(fine ? 144 : 156) || !(ibase>0 && lbase>0 && tbase>0)) { bad=1; return }
		ir=sqrt(e[5]/ibase)
		lr=sqrt((e[6]+e[7]+2*e[8])/lbase)
		tr=sqrt(e[9]/tbase)
		printf "%s  RMS I %.4f A (%.3f%%), Ld/q/dq %.4f/%.4f/%.4f uH (%.3f%%), T %.4f Nm (%.3f%%)\n", \
			name,sqrt(e[5]/n),100*ir,sqrt(e[6]/n),sqrt(e[7]/n),sqrt(e[8]/n),100*lr,sqrt(e[9]/n),100*tr
		if (!fine && (ir>.005 || lr>.02 || tr>.04)) bad=1
	}
}
FNR==1 {
	if (NR>1) summarize()
	name=FILENAME
	sub(/^.*\//,"",name)
	ac=name ~ /-response.csv$/
	fine=name ~ /-fine.csv$/
	n=nb=peak=y=bias=gap=flips=wrong=ibase=lbase=tbase=0
	for (i=5; i<=9; i++) e[i]=0
	next
}
{
	for (i=1;i<=NF;i++) if ($i !~ /^[-+]?[0-9]+(\.[0-9]+)?([eE][-+]?[0-9]+)?$/) bad=1
	n++
	if (ac) {
		if (NF!=9) bad=1
		y+=$5^2
		if ($5>peak) peak=$5
		gap+=($6-$7)^2
		flips+=($6*$7<=0)
		if ($2==5 && !$3) {
			nb++
			bias+=($8-$9)^2
			wrong+=($8*$9<=0)
		}
	} else {
		if (NF!=13 || !$4) bad=1
		for (i=5;i<=9;i++) e[i]+=$i^2
		ibase+=$2^2+$3^2
		lbase+=$11^2+$12^2+2*$13^2
		tbase+=$10^2
	}
}
END {summarize(); exit bad}
