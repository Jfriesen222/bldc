# Model-reduction tolerances. Physical uncertainty is separate.
function report(   i) {
	if (!n) { failed=1; return }
	for (i=5; i<=9; i++) e[i]=sqrt(e[i]/n)
	# Relative to the approximate no-load mean inductance in microhenry.
	base = name ~ /g30_wide/ ? 310 : name ~ /g30_fast/ ? 150 : 200
	if (ac) {
		printf "%s  Y RMS %.3f%%, peak %.3f%%, Lq-Ld RMS %.3f uH, polarity RMS %.3f uH\n", \
			name, 100*e[5], 100*peak, e[6], sqrt(polarity/30)
		printf "  signed gap disagreements %d/%d, worst gap error %.3f uH\n", sign, n, worst
		if (n != 270 || e[5] > .015 || peak > .03 || e[6] > .01*base || nbias != 30 || polarity > 30*(.01*base)^2) failed=1
	} else {
		printf "%s  RMS current %.4f A, Ld/q/dq %.4f/%.4f/%.4f uH, torque %.4f Nm\n", \
			name, e[5], e[6], e[7], e[8], e[9]
		if (n != 143 || e[5] > .05 || e[6] > .01*base || e[7] > .01*base || e[8] > .01*base || e[9] > .05) failed=1
	}
}
FNR == 1 {
	if (NR>1) report()
	name=FILENAME
	sub(/^.*\//,"",name)
	ac=(name ~ /-response.csv$/)
	n=peak=polarity=nbias=sign=worst=0
	for (i=5; i<=9; i++) e[i]=0
	next
}
{
	if ($0 ~ /[Nn][Aa][Nn]|[Ii][Nn][Ff]/) failed=1
	n++
	if (ac) {
		if (NF != 9) failed=1
		if ($5>peak) peak=$5
		e[5]+=$5*$5
		e[6]+=($6-$7)^2
		if ($6*$7<=0) sign++
		if (sqrt(($6-$7)^2)>worst) worst=sqrt(($6-$7)^2)
		if ($2==5 && $3==0) {
			if ($8*$9<=0) failed=1
			polarity+=($8-$9)^2
			nbias++
		}
	} else {
		if (NF != 13 || !$4) failed=1
		for (i=5; i<=9; i++) e[i]+=$i*$i
	}
}
END { report(); exit failed }
