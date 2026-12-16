# Cover all thirteen angles and eleven current vectors. These limits are
# numerical interpolation tolerances at mesh 2, not motor uncertainties.
function report() {
	if (n != 143) failed = 1
	printf "%s  RMS current %.4f A, Ld/q/dq %.4f/%.4f/%.4f uH, torque %.4f Nm\n", \
		name, sqrt(e[5]/n), sqrt(e[6]/n), sqrt(e[7]/n), sqrt(e[8]/n), sqrt(e[9]/n)
}
FNR == 1 {
	if (NR > 1) report()
	name = FILENAME
	n = 0
	for (i = 5; i <= 9; i++) e[i] = 0
	next
}
{
	if (!$4 || NF != 13) failed = 1
	n++
	for (i = 5; i <= 9; i++) {
		limit = (i == 5 ? .06 : i == 9 ? .05 : .25)
		if (!($i >= -limit && $i <= limit)) failed = 1
		e[i] += $i*$i
	}
}
END {
	if (n) report()
	exit (!n || failed)
}
