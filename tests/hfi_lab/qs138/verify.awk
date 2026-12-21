# Thirteen angles and eleven current vectors in each range. Limits bound
# spline interpolation against the mesh, independently of geometry error.
function report(    j) {
	for (j = 0; j < 2; j++) {
		if (n[j] != 143) failed = 1
		if (!n[j]) continue
		printf "%s %s RMS current %.4f A, Ld/q/dq %.4f/%.4f/%.4f uH, torque %.4f Nm\n", \
			name, (j ? "overload" : "nominal"), sqrt(e[j,5] / n[j]), sqrt(e[j,6] / n[j]), \
			sqrt(e[j,7] / n[j]), sqrt(e[j,8] / n[j]), sqrt(e[j,9] / n[j])
	}
}
FNR == 1 {
	if (NR > 1) report()
	name = FILENAME
	for (j = 0; j < 2; j++) {
		n[j] = 0
		for (i = 5; i <= 9; i++) e[j,i] = 0
	}
	next
}
{
	if ($4 != 1 || NF != 13) failed = 1
	r = ($2*$2 + $3*$3 > 150*150)
	n[r]++
	for (i = 5; i <= 9; i++) {
		limit = (i == 5 ? (r ? .12 : .06) : i == 9 ? (r ? .07 : .05) : .25)
		if (!($i >= -limit && $i <= limit)) failed = 1
		e[r,i] += $i*$i
	}
}
END {
	if (NR) report()
	exit (!NR || failed)
}
