# Reapply the latched timer values from an independent, voltage-driven
# transient field solution. Only the reduced plant receives the rotor angle.
BEGIN {FS=","}
NR==FNR {
	if (FNR == 1) next
	if ($1 != n || NF != 18) exit 2
	d[n]=$4
	q[n]=$5
	torque[n]=$6
	n++
	if ($10) {
		if (!active) start=$2
		active++
		sq+=$8*$8
	}
	next
}
FNR==1 {FS=" "; next}
{
	if (NF != 4 || $4 || k>=n) exit 2
	amps+=($1-d[k])^2+($2-q[k])^2
	nm+=($3-torque[k])^2
	k++
}
END {
	if (n!=720 || k!=n || !active) exit 2
	printf "Recorded FE loop, acquired at %.2f ms, %.3f electrical deg RMS\n", start, sqrt(sq/active)
	printf "C replay, %d ticks, %.4f A vector RMS, %.5f Nm RMS\n", k, sqrt(amps/n), sqrt(nm/n)
	if (sqrt(amps/n)>.17 || sqrt(nm/n)>.02) exit 1
}
