# The field calculation takes three currents as inputs. The motor model
# takes the resulting three fluxes. Keep both rejected and accepted rows.
BEGIN { FS = "[, ]+" }
FNR == 1 && NR == 1 { next }
{
	for (j = 1; j <= NF; j++) {
		if ($j !~ /^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$/) exit 2
	}
}
NR == FNR {
	if (NF != 8) exit 2
	n++
	d[n] = $2
	q[n] = $3
	z[n] = $4
	t[n] = $8
	r = sqrt(($5 - .00416)^2 + $6^2) / .00090
	outside[n] = r > 1.30
	next
}
{
	if (NF != 5 || ++i > n || $5 != (outside[i] || $3^2 > 40^2)) exit 2
	if ($5) next
	if (($1 - d[i])^2 + ($2 - q[i])^2 > 4^2 || ($3 - z[i])^2 > 2.6^2 || ($4 - t[i])^2 > .2^2) exit 2
	dq2 += ($1 - d[i])^2 + ($2 - q[i])^2
	z2 += ($3 - z[i])^2
	t2 += ($4 - t[i])^2
	count++
}
END {
	if (i != n || n != 225 || count < 210) exit 1
	dq = sqrt(dq2 / count)
	iz = sqrt(z2 / count)
	tq = sqrt(t2 / count)
	printf "Closed delta field check  %d/%d inside  %.3f A dq  %.3f A zero sequence  %.4f Nm RMS\n",count,n,dq,iz,tq
	if (!(dq < 1.5 && iz < 1.0 && tq < .06)) exit 1
}
