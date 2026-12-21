# Average over a period using T(-theta,0,iq) = -T(theta,0,-iq).
FNR==1 {next}
{
	w=($1==0 || $1==30) ? .5 : 1
	if (!$2 && !$3) {
		p += w*$4
		d += w*$6
		q += w*$7
		if ($13*$13>c) c=$13*$13
		n+=w
	}
	if (!$2 && ($3==32 || $3==-32)) {
		t += w*$13*$3/32
		d32 += w*$6
		q32 += w*$7
		if ($6>$7) reverse++
		m+=w
	}
}
END {
	if (n!=18 || m!=36) exit 1
	kv=60/(2*atan2(0,-1)*sqrt(3)*88*p/n)
	printf "%.4f mWb, %.3f wheel rpm/V, %.2f/%.2f uH, max cogging %.4f Nm\n",p*1e3/n,kv,d*1e6/n,q*1e6/n,sqrt(c)
	printf "32 A mean torque %.3f Nm, %.2f/%.2f uH, Ld>Lq at %d/38 points\n",t/m,d32*1e6/m,q32*1e6/m,reverse
}
