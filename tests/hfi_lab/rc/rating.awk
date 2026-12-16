# Independent, current-driven fine grid. Reflect as (theta,q) -> (-theta,-q).
FNR==1 {next}
{
	if (NF!=13 || !($6>0 && $6*$7>$8*$8) || $10*$10>1e-24 || $11>1e-13) bad=1
	w=($1==0 || $1==30) ? .5 : 1
	if (!$2 && !$3) {
		p += w*$4
		d += w*$6
		q += w*$7
		if ($13*$13>c) c=$13*$13
		n+=w
	}
	if (!$2 && ($3==60 || $3==-60)) {
		t += w*$13*$3/60
		d60 += w*$6
		q60 += w*$7
		if ($6>$7) reverse++
		m+=w
	}
}
END {
	if (bad || n!=18 || m!=36) exit 1
	kv=60/(2*atan2(0,-1)*sqrt(3)*2*p/n)
	printf "%.5f mWb, %.1f rpm/V, %.4f/%.4f uH, max cogging %.5f Nm\n",p*1e3/n,kv,d*1e6/n,q*1e6/n,sqrt(c)
	printf "60 A mean torque %.5f Nm, %.4f/%.4f uH, Ld>Lq at %d/38 points\n",t/m,d60*1e6/m,q60*1e6/m,reverse
	if (kv<2090 || kv>2310 || (t/m/(3*60*p/n)-1)^2>.05^2) exit 1
}
