# Average the fine current-driven solution over a full period using
# T(-theta,0,iq) = -T(theta,0,-iq), including cogging and ripple.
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
	if (!$2 && ($3==60 || $3==-60)) {
		t += w*$13*$3/60
		d60 += w*$6
		q60 += w*$7
		if ($6>$7) reverse++
		m+=w
	}
}
END {
	if (n!=18 || m!=36) exit 1
	kv=60/(2*atan2(0,-1)*sqrt(3)*4*21.9*p/n)
	printf "%.4f mWb, %.3f crank rpm/V, %.2f/%.2f uH, max cogging %.3f Nm\n",p*1e3/n,kv,d*1e6/n,q*1e6/n,sqrt(c)
	printf "60 A mean torque %.3f Nm, %.2f/%.2f uH, Ld>Lq at %d/38 points\n",t/m,d60*1e6/m,q60*1e6/m,reverse
}
