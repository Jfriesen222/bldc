# Report polarity disagreements even when the effect is below the fit error.
function review() {
	if (!n) bad = 1
	else if (ac) {
		if (n!=270 || pos!=30 || zeros!=30) {bad = 1; return}
		printf "%s  Y RMS %.3f%%, Lq-Ld RMS error %.5f uH, d-bias RMS error %.5f uH (signal %.5f uH), %d/30 sign misses\n", \
			name,100*sqrt(transfer/n),sqrt(gap/zeros),sqrt(bias/pos),sqrt(signal/pos),miss
		if (transfer>n*.025^2 || gap>zeros*.065^2 || bias>pos*.02^2) bad=1
	} else {
		printf "%s  RMS current %.4f A, Ld/q/dq %.4f/%.4f/%.4f uH, torque %.5f Nm\n", \
			name,sqrt(e[5]/n),sqrt(e[6]/n),sqrt(e[7]/n),sqrt(e[8]/n),sqrt(e[9]/n)
		if (n!=247 || e[5]>n*.8^2 || e[9]>n*.006^2) bad = 1
		for (i=6;i<=8;i++) if (e[i]>n*.06^2) bad = 1
	}
}
FNR==1 {
	if (NR>1) review()
	name = FILENAME
	ac = ($4=="hz")
	n = transfer = gap = bias = zeros = pos = signal = miss = 0
	for (i=5;i<=9;i++) e[i]=0
	next
}
{
	n++
	if (ac) {
		if (NF!=9 || !($5>=0 && $5<1)) bad=1
		transfer += $5*$5
		if (!$2 && !$3) { gap += ($7-$6)^2; zeros++ }
		if ($2==5 && !$3) {
			if ($8*$9<=0) miss++
			bias += ($9-$8)^2
			signal += $8*$8
			pos++
		}
	} else {
		if (NF!=13 || !$4 || !($5>=0 && $5<5)) bad=1
		for (i=5;i<=9;i++) e[i]+=$i*$i
	}
}
END {review(); exit bad}
