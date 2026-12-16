# Independent static current, torque, high-frequency response and d-bias gap.
function review() {
	if (!n) bad = 1
	else if (ac) {
		if (n!=270 || pos!=30 || zeros!=30) {bad = 1; return}
		if (transfer > n*.025^2 || gap > pos*4^2 || bias > pos*7^2) bad = 1
		printf "%s  AC RMS %.2f%%, no-load gap RMS %.2f uH, d-bias RMS %.2f uH\n", \
			name, 100*sqrt(transfer/n), sqrt(gap/pos), sqrt(bias/pos)
	} else {
		if (n!=247 || e[5]>n*.45^2 || e[9]>n*.06^2) bad = 1
		for (i=6;i<=8;i++) if (e[i]>n*4^2) bad = 1
		printf "%s  RMS current %.4f A, Ld/q/dq %.3f/%.3f/%.3f uH, torque %.4f Nm\n", \
			name,sqrt(e[5]/n),sqrt(e[6]/n),sqrt(e[7]/n),sqrt(e[8]/n),sqrt(e[9]/n)
	}
}
FNR==1 {
	if (NR>1) review()
	name = FILENAME
	ac = ($4=="hz")
	n = transfer = gap = bias = zeros = pos = 0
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
			if ($8*$9<=0) bad=1
			bias += ($9-$8)^2
			pos++
		}
	} else {
		if (NF!=13 || !$4 || !($5>=0 && $5<5)) bad=1
		for (i=5;i<=9;i++) e[i]+=$i*$i
	}
}
END {review(); exit bad}
