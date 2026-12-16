# Acceptance of the reduced model against held-out field solutions.
# Bound both overall transfer error and the much smaller polarity signal.
function report() {
	if (!n) {fail=1; return}
	if (ac) {
		printf "%s: Y %.3f%% rms, %.3f%% max, saliency %.3f uH rms, polarity %.2f%% relative rms\n",\
			file,100*sqrt(y/n),100*peak,sqrt(gap/n),100*sqrt(bias/ref)
		if (n!=270 || k!=30 || y/n>.01^2 || peak>.03 || gap/n>1 || bias/ref>.25^2) fail=1
	} else {
		printf "%s: I %.3f A, Ldd/Lqq/Ldq %.3f/%.3f/%.3f uH, torque %.3f Nm rms\n",\
			file,sqrt(i/n),sqrt(d/n),sqrt(q/n),sqrt(x/n),sqrt(t/n)
		if (n!=143 || i/n>.1^2 || d/n>1 || q/n>1 || x/n>1 || t/n>.05^2) fail=1
	}
}
FNR==1 {
	if (NR>1) report()
	file=FILENAME
	sub(/^.*\//,"",file)
	ac=(file ~ /-response.csv$/)
	n=k=i=d=q=x=t=y=gap=peak=bias=ref=0
	next
}
{
	if ($0 ~ /[Nn][Aa][Nn]|[Ii][Nn][Ff]/) fail=1
	n++
	if (ac) {
		if (NF!=9) fail=1
		if ($5>peak) peak=$5
		y+=$5^2
		gap+=($6-$7)^2
		if ($2==5 && $3==0) {
			if ($8*$9<=0) fail=1
			k++
			bias+=($8-$9)^2
			ref+=$8^2
		}
	} else {
		if (NF!=13 || !$4) fail=1
		i+=$5^2; d+=$6^2; q+=$7^2; x+=$8^2; t+=$9^2
	}
}
END {report(); exit fail}
