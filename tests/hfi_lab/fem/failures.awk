# Check the repeat against the scored result, then categorize by
# observed state. These labels say where it failed, not a causal proof.
BEGIN {FS=","}
FNR==1 {next}
FILENAME==ARGV[1] {
	if ($7 || $17) next
	rms[$4,$6]=$12
	n++
	next
}
{
	if (!(($2,$5) in rms) || ($15-rms[$2,$5])^2 > .000001) exit 2
	k++
	g=$44?"domain":$13<0?"no_lock":$12?"abort":$14^2>8100?"pole":$19>0?"lost":$30>1.2*$69?"current":"angle"
	print $1,$2,$3,$4,$5,g,$13,$14,$15,$19,$39,$40,$41,$44,$29
}
END {if(k!=n) exit 2}
