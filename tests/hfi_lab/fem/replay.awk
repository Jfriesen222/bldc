# Recover the exact failed native jobs after commissioning. Keep the
# calibrated invert bit, which the paired study CSV does not print.
BEGIN {
	FS="[ ,]+"
}
FILENAME==ARGV[1] {
	n++
	for (i=1;i<=NF;i++) j[n,i]=$i
	next
}
FNR==1 {next}
FILENAME==ARGV[2] {ld[FNR-1]=$8; lq[FNR-1]=$9; next}
FILENAME==ARGV[3] {invert[FNR-1]=$7; next}
{
	k=int((FNR-2)/16)+1
	t=int((FNR-2)%16/2)
	if ($6!=j[k,3]+10+t || $2!=j[k,1]) exit 2
	if ($7 || $17) next
	print $2,$4,$5,$3,$6,j[k,7+3*t],j[k,8+3*t],j[k,9+3*t],"1 .3",j[k,4],$8,($4=="new"?invert[k]:0),$9,$10,ld[k],lq[k],"0 0 0 0",j[k,3],"0 16"
}
