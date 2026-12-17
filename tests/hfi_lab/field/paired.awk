# Compare current peaks to the matched virtual encoder. Read each encoder
# file before its fitted counterpart. sensorless_report.awk checks stimuli.
BEGIN {
	FS=OFS=","
	print "motor,drives,high_current,shared_with_encoder,adc_below_threshold"
}
FNR==1 {next}
{
	k=$4 SUBSEP FNR
	if ($7=="encoder") {
		encoder[k]=($23>1.2)
	} else if ($7=="fitted") {
		if (!(k in encoder)) exit 2
		if (!($1 in n)) names[++size]=$1
		n[$1]++
		high[$1]+=($23>1.2)
		both[$1]+=($23>1.2 && encoder[k])
		missed[$1]+=($23>1.2 && $35<=1.2)
	}
}
END {
	for(i=1;i<=size;i++) {
		key=names[i]
		print key,n[key],high[key],both[key],missed[key]
	}
}
