#!/bin/sh
# For the fitted current breaches, compare the true dq current at each V0
# control instant with both the ADC peak and the switched plant maximum.
set -eu
build=${1:?expected nominal build directory}
out=$build/field
for side in phase low; do
	bin=$build
	if [ "$side" = low ]; then bin=$build/low; fi
	p=$out/$side
	awk -F, 'NR==FNR {if (FNR>1 && $23>1.2) high[FNR-1]=1; next} high[FNR]' \
		"$p/fitted.csv" "$p/drives.in" >"$p/high.in"
	awk -F, 'FNR==1 || $23>1.2' "$p/fitted.csv" >"$p/high.expected"
	tmp=$(mktemp "$p/trace.XXXXXX")
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 "$bin/sensorless" trace fitted \
		<"$p/high.in" >"$p/high.csv" 2>"$tmp"
	cmp "$p/high.csv" "$p/high.expected"
	awk -F, 'BEGIN {OFS=","; print "motor,layout,seed,profile,plant_pu,trigger_pu,adc_pu"}
		NR==FNR {
			if (FNR>1) {
				desc[++n]=$1 OFS $4 OFS $3 OFS $8
				plant[n]=$23; margin[n]=$21; adc[n]=$35
			}
			next
		}
		$1=="time" {k++; next}
		{
			r=sqrt($4*$4+$5*$5)/margin[k]
			if (r>peak[k]) peak[k]=r
		}
		END {
			if (n!=k || !n) exit 2
			for (j=1;j<=n;j++) print desc[j],plant[j],peak[j],adc[j]
		}' "$p/high.csv" "$tmp" >"$p/trigger.csv"
	rm "$tmp"
done
