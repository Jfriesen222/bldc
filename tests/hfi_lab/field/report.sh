#!/bin/sh
set -eu
build=${1:?expected build directory}
out=$build/field
awk -f field/hfi.awk "$out/phase/hfi.csv" "$out/low/hfi.csv" >"$out/hfi.csv"
awk -F, '
	BEGIN { OFS=","; print "layout,motor,assemblies,accepted,pulsed,blocked_drives" }
	FNR==1 { nfile++; next }
	{
		if (NF!=20 || $13<0 || $13>7) exit 2
		layout=(nfile==1 ? "phase" : "low")
		for(i=0;i<2;i++) for(j=0;j<2;j++) {
			key=(i?"both":layout) SUBSEP (j?"all":$1)
			if (!(key in n)) names[++nn]=key
			n[key]++; accepted[key]+=($13==0); pulsed[key]+=$14
		}
	}
	END {
		for(i=1;i<=nn;i++) {
			k=names[i]
			split(k,s,SUBSEP)
			print s[1],s[2],n[k],accepted[k],pulsed[k],12*(n[k]-accepted[k])
		}
	}
' "$out/phase/cal.csv" "$out/low/cal.csv" >"$out/cal.csv"
for side in phase low; do
	p=$out/$side
	awk 'END {exit NR!=865}' "$p/hfi.csv"
	awk 'END {exit NR!=55}' "$p/cal.csv"
	awk -F, 'NR==FNR {if (FNR>1 && !$13) n+=12; next} END {exit FNR!=n+1}' "$p/cal.csv" "$p/fitted.csv"
done
awk -f field/paired.awk "$out/phase/encoder.csv" "$out/phase/fitted.csv" \
	"$out/low/encoder.csv" "$out/low/fitted.csv" >"$out/paired.csv"
