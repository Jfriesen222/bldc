#!/bin/sh
# Replay the detection and commissioning stages to retain diagnostics.
# Refit the prop only after calibration. Include a true-angle control.
set -eu
lab=$1 plan=$2 out=$3
awk '{print $1,"new hold",$2,$3+1,$5,"0 0 1 .3",$4,"0 0 0 0 0 0 0 0 0 0",$3,"0 16"}' "$plan" >"$out-detect.plan"
"$lab" detect <"$out-detect.plan" >"$out-detect.csv"
awk 'NR==FNR {angle[NR]=$6; f[NR]=$4; next}
	FNR>1 {i=FNR-1; print $1,"new hold",$2,$3+1,angle[i],"0 0 1 .3",f[i],"0 0 0 0",$8,$9,"0 0 0 0",$3-1,"0 16"}' \
	"$plan" FS=, "$out-detect.csv" >"$out-cal.plan"
"$lab" cal <"$out-cal.plan" >"$out-cal.csv"
awk 'NR==FNR {f[NR]=$11; d[NR]=$16; q[NR]=$17; next}
	FNR>1 {
		i=FNR-1
		for (k=0; k<3; k++) {
			if (k==0 && $5) continue
			method=k==0?"new":k==1?"v4":"encoder"
			print $1,method,"prop",$2,$3+16,$4,(i%2?.025:-.025),"0 1 .3",f[i],\
				(k==0?$6:0),(k==0?$7:0),(k==0?$8:0),(k==0?$9:0),d[i],q[i],"0 0 0 0",$3-2,"0 16"
		}
	}' "$out-cal.plan" FS=, "$out-cal.csv" >"$out-prop.plan"
"$lab" ride <"$out-prop.plan" >"$out-ride.csv"
awk -F, 'NR==1 {print $0 ",before_erpm"; next}
	$1=="#prop" {speed=$2; next}
	{print $0 "," (speed+0); speed=0}' "$out-ride.csv" >"$out-prop.csv"
awk -F, 'NR==1 {for(i=1;i<=NF;i++) col[$i]=i; next}
	{n[$2]++}
	!$12 && $15<=15 && $30<=1.2*$(col["rated"]) && $7*$NF>0 && $7*$(col["last_erpm"])<0 {pass[$2]++}
	END {
		if (n["encoder"]!=6 || n["v4"]!=6) exit 1
		printf "Prop passes per 6 planned including refusals: new %d, v4 %d, encoder %d\n", pass["new"],pass["v4"],pass["encoder"]
	}' "$out-prop.csv"
