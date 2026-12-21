#!/bin/sh
# Matched boards, noise and initial angles for all physical hypotheses.
set -eu
dir=$1/$4/$2-$3
awk -v motors="$2" -v hz="$3" -f study.awk >"$dir.plan"
run() {
	env -i PATH="$PATH" MOTOR_ERR=.5 "$1/$2" "$3"
}
for exe in lab lab_low; do
	out=$dir-$exe
	run "$1" "$exe" study <"$dir.plan" >"$out.csv"
	echo "$2 $3"
	awk -v count=48 -v stock=v4 -f summary.awk "$out.csv"
	awk '{print $1,"new hold",$2,$3+1,$5,"0 0 1 .3",$4,"0 0 0 0 0 0 0 0 0 0",$3,"0 16"}' \
		"$dir.plan" >"$out-detect.plan"
	run "$1" "$exe" detect <"$out-detect.plan" >"$out-detect.csv"
	awk 'FNR==NR {a[NR]=$6; f[NR]=$4; next} FNR>1 {n=FNR-1; print $1,"new hold",$2,$3+1,a[n],"0 0 1 .3",f[n],"0 0 0 0",$8,$9,"0 0 0 0",$3-1,"0 16"}' \
		"$dir.plan" FS=, "$out-detect.csv" >"$out-cal.plan"
	run "$1" "$exe" cal <"$out-cal.plan" >"$out-cal.csv"
	awk -F, 'NR==FNR {if(FNR==1) next; status[$3+8]=$5; if ($15!=0) fail=1; next}
		$4=="new" && $5=="hold" {if (!($6 in status) || status[$6]!=$7) fail=1; ++n} END {exit (fail || n!=6)}' \
		"$out-cal.csv" "$out.csv"
done
