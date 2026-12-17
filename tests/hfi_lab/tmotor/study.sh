#!/bin/sh
# Reproduce both current layouts on fixed assemblies, including refusals.
set -eu
b=$1
motors=$2
out=$b/tmotor
export LC_ALL=C
mkdir -p "$out"

hfi_run() {
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 "$lab" "$@"
}

observer_run() {
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 "$observer" "$@"
}

for hz in 30000 40000; do
	awk -v hz="$hz" -v motors="$motors" -f study.awk
done >"$out/hfi.plan"
awk '{print $1,"new hold",$2,$3+1,$5,"0 0 1 .3",$4,"0 0 0 0 0 0 0 0 0 0",$3,"0 16"}' \
	"$out/hfi.plan" >"$out/detect.plan"

# Filter after assigning assembly IDs to keep the full observer seeds.
"$b/lab" limits >"$out/limits.csv"
awk -f sensorless.awk "$out/limits.csv" >"$out/all.plan"
awk -v motors="$motors" 'BEGIN {n=split(motors,m); for (i=1;i<=n;i++) ok[m[i]]=1}
	ok[$1] {print; rows++} END {if (rows!=6*n) exit 1}' "$out/all.plan" >"$out/observer.plan"

for side in phase low; do
	case $side in
	phase) lab=$b/lab; observer=$b/sensorless ;;
	low) lab=$b/lab_low; observer=$b/low/sensorless ;;
	esac
	p=$out/$side
	echo "$side inductance detection and free-shaft fit"
	hfi_run detect <"$out/detect.plan" >"$p-detect.csv"
	awk 'NR==FNR {angle[NR]=$6; f[NR]=$4; next}
		FNR>1 {
			if (!($8>0 && $9>=$8 && $9<1)) exit 1
			i=FNR-1
			print $1,"new hold",$2,$3+1,angle[i],"0 0 1 .3",f[i],"0 0 0 0",$8,$9,"0 0 0 0",$3-1,"0 16"
		}' "$out/hfi.plan" FS=, "$p-detect.csv" >"$p-cal.plan"
	hfi_run cal <"$p-cal.plan" >"$p-cal.csv"

	# Refit the prop after calibration and start from a third angle.
	awk 'FNR==1 {file++}
		file==1 {f[NR]=$4; a[NR]=$7; load[NR]=.08*$8; next}
		file==2 {d[FNR-1]=$8; q[FNR-1]=$9; next}
		FNR>1 {
			i=FNR-1
			for (k=0;k<3;k++) {
				if (!k && $5) continue
				method=k==0?"new":k==1?"v4":"encoder"
				print $1,method,"prop",$2,$3+16,a[i],load[i],"0 1 .3",f[i], \
					(k?0:$6),(k?0:$7),(k?0:$8),(k?0:$9),d[i],q[i],"0 0 0 0",$3-2,"0 16"
			}
		}' "$out/hfi.plan" FS=, "$p-detect.csv" "$p-cal.csv" >"$p-prop.plan"
	echo "$side propeller reversals and HFI margin trials"
	hfi_run ride <"$p-prop.plan" >"$p-ride.csv"
	awk -F, 'NR==1 {print $0 ",before_erpm"; next}
		$1=="#prop" {speed=$2; next}
		{print $0 "," (speed+0); speed=0}' "$p-ride.csv" >"$p-prop.csv"
	hfi_run margin <"$out/hfi.plan" >"$p-margin.csv"

	echo "$side running sensorless dynamometer trials"
	observer_run identify <"$out/observer.plan" >"$p-identify.csv"
	awk -f sensorless.awk "$p-identify.csv" >"$p-drive.in"
	awk -v fast=1 -f sensorless.awk "$p-identify.csv" >"$p-fast.in"
	for method in encoder fitted stock matched; do
		observer_run run "$method" <"$p-drive.in" >"$p-$method.csv"
		observer_run fast "$method" <"$p-fast.in" >"$p-fast-$method.csv"
	done
	awk -v side="$side" -v motors="$motors" -f tmotor/summary.awk \
		stage=detect "$p-detect.csv" stage=cal "$p-cal.csv" stage=prop "$p-prop.csv" \
		stage=margin "$p-margin.csv" stage=identify "$p-identify.csv" stage=drive "$p-fitted.csv" \
		stage=fast "$p-fast-fitted.csv" >"$p-summary.csv"
	cat "$p-summary.csv"
done

for speed in "" "fast-"; do
	phase=$out/phase-$speed
	low=$out/low-$speed
	awk -f sensorless_report.awk "${phase}encoder.csv" "${phase}fitted.csv" "${phase}stock.csv" \
		"${phase}matched.csv" "${low}encoder.csv" "${low}fitted.csv" "${low}stock.csv" \
		"${low}matched.csv" >"$out/${speed}observer.csv"
	echo "${speed}observer"
	awk -F, 'NR==1 || ($1=="both" && $2=="all")' "$out/${speed}observer.csv"
done
