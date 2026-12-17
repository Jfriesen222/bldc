#!/bin/sh
# Optional integration sensitivity after make tmotor. Hold the regular
# observer identification fixed. Repeat the full HFI calibration and
# drive for every assembly with a failed margin trial.
set -eu
b=${1:-../../build/hfi_lab/native}
d=$b/tmotor
r=$d/replay
mkdir -p "$r"
for side in phase low; do
	case $side in
	phase) lab=$b/lab; observer=$b/sensorless ;;
	low) lab=$b/lab_low; observer=$b/low/sensorless ;;
	esac
	awk -F, 'NR==FNR {if (FNR>1 && !$32) bad[$5-10-((FNR-2)%8)]=1; next}
		$3 in bad {print}' "$d/$side-margin.csv" FS=" " "$d/hfi.plan" >"$r/$side.plan"
	if test -s "$r/$side.plan"; then
		env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=2 SLICES=8 \
			"$lab" margin <"$r/$side.plan" >"$r/$side-margin.csv"
		awk -F, 'FNR>1 && !$32 {print $0}' "$r/$side-margin.csv"
	fi
	for method in encoder fitted; do
		env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=2 SLICES=8 \
			"$observer" fast "$method" <"$d/$side-fast.in" >"$r/$side-$method.csv"
	done
done
awk -f sensorless_report.awk "$r/phase-encoder.csv" "$r/phase-fitted.csv" \
	"$r/low-encoder.csv" "$r/low-fitted.csv" >"$r/observer.csv"
awk -F, 'NR==1 || ($1=="both" && $2=="all")' "$r/observer.csv"
