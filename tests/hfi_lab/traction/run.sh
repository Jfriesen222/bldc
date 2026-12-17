#!/bin/sh
# Run from tests/hfi_lab. No hardware. One make job and one simulation at a time.
set -eu
build=${BUILD:-../../build/hfi_lab/native}
out=${1:-$build/traction-results}
mkdir -p "$out"
make -s -j1 BUILD="$build" both sensorless
make -s -j1 BUILD="$build/low" LOW=1 sensorless
motors=$(awk -F, 'NR>1 {print $1}' traction/fit.csv | paste -sd ' ' -)
pattern=$(printf '%s' "$motors" | tr ' ' '|')
"$build/lab" limits > "$out/limits.csv"

# study.awk supplies nominal rate ratios (1 and 4/3) at each motor's own f_zv.
for rate in 30000 40000; do
	awk -v motors="$motors" -v hz="$rate" -v shared=1 -f study.awk
done > "$out/margin.plan"
awk -v motors="$motors" -v hz=30000 -v shared=1 -v noise=bench -f study.awk > "$out/peak.plan"
awk -v motors="$pattern" -f sensorless.awk "$out/limits.csv" > "$out/observer.plan"

# Export the individual detector measurements as well as the campaign scores.
awk '{print $1,"new hold",$2,$3+1,$5,1,0,1,.3,$4,0,0,0,0,0,0,0,0,0,0,$3,0,16}' \
	"$out/margin.plan" > "$out/detect.in"
simulate() {
	env -i PATH="$PATH" MOTOR_ERR=.5 SUB=1 SLICES=3 "$@"
}
for side in phase low; do
	b="$build"
	test "$side" = phase || b="$build/low"
	echo "$side HFI"
	simulate WIZARD=1.25 DRAG=.006 "$b/lab" detect < "$out/detect.in" > "$out/$side-detect.csv"
	simulate WIZARD=1.25 DRAG=.006 "$b/lab" margin < "$out/margin.plan" > "$out/$side-hfi.csv"
	simulate DRAG=.006 "$b/lab" study < "$out/peak.plan" > "$out/$side-peak.csv"
	echo "$side ordinary sensorless"
	simulate WIZARD=1.25 "$b/sensorless" identify < "$out/observer.plan" > "$out/$side-identify.csv"
	awk -f sensorless.awk "$out/$side-identify.csv" > "$out/$side-drive.in"
	for recipe in encoder fitted matched stock; do
		simulate WIZARD=1.25 "$b/sensorless" run "$recipe" < "$out/$side-drive.in" > "$out/$side-$recipe.csv"
	done
done
awk -f sensorless_report.awk "$out/phase-encoder.csv" "$out/phase-fitted.csv" \
	"$out/phase-matched.csv" "$out/phase-stock.csv" "$out/low-encoder.csv" "$out/low-fitted.csv" \
	"$out/low-matched.csv" "$out/low-stock.csv" > "$out/observer.csv"
awk -F, '$1=="both" && $2=="all" {print "ordinary sensorless", $3, $5 "/" $4, "drives passed"}' "$out/observer.csv"
awk -F, 'FNR>1 {n++; ok+=$32; refused+=$9!=0; outside+=$29!=0}
	END {print "HFI", ok "/" n, "drives passed,", refused, "blocked by calibration,", outside, "drive map exits"}' \
	"$out/phase-hfi.csv" "$out/low-hfi.csv"
awk -f traction/report.awk "$out"/phase-detect.csv "$out"/low-detect.csv \
	"$out"/phase-hfi.csv "$out"/low-hfi.csv "$out"/phase-peak.csv "$out"/low-peak.csv \
	"$out"/phase-identify.csv "$out"/low-identify.csv "$out"/observer.csv > "$out/summary.csv"
