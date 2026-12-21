#!/bin/sh
# Repeat calibration as well as the drives on the fitted observer's
# three failing cases. The virtual encoder sees identical commands.
set -eu
build=${1:?expected build directory}
out=$build/field/peaks
mkdir -p "$out"
awk '$1=="ec4_30" || $1=="gl35" || $1=="takuma_v1"' "$build/field/observer.plan" >"$out/observer.plan"
simulate() {
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=4 SLICES=16 "$@"
}
for side in phase low; do
	bin=$build
	if [ "$side" = low ]; then bin=$build/low; fi
	simulate "$bin/sensorless" identify <"$out/observer.plan" >"$out/$side-cal.csv"
	awk -f sensorless.awk "$out/$side-cal.csv" >"$out/$side.in"
	for method in encoder fitted; do
		simulate "$bin/sensorless" run "$method" <"$out/$side.in" >"$out/$side-$method.csv"
	done
done
awk -f sensorless_report.awk "$out/phase-encoder.csv" "$out/phase-fitted.csv" \
	"$out/low-encoder.csv" "$out/low-fitted.csv" >"$out/observer.csv"
awk -f field/paired.awk "$out/phase-encoder.csv" "$out/phase-fitted.csv" \
	"$out/low-encoder.csv" "$out/low-fitted.csv" >"$out/paired.csv"
