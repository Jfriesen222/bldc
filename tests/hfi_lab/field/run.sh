#!/bin/sh
# Run from tests/hfi_lab. Use a different absolute BUILD directory for each
# variant. The makefiles track source edits but not changes of CC flags.
set -eu
build=${1:?usage: sh field/run.sh /absolute/build}
case "$build" in /*) ;; *) echo 'Expected an absolute build path' >&2; exit 2 ;; esac
mkdir -p "$build"
make -j1 BUILD="$build" both sensorless
make -j1 BUILD="$build/low" LOW=1 sensorless
out=$build/field
mkdir -p "$out"
"$build/lab" limits >"$out/limits.csv"
motors=$(awk -F'"' '/^FIELD_ROW\("/{print $2}' field/models.inc | paste -sd ' ' -)
for hz in 30000 40000; do
	awk -v motors="$motors" -v hz="$hz" -v shared=1 -f study.awk
done >"$out/margin.plan"
awk -v motors="$(echo "$motors" | tr ' ' '|')" -f sensorless.awk "$out/limits.csv" >"$out/observer.plan"
awk '$2=="bench" && $4==1 {print $1,"new hold bench",$3+1,$5,"1 0 1 .3 1"}' "$out/margin.plan" >"$out/detect.plan"
simulate() {
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 "$@"
}
for side in phase low; do
	bin=$build
	if [ "$side" = low ]; then bin=$build/low; fi
	p=$out/$side
	mkdir -p "$p"
	echo "$side detector"
	simulate env DRAG=.006 "$bin/lab" detect <"$out/detect.plan" >"$p/detect.csv"
	echo "$side HFI"
	simulate env DRAG=.006 "$bin/lab" margin <"$out/margin.plan" >"$p/hfi.csv"
	echo "$side sensorless"
	simulate "$bin/sensorless" identify <"$out/observer.plan" >"$p/cal.csv"
	awk -f sensorless.awk "$p/cal.csv" >"$p/drives.in"
	for method in encoder fitted stock matched; do
		simulate "$bin/sensorless" run "$method" <"$p/drives.in" >"$p/$method.csv"
	done
done
awk -f sensorless_report.awk "$out"/phase/encoder.csv "$out"/phase/fitted.csv "$out"/phase/stock.csv \
	"$out"/phase/matched.csv "$out"/low/encoder.csv "$out"/low/fitted.csv "$out"/low/stock.csv \
	"$out"/low/matched.csv >"$out/observer.csv"
sh field/check.sh "$build"
sh field/report.sh "$build"
