#!/bin/sh
# Repeat only the models with unknown inductance separation. Filter the
# original plans after generation to preserve all assembly seeds.
set -eu
base=${1:?expected nominal build directory}/field
for scale in 0.25 2; do
	b=$base/gap-$scale
	out=$b/field
	mkdir -p "$out"
	make -j1 BUILD="$b" CC="cc -DFIELD_GAP=$scale" both sensorless
	make -j1 BUILD="$b/low" LOW=1 CC="cc -DFIELD_GAP=$scale" sensorless
	"$b/lab" limits >"$out/limits.csv"
	sh field/check.sh "$b"
	for plan in margin observer; do
		awk '$1=="takuma_v1" || $1=="ro80_lite" || $1=="gl35"' "$base/$plan.plan" >"$out/$plan.plan"
	done
	for side in phase low; do
		bin=$b
		if [ "$side" = low ]; then bin=$b/low; fi
		env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 DRAG=.006 \
			"$bin/lab" margin <"$out/margin.plan" >"$out/$side-hfi.csv"
		env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 \
			"$bin/sensorless" identify <"$out/observer.plan" >"$out/$side-cal.csv"
		awk -f sensorless.awk "$out/$side-cal.csv" >"$out/$side.in"
		for method in encoder fitted; do
			env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 \
				"$bin/sensorless" run "$method" <"$out/$side.in" >"$out/$side-$method.csv"
		done
	done
	awk -f field/hfi.awk "$out/phase-hfi.csv" "$out/low-hfi.csv" >"$out/hfi.csv"
	awk -f sensorless_report.awk "$out/phase-encoder.csv" "$out/phase-fitted.csv" \
		"$out/low-encoder.csv" "$out/low-fitted.csv" >"$out/observer.csv"
done
