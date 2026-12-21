#!/bin/sh
# Check the four non-control models with HFI pole errors or the largest
# pass-rate changes. Keep the same board, angle and noise plan.
set -eu
build=${1:?expected build directory}
out=$build/field
awk '$1=="sting" || $1=="mxus_5t" || $1=="gl35" || $1=="ro80_lite"' "$out/margin.plan" >"$out/refine.plan"
awk '$1=="sting" && $2=="adc5"' "$out/margin.plan" >"$out/sting.plan"
for tag in refine sting; do
	if [ "$tag" = refine ]; then
		sub=2
		slices=8
	else
		sub=4
		slices=16
	fi
	for side in phase low; do
		bin=$build
		if [ "$side" = low ]; then bin=$build/low; fi
		env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB="$sub" SLICES="$slices" DRAG=.006 \
			"$bin/lab" margin <"$out/$tag.plan" >"$out/$side/$tag.csv"
	done
	awk -f field/hfi.awk "$out/phase/$tag.csv" "$out/low/$tag.csv" >"$out/$tag.csv"
done
