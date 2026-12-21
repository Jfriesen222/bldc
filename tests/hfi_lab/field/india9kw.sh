#!/bin/sh
# Run from tests/hfi_lab, using a fresh build directory for each compiler setting.
set -eu
b=${1:?usage: sh field/india9kw.sh /absolute/build}
case "$b" in /*) ;; *) echo 'Expected an absolute build path' >&2; exit 2 ;; esac
make -j2 BUILD="$b" both
out=$b/india9kw
mkdir -p "$b/field" "$out"
"$b/lab" limits >"$b/field/limits.csv"
sh field/check.sh "$b"
awk -F, '$1=="india9kw" {print $1,$6}' "$b/field/limits.csv" | "$b/check-field" india9kw >"$out/axes.csv"
awk -v motors=india9kw -v hz=30000 -v fixed=30000 -v shared=1 -f study.awk >"$out/margin.plan"
for exe in lab lab_low; do
	env -i PATH="$PATH" "$b/$exe" check >"$out/$exe-check.log"
	# Ideal angle reference at 3,000 mechanical rpm, 230 A requested.
	echo 'india9kw encoder roll bench 38401010 37 .46 15000 1 .3 30000' |
		env -i PATH="$PATH" SUB=4 SLICES=16 "$b/$exe" >"$out/$exe-encoder.csv"
	awk -F, -v exe="$exe" 'NR==2 {
		if ($12 || $44 || $65 || $66) exit 1
		rpm=$8 / 5
		printf "%s %.3f Nm, %.1f W converted, %.1f W modeled loss\n", exe,$23,$23*rpm*atan2(0,-1)/30,$27
	} END {if (NR!=2) exit 1}' "$out/$exe-encoder.csv"
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 J="${J:-1}" \
		"$b/$exe" margin <"$out/margin.plan" >"$out/$exe-hfi.csv"
	awk 'NR==FNR {n+=8; next} END {if (!n || FNR!=n+1) exit 1}' "$out/margin.plan" "$out/$exe-hfi.csv"
done
awk -f field/hfi.awk "$out/lab-hfi.csv" "$out/lab_low-hfi.csv" >"$out/hfi.csv"
cat "$out/axes.csv" "$out/hfi.csv"
