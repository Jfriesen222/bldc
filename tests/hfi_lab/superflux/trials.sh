#!/bin/sh
# Run from tests/hfi_lab. Keep the same source jobs for both shunt layouts.
set -eu
build=$1
out=$build/superflux
mkdir -p "$out"
awk 'BEGIN {
	for (i=0; i<24; i++)
		print "superflux new hold adc5", 300100+i, 2.5*i, 0, 0, 1, .3, 1
}' >"$out/detect.plan"

for exe in lab lab_low; do
	det=$out/$exe-detect.csv
	env -i PATH="$PATH" "$build/$exe" detect <"$out/detect.plan" >"$det"
	awk -F, 'NR>1 {
		l=5e5*($8+$9); g=1e6*($9-$8)
		if (!($8>0 && $9>=$8)) exit 2
		L+=l; G+=g
		inL+=(l>=106.97 && l<=113.22); inG+=(g>=28.14 && g<=38.23)
		if (NR==2 || l<lo) lo=l
		if (NR==2 || l>hi) hi=l
		if (NR==2 || g<gl) gl=g
		if (NR==2 || g>gh) gh=g
	} END {
		if (NR!=25) exit 2
		printf "%s L %.3f (%.3f..%.3f, %d/24), q-d %.3f (%.3f..%.3f, %d/24) uH\n", \
			FILENAME,L/24,lo,hi,inL,G/24,gl,gh,inG
	}' "$det"
done

study() {
	name=$1
	awk -v hz="$2" -v motors="$3" -f study.awk >"$out/$name.plan"
	echo "$name"
	for exe in lab lab_low; do
		result=$out/$exe-$name.csv
		env -i PATH="$PATH" J="$4" MOTOR_ERR=.5 DRAG=.006 "$build/$exe" study <"$out/$name.plan" >"$result"
		awk -v count=48 -v stock=v4 -f summary.awk "$result"
		awk -F, '$4=="new" && $7 {n[$7]++}
			END {for (k in n) printf "  code %s refused %d assemblies\n",k,n[k]/8}' "$result"
	done
}

study nominal 30000 superflux 1
study fast 40000 superflux 1
study light 30000 superflux .70
study heavy 30000 superflux 1.30
study static 30000 superflux_dc 1
