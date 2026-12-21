#!/bin/sh
set -eu
for exe in lab lab_low; do
	p=$1/$4/$2-$3
	o=$p-$exe
	awk -f fem/replay.awk "$p.plan" "$o-detect.csv" "$o-cal.csv" "$o.csv" >"$o-replay.plan"
	env -i PATH="$PATH" MOTOR_ERR=.5 "$1/$exe" <"$o-replay.plan" >"$o-replay.csv"
	awk -f fem/failures.awk "$o.csv" "$o-replay.csv" >"$o-failures.txt"
done
