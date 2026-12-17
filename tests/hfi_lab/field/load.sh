#!/bin/sh
set -eu
# Hold the 25% starting angle, seed and commissioning result fixed
# while varying requested current. Replay only accepted assemblies.
b=${1:?expected nominal build directory}
out=$b/field/load
mkdir -p "$out"
for side in phase low; do
	bin=$b
	test "$side" = phase || bin=$b/low
	awk -F, '$2=="sting" && $4=="hold" && ($8==.25 || $8==-.25) && !$9 {
		for(l=2;l<=20;l++) print $2,"new hold",$3,$5,$7,($8>0?l:-l)*.05,0,1,.30,$6,
			$10,$11,$12,$13,$14,$15,0,0,0,0,$5-10,0,16
	}' "$b/field/$side/hfi.csv" >"$out/$side-sting.in"
	env -i PATH="$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 \
		"$bin/lab" <"$out/$side-sting.in" >"$out/$side-sting.csv"
done
awk -F, 'FNR==1 { for(i=1;i<=NF;i++) indexof[$i]=i; next }
{
	l=int(20*($7<0?-$7:$7)+.5)
	n[l]++
	amps[l]=$(indexof["rated"])*.05*l
	pass[l]+=(!$12 && $15<=15 && $17<90 && $19==0 && !$44 && !$(indexof["early"]) && !$(indexof["clipped"]) && $30/$(indexof["rated"])<=1.2)
	aborted[l]+=$12
	bad[l]+=($19>0)
	if (sqrt($14*$14)>pole[l]) pole[l]=sqrt($14*$14)
	if (!$12){ncompleted[l]++; e[l]+=$15}
}
END {
	print "fraction,amps,N,passed,aborted,ge90,mean_rms_deg,max_start_err_deg"
	for(i=2;i<=20;i++) {
		if(!n[i] || n[i]!=n[2]) exit 2
		printf "%.2f,%.3f,%d,%d,%d,%d,%s,%.5g\n", i*.05,amps[i],n[i],pass[i],aborted[i],bad[i],
			ncompleted[i]?sprintf("%.4f",e[i]/ncompleted[i]):"",pole[i]
	}
}' "$out/phase-sting.csv" "$out/low-sting.csv" >"$out/sting-load.csv"
