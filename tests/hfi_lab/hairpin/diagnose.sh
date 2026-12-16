#!/bin/sh
# Single-factor replays. Hold detection for calibration, hold both detection
# and calibration for startup. No change to the saturation or calibration C.
set -eu
export MOTOR_ERR=.5 DRAG=.006
dir=$1/hairpin
low=$1/low/hairpin/diagnose
phase=$1/hairpin/diagnose
input=hairpin/repro
awk '$22==58604000' "$input/lab_low-cal.jobs" >"$dir/cal.job"
awk '$22==58604000' "$input/lab_low.jobs" >"$dir/bad.jobs"
echo "factor,first_time,angle,speed,estimate,first_swing,second_swing,average,code,invert" >"$dir/motion.csv"
echo "factor,layout,seed,profile,bad,ready_ms,start_deg,rms_deg,snr,status,invert,pole_deg" >"$dir/stages.csv"
for f in report gain offset pedestal noise quantization bandwidth dead bus ripple resistance cogging light heavy drag substeps slices; do
	export HAIRPIN_FACTOR=$f J=1 DRAG=.006
	case $f in
		light) J=.8 ;;
		heavy) J=1.2 ;;
		drag) DRAG=0 ;;
	esac
	"$low" caltrace <"$dir/cal.job" >"$dir/cal-$f.csv"
	"$low" cal <"$dir/cal.job" >"$dir/result-$f.csv"
	awk -F, -v f="$f" '
		NR==FNR {
			if ($9==1 && prev==0 && n<3) {
				if (!n) { t=$1; a=$4; v=$5 }
				pos[n++]=$15
			}
			prev=$9
			next
		}
		FNR==2 {
			x=pos[1]-pos[0]; y=pos[1]-pos[2]
			printf "%s,%s,%s,%s,%s,%.8f,%.8f,%.8f,%s,%s\n",f,t,a,v,pos[0],x,y,(x+y)/2,$5,$7
		}' "$dir/cal-$f.csv" "$dir/result-$f.csv" >>"$dir/motion.csv"
done
export DRAG=.006 J=1
for layout in lab_low lab; do
	exe=$low
	if [ "$layout" = lab ]; then exe=$phase; fi
	for f in baseline warm invert stationary gain offset pedestal noise quantization bandwidth dead bus ripple resistance cogging substeps; do
		export HAIRPIN_FACTOR=$f
		awk -v f="$f" '{
			if (f=="warm") $3="warm_" $3
			if (f=="invert" && $22==58604000) $13=0
			if (f=="stationary" && $3=="roll") $8=0
			print
		}' "$input/$layout.jobs" >"$dir/$layout-$f.jobs"
		"$exe" <"$dir/$layout-$f.jobs" >"$dir/$layout-$f.csv"
		awk -F, -v f="$f" -v layout="$layout" 'BEGIN{OFS=","}
			NR>1{print f,layout,$5,$3,$12,$13,$14,$15,$38,$39,$41,$57}' \
			"$dir/$layout-$f.csv" >>"$dir/stages.csv"
	done
done
cat "$dir/motion.csv"
awk -F, 'NR==1 || $1=="baseline" || $1=="warm" || ($1=="invert" && $3>=58604010 && $3<=58604017)' "$dir/stages.csv"

# Keep the measured inductances, board and stimulus unchanged while
# sweeping either calibration noise seed or mechanical initial condition.
export HAIRPIN_FACTOR=baseline
for test in seed angle; do
	awk -v test="$test" '{
		for(i=0;i<96;i++){
			if(test=="seed") $5=58604002+200*i
			else $6=(83.898+3.75*i)%360
			print
		}
	}' "$dir/cal.job" >"$dir/$test-cal.jobs"
	"$low" cal <"$dir/$test-cal.jobs" >"$dir/$test-cal.csv"
	awk -F, -v test="$test" '
		NR>1 { if($5) refused++; else if($7) inverted++; else straight++ }
		END{print test,"straight",straight+0,"inverted",inverted+0,"refused",refused+0}
	' "$dir/$test-cal.csv"
done
