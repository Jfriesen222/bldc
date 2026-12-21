# Match a second free-shaft calibration by motor and realization. The two
# measurements share an inverter but have different rotor positions and noise.
BEGIN { FS = "," }
FNR == 1 { next }
FNR == NR {
	if ($2 != "adc10" || $13) next
	if (commands) {
		print $1,"new","hold",$2,$3+1,$5+157,0,0,1,.30,$6,0,0,0,0,$11,$12,0,0,0,0,$4,0,0
	} else {
		key = $1 SUBSEP ($3+1)
		drive[key] = $1 " " $2 " " $3 " " $4 " " $5 " " $6 " " $11 " " $12 " " $15 " " $16 " " $17 " " $18
		left++
	}
	next
}
{
	key = $1 SUBSEP $3
	if (!(key in drive)) {
		print "Unmatched HFI calibration " $1 " " $3 > "/dev/stderr"
		exit 1
	}
	if (!$5) print drive[key],$6,$7,$8,$9
	delete drive[key]
	left--
}
END { if (left) exit 1 }
