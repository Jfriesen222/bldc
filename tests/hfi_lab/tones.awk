# Replay the same assembly on different firmware revisions. Column 4
# scales the model's nominal zero-vector frequency, not its bus voltage.
BEGIN {
	split(".35 .6 .07 0", load)
	split("100 0 80 0", speed)
	if (side != "lo" && side != "ph") exit 2
}
$1 == side {
	axis = $5 == 0 || $5 == 5
	if (match_voltage && !axis) next
	scale = match_voltage ? (side == "lo" || $5 == 5 ? .85 : .82) : 1
	for (j = 1; j <= 4; j++) {
		print $2, "new tone adc10", $3+128+226*(j-1), $(10+j), load[j], speed[j], \
			scale, ".3", $4, $5, $6, $7, $8, $9, $10, "0 0 0 0", $3, "0 16"
	}
}
