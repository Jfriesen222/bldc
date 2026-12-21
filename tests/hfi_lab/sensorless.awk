# Deterministic assembly and drive plans. The only inputs are the loss
# budgets from "lab limits" and the records written by "sensorless identify".
BEGIN {
	FS = ","
	if (!seed) seed = 87000000
	if (!noise) noise = "adc5 adc10 bench"
	n = split(noise, env, " ")
}

function assembly(name,    b, v, id, a) {
	if (motors && name !~ ("^(" motors ")$")) return
	serial++
	for (b = 1; b <= n; b++) for (v = 0; v <= (fixed ? 0 : 1); v++) {
		id = seed + 10000 * serial + 1000 * b + 100 * v
		a = (id * .01732 + 237.508 * serial + 113.89 * b + 163.64 * v) % 360
		printf "%s %s %d %d %.7f %.12g %s %s\n",name,env[b],id+2,id,a,(fixed ? fixed : 1+v/3),$3,$6
	}
}

FNR == 1 { next }
NF == 6 {
	assembly($1)
	if ($1 == "lrk_ac") assembly("lrk_hy")
	if ($1 == "skate") assembly("skate_hy")
	if ($1 == "faded") assembly("drift")
	next
}

# Speed is a fraction of the lower of a control-rate limit and the
# estimated speed at the inverter voltage ceiling. See evaluate_drive().
function drive(profile, amps, speed, phase, velocity, heat) {
	print $0,profile,sample+0,amps,dir*speed,phase,velocity,heat,.195
}

NF == 20 {
	if ($13) next
	dir = int($4/1000) % 2 ? -1 : 1
	$1 = $1
	if (fast) {
		if ($2 != "adc10") next
		drive("flip",    .25,  .93,  0, 1, 1)
		drive("weaken", 1,   -.98,  0, 1, 1)
		drive("ramp",    .6,   .92, -9, .94, 1)
		drive("chop",    .8,  -.77, 12, 1.04, 1)
		drive("brake",   1,    .86,  0, 1, 1)
		drive("unload",  1,   -.93,-12, 1.04, 1.30)
		next
	}
	drive("flip",   .25,  .14,  0, 1, 1)
	drive("weaken", .5,  -.52,  0, 1, 1)
	drive("flip",   .8,  -.14,  0, 1, 1)
	drive("weaken", 1,    .14,  0, 1, 1)
	drive("flip",   1,    .52,  0, 1, 1)
	drive("weaken", 1,   -.52,  0, 1, 1)
	drive("ramp",   1,    .37, -9, .94, 1)
	drive("chop",   .8,  -.37, 12, 1.04, 1)
	drive("sine",   1,   -.14, -9, .94, 1.30)
	drive("flip",   1,    .14, 12, 1.04, 1.30)
	drive("brake",  1,    .65,  0, 1, 1)
	drive("unload", 1,   -.65,-12, 1.04, 1.30)
	next
}

{ print "Unexpected plan record " FNR > "/dev/stderr"; exit 1 }
