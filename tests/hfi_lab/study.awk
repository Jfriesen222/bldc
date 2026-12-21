# One assembly per line. Angles in electrical degrees, speed in ERPM.
# The study reuses the board for detection, free-shaft calibration, then
# eight independent cold starts. Signs reverse on the paired assembly.
BEGIN {
	n = split(motors, m)
	if (!base) base = 38100000
	k = split(noise ? noise : "adc5 adc10 bench", env)
	if (!n || (hz != 23000 && hz != 30000 && hz != 40000)) exit 2
	for (a = 1; a <= n; a++) for (b = 1; b <= k; b++) for (r = 0; r < 2; r++) {
		variant = shared ? 0 : a
		seed = base + 10*hz + 10000*variant + 1000*b + 100*r
		t = (137.508*(shared ? 1 : a) + 47.02*b + 177.24*r + .0015*hz) % 360
		printf "%s %s %d %.17g %.6f %.6f", m[a], env[b], seed, (fixed ? hz : hz/30000), t, (t+73.31)%360
		s = r ? -1 : 1
		printf " %.6f %d 0", (t+123)%360, s
		printf " %.6f %.1f 0", (t+43)%360, .8*s
		printf " %.6f %.1f %d", (t+296)%360, .7*s, 445*s
		printf " %.6f %.1f %d", (t+211)%360, -.5*s, 105*s
		printf " %.6f %.1f %d", (t+8)%360, .3*s, 320*s
		printf " %.6f %.1f %d", (t+312)%360, -.2*s, 375*s
		printf " %.6f %.1f %d", (t+86)%360, .6*s, 420*s
		printf " %.6f %.1f 0\n", (t+173)%360, .4*s
	}
}
