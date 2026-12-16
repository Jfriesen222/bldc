# Current-driven FE validation points, not the compressed tables or HFI outputs.
# Trapezoidal rule over 0..30 electrical degrees for the DC data.
function sample(key, value, weight) {
	if (!n[key] || value < lo[key]) lo[key] = value
	if (!n[key] || value > hi[key]) hi[key] = value
	y[key] += value * weight
	n[key] += weight
}
function avg(key) { return y[key] / n[key] }
FILENAME ~ /-static.csv$/ {
	if (FNR == 1) next
	if (!$2 && !$3) {
		w = ($1 == 0 || $1 == 30) ? .5 : 1
		sample("pm", $4, w)
		sample("cog", sqrt($13*$13), w)
		sample("dd", 1e6*$6, w)
		sample("qq", 1e6*$7, w)
	} else if (!$2 && $3 == 40) {
		sample("tau", $13, w)
		sample("dq", 1e6*$8, w)
	}
	next
}
$4 == 15000 {
	if (!$2 && !$3) {
		sample("d", 1e6*$5, 1)
		sample("q", 1e6*$7, 1)
		sample("gap", 1e6*($7-$5), 1)
	}
	if ($2 == -5 && !$3) minus[$1]=$5
	if ($2 == 5 && !$3) sample("bias", 1e6*(minus[$1]-$5), 1)
}
END {
	if (n["pm"] != 12 || n["tau"] != 12 || n["bias"] != 6 || n["gap"] != 6) exit 1
	pi=atan2(0,-1)
	kv=60/(2*pi*sqrt(3)*15*avg("pm"))
	printf "%s  PM %.3f mWb, ideal %.2f rpm/V, %.2f km/h at 42 V, DC %.2f/%.2f uH, cog max %.3f Nm\n",
		name, 1e3*avg("pm"), kv, kv*42*pi*.2491*.06, avg("dd"), avg("qq"), hi["cog"]
	printf "40 A q (half-repeat)  %.2f Nm, Ldq %.2f uH. 15 kHz no load %.2f/%.2f uH, gap %.2f..%.2f, bias %.2f..%.2f uH\n",
		avg("tau"), avg("dq"), avg("d"), avg("q"), lo["gap"], hi["gap"], lo["bias"], hi["bias"]
}
