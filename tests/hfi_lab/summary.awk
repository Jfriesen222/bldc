# Print inclusive, paired results. Refused calibrations carry the same
# 180-degree score as an aborted run. Keep them in the denominator.
BEGIN { FS = "," }
NR == 1 {
	if ($1 != "shunts" || $17 != "pass") exit 2
	next
}
{
	g = ($4 == "new" ? "new" : "tuned")
	if (NF != 17 || seen[g, $6]++ || ($1 != layout && NR > 2)) exit 2
	layout = $1
	trial = $2 SUBSEP $3 SUBSEP $5 SUBSEP $6
	if (g == "new") {
		if (pending) exit 2
		if (regression == 2 && $7 != ($2 == "roundpm" ? 6 : 0)) exit 1
		pending = trial
	} else {
		if (pending != trial) exit 2
		pending = ""
	}
	n[g]++
	good[g] += $17
	refused[g] += ($7 != 0)
	abort_count[g] += $16
	if ($13 > peak[g]) peak[g] = $13
	# Insertion sort is sufficient for 1680 trials per method.
	i = n[g]
	while (i > 1 && err[g, i - 1] > $12 + 0) {
		err[g, i] = err[g, i - 1]
		i--
	}
	err[g, i] = $12 + 0
}
function quantile(g, p, x, i) {
	x = 1 + p * (n[g] - 1)
	i = int(x)
	return err[g, i] + (x - i) * (err[g, i + 1] - err[g, i])
}
function report(g) {
	printf "%-5s %-5s %4d/%-4d passed, %d refused, %d aborted, RMS median %.2f p90 %.2f deg, peak %.3f pu\n", \
		layout, g, good[g], n[g], refused[g], abort_count[g], quantile(g, .5), quantile(g, .9), peak[g]
}
END {
	if (pending || !n["new"] || n["new"] != n["tuned"] || (count && n["new"] != count)) exit 2
	report("tuned")
	report("new")
	if (regression == 2 && (refused["new"] != 8 || good["new"] != n["new"] - 8)) exit 1
	if (regression == 1 && (good["new"] != n["new"] || quantile("new", .9) > 8)) exit 1
}
