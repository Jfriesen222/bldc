# Print inclusive, paired results. Refused calibrations carry the same
# 180-degree score as an aborted run. Keep them in the denominator.
BEGIN { FS = ","; if (!stock) stock = "tuned" }
NR == 1 {
	if ($1 != "shunts" || $17 != "pass") exit 2
	next
}
{
	g = ($4 == "new" ? "new" : stock)
	if ((stock == "v4" && $4 != "v4" && $4 != "new") || NF != 17 || seen[g, $6]++ || ($1 != layout && NR > 2)) exit 2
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
	good[g] += $17
	refused[g] += ($7 != 0)
	abort_count[g] += $16
	if ($13 > peak[g]) peak[g] = $13
	add(g, $12)
	if (csv && !$7 && $11 >= 0) {
		add(g "ready", $11)
		add(g "ripple", $14)
		add(g "loss", $15)
	}
}
function add(g, value, i) {
	# Insertion sort is sufficient for 1680 trials per method.
	i = ++n[g]
	while (i > 1 && err[g, i - 1] > value + 0) {
		err[g, i] = err[g, i - 1]
		i--
	}
	err[g, i] = value + 0
}
function quantile(g, p, x, i) {
	if (!n[g]) exit 2
	x = 1 + p * (n[g] - 1)
	i = int(x)
	return err[g, i] + (x - i) * (err[g, i + 1] - err[g, i])
}
function report(g) {
	if (csv) {
		printf "%s,%s,%s,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n", \
			csv, layout, g, n[g], good[g], refused[g], abort_count[g], quantile(g, .5), \
			quantile(g, .9), quantile(g, 1), peak[g], quantile(g "ready", .5), \
			quantile(g "ripple", .5), quantile(g "loss", .5)
		return
	}
	printf "%-5s %-5s %4d/%-4d passed, %d refused, %d aborted, RMS median %.2f p90 %.2f deg, peak %.3f pu\n", \
		layout, g, good[g], n[g], refused[g], abort_count[g], quantile(g, .5), quantile(g, .9), peak[g]
}
END {
	if (pending || !n["new"] || n["new"] != n[stock] || (count && n["new"] != count)) exit 2
	report("new")
	report(stock)
	if (regression == 2 && (refused["new"] != 8 || good["new"] != n["new"] - 8)) exit 1
	if (regression == 1 && (good["new"] != n["new"] || quantile("new", .9) > 8)) exit 1
}
