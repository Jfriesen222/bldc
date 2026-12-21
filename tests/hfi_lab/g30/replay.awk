# Independent replay from detector and calibration output. Skip only starts
# that the firmware declined at commissioning. Board seeds stay unchanged.
BEGIN { split("hold step reverse crawl launch roll shaft immediate", profile, " ") }
FILENAME ~ /-detect.csv$/ {
	if (FNR > 1) {
		n = FNR-1
		d[n] = $8
		q[n] = $9
		board[n] = $3-1
	}
	next
}
FILENAME ~ /-cal.csv$/ {
	if (FNR > 1) {
		n = FNR-1
		if (board[n] != $3-2) exit 2
		cal[n] = $6 " " $7 " " $8 " " $9
		refused[n] = $5
	}
	next
}
{
	if (split($0, x, " ") != 30 || board[FNR] != x[3] || !cal[FNR]) exit 2
	if (refused[FNR]) next
	for (j=1; j<=8; j++) {
		i = 3*j+4
		print x[1],"new",profile[j],x[2],x[3]+9+j,x[i],x[i+1],x[i+2],"1 .3",x[4],cal[FNR], \
			d[FNR],q[FNR],"0 0 0 0",x[3],"0 16"
	}
}
END { if (FNR != 6) exit 2 }
