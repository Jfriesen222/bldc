# Expand study input using the same board and noise seeds as campaign.c.
# For pass=cal supply -v detect=...csv. For jobs also -v cal=...csv.
BEGIN {
	split("hold step reverse crawl launch roll shaft immediate", profile)
	if (detect) while ((getline row < detect) > 0) {
		split(row, d, ",")
		ld[d[3]-1] = d[8]; lq[d[3]-1] = d[9]
	}
	if (cal) while ((getline row < cal) > 0) {
		split(row, c, ",")
		conf[c[3]-2] = c[6] " " c[7] " " c[8] " " c[9]
	}
}
$1 == "hairpin_weak" {
	b = $3
	if (!detect) {
		print $1,"new hold",$2,b+1,$5,"0 0 1 .3",$4,"0 0 0 0 0 0 0 0 0 0",b,"0 16"
	} else if (!cal) {
		print $1,"new hold",$2,b+2,$6,"0 0 1 .3",$4,"0 0 0 0",ld[b],lq[b],"0 0 0 0",b,"0 16"
	} else {
		for (i=1; i<=8; i++)
			print $1,"new",profile[i],$2,b+9+i,$(3*i+4),$(3*i+5),$(3*i+6),"1 .3",$4,conf[b],ld[b],lq[b],"0 0 0 0",b,"0 16"
	}
}
