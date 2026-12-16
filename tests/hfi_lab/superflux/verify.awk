# Independent FE validation. Report errors against the field model,
# separately from the physical measurements in the Mk1 survey.
FNR == 1 && !/^[0-9]/ {next}
/./ {
	if (FILENAME ~ /sensitivity-/) {
		if (NF!=14 || $6!=15000) bad=1
		z=$1 "/" $2
		s[z]++
		g[z]+=1e6*($9-$7)
		l[z]+=5e5*($9+$7)
	} else if (FILENAME ~ /probe-errors/) {
		if(NF!=10) bad=1
		i=FNR-2
		if (i%3==0) {signal=-2*$2; delta=-2*$10}
		else {signal+=$2; delta+=$10}
		if (i%3==2) {
			k=int((i%12)/3)
			p[k]++
			ref[k]+=signal*signal
			drift[k]+=delta*delta
			wrong[k]+=(signal*(signal+delta)<0)
		}
	} else if (FILENAME ~ /ac-errors/) {
		if (NF!=10 || !($8>=0)) bad=1
		n[$4]++
		se[$4]+=$8*$8
		split_error[$4]+=$9*$9
		if ($8>peak[$4]) peak[$4]=$8
	} else {
		if (NF!=13 || !$4) bad=1
		rows++
		for (i=5;i<=9;i++) {
			e[i]+=$i*$i
			if ($i*$i>maxsq[i]) maxsq[i]=$i*$i
		}
		if ($2==0 && $3==100) {
			points++
			t+=$10
			d+=$11
			q+=$12
			x+=$13
		}
	}
}
END {
	if (rows!=176 || points!=16) exit 2
	for(i=0;i<4;i++) {
		if (p[i]!=16) exit 2
		printf "Static +/-0.5 mWb %s at %d Aq, even d RMS %.3f mA, error %.3f mA, %d sign mismatches\n", \
			(i%2 ? "q" : "d"), (i>1 ? 70 : 0),1000*sqrt(ref[i]/p[i]),1000*sqrt(drift[i]/p[i]),wrong[i]
	}
	printf "Static FE current A, Ld/Lq/Ldq uH, torque Nm\n RMS "
	for (i=5;i<=9;i++) printf " %.5f",sqrt(e[i]/rows)
	printf "\n max "
	for (i=5;i<=9;i++) printf " %.5f",sqrt(maxsq[i])
	printf "\n100 A mean %.3f Nm, differential Ld/Lq/Ldq %.3f %.3f %.3f uH\n",t/points,d/points,q/points,x/points
	split("0 375 3750 7500 15000 30000 60000",f," ")
	for(i=1;i<=7;i++) {
		k=f[i]
		if (n[k]!=36) exit 2
		printf "%5d Hz  tensor RMS %.3f%% max %.3f%%  real split RMS %.3f uH\n",k,100*sqrt(se[k]/n[k]),100*peak[k],sqrt(split_error[k]/n[k])
	}
	for(i=7;i<=9;i++) for(j=20;j<=50;j+=15) {
		z=sprintf("%.1f/%.2f",i/10,j/100)
		if(s[z]!=7) exit 2
		printf "Tip/sheet %s mm at 15 kHz  L %.2f q-d %.2f uH\n",z,l[z]/s[z],g[z]/s[z]
	}
	exit bad ? 1 : 0
}
