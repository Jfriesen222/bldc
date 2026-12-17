#!/bin/sh
# The comparison uses only reversible field and terminal flux data.
set -eu
b=${1:?expected build directory}
out=$b/field
motors=$(awk -F'"' '/^FIELD_ROW\("/{print $2}' field/models.inc | paste -sd ' ' -)
cc -std=gnu99 -O2 -Wall -Wextra -Werror -I. -I"$b" -I../virtual_motor -I../.. -I../../motor -I../../util \
	-DNO_STM32 -DHW_HAS_3_SHUNTS -DHW_HAS_PHASE_SHUNTS field/check.c \
	"$b/plant.o" "$b/delta.o" "$b/hysteresis.o" "$b/inverter.o" "$b/relaxation.o" "$b/cases.o" \
	"$b/hfi_saturation.o" "$b/utils_math.o" -lm -o "$b/check-field"
"$b/check-field" >"$out/priors.csv"
awk -F, -v keys="$motors" 'BEGIN { n=split(keys,k," ") } { current[$1]=$6 }
	END { for(i=1;i<=n;i++) print k[i],current[k[i]] }' "$out/limits.csv" | "$b/check-field" $motors >"$out/physics.csv"
