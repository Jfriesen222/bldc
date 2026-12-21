#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Shared PWM rate rules of a dual controller: sh dual/rate.sh <firmware root> <build dir>
set -e
root="$1"; out="$2"; here="$(dirname "$0")"
mkdir -p "$out"
for part in store:conf_general.c init:motor/mcpwm_foc.c live:motor/mcpwm_foc.c limits:motor/hfi_foc.c write:comm/commands.c; do
	"${AWK:-awk}" -v part="${part%%:*}" -f "$here/rate.awk" "$root/${part##*:}" >"$out/${part%%:*}.inc"
done
${CC:-cc} -std=gnu11 -O1 -g -Wall -Wextra -Werror -DFOC_FLUX_OBSERVER -DNO_STM32 -DHW_HAS_3_SHUNTS \
	-I"$root/tests/virtual_motor" -I"$root" -I"$root/motor" -I"$root/util" -I"$root/applications" -I"$out" \
	"$here/rate.c" "$root/util/buffer.c" "$root/util/crc.c" -lm -o "$out/rate"
"$out/rate"
