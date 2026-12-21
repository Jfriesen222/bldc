#!/bin/sh
# Run from tests/hfi_lab. Compiles verification against native harness objects.
set -eu
b=${BUILD:-../../build/hfi_lab/native}
make -s -j1 BUILD="$b" all
"${CC:-cc}" -std=gnu99 -O3 -Wall -Wextra -Werror -fno-math-errno -ffp-contract=off \
	traction/verify.c "$b"/delta.o "$b"/hysteresis.o "$b"/relaxation.o "$b"/inverter.o \
	"$b"/cases.o "$b"/hfi_saturation.o "$b"/utils_math.o -lm -o "$b"/traction-verify
"$b"/traction-verify
