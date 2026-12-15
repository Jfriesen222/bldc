#!/bin/sh
# Re-link stock images with all public HFI entry points retained. This
# deliberately has no flash target. Run from any directory with the Arm
# toolchain on PATH. Pass --reuse only for matching, unchanged stock builds.
set -eu
cd "$(dirname "$0")/../.."
dest=${BUILD_DIR:-"$PWD/build/hfi_lab/footprint"}
src=${HFI_DIR:-"$PWD/motor"}
tools=${TOOLS_DIR:-"$PWD/tools"}
mkdir -p "$dest"
dest=$(cd "$dest" && pwd)
command -v arm-none-eabi-gcc >/dev/null
case ${1:-} in ""|--reuse) ;; *) exit 2 ;; esac
cat >"$dest/sizing.mk" <<'END'
.PHONY: sizing
sizing:
	@$(LD) $(OBJS) $(EXTRA) $(subst $(BUILDDIR)/$(PROJECT).map,$(IMAGE).map,$(LDFLAGS)) $(LIBS) -o $(IMAGE).elf
END

measure() {
	label=$1
	out=$dir/$label
	ok=1
	make -s -f make/fw.mk -f "$dest/sizing.mk" PROJECT="$board" TCHAIN_PREFIX=arm-none-eabi- \
		BUILDDIR="$stock" DEPPATH="$stock/.dep" IMAGE="$out" EXTRA="$2" sizing \
		>"$out.log" 2>&1 || ok=0
	if [ "$ok" = 0 ] && ! grep -Eq 'overflowed|overlaps' "$out.log"; then
		cat "$out.log" >&2
		exit 1
	fi
	# Read the load address of the final RAM-resident code. The CRC
	# footer would otherwise make every .bin appear equally large.
	set -- $(awk '/^crcinfo / {limit=$2} /^\.icoderam / {len=$3; base=$6}
		$2=="__heap_end__" {hi=$1} $2=="__heap_base__" {lo=$1}
		END {print limit,base,len,hi,lo}' "$out.map")
	[ "$#" = 5 ]
	free=$(($1 - $2 - $3))
	heap=$(($4 - $5))
	[ "$ok" = "$((free >= 0 && heap >= 0))" ]
	if [ "$label" = stock ]; then
		arm-none-eabi-objcopy -O binary "$stock/$board.elf" "$dir/original"
		arm-none-eabi-objcopy -O binary "$out.elf" "$dir/rebuilt"
		cmp "$dir/original" "$dir/rebuilt"
		flash0=$free
		heap0=$heap
	fi
	echo "$board,$motors,$kind,$label,$ok,$free,$heap,$((flash0-free)),$((heap0-heap))"
}

flags="-mthumb -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16 -fsingle-precision-constant
	-fno-math-errno -ffp-contract=off -ffunction-sections -fdata-sections -fno-common
	-fomit-frame-pointer -freorder-blocks-algorithm=simple -std=gnu99 -Iutil"
echo 'board,motors,shunts,variant,linked,flash_free,heap,flash_delta,ram_delta'
for board in duet stormcore_100d_v2 duet_xs100 60_mk3; do
	stock=$dest/$board
	dir=$stock/probe
	mkdir -p "$stock/.dep" "$dir"
	if [ "${1:-}" != --reuse ]; then
		make -j3 "fw_$board" TOOLS_DIR="$tools" BUILD_DIR="$dest" DEPPATH="$stock/.dep" >"$dest/$board.log" 2>&1
	fi
	case "$board" in
		60_mk3) motors=1; low=0; kind=phase ;;
		*) motors=2; low=1; kind=low ;;
	esac
	measure stock ""
	printf '#include "hfi_saturation.h"\nhfi_sat_t states[%s];\nhfi_cal_t records[%s];\n' \
		"$motors" "$motors" >"$dir/state.c"
	for variant in full compact; do
		defs="-DHFI_SAT_LOW_SIDE=$low"
		if [ "$variant" = compact ]; then defs="$defs -DHFI_SAT_COMPACT"; fi
		cc="arm-none-eabi-gcc $flags $defs"
		$cc -I"$src" -Os -c "$dir/state.c" -o "$dir/state.o"
		$cc -I"$src" -O2 -c "$src/hfi_saturation.c" -o "$dir/run.o"
		$cc -I"$src" -Os -c "$src/hfi_calibration.c" -o "$dir/cal.o"
		extra="$dir/state.o $dir/run.o -Wl,-u,states,-u,records"
		for sym in adc init valid seed window pulse motion sample defaults; do
			extra="$extra -Wl,-u,hfi_sat_$sym"
		done
		measure "${variant}_run" "$extra"
		measure "$variant" "$extra $dir/cal.o -Wl,-u,hfi_calibrate"
	done
done
