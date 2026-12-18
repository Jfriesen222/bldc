# One output directory per layout. The C++ replay client is built separately
# from the matching VESC Tool desktop build (see wizard/readback.mk).
WIZARD_FLAGS := $(CPPFLAGS) $(CFLAGS) $(SINGLE) -I. -I$(ROOT)/applications \
	-DHFI_SAT_FOC -DFOC_FLUX_OBSERVER -DHFI_WIZARD_TEST
WIZARD_CORE := one_dof.c $(addprefix $(ROOT)/motor/,hfi_saturation.c hfi_foc.c foc_flux.c) \
	$(addprefix $(ROOT)/util/,utils_math.c buffer.c crc.c)
WIZARD_CAL := $(addprefix $(ROOT)/motor/,hfi_calibration.c foc_flux_calibration.c)
WIZARD_HEADERS := $(wildcard wizard/*.h $(ROOT)/motor/hfi_*.h $(ROOT)/motor/foc*.h) \
	$(addprefix $(ROOT)/,datatypes.h confgenerator.c confgenerator.h motor/mcconf_default.h applications/appconf_default.h)
WIZARD_COMMON := $(BOARD_PLANT) $(BUILD)/production.inc $(WIZARD_CORE) $(WIZARD_HEADERS) \
	wizard/model.mk Makefile cases.h

WIZARD_TOOLS := $(addprefix $(BUILD)/wizard-,detect board calibrate exercise interrupt rx)
.PHONY: wizard-tools wizard-clean
wizard-tools: $(BUILD)/wizard.plan $(WIZARD_TOOLS)

# The command-line runner chooses the rate. Generate only one assembly for
# each motor and noise level, independently of legacy test rate overrides.
$(BUILD)/limits: limits.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/wizard.plan: $(BUILD)/limits sensorless.awk wizard/model.mk
	$(BUILD)/limits >$(BUILD)/wizard-limits.csv
	$(AWK) -v fixed=1 -f sensorless.awk $(BUILD)/wizard-limits.csv >$@.tmp
	mv $@.tmp $@

clean: wizard-clean
wizard-clean:
	rm -f $(WIZARD_TOOLS) $(addsuffix .d,$(WIZARD_TOOLS))
	rm -f $(addprefix $(BUILD)/,wizard.plan wizard-limits.csv wizard-factory.h wizard-factory.h.macros)
	rm -f $(addprefix $(BUILD)/,detect.inc wizard-isr.inc wizard-limits.inc)

$(BUILD)/wizard-limits.inc: wizard/limits.awk $(ROOT)/hwconf/hw.h $(ROOT)/comm/commands.c | $(BUILD)
	$(AWK) -f $^ >$@.tmp && mv $@.tmp $@

$(BUILD)/detect.inc: wizard/pull.awk $(ROOT)/motor/mcpwm_foc.c $(ROOT)/conf_general.c | $(BUILD)
	$(AWK) -f $^ >$@.tmp && mv $@.tmp $@

$(BUILD)/wizard-isr.inc: dual/extract.awk $(ROOT)/motor/mcpwm_foc.c | $(BUILD)
	$(AWK) -v wizard=1 -v phase=$(if $(filter 1,$(LOW)),0,1) -f $^ >$@.tmp && mv $@.tmp $@

$(BUILD)/wizard-detect: wizard/wizard.c normal.c $(BUILD)/detect.inc $(BUILD)/wizard-limits.inc $(WIZARD_COMMON)
	$(CC) $(WIZARD_FLAGS) -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) \
		$< $(WIZARD_CORE) $(BOARD_PLANT) $(LDLIBS) -o $@

$(BUILD)/wizard-calibrate: wizard/calibrate.c adapter.c $(BUILD)/adapter.inc $(WIZARD_CAL) $(WIZARD_COMMON)
	$(CC) $(WIZARD_FLAGS) $(ADAPTER_BOARD) $< $(WIZARD_CORE) $(WIZARD_CAL) $(BOARD_PLANT) $(LDLIBS) -o $@

$(BUILD)/wizard-exercise: wizard/exercise.c normal.c $(WIZARD_COMMON)
	$(CC) $(WIZARD_FLAGS) -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) \
		$< $(WIZARD_CORE) $(BOARD_PLANT) $(LDLIBS) -o $@

$(BUILD)/wizard-interrupt: wizard/interrupt.c dual/board.h $(BUILD)/wizard-isr.inc $(WIZARD_COMMON)
	$(CC) $(WIZARD_FLAGS) $(ADAPTER_BOARD) -DHW_HAS_PHASE_FILTERS \
		$< $(WIZARD_CORE) $(BOARD_PLANT) $(LDLIBS) -o $@

$(BUILD)/wizard-rx: wizard/rx.c $(WIZARD_HEADERS) $(ROOT)/util/buffer.c | $(BUILD)
	$(CC) $(WIZARD_FLAGS) $(ADAPTER_BOARD) $< $(ROOT)/util/buffer.c $(ROOT)/util/crc.c $(LDLIBS) -o $@

# Pull the factory motor settings from the actual board. Do not import GPIO,
# DMA or other hardware definitions into the host board. The fleet variant
# uses the generic defaults and scales its inverter to the voltage class.
WIZARD_HW := $(ROOT)/hwconf/$(if $(filter 1,$(LOW)),vesc/duet_xs/hw_duet_xs60,trampa/vesc6/hw_60_mk3).h
WIZARD_BASE := $(dir $(WIZARD_HW))$(if $(filter 1,$(LOW)),hw_duet_xs_core,hw_60_core).h

$(BUILD)/wizard-factory.h: $(WIZARD_HW) $(WIZARD_BASE) wizard/model.mk | $(BUILD)
	$(CC) -E -dM -x c -include $(WIZARD_HW) - </dev/null >$@.macros
	$(AWK) '/^#define MCCONF_/ {print} /^#define (HW_LIM_|HW_FOC_CURRENT_FILTER_LIM|VIN_R[12] )/ {$$2="BOARD_"$$2;print}' \
		$@.macros >$@.tmp
	mv $@.tmp $@

$(BUILD)/wizard-board: wizard/wizard.c normal.c $(BUILD)/detect.inc $(BUILD)/wizard-limits.inc $(BUILD)/wizard-factory.h $(WIZARD_COMMON)
	$(CC) $(WIZARD_FLAGS) -DWIZARD_BOARD -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) \
		$< $(WIZARD_CORE) $(BOARD_PLANT) $(LDLIBS) -o $@

# Keep the Qt-dependent test separate from the freestanding C checks.
NODE ?= node
wizard_comma := ,
WIZARD_LAYOUT := $(if $(filter 1,$(LOW)),low,phase)
.PHONY: wizard-check
wizard-check: wizard-tools
	@test -n "$(VESC_TOOL)" -a -n "$(WIZARD_CLIENT)" || { \
		echo "Set VESC_TOOL and WIZARD_CLIENT (see wizard/README.md)"; exit 2; }
	@set -eu; dir=$$(mktemp -d "$(abspath $(BUILD))/wizard-check.XXXXXX"); \
		echo "Wizard test in $$dir"; \
		$(NODE) wizard/run.cjs --layout $(WIZARD_LAYOUT) --suite pack \
			--tool "$(VESC_TOOL)" --client "$(WIZARD_CLIENT)" --build "$(BUILD)" \
			--models mk3_6374 --tests $(if $(filter 1,$(LOW)),pair$(wizard_comma))drives,rolling,brake,road,observer,fast,stress \
			--out "$$dir/run"; \
		$(NODE) wizard/test.cjs "$$dir/run"
