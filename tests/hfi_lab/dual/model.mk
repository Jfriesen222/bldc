.PHONY: dual dual-run
dual:
	$(MAKE) LOW=1 BUILD=$(BUILD)/low dual-run

DUAL_MOTOR ?= $(ROOT)/motor
DUAL_PLAN ?= dual/plan.txt
DUAL_FIT := $(BUILD)/dual-$(notdir $(basename $(DUAL_PLAN))).in
DUAL_ENV := env -i PATH="$$PATH" WIZARD=1 MOTOR_ERR=.5 HFI_BOARD=duet SUB=2 SLICES=5

# Current groups are ranks 1 and 2 of the triple ADC. Add one 27-cycle
# conversion for M2, applying the same sample delay in detection and drive.
$(DUAL_FIT): $(DUAL_PLAN) $(BUILD)/sensorless dual/model.mk
	$(AWK) '{printf "%.10g %s\n", 2/168 + (15 + 27 * !(NR % 2))/42, $$0}' $< >$@.plan
	set -e; while read -r delay job; do \
		printf '%s\n' "$$job" | $(DUAL_ENV) SHIFT="$$delay" $(BUILD)/sensorless pair; \
	done <$@.plan >$@.conf
	paste $@.plan $@.conf >$@.tmp && mv $@.tmp $@

# Always extract and compile the candidate. Calibration and the plant
# stay on the reference tree when only DUAL_MOTOR changes.
dual-run: $(BOARD_PLANT) $(DUAL_FIT)
	$(AWK) -f dual/extract.awk $(DUAL_MOTOR)/mcpwm_foc.c firmware.c >$(BUILD)/dual.inc
	$(AWK) -f extract.awk $(DUAL_MOTOR)/foc_math.c $(DUAL_MOTOR)/mcpwm_foc.c >$(BUILD)/dual-production.inc
	$(CC) -I$(DUAL_MOTOR) $(CPPFLAGS) -I. $(DUAL_FLAGS) $(CFLAGS) $(SINGLE) -DHFI_SAT_FOC -DFOC_FLUX_OBSERVER \
		-DHW_HAS_DUAL_MOTORS -DHW_HAS_PHASE_FILTERS -DHFI_SAT_LOW_SIDE=1 \
		dual/drive.c $(DUAL_MOTOR)/hfi_saturation.c $(DUAL_MOTOR)/hfi_foc.c $(DUAL_MOTOR)/foc_flux.c \
		$(ROOT)/util/utils_math.c $(BOARD_PLANT) $(LDLIBS) -o $(BUILD)/dual
	$(DUAL_ENV) $(BUILD)/dual $(DUAL_TEST) <$(DUAL_FIT)
