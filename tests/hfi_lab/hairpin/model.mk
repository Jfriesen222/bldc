HAIRPIN_CASES := hairpin hairpin_thin hairpin_weak hairpin_dc hairpin_300
HAIRPIN_DIR := $(BUILD)/hairpin
$(HAIRPIN_DIR):
	mkdir -p $@

$(HAIRPIN_DIR)/fit: hairpin/fit.c | $(HAIRPIN_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(HAIRPIN_DIR)/verify: hairpin/verify.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(HAIRPIN_DIR)
	$(CC) $(CPPFLAGS) -I. $(CFLAGS) $^ $(LDLIBS) -o $@

.PHONY: hairpin-fit hairpin-verify hairpin hairpin-30000 hairpin-40000
hairpin-fit: $(HAIRPIN_DIR)/fit
	$< >$(HAIRPIN_DIR)/modes.h

hairpin-verify: $(HAIRPIN_DIR)/verify
	$<

# A cogging detent can move the shaft in the same direction after both
# current commands. Exercise real commissioning, including the retries.
.PHONY: hairpin-polarity
hairpin-polarity: both | $(HAIRPIN_DIR)
	@set -e; for exe in lab lab_low; do \
		out=$(HAIRPIN_DIR)/$$exe-polarity.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=.5 DRAG=.006 $(BUILD)/$$exe cal <hairpin/repro/$$exe-cal.jobs >$$out; \
		$(AWK) -F, 'NR>1 {if (NF!=15 || $$5 || $$7 || $$15) exit 1} END {if (NR<2) exit 1}' $$out; \
	done
	@echo 'Hairpin polarity checks passed'

hairpin: hairpin-30000 hairpin-40000
hairpin-30000 hairpin-40000: both | $(HAIRPIN_DIR)
	$(AWK) -v hz=$(@:hairpin-%=%) -v motors="$(HAIRPIN_CASES)" -v base=58300000 \
		-v shared=1 -v noise="adc5 adc10 bench stress" -f study.awk >$(HAIRPIN_DIR)/$@.plan
	@set -e; for exe in lab lab_low; do \
		out=$(HAIRPIN_DIR)/$@-$$exe.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(HAIRPIN_DIR)/$@.plan >$$out; \
		for name in $(HAIRPIN_CASES); do \
			$(AWK) -F, -v name=$$name 'NR==1 || $$2==name' $$out >$$out-$$name; \
			$(AWK) -v count=64 -v stock=v4 -v csv=$@-$$name -f summary.awk $$out-$$name; \
		done; \
	done

# Diagnostic binary only. Rebuild the plant setup with distinct names so
# the sensitivity wrapper can change one quantity after normal setup.
$(HAIRPIN_DIR)/cases.o: cases.c | $(HAIRPIN_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Dprepare=hairpin_prepare -Dstress_supply=hairpin_stress -c $< -o $@

$(HAIRPIN_DIR)/diagnose: hairpin/diagnose.c $(HAIRPIN_DIR)/cases.o $(filter-out $(BUILD)/cases.o,$(OBJECTS))
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

.PHONY: hairpin-diagnose
hairpin-diagnose: $(HAIRPIN_DIR)/diagnose
	$(MAKE) LOW=1 BUILD=$(BUILD)/low $(BUILD)/low/hairpin/diagnose
	env -i PATH="$$PATH" sh hairpin/diagnose.sh $(BUILD)
