# The C simulator reads the checked-in .bin and _ac.txt files directly.
TM_DIR := $(BUILD)/tmotor
TM_MOTORS := tm_u8 tm_u8lite tm_p80 tm_mn1018 tm_u15ii tm_mn1330 tm_u15xxl
TM_GRID := 0 1 2 3 4 5 6 7 8 9 10 11 12

$(TM_DIR):
	mkdir -p $@

$(TM_DIR)/rating: tmotor/rating.c tmotor/prop.h cases.h $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(TM_DIR)
	$(CC) $(CPPFLAGS) -I. $(CFLAGS) $(filter-out %.h,$^) $(LDLIBS) -o $@

.PHONY: tmotor-rating tmotor
tmotor-rating: $(TM_DIR)/rating
	env -i PATH="$(PATH)" $< $(TM_MOTORS) >$(TM_DIR)/rating.csv
	cat $(TM_DIR)/rating.csv

tmotor: both sensorless tmotor-rating
	$(MAKE) LOW=1 BUILD=$(BUILD)/low sensorless
	sh tmotor/study.sh "$(BUILD)" "$(TM_MOTORS)"

# Same assemblies, with eight distinct motion profiles and a stock V4 pair.
.PHONY: tmotor-paired
tmotor-paired: both | $(TM_DIR)
	@set -e; for hz in 30000 40000; do \
		$(AWK) -v hz=$$hz -v motors="$(TM_MOTORS)" -f study.awk; \
	done >$(TM_DIR)/paired.plan
	@set -e; for exe in lab lab_low; do \
		out=$(TM_DIR)/paired-$$exe.csv; \
		env -i PATH="$(PATH)" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 \
			$(BUILD)/$$exe study <$(TM_DIR)/paired.plan >$$out; \
		$(AWK) -v stock=v4 -v count=$$((96 * $(words $(TM_MOTORS)))) -f summary.awk $$out; \
	done

# Offline map generation and field verification require macOS Accelerate.
$(TM_DIR)/model: tmotor/model.cpp $(FE_SOLVER) | $(TM_DIR)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(TM_DIR)/ac: tmotor/model.cpp $(FE_SOLVER) fem/ac.h | $(TM_DIR)
	$(CXX) $(FE_FLAGS) -DTMOTOR_AC $< -framework Accelerate -o $@

$(TM_DIR)/acfit: acfit.c fit.h | $(TM_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(TM_DIR)/admittance: fem/admittance.c | $(TM_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

.PRECIOUS: $(TM_DIR)/%-grid.csv $(TM_DIR)/%-train.csv $(TM_DIR)/%-test.csv
$(TM_DIR)/%-grid.csv: $(TM_DIR)/model
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ,$*) >$@.tmp
	mv $@.tmp $@

$(TM_DIR)/%-train.csv: $(TM_DIR)/ac
	VECLIB_MAXIMUM_THREADS=1 $< $* ac >$@.tmp
	mv $@.tmp $@

$(TM_DIR)/%.bin: $(FE)/pack $(TM_DIR)/model $(foreach k,$(TM_GRID),$(TM_DIR)/%-$(k)-grid.csv)
	set -- $$($(TM_DIR)/model $* params) && $< $(TM_DIR)/$* $$1 $$2 $@.tmp
	mv $@.tmp $@

$(TM_DIR)/%_ac.txt: $(TM_DIR)/acfit $(TM_DIR)/ac $(TM_DIR)/%-train.csv
	set -- $$($(TM_DIR)/ac $* params) && $< $$1 $$3 <$(TM_DIR)/$*-train.csv >$@.tmp
	mv $@.tmp $@

.PHONY: tmotor-maps tmotor-verify tmotor-refine
tmotor-maps: $(foreach m,$(TM_MOTORS),$(TM_DIR)/$(m).bin $(TM_DIR)/$(m)_ac.txt)
	@for f in $^; do cmp tmotor/$${f##*/} $$f || exit 1; done

$(TM_DIR)/%-errors.csv: $(TM_DIR)/model $(FE)/verify tmotor/%.bin
	VECLIB_MAXIMUM_THREADS=1 $< $* validate >$(TM_DIR)/$*-validate.csv
	$(FE)/verify $* <$(TM_DIR)/$*-validate.csv >$@.tmp
	mv $@.tmp $@

$(TM_DIR)/%-fine.csv: $(TM_DIR)/model $(FE)/verify tmotor/%.bin
	VECLIB_MAXIMUM_THREADS=1 $< $* validate 2 >$(TM_DIR)/$*-refine.csv
	$(FE)/verify $* <$(TM_DIR)/$*-refine.csv >$@.tmp
	mv $@.tmp $@

$(TM_DIR)/%-test.csv: $(TM_DIR)/ac
	VECLIB_MAXIMUM_THREADS=1 $< $* holdout >$@.tmp
	mv $@.tmp $@

$(TM_DIR)/%-response.csv: $(TM_DIR)/admittance $(BUILD)/lab $(TM_DIR)/%-test.csv tmotor/%.bin tmotor/%_ac.txt
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(TM_DIR)/$*-test.csv >$(TM_DIR)/$*-ac.plan
	env -i PATH="$(PATH)" $(BUILD)/lab admittance <$(TM_DIR)/$*-ac.plan >$(TM_DIR)/$*-transfer.txt
	$(BUILD)/lab limits >$(TM_DIR)/$*-limits.csv
	$< $$($(AWK) -F, '$$1=="$*" {print $$2}' $(TM_DIR)/$*-limits.csv) $(TM_DIR)/$*-transfer.txt \
		<$(TM_DIR)/$*-test.csv >$@.tmp
	mv $@.tmp $@

tmotor-verify: $(foreach m,$(TM_MOTORS),$(TM_DIR)/$(m)-errors.csv $(TM_DIR)/$(m)-response.csv)
	$(AWK) -F, -f tmotor/verify.awk $^

tmotor-refine: $(foreach m,$(TM_MOTORS),$(TM_DIR)/$(m)-fine.csv)
	$(AWK) -F, -f tmotor/verify.awk $^

.PHONY: tmotor-spread
$(TM_DIR)/%-spread.csv: $(TM_DIR)/ac
	VECLIB_MAXIMUM_THREADS=1 $< $* sensitivity >$@.tmp
	mv $@.tmp $@

tmotor-spread: $(foreach m,$(TM_MOTORS),$(TM_DIR)/$(m)-spread.csv)
	$(AWK) -F, -f tmotor/spread.awk $^ >$(TM_DIR)/sensitivity.csv
	cat $(TM_DIR)/sensitivity.csv
