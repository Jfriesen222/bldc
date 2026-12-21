FOIL_DIR := $(BUILD)/foil
FOIL_CASES := foil foil_thin foil_high
FOIL_ENV := env -i PATH="$(PATH)" MOTOR_ERR=0.5 DRAG=0.006
FOIL_TRAIN := 0 2 4 6 8 10 12
FOIL_TEST := 1 3 5 7 9 11

$(FOIL_DIR):
	mkdir -p $@

$(FOIL_DIR)/solver: foil/model.cpp $(FE_SOLVER) fem/ac.h | $(FOIL_DIR)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(FOIL_DIR)/acfit: acfit.c fit.h | $(FOIL_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(FOIL_DIR)/admittance: fem/admittance.c | $(FOIL_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

.PRECIOUS: $(FOIL_DIR)/%-grid.csv $(FOIL_DIR)/%-ac.csv $(FOIL_DIR)/%-holdout.csv
$(FOIL_DIR)/%-grid.csv: $(FOIL_DIR)/solver
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ,$*) >$@.tmp
	mv $@.tmp $@

$(FOIL_DIR)/%-ac.csv: $(FOIL_DIR)/solver
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp
	mv $@.tmp $@

$(FOIL_DIR)/%-holdout.csv: $(FOIL_DIR)/solver
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, holdout ,$*) >$@.tmp
	mv $@.tmp $@

$(FOIL_DIR)/foil.bin: PARAMS := .0153 51e-6
$(FOIL_DIR)/foil_thin.bin: PARAMS := .015 55e-6
$(FOIL_DIR)/foil_high.bin: PARAMS := .0153 85e-6
$(FOIL_DIR)/%.bin: $(FE)/pack $(foreach k,$(FE_GRID),$(FOIL_DIR)/%-$(k)-grid.csv)
	$< $(FOIL_DIR)/$* $(PARAMS) $@.tmp
	mv $@.tmp $@

$(FOIL_DIR)/foil_ac.txt: PARAMS := .01511 .00765
$(FOIL_DIR)/foil_thin_ac.txt: PARAMS := .01505 .00825
$(FOIL_DIR)/foil_high_ac.txt: PARAMS := .01526 .01275
$(FOIL_DIR)/%_ac.txt: $(FOIL_DIR)/acfit $(foreach k,$(FOIL_TRAIN),$(FOIL_DIR)/%-$(k)-ac.csv)
	cat $(filter %.csv,$^) >$(FOIL_DIR)/$*-train.csv
	$< $(PARAMS) <$(FOIL_DIR)/$*-train.csv >$@.tmp
	mv $@.tmp $@

.PHONY: foil-maps foil-verify
foil-maps: $(foreach m,$(FOIL_CASES),$(FOIL_DIR)/$(m).bin $(FOIL_DIR)/$(m)_ac.txt)
	@for f in $^; do cmp foil/$${f##*/} $$f || exit 1; done

$(FOIL_DIR)/%-errors.csv: $(FOIL_DIR)/solver $(FE)/verify
	VECLIB_MAXIMUM_THREADS=1 $< $* validate >$(FOIL_DIR)/$*-static.csv
	$(FE)/verify $* <$(FOIL_DIR)/$*-static.csv >$@.tmp
	mv $@.tmp $@

$(FOIL_DIR)/%-response.csv: $(FOIL_DIR)/admittance $(BUILD)/lab $(foreach k,$(FOIL_TEST),$(FOIL_DIR)/%-$(k)-holdout.csv)
	cat $(filter %.csv,$^) >$(FOIL_DIR)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(FOIL_DIR)/$*-test.csv >$(FOIL_DIR)/$*-ac.plan
	env -i PATH="$(PATH)" $(BUILD)/lab admittance <$(FOIL_DIR)/$*-ac.plan >$(FOIL_DIR)/$*-transfer.txt
	$< $(if $(filter foil_high,$*),.029,.020) $(FOIL_DIR)/$*-transfer.txt <$(FOIL_DIR)/$*-test.csv >$@.tmp
	mv $@.tmp $@

foil-verify: $(foreach m,$(FOIL_CASES),$(FOIL_DIR)/$(m)-errors.csv $(FOIL_DIR)/$(m)-response.csv)
	$(AWK) -F, -f foil/verify.awk $^

.PHONY: foil foil-30000 foil-40000
foil: foil-30000 foil-40000
foil-30000 foil-40000: both | $(FOIL_DIR)
	@set -e; for m in $(FOIL_CASES); do \
		path=$(FOIL_DIR)/$$m-$(@:foil-%=%); \
		$(AWK) -v hz=$(@:foil-%=%) -v motors=$$m -f study.awk >$$path.plan; \
		for exe in lab lab_low; do \
			out=$$path-$$exe; \
			$(FOIL_ENV) $(BUILD)/$$exe study <$$path.plan >$$out.csv; \
			echo "$$m $(@:foil-%=%)"; \
			$(AWK) -v count=48 -v stock=v4 -f summary.awk $$out.csv; \
			$(FOIL_ENV) sh foil/prop.sh $(BUILD)/$$exe $$path.plan $$out; \
		done; \
	done
