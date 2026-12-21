# Only regeneration of field tables needs macOS Accelerate.
QS205_DIR := $(BUILD)/qs205
QS205_BASE := qs205_4t qs205_wide qs205_thin
QS205_ALL := $(QS205_BASE) qs205_3t qs205_5t
QS205_CASES := $(QS205_ALL) qs205_4t_dc qs205_wide_dc
QS205_GRID := 0 1 2 3 4 5 6 7 8 9 10 11 12
QS205_TRAIN := 0 2 4 6 8 10 12
QS205_TEST := 1 3 5 7 9 11
QS205_ENV := env -i PATH="$(PATH)" MOTOR_ERR=0.5 DRAG=0.006

$(QS205_DIR):
	mkdir -p $@

$(QS205_DIR)/hub: qs205/model.cpp $(FE_SOLVER) fem/ac.h | $(QS205_DIR)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(QS205_DIR)/acfit: acfit.c fit.h | $(QS205_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(QS205_DIR)/admittance: fem/admittance.c | $(QS205_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

# Static geometry and grid mirror the packer in qs138. Individual solves
# use one CPU thread so make -j2 bounds the expensive parallel work.
.PRECIOUS: $(QS205_DIR)/%-grid.csv $(QS205_DIR)/%-ac.csv $(QS205_DIR)/%-holdout.csv
$(QS205_DIR)/%-grid.csv: $(QS205_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ,$*) >$@.tmp
	mv $@.tmp $@

$(QS205_DIR)/%-ac.csv: $(QS205_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp
	mv $@.tmp $@

$(QS205_DIR)/%-holdout.csv: $(QS205_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, holdout ,$*) >$@.tmp
	mv $@.tmp $@

$(QS205_DIR)/qs205_4t.bin: PARAMS := .03225 95e-6
$(QS205_DIR)/qs205_wide.bin: PARAMS := .0305 125e-6
$(QS205_DIR)/qs205_thin.bin: PARAMS := .0335 80e-6

$(QS205_DIR)/%.bin: $(FE)/pack $(foreach k,$(QS205_GRID),$(QS205_DIR)/%-$(k)-grid.csv)
	$< $(QS205_DIR)/$* $(PARAMS) $@.tmp
	mv $@.tmp $@

$(QS205_DIR)/qs205_4t_ac.txt: PARAMS := .03225 .01425
$(QS205_DIR)/qs205_wide_ac.txt: PARAMS := .0305 .01875
$(QS205_DIR)/qs205_thin_ac.txt: PARAMS := .0335 .012

$(QS205_DIR)/%_ac.txt: $(QS205_DIR)/acfit $(foreach k,$(QS205_TRAIN),$(QS205_DIR)/%-$(k)-ac.csv)
	cat $(filter %.csv,$^) >$(QS205_DIR)/$*-train.csv
	$< $(PARAMS) <$(QS205_DIR)/$*-train.csv >$@.tmp
	mv $@.tmp $@

.PHONY: qs205-maps qs205-verify
qs205-maps: $(foreach m,$(QS205_BASE),$(QS205_DIR)/$(m).bin $(QS205_DIR)/$(m)_ac.txt)
	@for f in $^; do cmp qs205/$${f##*/} $$f || exit 1; done

$(QS205_DIR)/%-errors.csv: $(QS205_DIR)/hub $(FE)/verify
	VECLIB_MAXIMUM_THREADS=1 $< $* validate >$(QS205_DIR)/$*-static.csv
	$(FE)/verify $* <$(QS205_DIR)/$*-static.csv >$@.tmp
	mv $@.tmp $@

$(QS205_DIR)/%-response.csv: $(QS205_DIR)/admittance $(BUILD)/lab $(foreach k,$(QS205_TEST),$(QS205_DIR)/%-$(k)-holdout.csv)
	cat $(filter %.csv,$^) >$(QS205_DIR)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(QS205_DIR)/$*-test.csv >$(QS205_DIR)/$*-ac.plan
	env -i PATH="$(PATH)" $(BUILD)/lab admittance <$(QS205_DIR)/$*-ac.plan >$(QS205_DIR)/$*-transfer.txt
	$< .02425 $(QS205_DIR)/$*-transfer.txt <$(QS205_DIR)/$*-test.csv >$@.tmp
	mv $@.tmp $@

qs205-verify: $(foreach m,$(QS205_ALL),$(QS205_DIR)/$(m)-errors.csv) $(foreach m,$(QS205_BASE),$(QS205_DIR)/$(m)-response.csv)
	$(AWK) -F, -f qs205/verify.awk $^

# Identical plan on every geometry so only the physical machine changes.
# The paired study includes detection, free-shaft commissioning and all
# eight planned cold starts even when calibration refuses to proceed.
.PHONY: qs205 qs205-30000 qs205-40000 qs205-diag
qs205: qs205-30000 qs205-40000
qs205-30000 qs205-40000: both | $(QS205_DIR)
	@set -e; for m in $(QS205_CASES); do \
		path=$(QS205_DIR)/$$m-$(@:qs205-%=%); \
		$(AWK) -v hz=$(@:qs205-%=%) -v motors=$$m -f study.awk >$$path.plan; \
		for exe in lab lab_low; do \
			$(QS205_ENV) $(BUILD)/$$exe study <$$path.plan >$$path-$$exe.csv; \
			echo "$$m $(@:qs205-%=%)"; \
			$(AWK) -v count=48 -v stock=v4 -f summary.awk $$path-$$exe.csv; \
		done; \
	done

# Optional independent replay for raw Ld/Lq, travel, peak current and codes.
qs205-diag: both | $(QS205_DIR)
	@set -e; for m in $(QS205_CASES); do for hz in 30000 40000; do \
		path=$(QS205_DIR)/$$m-$$hz; \
		$(AWK) -v hz=$$hz -v motors=$$m -f study.awk >$$path-diag.plan; \
		$(AWK) '{print $$1,"new hold",$$2,$$3+1,$$5,"0 0 1 .3",$$4,"0 0 0 0 0 0 0 0 0 0",$$3,"0 16"}' \
			$$path-diag.plan >$$path-detect.plan; \
		for exe in lab lab_low; do \
			$(QS205_ENV) $(BUILD)/$$exe detect <$$path-detect.plan >$$path-$$exe-detect.csv; \
			$(AWK) 'FNR==NR {a[NR]=$$6; f[NR]=$$4; next} FNR>1 {n=FNR-1; print $$1,"new hold",$$2,$$3+1,a[n],"0 0 1 .3",f[n],"0 0 0 0",$$8,$$9,"0 0 0 0",$$3-1,"0 16"}' \
				$$path-diag.plan FS=, $$path-$$exe-detect.csv >$$path-$$exe-cal.plan; \
			$(QS205_ENV) $(BUILD)/$$exe cal <$$path-$$exe-cal.plan >$$path-$$exe-cal.csv; \
		done; \
	done; done
