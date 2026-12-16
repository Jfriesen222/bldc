# Only regeneration of field tables needs macOS Accelerate.
G30_DIR := $(BUILD)/g30
G30_BASE := g30 g30_wide g30_fast
G30_ALL := $(G30_BASE)
G30_CASES := $(G30_ALL) g30_dc g30_wide_dc g30_fast_dc
G30_GRID := 0 1 2 3 4 5 6 7 8 9 10 11 12
G30_TRAIN := 0 2 4 6 8 10 12
G30_TEST := 1 3 5 7 9 11
G30_ENV := env -i PATH="$(PATH)" MOTOR_ERR=0.5 DRAG=0.006

$(G30_DIR):
	mkdir -p $@

$(G30_DIR)/hub: g30/model.cpp $(FE_SOLVER) fem/ac.h | $(G30_DIR)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(G30_DIR)/acfit: acfit.c fit.h | $(G30_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(G30_DIR)/admittance: fem/admittance.c | $(G30_DIR)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

# Static geometry and grid mirror the packer in qs138. Individual solves
# use one CPU thread so make -j2 bounds the expensive parallel work.
.PRECIOUS: $(G30_DIR)/%-grid.csv $(G30_DIR)/%-ac.csv $(G30_DIR)/%-holdout.csv
$(G30_DIR)/%-grid.csv: $(G30_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ,$*) >$@.tmp
	mv $@.tmp $@

$(G30_DIR)/%-ac.csv: $(G30_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp
	mv $@.tmp $@

$(G30_DIR)/%-holdout.csv: $(G30_DIR)/hub
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, holdout ,$*) >$@.tmp
	mv $@.tmp $@

$(G30_DIR)/g30.bin: PARAMS := .0207 60e-6
$(G30_DIR)/g30_wide.bin: PARAMS := .021 90e-6
$(G30_DIR)/g30_fast.bin: PARAMS := .0157 40e-6

$(G30_DIR)/%.bin: $(FE)/pack $(foreach k,$(G30_GRID),$(G30_DIR)/%-$(k)-grid.csv)
	$< $(G30_DIR)/$* $(PARAMS) $@.tmp
	mv $@.tmp $@

$(G30_DIR)/g30_ac.txt: PARAMS := .0207 .009
$(G30_DIR)/g30_wide_ac.txt: PARAMS := .021 .0135
$(G30_DIR)/g30_fast_ac.txt: PARAMS := .0157 .006

$(G30_DIR)/%_ac.txt: $(G30_DIR)/acfit $(foreach k,$(G30_TRAIN),$(G30_DIR)/%-$(k)-ac.csv)
	cat $(filter %.csv,$^) >$(G30_DIR)/$*-train.csv
	$< $(PARAMS) <$(G30_DIR)/$*-train.csv >$@.tmp
	mv $@.tmp $@

.PHONY: g30-maps g30-verify
g30-maps: $(foreach m,$(G30_BASE),$(G30_DIR)/$(m).bin $(G30_DIR)/$(m)_ac.txt)
	@for f in $^; do cmp g30/$${f##*/} $$f || exit 1; done

$(G30_DIR)/%-errors.csv: $(G30_DIR)/hub $(FE)/verify
	VECLIB_MAXIMUM_THREADS=1 $< $* validate >$(G30_DIR)/$*-static.csv
	$(FE)/verify $* <$(G30_DIR)/$*-static.csv >$@.tmp
	mv $@.tmp $@

$(G30_DIR)/%-response.csv: $(G30_DIR)/admittance $(BUILD)/lab $(foreach k,$(G30_TEST),$(G30_DIR)/%-$(k)-holdout.csv)
	cat $(filter %.csv,$^) >$(G30_DIR)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(G30_DIR)/$*-test.csv >$(G30_DIR)/$*-ac.plan
	env -i PATH="$(PATH)" $(BUILD)/lab admittance <$(G30_DIR)/$*-ac.plan >$(G30_DIR)/$*-transfer.txt
	$< $(if $(filter g30_fast,$*),.075,.090) $(G30_DIR)/$*-transfer.txt <$(G30_DIR)/$*-test.csv >$@.tmp
	mv $@.tmp $@

g30-verify: $(foreach m,$(G30_ALL),$(G30_DIR)/$(m)-errors.csv) $(foreach m,$(G30_BASE),$(G30_DIR)/$(m)-response.csv)
	@set -e; for m in $(G30_BASE); do \
		$(AWK) -F, -v name=$$m -f g30/metrics.awk $(G30_DIR)/$$m-static.csv $(G30_DIR)/$$m-test.csv; \
	done
	$(AWK) -F, -f g30/verify.awk $^

# Identical plan on every geometry so only the physical machine changes.
# The paired study includes detection, free-shaft commissioning and all
# eight planned cold starts even when calibration refuses to proceed.
.PHONY: g30 g30-30000 g30-40000 g30-diag
g30: g30-30000 g30-40000
g30-30000 g30-40000: both | $(G30_DIR)
	@set -e; for m in $(G30_CASES); do \
		path=$(G30_DIR)/$$m-$(@:g30-%=%); \
		$(AWK) -v hz=$(@:g30-%=%) -v motors=$$m -f study.awk >$$path.plan; \
		for exe in lab lab_low; do \
			$(G30_ENV) $(BUILD)/$$exe study <$$path.plan >$$path-$$exe.csv; \
			echo "$$m $(@:g30-%=%)"; \
			$(AWK) -v count=48 -v stock=v4 -f summary.awk $$path-$$exe.csv; \
		done; \
	done

# Optional independent replay for raw Ld/Lq, travel, peak current and codes.
g30-diag: both | $(G30_DIR)
	@set -e; for m in $(G30_CASES); do for hz in 30000 40000; do \
		path=$(G30_DIR)/$$m-$$hz; \
		$(AWK) -v hz=$$hz -v motors=$$m -f study.awk >$$path-diag.plan; \
		$(AWK) '{print $$1,"new hold",$$2,$$3+1,$$5,"0 0 1 .3",$$4,"0 0 0 0 0 0 0 0 0 0",$$3,"0 16"}' \
			$$path-diag.plan >$$path-detect.plan; \
		for exe in lab lab_low; do \
			$(G30_ENV) $(BUILD)/$$exe detect <$$path-detect.plan >$$path-$$exe-detect.csv; \
			$(AWK) 'FNR==NR {a[NR]=$$6; f[NR]=$$4; next} FNR>1 {n=FNR-1; print $$1,"new hold",$$2,$$3+1,a[n],"0 0 1 .3",f[n],"0 0 0 0",$$8,$$9,"0 0 0 0",$$3-1,"0 16"}' \
				$$path-diag.plan FS=, $$path-$$exe-detect.csv >$$path-$$exe-cal.plan; \
			$(G30_ENV) $(BUILD)/$$exe cal <$$path-$$exe-cal.plan >$$path-$$exe-cal.csv; \
			$(AWK) -F, -f g30/replay.awk $$path-$$exe-detect.csv $$path-$$exe-cal.csv $$path-diag.plan >$$path-$$exe-replay.plan; \
			$(G30_ENV) $(BUILD)/$$exe <$$path-$$exe-replay.plan >$$path-$$exe-replay.csv; \
		done; \
	done; done
