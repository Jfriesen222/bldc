BB := $(BUILD)/bbshd
BB_MOTORS := bbshd bbshd_7t
BB_TRAIN := 0 2 4 6 8 10 12
BB_HELD := 1 3 5 7 9 11
BB_FINE := $(FE_GRID) 13 14 15 16 17 18

$(BB):
	mkdir -p $@

$(BB)/ipm: bbshd/model.cpp $(FE_SOLVER) fem/ac.h | $(BB)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(BB)/fit: acfit.c fit.h | $(BB)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

.PRECIOUS: $(BB)/%-grid.csv $(BB)/%-ac.csv $(BB)/%-held.csv $(BB)/%-validate.csv
$(BB)/%-grid.csv: $(BB)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, grid ,$*) >$@.tmp && mv $@.tmp $@

$(BB)/%-ac.csv: $(BB)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp && mv $@.tmp $@

$(BB)/%-held.csv: $(BB)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, held ,$*) >$@.tmp && mv $@.tmp $@

$(BB)/%-validate.csv: $(BB)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, validate ,$*) >$@.tmp && mv $@.tmp $@

$(BB)/bbshd.bin: PARAMS := .01935 80e-6
$(BB)/bbshd_7t.bin: PARAMS := .0195 70e-6
$(BB)/%.bin: $(FE)/pack $(foreach i,$(FE_GRID),$(BB)/%-$(i)-grid.csv)
	$< $(BB)/$* $(PARAMS) $@.tmp 37 && mv $@.tmp $@

$(BB)/bbshd_ac.txt: PARAMS := .01935 .012
$(BB)/bbshd_7t_ac.txt: PARAMS := .0195 .0105
$(BB)/%_ac.txt: $(BB)/fit $(foreach i,$(BB_TRAIN),$(BB)/%-$(i)-ac.csv)
	cat $(filter %.csv,$^) | $< $(PARAMS) >$@.tmp && mv $@.tmp $@

.PHONY: bbshd-maps
bbshd-maps: $(foreach m,$(BB_MOTORS),$(BB)/$(m).bin $(BB)/$(m)_ac.txt)
	@for f in $^; do cmp bbshd/$${f##*/} $$f || exit 1; done

$(BB)/mechanics: bbshd/mechanics.c gearbox.h plant.h | $(BB)
	$(CC) $(CFLAGS) -I. $< $(LDLIBS) -o $@

$(BB)/%-static.csv: $(FE)/verify $(foreach i,$(BB_FINE),$(BB)/%-$(i)-validate.csv)
	$(AWK) 'NR==1 || FNR>1' $(filter %.csv,$^) | $< $* >$@.tmp && mv $@.tmp $@

BB_MODELS := bbshd bbshd_7t bbshd_drag bbshd_wheel
.PHONY: bbshd bbshd-30000 bbshd-40000
bbshd: bbshd-30000 bbshd-40000
bbshd-30000 bbshd-40000: both | $(BB)
	@set -e; for motor in $(BB_MODELS); do \
		sh fem/geared.sh $(BUILD) $$motor $(@:bbshd-%=%) bbshd; \
	done

$(BB)/admittance: fem/admittance.c | $(BB)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(BB)/bbshd-response.csv: RESISTANCE := .043
$(BB)/bbshd_7t-response.csv: RESISTANCE := .0326
$(BB)/%-response.csv: $(BB)/admittance $(BUILD)/lab $(foreach i,$(BB_HELD),$(BB)/%-$(i)-held.csv)
	cat $(filter %.csv,$^) >$(BB)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(BB)/$*-test.csv >$(BB)/$*-ac.plan
	env -i PATH="$$PATH" $(BUILD)/lab admittance <$(BB)/$*-ac.plan >$(BB)/$*-transfer.txt
	$< $(RESISTANCE) $(BB)/$*-transfer.txt <$(BB)/$*-test.csv >$@.tmp && mv $@.tmp $@

.PHONY: bbshd-verify
bbshd-verify: $(BB)/mechanics $(foreach m,$(BB_MOTORS),$(BB)/$(m)-static.csv $(BB)/$(m)-response.csv)
	@for m in $(BB_MOTORS); do \
		$(AWK) -F, -f bbshd/rating.awk $(BB)/$$m-*-validate.csv || exit 1; \
		VECLIB_MAXIMUM_THREADS=1 $(BB)/ipm $$m wire 6 >$(BB)/$$m-wire.csv || exit 1; \
	done
	$(BB)/mechanics
	$(AWK) -F, -f fem/geared.awk $(filter %.csv,$^)

.PHONY: bbshd-replay bbshd-replay-30000 bbshd-replay-40000
bbshd-replay: bbshd-replay-30000 bbshd-replay-40000
bbshd-replay-30000 bbshd-replay-40000:
	@set -e; for motor in $(BB_MODELS); do \
		sh fem/replay.sh $(BUILD) $$motor $(@:bbshd-replay-%=%) bbshd; \
	done
