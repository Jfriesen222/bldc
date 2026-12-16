G310 := $(BUILD)/g310
G310_MOTORS := g310 g310_8t
G310_TRAIN := 0 2 4 6 8 10 12
G310_HELD := 1 3 5 7 9 11
G310_FINE := $(FE_GRID) 13 14 15 16 17 18

$(G310):
	mkdir -p $@

$(G310)/ipm: g310/model.cpp $(FE_SOLVER) fem/ac.h | $(G310)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(G310)/fit: acfit.c fit.h | $(G310)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

.PRECIOUS: $(G310)/%-grid.csv $(G310)/%-ac.csv $(G310)/%-held.csv $(G310)/%-validate.csv
$(G310)/%-grid.csv: $(G310)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, grid ,$*) >$@.tmp && mv $@.tmp $@

$(G310)/%-ac.csv: $(G310)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp && mv $@.tmp $@

$(G310)/%-held.csv: $(G310)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, held ,$*) >$@.tmp && mv $@.tmp $@

$(G310)/%-validate.csv: $(G310)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, validate ,$*) >$@.tmp && mv $@.tmp $@

$(G310)/g310.bin: PARAMS := .00735 24e-6
$(G310)/%.bin: $(FE)/pack $(foreach i,$(FE_GRID),$(G310)/%-$(i)-grid.csv)
	$< $(G310)/$* $(PARAMS) $@.tmp && mv $@.tmp $@

$(G310)/g310_ac.txt: PARAMS := .00735 .0036
$(G310)/g310_8t_ac.txt: PARAMS := .00588 .00288
$(G310)/%_ac.txt: $(G310)/fit $(foreach i,$(G310_TRAIN),$(G310)/%-$(i)-ac.csv)
	cat $(filter %.csv,$^) | $< $(PARAMS) >$@.tmp && mv $@.tmp $@

.PHONY: g310-maps
g310-maps: $(G310)/g310.bin $(foreach m,$(G310_MOTORS), $(G310)/$(m)_ac.txt)
	@for f in $^; do cmp g310/$${f##*/} $$f || exit 1; done

$(G310)/mechanics: g310/mechanics.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(G310)
	$(CC) $(CPPFLAGS) $(CFLAGS) -I. $^ $(LDLIBS) -o $@

$(G310)/%-static.csv: $(FE)/verify $(foreach i,$(G310_FINE),$(G310)/%-$(i)-validate.csv)
	$(AWK) 'NR==1 || FNR>1' $(filter %.csv,$^) | $< $* >$@.tmp && mv $@.tmp $@

G310_MODELS := $(G310_MOTORS) g310_drag g310_bare
.PHONY: g310 g310-30000 g310-40000
g310: g310-30000 g310-40000
g310-30000 g310-40000: both | $(G310)
	@set -e; for motor in $(G310_MODELS); do \
		sh fem/geared.sh $(BUILD) $$motor $(@:g310-%=%) g310; \
	done

$(G310)/admittance: fem/admittance.c | $(G310)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(G310)/g310-response.csv: RESISTANCE := .062
$(G310)/g310_8t-response.csv: RESISTANCE := .049
$(G310)/%-response.csv: $(G310)/admittance $(BUILD)/lab $(foreach i,$(G310_HELD),$(G310)/%-$(i)-held.csv)
	cat $(filter %.csv,$^) >$(G310)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(G310)/$*-test.csv >$(G310)/$*-ac.plan
	env -i PATH="$$PATH" $(BUILD)/lab admittance <$(G310)/$*-ac.plan >$(G310)/$*-transfer.txt
	$< $(RESISTANCE) $(G310)/$*-transfer.txt <$(G310)/$*-test.csv >$@.tmp && mv $@.tmp $@

.PHONY: g310-verify
g310-verify: $(G310)/mechanics $(foreach m,$(G310_MOTORS),$(G310)/$(m)-static.csv $(G310)/$(m)-response.csv)
	@for m in $(G310_MOTORS); do \
		$(AWK) -F, -f g310/rating.awk $(G310)/$$m-*-validate.csv || exit 1; \
		VECLIB_MAXIMUM_THREADS=1 $(G310)/ipm $$m wire 6 >$(G310)/$$m-wire.csv || exit 1; \
	done
	$(G310)/mechanics
	$(AWK) -F, -f fem/geared.awk $(filter %.csv,$^)

.PHONY: g310-replay g310-replay-30000 g310-replay-40000
g310-replay: g310-replay-30000 g310-replay-40000
g310-replay-30000 g310-replay-40000:
	@set -e; for motor in $(G310_MODELS); do \
		sh fem/replay.sh $(BUILD) $$motor $(@:g310-replay-%=%) g310; \
	done
