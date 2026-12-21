RC := $(BUILD)/rc
RC_MOTORS := rc rc_thin
RC_TRAIN := 0 2 4 6 8 10 12
RC_HELD := 1 3 5 7 9 11
RC_FINE := $(FE_GRID) 13 14 15 16 17 18

$(RC):
	mkdir -p $@

$(RC)/ipm: rc/model.cpp $(FE_SOLVER) fem/ac.h | $(RC)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(RC)/fit: acfit.c fit.h | $(RC)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

.PRECIOUS: $(RC)/%-grid.csv $(RC)/%-ac.csv $(RC)/%-held.csv $(RC)/%-validate.csv
$(RC)/%-grid.csv: $(RC)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, grid ,$*) >$@.tmp && mv $@.tmp $@

$(RC)/%-ac.csv: $(RC)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ac ,$*) >$@.tmp && mv $@.tmp $@

$(RC)/%-held.csv: $(RC)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, held ,$*) >$@.tmp && mv $@.tmp $@

$(RC)/%-validate.csv: $(RC)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, validate ,$*) >$@.tmp && mv $@.tmp $@

$(RC)/rc.bin $(RC)/rc_thin.bin: PARAMS := .00125 2e-6
$(RC)/%.bin: $(FE)/pack $(foreach i,$(FE_GRID),$(RC)/%-$(i)-grid.csv)
	$< $(RC)/$* $(PARAMS) $@.tmp && mv $@.tmp $@

$(RC)/rc_ac.txt $(RC)/rc_thin_ac.txt: PARAMS := .00125 .0003
$(RC)/%_ac.txt: $(RC)/fit $(foreach i,$(RC_TRAIN),$(RC)/%-$(i)-ac.csv)
	cat $(filter %.csv,$^) | $< $(PARAMS) >$@.tmp && mv $@.tmp $@

.PHONY: rc-maps
rc-maps: $(foreach m,$(RC_MOTORS),$(RC)/$(m).bin $(RC)/$(m)_ac.txt)
	@for f in $^; do cmp rc/$${f##*/} $$f || exit 1; done


$(RC)/%-static.csv: $(FE)/verify $(foreach i,$(RC_FINE),$(RC)/%-$(i)-validate.csv)
	$(AWK) 'NR==1 || FNR>1' $(filter %.csv,$^) | $< $* >$@.tmp && mv $@.tmp $@

RC_MODELS := $(RC_MOTORS) rc_6s rc_r
.PHONY: rc rc-30000 rc-40000
rc: rc-30000 rc-40000
rc-30000 rc-40000: both | $(RC)
	@set -e; for motor in $(RC_MODELS); do \
		sh rc/study.sh $(BUILD) $$motor $(@:rc-%=%); \
	done

$(RC)/admittance: fem/admittance.c | $(RC)
	$(CC) $(CFLAGS) $< $(LDLIBS) -o $@

$(RC)/rc-response.csv $(RC)/rc_thin-response.csv: RESISTANCE := .003
$(RC)/%-response.csv: $(RC)/admittance $(BUILD)/lab $(foreach i,$(RC_HELD),$(RC)/%-$(i)-held.csv)
	cat $(filter %.csv,$^) >$(RC)/$*-test.csv
	$(AWK) -F, '$$4 {for (j=0; j<2; j++) printf "%s %.15g %g %g %g %d 64\n", "$*", $$1*atan2(0,-1)/180,$$2,$$3,$$4,j}' \
		$(RC)/$*-test.csv >$(RC)/$*-ac.plan
	env -i PATH="$$PATH" $(BUILD)/lab admittance <$(RC)/$*-ac.plan >$(RC)/$*-transfer.txt
	$< $(RESISTANCE) $(RC)/$*-transfer.txt <$(RC)/$*-test.csv >$@.tmp && mv $@.tmp $@

.PHONY: rc-verify
rc-verify: $(foreach m,$(RC_MOTORS),$(RC)/$(m)-static.csv $(RC)/$(m)-response.csv)
	@for m in $(RC_MOTORS); do \
		$(AWK) -F, -f rc/rating.awk $(RC)/$$m-*-validate.csv || exit 1; \
		VECLIB_MAXIMUM_THREADS=1 $(RC)/ipm $$m wire 6 >$(RC)/$$m-wire.csv || exit 1; \
	done
	$(AWK) -F, -f rc/verify.awk $^
