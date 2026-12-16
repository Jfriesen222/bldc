# The reduced model runs everywhere. Only the offline field calculations
# below use Apple's sparse solver. Share the QS138 packer and hub AC solve.
SUPERFLUX := $(BUILD)/superflux
SUPERFLUX_AC := 0 1 2 3 4 5 6
SUPERFLUX_CHECK := $(FE_GRID) 13 14 15
SUPERFLUX_HELD := 1 3 5 7 9 11
SUPERFLUX_FILES := $(foreach i,$(SUPERFLUX_AC),$(SUPERFLUX)/ac-$(i).csv)

$(SUPERFLUX):
	mkdir -p $@

$(SUPERFLUX)/fem: superflux/model.cpp $(FE_SOLVER) fem/ac.h | $(SUPERFLUX)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(SUPERFLUX)/fit: acfit.c fit.h | $(SUPERFLUX)
	$(CC) -std=gnu99 -O2 -Wall -Wextra -Werror $< -lm -o $@

$(SUPERFLUX)/compare: superflux/compare.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(SUPERFLUX)
	$(CC) $(CPPFLAGS) -I. $(CFLAGS) $^ $(LDLIBS) -o $@

$(SUPERFLUX)/superflux-%-grid.csv: $(SUPERFLUX)/fem
	VECLIB_MAXIMUM_THREADS=1 $< grid $* >$@.tmp && mv $@.tmp $@

$(SUPERFLUX)/%.csv: $(SUPERFLUX)/fem
	VECLIB_MAXIMUM_THREADS=1 $< $(subst check ac,check-ac,$(subst -, ,$*)) >$@.tmp && mv $@.tmp $@

$(SUPERFLUX)/superflux.bin: $(FE)/pack $(foreach i,$(FE_GRID),$(SUPERFLUX)/superflux-$(i)-grid.csv)
	$< $(SUPERFLUX)/superflux .02409 .0001 $@.tmp && mv $@.tmp $@

$(SUPERFLUX)/superflux_ac.txt: $(SUPERFLUX)/fit $(SUPERFLUX_FILES)
	cat $(SUPERFLUX_FILES) | $< .02409 .012 >$@.tmp && mv $@.tmp $@

$(SUPERFLUX)/errors.csv: $(FE)/verify $(foreach i,$(SUPERFLUX_CHECK),$(SUPERFLUX)/validate-$(i).csv) superflux/superflux.bin
	$(AWK) 'NR==1 || FNR>1' $(filter %.csv,$^) | $< superflux >$@.tmp && mv $@.tmp $@

$(SUPERFLUX)/ac-errors.csv: $(SUPERFLUX)/compare $(foreach i,$(SUPERFLUX_HELD),$(SUPERFLUX)/check-ac-$(i).csv) superflux/superflux.bin superflux/superflux_ac.txt
	cat $(filter %.csv,$^) | $< >$@.tmp && mv $@.tmp $@

$(SUPERFLUX)/probe-errors.csv: $(SUPERFLUX)/compare $(foreach i,$(SUPERFLUX_CHECK),$(SUPERFLUX)/probe-$(i).csv) superflux/superflux.bin superflux/superflux_ac.txt
	cat $(filter %.csv,$^) | $< >$@.tmp && mv $@.tmp $@

.PHONY: superflux-maps superflux-verify superflux
superflux-maps: $(SUPERFLUX)/superflux.bin $(SUPERFLUX)/superflux_ac.txt
	@for f in $^; do cmp superflux/$${f##*/} $$f || exit 1; done

superflux-verify: $(SUPERFLUX)/probe-errors.csv $(SUPERFLUX)/errors.csv $(SUPERFLUX)/ac-errors.csv $(foreach i,$(SUPERFLUX_AC),$(SUPERFLUX)/sensitivity-$(i).csv)
	$(AWK) -F, -f superflux/verify.awk $^

superflux: both | $(SUPERFLUX)
	sh superflux/trials.sh $(BUILD)
