FE := $(BUILD)/qs138
QS_MOTORS := qs138_70 qs138_v3 qs138_5k qs138_5k_ll qs138_90 qs138_90_bias qs138_90_light

# Trial pairs use the same simulated assembly and initial conditions.
.PHONY: qs138 qs138-30000 qs138-40000
qs138: qs138-30000 qs138-40000
qs138-30000 qs138-40000: both | $(FE)
	$(AWK) -v hz=$(@:qs138-%=%) -v motors="$(QS_MOTORS)" -f study.awk >$(FE)/$@.plan
	@set -e; for exe in lab lab_low; do \
		out=$(FE)/$@-$$exe.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(FE)/$@.plan >$$out; \
		$(AWK) -v count=336 -v stock=v4 -v csv=$@ -f summary.awk $$out; \
	done

# Offline macOS tools. The C simulator uses the checked-in maps on any host.
FE_SOLVER := fem/base.h fem/solver.h
FE_FLAGS := -std=c++17 -O3 -Wall -Wextra -Werror -ffp-contract=off
FE_NAMES := qs90 qs90_bias qs90_light
FE_GRID := 0 1 2 3 4 5 6 7 8 9 10 11 12

$(FE):
	mkdir -p $@

$(FE)/ipm: qs138/ipm.cpp $(FE_SOLVER) | $(FE)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(FE)/pack: qs138/pack.cpp | $(FE)
	$(CXX) $(FE_FLAGS) $< -o $@

$(FE)/verify: qs138/verify.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(FE)
	$(CC) $(CPPFLAGS) -I. $(CFLAGS) $^ $(LDLIBS) -o $@

# Build separately per angle so make -j controls memory and CPU use.
.PRECIOUS: $(FE)/%-grid.csv
$(FE)/%-grid.csv: $(FE)/ipm
	VECLIB_MAXIMUM_THREADS=1 $< $(subst -, ,$*) > $@.tmp
	mv $@.tmp $@

$(FE)/%.bin: $(FE)/pack $(foreach i,$(FE_GRID),$(FE)/%-$(i)-grid.csv)
	$< $(FE)/$* $(PARAMS) $@.tmp 61
	mv $@.tmp $@

$(FE)/qs90.bin: PARAMS := .01145 28e-6
$(FE)/qs90_bias.bin: PARAMS := .01350 24e-6
$(FE)/qs90_light.bin: PARAMS := .00902 31e-6

# Independently drive the mesh with current and compare the spline at
# the resulting flux. The phase-shunt/low-side logic is downstream.
$(FE)/%-errors.csv: $(FE)/ipm $(FE)/verify data/%.bin
	VECLIB_MAXIMUM_THREADS=1 $< $* validate > $(FE)/$*-test.csv
	$(FE)/verify $(patsubst qs90%,qs138_90%,$*) < $(FE)/$*-test.csv > $@.tmp
	mv $@.tmp $@

.PHONY: qs138-maps qs138-verify
qs138-maps: $(addprefix $(FE)/,$(addsuffix .bin,$(FE_NAMES)))
	@for f in $^; do cmp data/$${f##*/} $$f || exit 1; done

qs138-verify: $(addprefix $(FE)/,$(addsuffix -errors.csv,$(FE_NAMES)))
	$(AWK) -F, -f qs138/verify.awk $^
