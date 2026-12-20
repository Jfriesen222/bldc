.DEFAULT_GOAL := all
ROOT := ../..
BUILD ?= $(ROOT)/build/hfi_lab/native$(if $(ZV),-$(ZV))
AWK ?= awk
# SHUNTS=2 models a controller with two shunts.
SHUNTS ?= 3
# The calibrations of LC-HFI and the flux observer are in the Saturation
# Detection package. Its own headers come after those of the firmware.
PKG ?= $(ROOT)/../vesc_pkg-sat-detect/sat_detect/cal_lib
PKG_IF ?= $(PKG)/../../c_libs
CPPFLAGS := -I$(BUILD) -I../virtual_motor -I$(ROOT) -I$(ROOT)/motor -I$(ROOT)/util -I$(PKG) \
	-DNO_STM32 $(if $(filter 2,$(SHUNTS)),,-DHW_HAS_3_SHUNTS)
ifeq ($(LOW),1)
CPPFLAGS += -DHFI_LAB_LOW_SIDE
else
CPPFLAGS += -DHW_HAS_PHASE_SHUNTS
endif
CFLAGS := -std=gnu99 -O3 -Wall -Wextra -Werror -fno-math-errno -ffp-contract=off -MMD -MP
# The MCU build treats unsuffixed FP constants as floats. Keep the plant
# in double precision and apply the firmware rule to controller objects only.
ifneq (,$(findstring clang,$(shell $(CC) --version)))
SINGLE := -cl-single-precision-constant
else
SINGLE := -fsingle-precision-constant
endif
$(BUILD)/firmware.o $(BUILD)/utils_math.o $(BUILD)/hfi_saturation.o $(BUILD)/hfi_calibration.o: CFLAGS += $(SINGLE)
LDLIBS := -lm
SOURCES := plant.c delta.c hysteresis.c inverter.c relaxation.c firmware.c coast.c cases.c commission.c detect.c checks.c convergence.c bench.c campaign.c tones.c
OBJECTS := $(SOURCES:%.c=$(BUILD)/%.o) $(BUILD)/utils_math.o $(BUILD)/hfi_saturation.o $(BUILD)/hfi_calibration.o

.PHONY: all clean low both check settings adapter
all: $(BUILD)/lab
both: all low
low:
	$(MAKE) LOW=1 BUILD=$(BUILD)/low all
	tmp=$(BUILD)/lab_low.$$$$; cp $(BUILD)/low/lab $$tmp && mv -f $$tmp $(BUILD)/lab_low

# A calibration file can include the estimator before the board header.
.PHONY: layout
layout: | $(BUILD)
	mkdir -p $(BUILD)/layout
	printf '%s\n' '#if PHASE' '#define HW_HAS_PHASE_SHUNTS' '#endif' >$(BUILD)/layout/hw.h
	$(CC) -fsyntax-only -DUSE_STDPERIPH_DRIVER -DPHASE=0 -I$(BUILD)/layout -I$(ROOT)/motor -I$(PKG) layout.c
	$(CC) -fsyntax-only -DUSE_STDPERIPH_DRIVER -DPHASE=1 -I$(BUILD)/layout -I$(ROOT)/motor -I$(PKG) layout.c

check: layout both settings shared-rate adapter normal geared flux-check sensorless
	$(MAKE) LOW=1 BUILD=$(BUILD)/low normal sensorless
	$(MAKE) LOW=1 BUILD=$(BUILD)/low adapter
	$(BUILD)/lab check
	$(BUILD)/lab_low check
	$(MAKE) slot-fit axial-fit

# Weak saliency with strong d-axis saturation. The transverse response
# alone loses its restoring slope at one or more of these loads.
.PHONY: axial-fit
axial-fit: both
	set -e; for exe in lab lab_low; do \
		env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 \
			$(BUILD)/$$exe margin <data/axial-fit.txt >$(BUILD)/axial-$$exe.csv; \
		$(AWK) -F, 'NR>1 && !$$9 && $$10==0 && $$32 {ok++} END {if (NR!=17 || ok!=16) exit 1}' \
			$(BUILD)/axial-$$exe.csv; \
	done

# The initial scan falls between two classifiers. An independent winding
# sweep must confirm the sixth harmonic before any of the eight drives.
.PHONY: slot-fit
slot-fit: both
	env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 \
		$(BUILD)/lab_low margin <data/g30-fit.txt >$(BUILD)/g30-fit.csv
	$(AWK) -F, 'NR>1 && !$$9 && $$10==5 && $$32 {ok++} END {if (NR!=9 || ok!=8) exit 1}' $(BUILD)/g30-fit.csv

.PHONY: shared-rate
shared-rate: | $(BUILD)
	CC="$(CC)" AWK="$(AWK)" sh dual/rate.sh "$(ROOT)" "$(BUILD)/shared-rate"

settings: | $(BUILD)
	$(AWK) -v part=sanitize -f settings.awk $(ROOT)/motor/mc_interface.c >$(BUILD)/sanitize.inc
	$(AWK) -v part=fields -f settings.awk $(ROOT)/confgenerator.c >$(BUILD)/fields.inc
	$(CC) $(CPPFLAGS) -I$(ROOT)/applications $(CFLAGS) settings.c $(ROOT)/util/buffer.c -o $(BUILD)/stock_conf
	$(CC) $(CPPFLAGS) -I$(ROOT)/applications $(CFLAGS) -DHFI_SAT_FOC -DFOC_FLUX_OBSERVER \
		-DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) settings.c $(ROOT)/util/buffer.c \
		$(ROOT)/motor/hfi_foc.c $(ROOT)/motor/hfi_saturation.c $(ROOT)/util/utils_math.c $(LDLIBS) -o $(BUILD)/hfi_conf
	$(BUILD)/stock_conf
	$(BUILD)/hfi_conf

.PHONY: geared
geared: $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o
	$(CC) $(CPPFLAGS) $(CFLAGS) geared.c $^ $(LDLIBS) -o $(BUILD)/geared
	gzip -dc data/geared.txt.gz | $(BUILD)/geared

# Substitute host peripherals, retaining the complete adapter body.
BOARD_PLANT := $(addprefix $(BUILD)/,plant.o delta.o hysteresis.o inverter.o relaxation.o cases.o)
.PHONY: normal reversals
reversals: normal
	$(MAKE) LOW=1 BUILD=$(BUILD)/low normal
	$(BUILD)/normal reversals
	$(BUILD)/low/normal reversals

normal: $(BUILD)/production.inc $(BOARD_PLANT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SINGLE) -DHFI_SAT_FOC -DFOC_FLUX_OBSERVER -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) \
		normal.c one_dof.c $(ROOT)/motor/hfi_saturation.c $(ROOT)/motor/hfi_foc.c $(ROOT)/motor/foc_flux.c \
		$(ROOT)/util/utils_math.c $(BOARD_PLANT) $(LDLIBS) -o $(BUILD)/normal
	$(BUILD)/normal

.PHONY: flux-check
flux-check: layout
	# As on STM32 the shunt type must come from the board header.
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SINGLE) -DFOC_FLUX_OBSERVER -DUSE_STDPERIPH_DRIVER \
		-UHW_HAS_PHASE_SHUNTS -I$(BUILD)/layout -DPHASE=$(if $(filter 1,$(LOW)),0,1) \
		flux_check.c $(ROOT)/motor/foc_flux.c $(ROOT)/util/utils_math.c $(LDLIBS) -o $(BUILD)/flux-check
	$(BUILD)/flux-check

.PHONY: sensorless
sensorless: $(BUILD)/sensorless
$(BUILD)/sensorless: sensorless.c firmware.c detect.c commission.c $(BUILD)/hfi_calibration.o $(BUILD)/production.inc $(BOARD_PLANT) \
		$(ROOT)/motor/foc_math.h $(PKG)/foc_flux_calibration.h \
		$(ROOT)/motor/foc_flux.c $(PKG)/foc_flux_calibration.c $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SINGLE) -DFOC_FLUX_OBSERVER \
		$(filter-out firmware.c %.h $(BUILD)/production.inc,$^) $(LDLIBS) -o $@

# Compare ordinary sensorless observers on identical commands. Fit once
# per assembly. Pass the same quantized settings to all the drive runs.
OBS_METHODS := encoder fitted stock factor lambda both matched linear adaptive nominal
OBS_ERROR ?= .5
OBS_IDENTIFY ?= identify
OBS_RUN := env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=$(OBS_ERROR) SUB=1 SLICES=3 $(BUILD)/sensorless
# The paired report needs these two references before any other method.
OBS_ORDER := encoder fitted $(filter-out encoder fitted,$(OBS_METHODS))
OBS_FILES := $(addprefix observer-,$(addsuffix .csv,$(OBS_ORDER)))

$(BUILD)/observer.plan: $(BUILD)/lab sensorless.awk Makefile
	$(BUILD)/lab limits >$(BUILD)/observer-limits.csv
	$(AWK) $(OBS_PLAN) -v fixed="$(ZV)" -f sensorless.awk $(BUILD)/observer-limits.csv >$@.tmp
	mv $@.tmp $@

$(BUILD)/observer.in: $(BUILD)/observer.plan $(BUILD)/sensorless
	$(OBS_RUN) $(OBS_IDENTIFY) <$< >$(BUILD)/observer-cal.csv
	$(AWK) -f sensorless.awk $(BUILD)/observer-cal.csv >$@.tmp
	mv $@.tmp $@

$(BUILD)/observer-%.csv: $(BUILD)/observer.in
	$(OBS_RUN) run $(subst -, ,$*) <$< >$@.tmp
	mv $@.tmp $@

# The 100 A 6374 case goes beyond the wizard +25% sweep. Pass the
# measured settings from both free-shaft fits to the drive.
.PHONY: loaded loaded-layout
loaded: loaded-layout
	$(MAKE) LOW=1 BUILD=$(BUILD)/low loaded-layout

loaded-layout: normal $(BUILD)/sensorless $(BUILD)/observer.plan
	$(AWK) '$$1 == "mk3_6374"' $(BUILD)/observer.plan >$(BUILD)/loaded.plan
	env -i PATH="$$PATH" SUB=2 SLICES=5 \
		WIZARD=$$($(AWK) -F, '$$1 == "mk3_6374" {printf "%.10g",100/$$5}' $(BUILD)/observer-limits.csv) \
		$(BUILD)/sensorless pair <$(BUILD)/loaded.plan >$(BUILD)/loaded.conf
	$(BUILD)/normal loaded <$(BUILD)/loaded.conf

# Replay the quantized calibration alone against the reversible DC flux.
$(BUILD)/observer-curve.csv: $(BUILD)/observer.in
	$(AWK) -F, 'NR>1 && !$$13 {$$1=$$1;print}' $(BUILD)/observer-cal.csv >$(BUILD)/curve.in
	$(OBS_RUN) curve <$(BUILD)/curve.in >$@.tmp
	$(AWK) 'NR==FNR {n++; next} END {if (!n || FNR!=1+5*n) exit 1}' $(BUILD)/curve.in $@.tmp
	mv $@.tmp $@

.PHONY: observer observer-layout
observer-layout: $(addprefix $(BUILD)/,$(OBS_FILES)) $(BUILD)/observer-curve.csv
observer: observer-layout
	$(MAKE) LOW=1 BUILD=$(BUILD)/low observer-layout
	$(AWK) -f sensorless_report.awk $(addprefix $(BUILD)/,$(OBS_FILES)) \
		$(addprefix $(BUILD)/low/,$(OBS_FILES)) >$(BUILD)/observer.csv.tmp
	mv $(BUILD)/observer.csv.tmp $(BUILD)/observer.csv
	$(AWK) -F, 'NR == 1 || ($$1 == "both" && $$2 == "all")' $(BUILD)/observer.csv

.PHONY: observer-stress
observer-stress:
	$(MAKE) BUILD=$(BUILD)/stress OBS_ERROR=1 OBS_METHODS="encoder fitted stock matched adaptive" \
		OBS_PLAN="-v seed=879277000 -v noise='adc10 bench ringplus'" observer

# Repeat the same windings at the MK3 sample rate, ADC gain and voltage
# limit with three new combinations of starting angle, noise and gain.
MK3_MOTORS := mk3_6374|superflux(_dc)?|qs205_wide|bbshd(_drag|_wheel|_7t)?|foil(_thin|_high)?|g310(_drag|_bare|_8t)?|rc(_r)?|g30_wide|qs138_(90|v3|5k_ll)|lrk|ten_ac|skate(_delta)?
.PHONY: observer-bench
observer-bench: $(BUILD)/observer.plan $(BUILD)/sensorless
	$(AWK) '$$1 ~ /^($(MK3_MOTORS))$$/ {for (i=0; i<3; i++) {\
		d=5210300 + i*1780030; print $$1,$$2,$$3+d,$$4+d,($$5+71+i*137.508)%360,$$6,$$7,$$8}}' \
		$< >$(BUILD)/bench.plan
	@set -e; for bus in 22 24.5; do \
		env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3 MK3_BUS=$$bus \
			$(BUILD)/sensorless identify <$(BUILD)/bench.plan >$(BUILD)/bench-$$bus.csv; \
		$(AWK) -F, 'NR>1 {n++; failed+=($$13!=0); p+=$$14} END { \
			print FILENAME,n,"assemblies,",p,"pulsed,",failed,"failed"; if (n!=450 || failed) exit 1 \
		}' $(BUILD)/bench-$$bus.csv; \
	done

# Optional exhaustive stock comparison. All controller and inverter
# settings except the observer and saturation law are held fixed within
# each of the stock and matched groups. Use the same assembly files.
GRID_STRENGTHS := 5 12 20 30 45
GRID_MODES := $(foreach i,0 1 2 3 4 5 6,$(addprefix o$(i)m,0f0 $(addprefix 1f,$(GRID_STRENGTHS)))) \
	$(foreach i,2 3 5 6,$(addprefix o$(i)m,2f0 $(addprefix 3f,$(GRID_STRENGTHS))))
GRID_FILES := $(foreach kind,stock matched,$(addprefix grid-$(kind)-,$(addsuffix .csv,$(GRID_MODES))))

$(BUILD)/grid-%.csv: $(BUILD)/observer.in
	$(OBS_RUN) run $(subst -, ,$*) <$< >$@.tmp
	mv $@.tmp $@

# Faster dynamometer replay on the same assemblies, up to the estimated
# voltage ceiling. The limited speed modulation keeps the bus comparable.
FAST_FILES := $(addprefix fast-,encoder.csv fitted.csv stock.csv matched.csv)
$(BUILD)/fast.in: $(BUILD)/observer.in
	$(AWK) -v fast=1 -f sensorless.awk $(BUILD)/observer-cal.csv >$@.tmp
	mv $@.tmp $@

$(BUILD)/fast-%.csv: $(BUILD)/fast.in
	$(OBS_RUN) fast $* <$< >$@.tmp
	mv $@.tmp $@

.PHONY: observer-fast fast-layout
fast-layout: $(addprefix $(BUILD)/,$(FAST_FILES))
observer-fast: fast-layout
	$(MAKE) LOW=1 BUILD=$(BUILD)/low fast-layout
	$(AWK) -f sensorless_report.awk $(addprefix $(BUILD)/,$(FAST_FILES)) \
		$(addprefix $(BUILD)/low/,$(FAST_FILES)) >$(BUILD)/observer-fast.csv.tmp
	mv $(BUILD)/observer-fast.csv.tmp $(BUILD)/observer-fast.csv

# Blind acquisition and torque reversal through both observer transitions.
LINK_ENV := env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3
.PHONY: handover handover-layout pickup pickup-layout
handover: handover-layout
pickup: pickup-layout
handover pickup:
	$(MAKE) LOW=1 BUILD=$(BUILD)/low $@-layout

$(BUILD)/handover.in: $(BUILD)/observer.in handover.awk
	$(AWK) -v commands=1 -f handover.awk $(BUILD)/observer-cal.csv >$(BUILD)/handover.plan
	$(LINK_ENV) $(BUILD)/lab cal <$(BUILD)/handover.plan >$(BUILD)/handover-cal.csv
	$(AWK) -f handover.awk $(BUILD)/observer-cal.csv $(BUILD)/handover-cal.csv >$@.tmp
	mv $@.tmp $@

handover-layout pickup-layout: normal $(BUILD)/handover.in
	$(LINK_ENV) $(BUILD)/normal $(@:-layout=) <$(BUILD)/handover.in >$(BUILD)/$(@:-layout=).csv.tmp
	mv $(BUILD)/$(@:-layout=).csv.tmp $(BUILD)/$(@:-layout=).csv

.PHONY: observer-grid grid-layout
grid-layout: observer-layout $(addprefix $(BUILD)/,$(GRID_FILES))
observer-grid: grid-layout
	$(MAKE) LOW=1 BUILD=$(BUILD)/low grid-layout
	$(AWK) -f sensorless_report.awk $(addprefix $(BUILD)/,$(OBS_FILES) $(GRID_FILES)) \
		$(addprefix $(BUILD)/low/,$(OBS_FILES) $(GRID_FILES)) >$(BUILD)/observer-grid.csv.tmp
	mv $(BUILD)/observer-grid.csv.tmp $(BUILD)/observer-grid.csv

# Phase shunts are the single-motor MK3. Low-side shunts are the
# dual-motor DUET XS60.
ADAPTER_BOARD := $(if $(filter 1,$(LOW)),-DHFI_SAT_LOW_SIDE=1 -DHW_HAS_DUAL_MOTORS,-DHFI_SAT_LOW_SIDE=0)
adapter: adapter-series
	$(BUILD)/adapter </dev/null
# Replay the 19 free-shaft hairpin tests that used to accept a reversed pole.
	env -i PATH="$$PATH" SERIES=1 WIZARD=1.25 MOTOR_ERR=.5 SLICES=3 SUB=1 DRAG=.006 $(BUILD)/adapter \
		<hairpin/repro/$(if $(filter 1,$(LOW)),low,phase)-rebound.jobs >$(BUILD)/rebound.csv
	$(AWK) -F, 'NR>1 {if (NF!=37 || $$7 || !$$8 || $$9 || $$17) exit 1} \
		END {if (NR != $(if $(filter 1,$(LOW)),8,13)) exit 1}' $(BUILD)/rebound.csv

.PHONY: adapter-series pkg-check
$(BUILD)/adapter.inc: $(ROOT)/motor/mcpwm_foc.c $(ROOT)/motor/foc_raw.c Makefile | $(BUILD)
	sed -n -e '/^static bool release_timeout_brake(/,/^}/p; /^bool mcpwm_foc_raw_release_brake(/,/^}/p' \
		$(ROOT)/motor/mcpwm_foc.c >$(BUILD)/adapter.inc
	sed '/^#include /d' $(ROOT)/motor/foc_raw.c >>$(BUILD)/adapter.inc

# The lib of the package and the firmware share one estimator here, which
# needs the copies in the package to be those of the firmware.
pkg-check:
	cmp $(PKG)/hfi_saturation.c $(ROOT)/motor/hfi_saturation.c
	cmp $(PKG)/hfi_saturation.h $(ROOT)/motor/hfi_saturation.h
	cmp $(PKG)/hfi_math.h $(ROOT)/motor/hfi_math.h
	cmp $(PKG)/utils_math.h $(ROOT)/util/utils_math.h

adapter-series: $(BUILD)/production.inc $(BOARD_PLANT) $(BUILD)/adapter.inc pkg-check
	$(CC) $(CPPFLAGS) -I$(PKG_IF) $(CFLAGS) $(SINGLE) -DHFI_SAT_FOC -DFOC_FLUX_OBSERVER $(ADAPTER_BOARD) \
		adapter.c package.c $(PKG)/hfi_calibration.c $(PKG)/foc_flux_calibration.c \
		$(ROOT)/motor/hfi_saturation.c one_dof.c $(ROOT)/motor/hfi_foc.c $(ROOT)/motor/foc_flux.c \
		$(ROOT)/util/utils_math.c $(ROOT)/util/buffer.c $(BOARD_PLANT) $(LDLIBS) -o $(BUILD)/adapter

$(BUILD):
	mkdir -p $@

$(BUILD)/production.inc: extract.awk $(ROOT)/motor/foc_math.c $(ROOT)/motor/mcpwm_foc.c | $(BUILD)
	$(AWK) -f $^ >$@.tmp && mv $@.tmp $@

$(BUILD)/firmware.o: $(BUILD)/production.inc
$(BUILD)/hfi_saturation.o: $(ROOT)/motor/hfi_saturation.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(BUILD)/utils_math.o: $(ROOT)/util/utils_math.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(BUILD)/lab: $(OBJECTS)
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

clean:
	rm -f $(OBJECTS) $(OBJECTS:.o=.d) $(BUILD)/lab $(BUILD)/production.inc $(BUILD)/lab_low
	rm -f $(BUILD)/low/*.o $(BUILD)/low/*.d $(BUILD)/low/lab $(BUILD)/low/production.inc
	rm -f $(BUILD)/acfit $(BUILD)/noise $(BUILD)/motionfit
	rm -f $(BUILD)/skate-field $(BUILD)/delta-field.csv $(BUILD)/delta.in $(BUILD)/delta.out
	rm -f $(BUILD)/test.eeprom $(BUILD)/stock_conf $(BUILD)/hfi_conf
	rm -f $(BUILD)/adapter.inc $(BUILD)/adapter $(BUILD)/normal $(BUILD)/geared
	rm -f $(addprefix $(BUILD)/,adapter.d normal.d geared.d stock_conf.d hfi_conf.d)
	rm -f $(BUILD)/low/normal $(BUILD)/low/normal.d $(BUILD)/low/adapter $(BUILD)/low/adapter.inc $(BUILD)/low/adapter.d
	rm -f $(BUILD)/flux-check $(BUILD)/flux-check.d
	rm -f $(BUILD)/sensorless $(BUILD)/low/sensorless $(BUILD)/sensorless.d $(BUILD)/low/sensorless.d
	rm -f $(BUILD)/grid-*.csv $(BUILD)/low/grid-*.csv
	rm -f $(BUILD)/loaded.plan $(BUILD)/loaded.conf $(BUILD)/low/loaded.plan $(BUILD)/low/loaded.conf
	rm -f $(BUILD)/observer.* $(BUILD)/observer-*.csv $(BUILD)/low/observer.* $(BUILD)/low/observer-*.csv

-include $(OBJECTS:.o=.d)

$(BUILD)/hfi_calibration.o: $(PKG)/hfi_calibration.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Run each shunt layout in its own process. Prevent exploratory environment
# overrides from leaking into the advertised comparisons.
.PHONY: demo matrix followup
demo matrix followup: both
	gzip -dc data/primary.txt.gz >$(BUILD)/all-$@.plan
	$(AWK) -v name=$@ 'name == "demo" {if ($$2 == "adc10" && $$3 % 5000 == 0 && \
		$$1 ~ /^(skate|hub|lrk_ac|wide|roundpm|magnet_hot)$$/) print; next} \
		(name == "followup") == ($$1 == "short" || $$1 == "short_dc")' $(BUILD)/all-$@.plan >$(BUILD)/$@.plan
	@set -e; for exe in lab_low lab; do \
		out=$(BUILD)/$@-$$exe.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(BUILD)/$@.plan >$$out; \
		$(AWK) -v count=$(if $(filter demo,$@),48,$(if $(filter matrix,$@),1680,160)) \
			-v regression=$(if $(filter demo,$@),1,0) -f summary.awk $$out; \
	done

.PHONY: field drift fit report
report:
	@echo 'campaign,layout,method,trials,passed,refused,aborted,median_deg,p90_deg,worst_deg,peak_pu,median_ready_ms,median_ripple_pu,median_loss_w' >$(BUILD)/native.tmp
	@set -e; for name in matrix followup battery laptop faded drift; do \
		for exe in lab lab_low; do \
			$(AWK) -v csv=$$name -f summary.awk $(BUILD)/$$name-$$exe.csv >>$(BUILD)/native.tmp; \
		done; \
	done
	mv $(BUILD)/native.tmp $(BUILD)/native.csv

# A 25% increase in current corresponds to 56.25% more copper loss.
# All measured families and the negative controls use the same load fractions.
.PHONY: margin margin-phase margin-low
margin: margin-phase margin-low

$(BUILD)/margin.plan: $(BUILD)/lab study.awk Makefile
	$(BUILD)/lab limits >$(BUILD)/limits.csv
	@set -e; motors=$$($(AWK) -F, 'NR > 1 {print $$1}' $(BUILD)/limits.csv | paste -sd ' ' -); \
	for rate in $(or $(ZV),30000 40000); do \
		$(AWK) -v motors="$$motors lrk_hy skate_hy drift" -v hz=$$rate -v fixed="$(ZV)" -v shared=1 -f study.awk; \
	done >$@.tmp
	mv $@.tmp $@

margin-phase margin-low: both $(BUILD)/margin.plan
	env -i PATH="$$PATH" WIZARD=1.25 MOTOR_ERR=.5 DRAG=.006 SUB=1 SLICES=3 \
		$(BUILD)/lab$(if $(filter margin-low,$@),_low) margin <$(BUILD)/margin.plan >$(BUILD)/$@.csv.tmp
	mv $(BUILD)/$@.csv.tmp $(BUILD)/$@.csv
	$(AWK) -F, 'NR>1 {n++; ok+=$$32; refused+=$$9!=0; outside+=$$29!=0} \
		END {print "$@", ok "/" n, "passed,", refused, "blocked by calibration,", outside, "outside map"}' $(BUILD)/$@.csv

# Optional field reference regeneration on macOS. The replay itself is portable.
$(BUILD)/skate-field: fem/skate.cpp fem/base.h fem/solver.h | $(BUILD)
	$(CXX) $(FE_FLAGS) $< -framework Accelerate -o $@

$(BUILD)/delta-field.csv: $(BUILD)/skate-field
	VECLIB_MAXIMUM_THREADS=1 $< >$@.tmp
	mv $@.tmp $@

DELTA_FIELD ?= data/delta-field.csv
.PHONY: delta-check
delta-check: low $(DELTA_FIELD)
	$(AWK) -F, 'NR>1 {printf "%.12g %s %s %s\n",$$1*atan2(0,-1)/180,$$5,$$6,$$7}' $(DELTA_FIELD) >$(BUILD)/delta.in
	env -i PATH="$$PATH" $(BUILD)/lab_low delta <$(BUILD)/delta.in >$(BUILD)/delta.out
	$(AWK) -f fem/delta.awk $(DELTA_FIELD) $(BUILD)/delta.out

field: low delta-check
	gzip -dc data/field.csv.gz >$(BUILD)/field.csv
	( echo 'skate new hold ideal 136010002 37.125 0.6 0 1 0.3 1.3333333333333333 0 0 0.041008234 0.0089925015 8.0207778e-6 9.0265906e-6 0 0 0 0 136010000 0 16'; \
		$(AWK) -F, 'NR>1 {print $$13,$$14,$$15}' $(BUILD)/field.csv ) >$(BUILD)/shadow.in
	env -i PATH="$$PATH" $(BUILD)/lab_low shadow <$(BUILD)/shadow.in >$(BUILD)/shadow.out
	$(AWK) -f field.awk $(BUILD)/field.csv $(BUILD)/shadow.out

# Hold everything else fixed between the two remanence scenarios.
drift: both
	gzip -dc data/primary.txt.gz >$(BUILD)/all-drift.plan
	@set -e; for m in faded drift; do \
		$(AWK) -v name=$$m '$$1=="skate" {$$3+=14000000; $$1=name; print}' \
			$(BUILD)/all-drift.plan >$(BUILD)/$$m.plan; \
		echo "$$m"; \
		for exe in lab_low lab; do \
			out=$(BUILD)/$$m-$$exe.csv; \
			env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(BUILD)/$$m.plan >$$out; \
			$(AWK) -v count=80 -f summary.awk $$out; \
		done; \
	done

.PHONY: motion
motion: motionfit.c fit.h | $(BUILD)
	$(CC) -std=gnu99 -O2 -Wall -Wextra -Werror $< -lm -o $(BUILD)/motionfit
	gzip -dc data/mk3_motion.csv.gz | $(BUILD)/motionfit >$(BUILD)/motion.csv
	cat $(BUILD)/motion.csv

fit: acfit.c fit.h | $(BUILD)
	$(CC) -std=gnu99 -O2 -Wall -Wextra -Werror $< -lm -o $(BUILD)/acfit
	gzip -dc data/faded.csv.gz >$(BUILD)/bias.csv
	$(BUILD)/acfit .00402 .00061 <$(BUILD)/bias.csv >$(BUILD)/fit.txt
	$(AWK) 'FNR==NR {for(i=1;i<=NF;i++) x[FNR,i]=$$i; next} \
		{for(i=1;i<=NF;i++) {e=x[FNR,i]-$$i; s+=e*e; n++}} \
		END {if(n!=352 || s>1e-8) exit 1; printf "AC fit RMS coefficient error %.3g\n", sqrt(s/n)}' \
		data/faded_ac.txt $(BUILD)/fit.txt

.PHONY: noise battery laptop test distortion
noise: noise.c | $(BUILD)
	$(CC) -std=gnu99 -O2 -Wall -Wextra -Werror $< -lm -o $(BUILD)/noise
	$(BUILD)/noise

battery laptop: both
	gzip -dc data/primary.txt.gz >$(BUILD)/all-$@.plan
	$(AWK) -v env=$(if $(filter battery,$@),pack,laptop) '$$1=="skate" || $$1=="skate_delta" {$$3+=20000000; $$2=env; $$4=1; print}' \
		$(BUILD)/all-$@.plan >$(BUILD)/$@.plan
	@set -e; for exe in lab lab_low; do \
		out=$(BUILD)/$@-$$exe.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(BUILD)/$@.plan >$$out; \
		$(AWK) -v count=160 -f summary.awk $$out; \
	done

# Even-order error in one shunt can look like a magnetic pole. Test
# commissioning separately from the directional scan on the same jobs.
distortion: both
	$(AWK) 'BEGIN {split("linear round magnet_linear magnet_weak",m); \
		for (j=1;j<=4;j++) for (i=0;i<32;i++) \
			print m[j],"new identify bench",5001+i,10+11.25*i,0,0,1,.3,"1.333333333333"}' >$(BUILD)/distortion.plan
	@set -e; for exe in lab lab_low; do \
		for q in 0 .01 .02 .03 .05 -.02 0,.02,0 0,0,-.02 .02,0,-.02 0,-.02,.02 \
				.02,.02,.02 -.015,-.015,-.015 .01,0,.01 0,.01,-.01 -.01,.02,.005 .007,-.004,.011; do \
			for cmd in scan cal; do \
				out=$(BUILD)/$$exe-$$cmd-$$q.csv; \
				env -i PATH="$$PATH" QUAD=$$q $(BUILD)/$$exe $${cmd%scan} <$(BUILD)/distortion.plan >$$out; \
				$(AWK) -F, -v exe=$$exe -v op=$$cmd -v q=$$q 'NR>1 { \
					ok=(op=="cal" ? !$$5 : !$$12); \
					if ($$1=="magnet_weak") good+=ok; else bad+=ok \
				} END {printf "%s %s %s  false poles %d/96, weak PM accepted %d/32\n",exe,q,op,bad,good; \
					if (NR!=129 || (op=="cal" && (bad || (q!~/[,-]/ && q<=.02 && good!=32)))) exit 1}' $$out; \
			done; \
		done; \
	done

test: check field fit motion demo noise hairpin-polarity

include qs138/model.mk
include qsj165/model.mk
include hairpin/model.mk
include qs205/model.mk
include superflux/model.mk
include bbshd/model.mk
include foil/model.mk
include g310/model.mk
include rc/model.mk
include g30/model.mk
include tmotor/model.mk
include dual/model.mk
include wizard/model.mk

include commissioned.mk
