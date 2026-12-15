.DEFAULT_GOAL := all
ROOT := ../..
BUILD ?= $(ROOT)/build/hfi_lab/native$(if $(filter 1,$(COMPACT)),-compact)
AWK ?= awk
CPPFLAGS := -I$(BUILD) -I../virtual_motor -I$(ROOT) -I$(ROOT)/motor -I$(ROOT)/util \
	-DNO_STM32 -DHW_HAS_3_SHUNTS
ifeq ($(LOW),1)
CPPFLAGS += -DHFI_LAB_LOW_SIDE
else
CPPFLAGS += -DHW_HAS_PHASE_SHUNTS
endif
ifeq ($(COMPACT),1)
CPPFLAGS += -DHFI_SAT_COMPACT -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0)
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
SOURCES := plant.c delta.c hysteresis.c inverter.c relaxation.c firmware.c coast.c cases.c commission.c detect.c checks.c convergence.c bench.c campaign.c
OBJECTS := $(SOURCES:%.c=$(BUILD)/%.o) $(BUILD)/utils_math.o $(BUILD)/hfi_saturation.o $(BUILD)/hfi_calibration.o

.PHONY: all clean low both check compact settings adapter
all: $(BUILD)/lab
both: all low
low:
	$(MAKE) LOW=1 BUILD=$(BUILD)/low all
	cp $(BUILD)/low/lab $(BUILD)/lab_low.tmp
	mv -f $(BUILD)/lab_low.tmp $(BUILD)/lab_low

compact:
	$(MAKE) BUILD=$(BUILD)/compact COMPACT=1 check demo

check: both settings adapter normal
	$(MAKE) LOW=1 BUILD=$(BUILD)/low normal
	$(BUILD)/lab check
	$(BUILD)/lab_low check

settings: | $(BUILD)
	$(CC) $(CPPFLAGS) -I$(ROOT)/applications $(CFLAGS) settings.c $(ROOT)/util/buffer.c $(ROOT)/util/crc.c -o $(BUILD)/stock_conf
	$(CC) $(CPPFLAGS) -I$(ROOT)/applications $(CFLAGS) -DHFI_LAB settings.c $(ROOT)/util/buffer.c $(ROOT)/util/crc.c -o $(BUILD)/paired_conf
	rm -f $(BUILD)/test.eeprom
	$(BUILD)/stock_conf $(BUILD)/test.eeprom
	$(BUILD)/paired_conf $(BUILD)/test.eeprom
	$(BUILD)/stock_conf $(BUILD)/test.eeprom

# Substitute host peripherals, retaining the complete adapter body.
BOARD_PLANT := $(addprefix $(BUILD)/,plant.o delta.o hysteresis.o inverter.o relaxation.o cases.o)
.PHONY: normal
normal: $(BUILD)/production.inc $(BOARD_PLANT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SINGLE) -DHFI_LAB -DHFI_SAT_FOC -DHFI_SAT_LOW_SIDE=$(if $(filter 1,$(LOW)),1,0) \
		normal.c $(ROOT)/motor/hfi_saturation.c $(ROOT)/motor/hfi_foc.c \
		$(ROOT)/util/utils_math.c $(BOARD_PLANT) $(LDLIBS) -o $(BUILD)/normal
	$(BUILD)/normal

adapter: $(BUILD)/production.inc $(BOARD_PLANT)
	sed '/^#include /d' $(ROOT)/motor/hfi_lab.c >$(BUILD)/adapter.inc
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SINGLE) -DHFI_LAB -DHFI_SAT_LOW_SIDE=0 \
		adapter.c $(ROOT)/motor/hfi_saturation.c $(ROOT)/motor/hfi_calibration.c \
		$(ROOT)/util/utils_math.c $(ROOT)/util/buffer.c $(BOARD_PLANT) $(LDLIBS) -o $(BUILD)/adapter
	gzip -dc data/mk3_scans.txt.gz | $(BUILD)/adapter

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
	rm -f $(BUILD)/acfit $(BUILD)/noise
	rm -f $(BUILD)/test.eeprom $(BUILD)/stock_conf $(BUILD)/paired_conf
	rm -f $(BUILD)/adapter.inc $(BUILD)/adapter $(BUILD)/normal
	rm -f $(addprefix $(BUILD)/,adapter.d normal.d stock_conf.d paired_conf.d)
	rm -f $(BUILD)/low/normal $(BUILD)/low/normal.d

-include $(OBJECTS:.o=.d)

$(BUILD)/hfi_calibration.o: $(ROOT)/motor/hfi_calibration.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Run each shunt layout in its own process. Prevent exploratory environment
# overrides from leaking into the advertised comparisons.
.PHONY: demo matrix followup
demo matrix followup: both
	gzip -dc data/primary.txt.gz >$(BUILD)/all.plan
	$(AWK) -v name=$@ 'name == "demo" {if ($$2 == "adc10" && $$3 % 5000 == 0 && \
		$$1 ~ /^(skate|hub|lrk_ac|wide|roundpm|magnet_hot)$$/) print; next} \
		(name == "followup") == ($$1 == "short" || $$1 == "short_dc")' $(BUILD)/all.plan >$(BUILD)/$@.plan
	@set -e; for exe in lab_low lab; do \
		out=$(BUILD)/$@-$$exe.csv; \
		env -i PATH="$$PATH" MOTOR_ERR=0.5 DRAG=0.006 $(BUILD)/$$exe study <$(BUILD)/$@.plan >$$out; \
		$(AWK) -v count=$(if $(filter demo,$@),48,$(if $(filter matrix,$@),1680,160)) \
			-v regression=$(if $(filter demo,$@),$(if $(filter 1,$(COMPACT)),2,1),0) -f summary.awk $$out; \
	done

.PHONY: field drift fit
field: low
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

fit: acfit.c | $(BUILD)
	$(CC) -std=gnu99 -O2 -Wall -Wextra -Werror $< -lm -o $(BUILD)/acfit
	gzip -dc data/faded.csv.gz >$(BUILD)/bias.csv
	$(BUILD)/acfit .00402 .00061 <$(BUILD)/bias.csv >$(BUILD)/fit.txt
	$(AWK) 'FNR==NR {for(i=1;i<=NF;i++) x[FNR,i]=$$i; next} \
		{for(i=1;i<=NF;i++) {e=x[FNR,i]-$$i; s+=e*e; n++}} \
		END {if(n!=352 || s>1e-8) exit 1; printf "AC fit RMS coefficient error %.3g\n", sqrt(s/n)}' \
		data/faded_ac.txt $(BUILD)/fit.txt

.PHONY: noise battery laptop test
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

test: check field fit demo noise
