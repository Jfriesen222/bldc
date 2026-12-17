# One plan for each layout, saturation assumption and current limit.
QSJ := $(BUILD)/qsj165
QSJ_MAPS := nominal bias light

$(QSJ):
	mkdir -p $@

$(QSJ)/verify: qsj165/verify.c $(BOARD_PLANT) $(BUILD)/hfi_saturation.o $(BUILD)/utils_math.o | $(QSJ)
	$(CC) $(CPPFLAGS) -I. $(CFLAGS) $^ $(LDLIBS) -o $@

.PHONY: qsj165 qsj165-verify qsj165-lab qsj165-lab_low
qsj165-verify: both $(QSJ)/verify
	@set -e; for map in $(QSJ_MAPS); do \
		env -i PATH="$$PATH" QSJ165_MAP=$$map $(QSJ)/verify; \
	done
	$(AWK) 'BEGIN {for (i=0; i<12; i++) print "qsj165 new hold bench",53401+i,5*i,0,0,1,.3,30000}' >$(QSJ)/probe.in
	@set -e; for exe in lab lab_low; do \
		out=$(QSJ)/probe-$$exe.csv; \
		env -i PATH="$$PATH" WIZARD=1 $(BUILD)/$$exe detect <$(QSJ)/probe.in >$$out; \
		$(AWK) -F, 'NR>1 {d+=$$8; q+=$$9} END {d*=1e6/12; q*=1e6/12; \
			printf "%s mean Ld/Lq %.3f/%.3f uH\n", FILENAME,d,q; \
			if (NR!=13 || !(d>14 && d<16 && q>22 && q<26)) exit 1}' $$out; \
	done

$(QSJ)/study.plan: study.awk qsj165/model.mk | $(QSJ)
	$(AWK) -v motors=qsj165 -v hz=30000 -v fixed=1 -v shared=1 -f study.awk >$@

qsj165: qsj165-verify qsj165-lab qsj165-lab_low
qsj165-lab qsj165-lab_low: both $(QSJ)/study.plan
	@set -e; exe=$(@:qsj165-%=%); for map in $(QSJ_MAPS); do \
		for level in base wizard; do \
			extra=; if test $$level = wizard; then extra=WIZARD=1; fi; \
			out=$(QSJ)/$$map-$$exe-$$level.csv; echo "$$out"; \
			env -i PATH="$$PATH" QSJ165_MAP=$$map $$extra $(BUILD)/$$exe study <$(QSJ)/study.plan >$$out; \
			$(AWK) -v count=48 -v stock=v4 -f summary.awk $$out; \
		done; \
	done
