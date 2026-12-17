# Use an independent build directory per switching frequency and measurement plan.
# "make commissioned" defaults to the 30 kHz run on both shunt layouts.
LEVELS ?= wizard half margin
.PHONY: commissioned commissioned-layout
commissioned:
	$(MAKE) ZV=$(or $(ZV),30000) BUILD=$(BUILD)/phase commissioned-layout
	$(MAKE) ZV=$(or $(ZV),30000) BUILD=$(BUILD)/low LOW=1 commissioned-layout

commissioned-layout: normal adapter-series $(BUILD)/observer.in
	@set -eu; for level in $(LEVELS); do \
		prefix="$(BUILD)/$$level"; obs="$(BUILD)/observer-cal.csv"; \
		$(AWK) -v current=$$level -v stage=flux -f commissioned.awk "$$obs" >"$$prefix-flux.in"; \
		$(LINK_ENV) SERIES=1 FLUX=1 $(BUILD)/adapter <"$$prefix-flux.in" >"$$prefix-flux.csv"; \
		$(AWK) -v current=$$level -v stage=hfi -f commissioned.awk "$$obs" "$$prefix-flux.csv" >"$$prefix-hfi.in"; \
		$(LINK_ENV) SERIES=1 $(BUILD)/adapter <"$$prefix-hfi.in" >"$$prefix-hfi.csv"; \
		$(AWK) -v current=$$level -v stage=drive -f commissioned.awk "$$obs" "$$prefix-flux.csv" \
			"$$prefix-hfi.csv" >"$$prefix-drive.in"; \
		$(filter-out DRAG=%,$(LINK_ENV)) $(BUILD)/normal commissioned <"$$prefix-drive.in" >"$$prefix-drive.csv"; \
		$(AWK) -F, 'FNR==1 {file++; next} file==1 {n++; flux+=!$$7} file==2 {hfi+=!$$7} \
			file==3 {runs++; lost+=($$13>90); pass+=(!$$11 && $$12<=15 && $$13<=60 && $$16<=1.2 && $$20>0)} \
			END {if (!n || runs!=7*hfi) exit 1; printf "%s flux %d/%d HFI %d/%d drive %d/%d lost %d\n", \
			FILENAME,flux,n,hfi,flux,pass,runs,lost}' "$$prefix-flux.csv" "$$prefix-hfi.csv" "$$prefix-drive.csv"; \
	done
