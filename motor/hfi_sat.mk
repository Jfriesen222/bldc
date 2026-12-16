# Production opt-in saturated flux observer + saturation-aware HFI build.
# Omits the bench-drive harness (HFI_LAB / hfi_lab.c) to save Flash, CCMRAM,
# and ISR overhead while preserving full 6-mode HFI and config compatibility.
CSRC += motor/hfi_saturation.c motor/hfi_foc.c motor/foc_flux.c

HFI_SAT_LOW_SIDE ?= $(if $(filter duet_xs%,$(PROJECT)),1,0)
USE_OPT += -DFOC_FLUX_OBSERVER -DHFI_SAT_FOC -DHFI_SAT_NO_PROBING -DHFI_SAT_LOW_SIDE=$(HFI_SAT_LOW_SIDE)

# Word-align cold functions; keep 16-byte flash alignment on FOC and interpreter hot paths.
USE_OPT += -falign-functions=4
HFI_FAST_OBJS = mcpwm_foc.o foc_math.o mc_interface.o foc_flux.o hfi_foc.o eval_bc.o eval_cps.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_FAST_OBJS)): COPT += -falign-functions=16

# Keep FOC and interpreter hot paths at -O2; compile HFI saturation with -Os
# (selective HFI_HOT attributes keep worst-case ISR paths fast and compact).
$(addprefix $(BUILDDIR)/obj/,foc_flux.o hfi_saturation.o hfi_foc.o): COPT += -ffp-contract=off
$(BUILDDIR)/obj/hfi_saturation.o: COPT += -Os -fno-align-functions -fno-reorder-blocks
