# Opt-in engineering build. Do not change the schema of normal controllers.
ifneq ($(PROJECT),60_mk3)
$(error The HFI Lab drive is currently qualified for the 60_mk3 target only)
endif
CSRC += motor/hfi_saturation.c motor/hfi_calibration.c motor/hfi_lab.c motor/hfi_foc.c
USE_OPT += -DHFI_LAB -DHFI_SAT_FOC -DHFI_SAT_LOW_SIDE=0 -fstack-usage
# Word-align ordinary functions on this image. Keep the existing 16-byte
# flash alignment on the current loop, HFI and interpreter hot paths.
USE_OPT += -falign-functions=4
HFI_FAST_OBJS = mcpwm_foc.o foc_math.o mc_interface.o hfi_saturation.o hfi_foc.o \
	eval_bc.o eval_cps.o utils_math.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_FAST_OBJS)): COPT += -falign-functions=16
$(addprefix $(BUILDDIR)/obj/,hfi_saturation.o hfi_calibration.o hfi_lab.o hfi_foc.o): COPT += -ffp-contract=off
# Keep the word stores in hfi_sat_init. With -Os the compiler calls
# the byte-wise memset in newlib-nano on every observer handover.
$(addprefix $(BUILDDIR)/obj/,hfi_saturation.o hfi_lab.o): COPT += -fno-inline-small-functions

# Keep FOC, the HFI tracker and the interpreter at -O2. Use -Os for
# calibration, the legacy BLDC drive and data handling on the test image.
HFI_SIZE_OBJS = lbm_flat_value.o lbm_image.o symrepr.o heap.o confgenerator.o \
	string_extensions.o print.o terminal.o hfi_calibration.o hfi_lab.o mcpwm.o \
	array_extensions.o minilzo.o lbm_dyn_lib.o tokpar.o lbm_channel.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_SIZE_OBJS)): COPT += -Os -fno-align-functions
