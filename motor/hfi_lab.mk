# Opt-in engineering build. Do not change the schema of normal controllers.
ifneq ($(PROJECT),60_mk3)
$(error The HFI Lab drive is currently qualified for the 60_mk3 target only)
endif
CSRC += motor/hfi_saturation.c motor/hfi_calibration.c motor/hfi_lab.c
USE_OPT += -DHFI_LAB -DHFI_SAT_LOW_SIDE=0 -fstack-usage
$(addprefix $(BUILDDIR)/obj/,hfi_saturation.o hfi_calibration.o hfi_lab.o): COPT += -ffp-contract=off

# Keep real-time paths and the interpreter at -O2. Save space on flash
# image handling, serialization and free-shaft identification instead.
HFI_SIZE_OBJS = lbm_flat_value.o lbm_image.o symrepr.o heap.o confgenerator.o hfi_calibration.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_SIZE_OBJS)): COPT += -Os -fno-align-functions
