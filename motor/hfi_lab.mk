# Opt-in engineering build. Do not change the schema of normal controllers.
ifneq ($(PROJECT),60_mk3)
$(error The HFI Lab drive is currently qualified for the 60_mk3 target only)
endif
CSRC += motor/hfi_saturation.c motor/hfi_calibration.c motor/hfi_lab.c motor/hfi_foc.c
CSRC += motor/foc_flux.c motor/foc_flux_calibration.c
USE_OPT += -DFOC_FLUX_OBSERVER
USE_OPT += -DHFI_LAB -DHFI_SAT_FOC -DHFI_SAT_LOW_SIDE=0 -fstack-usage
# Word-align ordinary functions on this image. Keep the existing 16-byte
# flash alignment on the current loop, HFI and interpreter hot paths.
USE_OPT += -falign-functions=4
HFI_FAST_OBJS = mcpwm_foc.o foc_math.o mc_interface.o foc_flux.o hfi_foc.o \
	eval_bc.o eval_cps.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_FAST_OBJS)): COPT += -falign-functions=16
$(addprefix $(BUILDDIR)/obj/,foc_flux.o hfi_saturation.o hfi_calibration.o hfi_lab.o hfi_foc.o): COPT += -ffp-contract=off
$(BUILDDIR)/obj/hfi_saturation.o: COPT += -Os -fno-align-functions -fno-reorder-blocks
$(BUILDDIR)/obj/hfi_lab.o: COPT += -fno-inline-small-functions
$(BUILDDIR)/obj/commands.o: COPT += -fno-reorder-blocks

# Keep FOC and the interpreter at -O2. Use -Os for
# calibration, the legacy BLDC drive and data handling on the test image.
HFI_SIZE_OBJS = lbm_flat_value.o lbm_image.o symrepr.o heap.o confgenerator.o conf_general.o \
	string_extensions.o print.o terminal.o foc_flux_calibration.o hfi_calibration.o hfi_lab.o mcpwm.o \
	array_extensions.o minilzo.o lbm_dyn_lib.o tokpar.o lbm_channel.o utils_math.o \
	packet.o buffer.o usb.o serial_usb.o usb_lld.o crc.o mempools.o \
	virtual_motor.o imu.o imu_thread.o mpu9150.o lsm6ds3.o lsm6dsv32x.o icm20948.o bmi160.o ahrs.o digital_filter.o \
	app_adc.o app_nunchuk.o app_ppm.o app_pas.o canard.o drv8301.o vesc_RTData.o fundamental.o \
	stm32f4xx_tim.o stm32f4xx_adc.o stm32f4xx_dma.o stm32f4xx_rcc.o comm_can.o commands.o canard_driver.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_SIZE_OBJS)): COPT += -Os -fno-align-functions
