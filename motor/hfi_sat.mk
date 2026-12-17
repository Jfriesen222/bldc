# Opt-in build with the saturated flux observer and HFI Saturation. It
# stores more motor settings than the stock firmware and reports its own
# firmware name, so that only a matching VESC Tool reads and writes them.
#
# hfi_lab.mk builds the same firmware with on-board calibration.
CSRC += motor/hfi_saturation.c motor/hfi_foc.c motor/foc_flux.c
# The BLDC and DC drive is built only for controllers that can select it.
CSRC := $(filter-out motor/mcpwm.c,$(CSRC)) motor/mcpwm_optional.c
USE_OPT += -DFOC_FLUX_OBSERVER -DHFI_SAT_FOC
HFI_MATH_OBJS = foc_flux.o hfi_saturation.o hfi_foc.o

ifdef HFI_CALIBRATION
CSRC += motor/hfi_calibration.c motor/hfi_lab.c motor/foc_flux_calibration.c
USE_OPT += -DHFI_LAB
HFI_MATH_OBJS += hfi_calibration.o hfi_lab.o
HFI_CALIBRATION_OBJS = foc_flux_calibration.o hfi_calibration.o hfi_lab.o
# Smaller code for the calibration build, the largest of the HFI builds.
$(BUILDDIR)/obj/hfi_lab.o: COPT += -fno-inline-small-functions
$(BUILDDIR)/obj/commands.o: COPT += -fno-reorder-blocks
else
# Nothing probes or winds the motor, which drops those paths from the estimator.
USE_OPT += -DHFI_SAT_NO_PROBING
endif

# The estimator is tuned and tested without fused multiply-add.
$(addprefix $(BUILDDIR)/obj/,$(HFI_MATH_OBJS)): COPT += -ffp-contract=off

# Word-align functions, except on the current loop, HFI and interpreter
# hot paths, which keep their 16-byte flash alignment.
USE_OPT += -falign-functions=4
HFI_FAST_OBJS = mcpwm_foc.o foc_math.o mc_interface.o foc_flux.o hfi_foc.o eval_bc.o eval_cps.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_FAST_OBJS)): COPT += -falign-functions=16

# The estimator is built for size. HFI_HOT marks what its interrupt path needs fast.
$(BUILDDIR)/obj/hfi_saturation.o: COPT += -Os -fno-align-functions -fno-reorder-blocks

# Everything outside the motor interrupt and the interpreter loop is built
# for size: terminal, BLDC drive, settings, USB and packets, IMU, drivers
# and the LispBM library. This is what lets the dual-motor targets fit.
HFI_SIZE_OBJS = lbm_flat_value.o lbm_image.o symrepr.o heap.o lbm_memory.o math_extensions.o \
	confgenerator.o conf_general.o string_extensions.o print.o terminal.o mcpwm_optional.o \
	array_extensions.o minilzo.o lbm_dyn_lib.o tokpar.o lbm_channel.o fundamental.o utils_math.o \
	packet.o buffer.o usb.o serial_usb.o usb_lld.o crc.o mempools.o virtual_motor.o \
	pal_lld.o serial_lld.o shutdown.o \
	imu.o imu_thread.o mpu9150.o lsm6ds3.o lsm6dsv32x.o icm20948.o bmi160.o ahrs.o FusionAhrs.o \
	digital_filter.o canard.o canard_driver.o nrf_driver.o rf.o rfhelp.o spi_bb.o i2c_bb.o \
	chprintf.o can_lld.o i2c_lld.o drv8301.o drv8323s.o hw.o hw_60_core.o \
	hw_stormcore_100d_core.o hw_stormcore_60d_core.o \
	stm32f4xx_tim.o stm32f4xx_adc.o stm32f4xx_dma.o stm32f4xx_rcc.o stm32f4xx_flash.o vesc_RTData.o \
	$(HFI_CALIBRATION_OBJS)
$(addprefix $(BUILDDIR)/obj/,$(HFI_SIZE_OBJS)): COPT += -Os -fno-align-functions
