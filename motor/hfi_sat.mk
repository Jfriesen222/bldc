# Production opt-in saturated flux observer + saturation-aware HFI build.
# Omits the bench-drive harness (HFI_LAB / hfi_lab.c) to save Flash, CCMRAM,
# and ISR overhead while preserving full 6-mode HFI and config compatibility.
CSRC += motor/hfi_saturation.c motor/hfi_foc.c motor/foc_flux.c

USE_OPT += -DFOC_FLUX_OBSERVER -DHFI_SAT_FOC -DHFI_SAT_NO_PROBING
ifdef HFI_SAT_LOW_SIDE
USE_OPT += -DHFI_SAT_LOW_SIDE=$(HFI_SAT_LOW_SIDE)
endif

# Word-align cold functions; keep 16-byte flash alignment on FOC and interpreter hot paths.
USE_OPT += -falign-functions=4
HFI_FAST_OBJS = mcpwm_foc.o foc_math.o mc_interface.o foc_flux.o hfi_foc.o eval_bc.o eval_cps.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_FAST_OBJS)): COPT += -falign-functions=16

# Keep FOC and interpreter hot paths at -O2; compile HFI saturation with -Os
# (selective HFI_HOT attributes keep worst-case ISR paths fast and compact).
$(addprefix $(BUILDDIR)/obj/,foc_flux.o hfi_saturation.o hfi_foc.o): COPT += -ffp-contract=off
$(BUILDDIR)/obj/hfi_saturation.o: COPT += -Os -fno-align-functions -fno-reorder-blocks

# Compile cold non-ISR subsystems (CLI terminal, legacy BLDC, config codecs,
# USB/packet framing, IMU/drivers, and non-loop LispBM utilities) with -Os so
# tight dual-motor Flash targets (e.g. Stormcore 60D/100D, DUET XS60) fit with
# generous headroom without touching FOC or interpreter ISR speed.
HFI_SIZE_OBJS = lbm_flat_value.o lbm_image.o symrepr.o heap.o lbm_memory.o math_extensions.o \
	confgenerator.o conf_general.o string_extensions.o print.o terminal.o mcpwm.o \
	array_extensions.o minilzo.o lbm_dyn_lib.o tokpar.o lbm_channel.o fundamental.o utils_math.o \
	packet.o buffer.o usb.o serial_usb.o usb_lld.o crc.o mempools.o virtual_motor.o \
	imu.o imu_thread.o mpu9150.o lsm6ds3.o lsm6dsv32x.o icm20948.o bmi160.o ahrs.o FusionAhrs.o \
	digital_filter.o canard.o canard_driver.o nrf_driver.o rf.o rfhelp.o spi_bb.o i2c_bb.o \
	chprintf.o can_lld.o i2c_lld.o drv8301.o drv8323s.o hw.o hw_60_core.o \
	hw_stormcore_100d_core.o hw_stormcore_60d_core.o \
	stm32f4xx_tim.o stm32f4xx_adc.o stm32f4xx_dma.o stm32f4xx_rcc.o stm32f4xx_flash.o
$(addprefix $(BUILDDIR)/obj/,$(HFI_SIZE_OBJS)): COPT += -Os -fno-align-functions
