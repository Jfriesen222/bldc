# hfi_sat.mk with on-board calibration of the HFI
# profile and of the flux observer. Calibration drives the bridge itself,
# so it is enabled only where it has been qualified.
HFI_CALIBRATION_TARGETS = 60_mk3 duet_xs60
ifeq ($(filter $(PROJECT),$(HFI_CALIBRATION_TARGETS)),)
$(error On-board HFI calibration is qualified for these targets only: $(HFI_CALIBRATION_TARGETS))
endif

HFI_CALIBRATION = 1
include motor/hfi_sat.mk
