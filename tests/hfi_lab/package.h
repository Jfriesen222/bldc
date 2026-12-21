// SPDX-License-Identifier: GPL-3.0-or-later
// The calibration package of LC-HFI and the flux observer on the host. Its
// lib is built from the sources of the package and runs on foc_raw.c. The
// board side supplies the host_ functions behind the VESC interface.
#ifndef PACKAGE_H_
#define PACKAGE_H_

#include <stdbool.h>
#include <stdint.h>

enum { PKG_LC_HFI = 1, PKG_FLUX };
// States and codes of ext-cal-state
enum { PKG_IDLE, PKG_START, PKG_RUNNING, PKG_DONE, PKG_FAILED };
enum { PKG_CONFIG = 7, PKG_NOT_IDLE, PKG_TIMING, PKG_LIMIT, PKG_FAULT, PKG_TIMEOUT, PKG_NO_FIRMWARE, PKG_UI };
// Arguments of ext-cal-start
#define PKG_START_ARGS 17

void host_sleep_ms(uint32_t ms);
float host_system_time(void);
void host_timeout_reset(void);
int host_mc_get_fault(void);
float host_mc_get_rpm(void);
float host_mc_get_input_voltage_filtered(void);

// Loads the lib, as load-native-lib does.
bool pkg_load(void);
// The extensions of the lib, with numbers in and out. A list is returned
// in v and its length, -1 for nil or an error.
bool pkg_start(const float *args, int n);
void pkg_stop(void);
void pkg_alive(void);
int pkg_state(float *v, int n);
int pkg_result(float *v, int n);
int pkg_point(int k, float *v, int n);
// One pass of the lib thread, which runs a started calibration to its end.
void pkg_thread(void);

// What the drive of the lib is doing, for the checks of the board.
typedef struct {
	int op, mode, error;
	uint32_t brake_until, finish;
	float id, iq, current, run, angle;
} pkg_view_t;
void pkg_view(pkg_view_t *v);
int pkg_mode(void);
float pkg_angle(void);
float pkg_reference_current(float amps);
// Prepares a started LC-HFI calibration on its first call, then runs one
// sequence of steps V7 samples of HFI_FORCE and the brake.
bool pkg_sequence(int steps);
void pkg_end(void);

#endif
