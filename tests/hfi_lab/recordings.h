// Simultaneous V0 samples after the board's polarity correction, before
// offset subtraction. Each signed byte stores one 12-bit code minus 2048.
#ifndef HFI_LAB_RECORDINGS_H_
#define HFI_LAB_RECORDINGS_H_

#include <stdbool.h>

enum { BLOCK_SAMPLES = 1000, BLOCKS = 24, RECORD_SAMPLES = BLOCKS * BLOCK_SAMPLES };

typedef struct {
	const char *name, *path, *label;
	const double *offset;
	double bus;
	int sample_hz;
	bool low_side;
} recording_t;

static const double mk3_wall[] = {3.553955078125, 3.889892578125, 4.218994140625};
static const double mk3_pack[] = {2.81591796875, 3.7080078125, 4.169921875};
static const double xs60_m1[] = {-8.7760009765625, -8.77001953125, -8.405029296875};
static const double xs60_m2[] = {-8.29296875, -8.64404296875, -8.3580322265625};

static const recording_t recordings[] = {
		{"mk3", "data/mk3.bin", "wall_open", mk3_wall, 26.1, 15000, false},
		{"pack", "data/battery.bin", "battery_6374", mk3_pack, 24.5, 15000, false},
		{"laptop", "data/laptop.bin", "laptop_unplugged", mk3_pack, 24.5, 15000, false},
		{"xs1off", "data/xs60-idle-1.bin", "xs60_m1_off", xs60_m1, 23.5, 11500, true},
		{"xs2off", "data/xs60-idle-2.bin", "xs60_m2_off", xs60_m2, 23.5, 11500, true},
		{"xs1on", "data/xs60-active-1.bin", "xs60_m1_pwm", xs60_m1, 23.5, 11500, true},
		{"xs2on", "data/xs60-active-2.bin", "xs60_m2_pwm", xs60_m2, 23.5, 11500, true}};

enum { RECORDINGS = sizeof(recordings) / sizeof(recordings[0]) };

#endif
