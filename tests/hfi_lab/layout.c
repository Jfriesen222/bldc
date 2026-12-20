// SPDX-License-Identifier: GPL-3.0-or-later
// Include order in hfi_calibration.c of the package. The late hardware include must
// agree with the layout chosen by the first include.
#include "hfi_calibration.h"
#include "hw.h"

#define PAIRS (sizeof(((hfi_carrier_t *)0)->pairs) / sizeof(hfi_pair_t))
#ifdef HW_HAS_PHASE_SHUNTS
_Static_assert(!HFI_SAT_LOW_SIDE && PAIRS >= 4, "Missing phase-shunt history");
#else
_Static_assert(HFI_SAT_LOW_SIDE, "Expected V0 sampling");
#endif
