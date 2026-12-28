/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Not part of the firmware. This is tk_count() of src/controller.c written the obvious way, which GCC 15.2 compiles
 * wrongly for SH-2A: the test t <= TC_TRIPS_MAX is missing from the code (checks/smin_gate.py explains why). The build
 * compiles this file with the firmware's flags for two purposes:
 *   - smin_gate.py has to find the fault here. If it doesn't, it would not find it in the firmware either.
 *   - region1_pin.py puts these 28 bytes in place of tk_count to get back the older region 1 that this one is based on.
 */
#include "cave.h"

NOINLINE int32_t tk_count(void) {
  int32_t t = ST->tk;
  return ((t ^ ST->tk_cmp) == 0xFF && t <= TC_TRIPS_MAX) ? t : TC_TRIPS_MAX;
}
