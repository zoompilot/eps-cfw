"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.7 trial: revision 2.6.4 rebuilt on the 2.7 code, for the replay of the 2.6.4 goldens (tests/golden/rev264)
and for every test module written for 2.6.4 or earlier.

  law264() -> context manager; inside it consts.set_rev27(False): the 17-25 count gain ramp and the sign-blind latch
  (stage_law's 2.6.4 branch), no H, no engage blend and no hands level (stage_blend is not called; gh, blend, hands and hand_ctr
  are never written, so the state block is 2.6.4's byte for byte), the output rate from rl_d, the slew monitor's limit
  RL_D_MAX << 10, telemetry layout 4 (page LAW byte 5 = latched << 7 | GL >> 9), the v8 calibration block
  (4156 bytes, the gain-ramp words, the PD tables, rl_d) at 0x4EC00, the 2.6.4 cross rules, BUILD 0x0C, CAL_VERSION 8.
  Every 2.6.4 golden must reproduce byte for byte inside it (tests/test_rev27.py).
"""
import contextlib

import angle_ref_mazda as A
import consts as C

ACTIVE = []


@contextlib.contextmanager
def law264():
  """Re-entrant."""
  was = C.REV27_LAW
  C.set_rev27(False)
  A.Cal._BOUNDS = None
  ACTIVE.append(1)
  try:
    yield A.AngleRef
  finally:
    ACTIVE.pop()
    C.set_rev27(was)
    A.Cal._BOUNDS = None
