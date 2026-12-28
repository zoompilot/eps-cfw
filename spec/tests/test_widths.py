"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Arithmetic that has to fit: the divisions without the CPU's divide.
"""
import numpy as np

from helpers import A, C


def test_the_division_by_358():
  """udiv24_v6 multiplies by 2^32 / 358, rounded up, instead of dividing. That is exact for every number below 2^24, far
  above the largest one track_check divides. With the factor one lower it is not."""
  assert max(C.TC_BAND_A) * C.UDIV_D == 1145600 < 1 << 24
  wrong = 0
  for lo in range(0, 1 << 24, 1 << 21):
    n = np.arange(lo, lo + (1 << 21), dtype=np.uint64)
    assert np.array_equal(n * np.uint64(C.UDIV_M) >> np.uint64(32), n // np.uint64(358))
    wrong += int(np.count_nonzero(n * np.uint64(C.UDIV_M - 1) >> np.uint64(32) != n // np.uint64(358)))
  assert wrong > 0 and A.udiv24(1145600, 358) == 3200
