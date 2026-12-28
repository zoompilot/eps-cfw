"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

To remove at the merge: calibration.py holds the calibrations now, and consts.v6_cal reads them.
"""
import consts as C

SOURCES = {}


def load(name):
  return C.v6_cal(name)[0]
