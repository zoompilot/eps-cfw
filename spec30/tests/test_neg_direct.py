"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.9 (negative_controls.EQUIVALENT_29 / DEVIATIONS_29; moved here from proof/test_neg28_direct.py as the owner
ruled on 2026-12-11): the direct kills of the firmware mutants the shared ladder does not catch. Each cave is built here
from the 2.9 sources (firmware/cave, the sources of cave f4a8a6fa) by proof/build_neg.sh, with
firmware/neg/apply.py (single faults) or tests/neg_direct_apply.py (the double faults), into proof/out/neg29_direct,
and run on the emulator (SH2A_EMU), called function by function. Needs SH_TC and SH2A_EMU; skipped without them.

  neg_no_cross_spd_axis_order (equivalent): with spd_axis_fixed bypassed in both caves (the second fault,
    proof/neg28_direct_apply.py), a block whose axis does not start at 0 is refused by the cave and accepted by the
    mutant.
  neg_auth_rounds_up (recorded deviation): on a block the 2.9 rules accept (d_max 2208, auth_d varied between 1724 and
    2208) auth_cap differs from the cave's and from the spec at some speed; on r9b's own block it never differs.

usage: EPS_SPEC_DIR=<spec30> REV27=1 python -m pytest -q -p no:cacheprovider \
         tests/test_neg_direct.py
"""
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
T = EA = os.path.dirname(os.path.dirname(HERE))      # the repository root (spec30/tests -> spec30 -> root)
FWE = os.path.join(T, "firmware", "emu")
if not (os.environ.get("SH2A_EMU") and os.environ.get("SH_TC")):
  pytest.skip("test_neg_direct needs SH2A_EMU (the emulator) and SH_TC (the sh-elf toolchain)", allow_module_level=True)
sys.path.insert(0, FWE)
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import cal_sources as CS  # noqa: E402
import unit as U  # noqa: E402

CAVE29_SHA = "55a28bce28dec0431306037727561f7199c225e9835d8bcb95abfa2c3b122581"   # revision 3.0 (V5)
SRC = os.path.join(EA, "firmware", "cave")
BUILD_NEG = os.path.join(EA, "proof", "build_neg.sh")
APPLY = os.path.join(T, "firmware", "neg", "apply.py")
DIRECT = os.path.join(EA, "proof", "out", "neg29_direct")
PLAIN_SHA = CAVE29_SHA


def setup_module():
  if (C.BUILD_ID, C.CAL_VERSION, getattr(C, "R_TRACK_FAULT", None), getattr(C, "REV29", False)) != (0x11, 12, 15, True):
    pytest.skip("test_neg_direct needs spec 2.9 (EPS_SPEC_DIR = spec30, REV27=1)", allow_module_level=True)


def cave(d):
  return open(os.path.join(d, "cave.bin"), "rb").read(), E.syms_of(d)


def built(name):
  """The cave NAME (cave = the plain sources, neg_* = a control of apply.py, neg_d28_* = a double fault), built once."""
  d = os.path.join(DIRECT, name)
  if not os.path.isfile(os.path.join(d, "cave.bin")):
    env = dict(os.environ, NEG_EXTRA_CFLAGS="-fno-jump-tables")
    apply_ = os.path.join(HERE, "neg_direct_apply.py") if name.startswith("neg_d28_") else APPLY
    subprocess.run(["bash", BUILD_NEG, SRC, apply_, name, d], check=True, env=env, stdout=subprocess.DEVNULL)
  return cave(d)


def blob_of(o):
  """Serialise a block without validate_cal (the double-fault blocks are refused by it, by design)."""
  cal = C.cal_values(o)
  keep, C.validate_cal = C.validate_cal, lambda c: None
  try:
    return cal, C.serialise_cal(cal)
  finally:
    C.validate_cal = keep


def emu(cv, blob):
  return E.CaveEmu(U.make_image(cv[0], blob), cv[1], cov=False)


def test_plain_is_the_pinned_cave():
  import hashlib
  assert hashlib.sha256(built("cave")[0]).hexdigest() == PLAIN_SHA


def test_spd_axis_order_killed_with_axis_fixed_bypassed():
  o = dict(CS.overrides("cal_target_r9b")[0])
  # the plain block is accepted by all four caves: the bypass alone does not change an accepted block
  _, good = blob_of(o)
  # the axis starts at 8, rises, with matching reciprocals: only spd_axis_order (and spd_axis_fixed) refuse it
  ax = [8, 40, 80, 120, 160, 240]
  _, bad = blob_of(dict(o, spd_axis=ax))
  plain, mut = built("cave"), built("neg_no_cross_spd_axis_order")
  p_off, m_off = built("neg_d28_axis_fixed_off"), built("neg_d28_axis_fixed_off_order")
  for cv in (plain, mut, p_off, m_off):
    assert emu(cv, good).call("cross_ok") == 1
  # with spd_axis_fixed in place the mutant is invisible (the equivalence)
  assert emu(plain, bad).call("cross_ok") == 0 and emu(mut, bad).call("cross_ok") == 0
  # with it bypassed in both, the cave refuses the block and the mutant accepts it: killed
  assert emu(p_off, bad).call("cross_ok") == 0
  assert emu(m_off, bad).call("cross_ok") == 1


def _auth_varied():
  o = dict(CS.overrides("cal_target_r9b")[0])
  cal = C.cal_values(o)
  assert cal["d_max"] == 2208
  # every knot >= min(d_max, 1724) = 1724 (auth_at_limit), steps small enough for cap_slope, ffcap_d below auth_d
  auth = [2208, 1724, 2100, 1800, 2208, 1730]
  o2 = dict(o, auth_d=auth, ffcap_d=[min(f, a) for f, a in zip(cal["ffcap_d"], auth)])
  return o2


def test_auth_rounds_up_killed_on_varied_auth_d():
  o = _auth_varied()
  cal = C.cal_values(o)
  C.validate_cal(cal)                     # a block the 2.9 rules accept: the deviation is reachable in principle
  _, blob = blob_of(o)
  ref = A.AngleRef(cal_blob=blob)
  pe, me = emu(built("cave"), blob), emu(built("neg_auth_rounds_up"), blob)
  assert pe.call("cross_ok") == 1 and me.call("cross_ok") == 1
  diff = 0
  for v in range(0, C.SPEED_MAX_RAW + 1):
    want = ref.auth_cap(v)
    assert pe.call("auth_cap", v) == want
    diff += me.call("auth_cap", v) != want
  assert diff > 0


def test_auth_rounds_up_unreachable_on_r9b():
  _, blob = blob_of(dict(CS.overrides("cal_target_r9b")[0]))
  cal = CS.load("cal_target_r9b")
  assert list(cal["auth_d"]) == [2208] * C.N_SPD
  pe, me = emu(built("cave"), blob), emu(built("neg_auth_rounds_up"), blob)
  for v in range(0, C.SPEED_MAX_RAW + 1):
    assert me.call("auth_cap", v) == pe.call("auth_cap", v)
