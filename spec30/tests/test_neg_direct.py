"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.9 (negative_controls.EQUIVALENT_29 / DEVIATIONS_29; moved here from proof/test_neg28_direct.py as the owner
ruled on 2026-12-11): the direct kills of the firmware mutants the shared ladder does not catch. Each cave is built here
from the 2.9 sources (firmware/cave, the sources of cave f4a8a6fa) by proof/build_neg.sh, with
firmware/neg/apply.py (single faults) or tests/neg_direct_apply.py (the double faults), into proof/out/neg31_direct,
and run on the emulator (SH2A_EMU), called function by function. Needs SH_TC and SH2A_EMU; skipped without them.

  neg_no_cross_spd_axis_order (equivalent): with spd_axis_fixed bypassed in both caves (the second fault,
    proof/neg28_direct_apply.py), a block whose axis does not start at 0 is refused by the cave and accepted by the
    mutant.
  neg_auth_rounds_up (recorded deviation): on a block the 2.9 rules accept (d_max 2208, auth_d varied between 1724 and
    2208) auth_cap differs from the cave's and from the spec at some speed; on r9b's own block it never differs.

  neg_r31_* (revision 3.1; none is listed as equivalent, the ladder's goldens kill each): each on the golden named in
    MUT31, tick for tick against the spec (ticks.Pair, the ladder's own comparison). The plain cave has no mismatching
    tick on that golden; the mutant has at least one.
  neg_r32_* (revision 3.2, the fast frame on 0x219): the same, on the goldens named in MUT32.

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

CAVE29_SHA = "b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96"   # revision 3.2 with P1 (V5.2; 3.2 before P1: fa802330, 3.1: 1b70b75d)
SRC = os.path.join(EA, "firmware", "cave")
BUILD_NEG = os.path.join(EA, "proof", "build_neg.sh")
APPLY = os.path.join(T, "firmware", "neg", "apply.py")
DIRECT = os.path.join(EA, "proof", "out", "neg32_direct")
PLAIN_SHA = CAVE29_SHA


def setup_module():
  if (C.BUILD_ID, C.CAL_VERSION, getattr(C, "R_TRACK_FAULT", None), getattr(C, "REV30", False),
      getattr(C, "REV31", False), getattr(C, "REV32", False)) != (0x14, 12, 15, True, True, True):
    pytest.skip("test_neg_direct needs spec 3.2 (EPS_SPEC_DIR = spec30, REV27=1)", allow_module_level=True)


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


def test_stall_keeps_sign_killed_on_a_sign_jump():
  """neg_r30_stall_keeps_sign: S of the old sign (+600) meets an error of the other sign at the stall gate (wheel still,
  |e| >= STALL_E_A, w_ref at -w_ref_max, free to push, not closing). The cave zeroes S (spec stall_term); the mutant
  carries it. Unreached by the ladder: a sign change of e passes |e| < STALL_E_A, where the decay branch zeroes S in both
  (the reference moves <= RATE_CAP_Q8 / 256 = 160 A a tick); only a one-tick SAS step of about 4 deg gets here."""
  _, blob = blob_of(dict(CS.overrides("cal_target_r9b")[0]))
  priv = {"_dlim": 1724, "_c": -4000, "_stock_binds": False, "_lim": 7200, "_auth_binds": False}

  def run(name):
    ref = U._fresh_ref(blob, steering=1)
    for k, v in (("g_auth", C.Q16), ("gh", C.Q16), ("law_latched", 0), ("stall_s", 600), ("v_q8", 0),
                 ("r_q8", -4000 * C.Q8)):
      ref.set(k, v)
    _, errs = U._direct(emu(built(name), blob), "stage_loop", ref, lambda r: (r.stage_loop(0, 20), (0, 20)), priv=priv)
    return ref, errs

  ref, errs = run("cave")
  assert ref.st("stall_s") == 0 and errs == []
  _, errs = run("neg_r30_stall_keeps_sign")
  assert errs


# ---- revision 3.1: the feed-forward clamp to dlim, the wrong-push rule, the unwind hold ------------------------------
# mutant -> the golden that kills it (the spec mirror of each is in tests/test_rev27.py, R31*)
MUT31 = {
  "neg_r31_ff_dlim_removed": "r31_ff_dlim",
  "neg_r31_ff_dlim_one_sided": "r31_ff_dlim",
  "neg_r31_wrong_push_30": "r31_wrong_push",
  "neg_r31_unwind_never": "r31_unwind",
  "neg_r31_unwind_wrong_sign": "r31_unwind",
  "neg_r31_unwind_always": "r28_track_dead_60",
  "neg_r31_unwind_any_output": "r28_track_dead_60",
  "neg_r31_i_fast_removed": "r31_i_unwind",
  "neg_r31_i_fast_no_zero_stop": "r31_i_unwind",
  "neg_r31_i_fast_wrong_sign": "r31_i_unwind",
  "neg_r31_i_zc_removed": "r31_i_zc",
  "neg_r31_i_zc_ungated": "r31_i_zc",
  "neg_r31_i_zc_on_zero": "r31_i_zc",
}
# two 2.8 controls the 3.0 goldens killed and the same goldens under the 3.1 rules do not (TC_KW is no longer counted
# on any of them): each has its 3.1 golden
MUT28 = {
  "neg_r28_wrongway_removed": "r31_wrong_way",
  "neg_r28_led_excuse_any_output": "r31_wrong_way_led",
  # the clamp to A(v): idle on every accepted block since the 3.1 clamp to dlim, so the goldens that killed these on 3.0
  # no longer do; r31_auth_flip changes auth_d in flash after acceptance, the one case the clamp still serves
  "neg_auth_cap_ignored": "r31_auth_flip",
  "neg_ff_clamp_missing": "r31_auth_flip",
  "neg_ff_clamp_before_kv": "r31_auth_flip",
  "neg_ff_clamp_one_sided": "r31_auth_flip_neg",
}


def _golden_mismatches(cave_name, scenario):
  """(ticks on which the cave differs from the spec, the first such tick) over one golden's inputs."""
  import json
  import scenarios as S
  import ticks as TK
  doc = json.load(open(os.path.join(TK.GOLD, f"ticks_{scenario}.json")))
  cv = built(cave_name)
  p = TK.Pair(cv[0], cv[1], S.cal_blob(doc["cal_overrides"]), None, A.AngleRef)
  bad, first = 0, None
  for i, inp in enumerate(S.dec_inputs(doc["inputs"])):
    _, _, errs = p.tick(inp)
    if errs:
      bad += 1
      first = i if first is None else first
  return bad, first


@pytest.mark.parametrize("scenario", sorted(set(MUT31.values()) | set(MUT28.values())))
def test_r31_plain_cave_matches_the_spec(scenario):
  assert _golden_mismatches("cave", scenario) == (0, None)


@pytest.mark.parametrize("mutant", sorted(MUT31) + sorted(MUT28))
def test_r31_mutant_killed_on_its_golden(mutant):
  bad, first = _golden_mismatches(mutant, {**MUT31, **MUT28}[mutant])
  assert bad > 0 and first is not None, mutant


def test_r31_mutant_list_is_apply_pys():
  out = subprocess.run([sys.executable, "-I", APPLY, "--list", "--rev31"], check=True, capture_output=True, text=True,
                       timeout=60).stdout.split()
  assert sorted(out) == sorted(MUT31)


# ---- revision 3.2: the fast frame on 0x219 ----------------------------------------------------------------------------
# mutant -> the golden that kills it (spec mirror in tests/test_rev27.py, R32OldId)
MUT32 = {
  "neg_r32_old_id": "first_drive",
  # P1, the THETA trim (ERRATA N6; spec mirrors P1WrongApplySpeed, P1NoClamp, P1MonitorTrimmed, P1NoUnlatchReset)
  "neg_r32_trim_apply_20": "p1_low",
  "neg_r32_trim_no_clamp": "p1_clamp",
  "neg_r32_trim_monitor": "p1_monitor",
  "neg_r32_trim_no_reset": "p1_unlatch",
}


def test_plain_cave_is_the_v52_build():
  # the plain cave as this module builds it is the cave the image was built from (firmware/out/cave)
  import hashlib
  ref = open(os.path.join(T, "firmware", "out", "cave", "cave.bin"), "rb").read()
  assert hashlib.sha256(ref).hexdigest() == CAVE29_SHA


@pytest.mark.parametrize("scenario", sorted(set(MUT32.values())))
def test_r32_plain_cave_matches_the_spec(scenario):
  assert _golden_mismatches("cave", scenario) == (0, None)


@pytest.mark.parametrize("mutant", sorted(MUT32))
def test_r32_mutant_killed_on_its_golden(mutant):
  bad, first = _golden_mismatches(mutant, MUT32[mutant])
  assert bad > 0 and first is not None, mutant


def test_r32_mutant_list_is_apply_pys():
  out = subprocess.run([sys.executable, "-I", APPLY, "--list", "--rev32"], check=True, capture_output=True, text=True,
                       timeout=60).stdout.split()
  assert sorted(out) == sorted(n for n in MUT32 if n.startswith("neg_r32_"))
