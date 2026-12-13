"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.2 (control/wopf_2026-12-08; spec_review_261 findings 1 and 4; control/turn1020_2026-12-08 section 5):
the w_op low-pass is a 12-tap FIR on the raw MOTOR_W history (wop_h0..wop_h10, primed on every reset_loop), and the
cross rule ffcap_le_auth counts kv_sat at knots where kv_q16 > 0. BUILD 0x0C, CAL_VERSION 8 and every calibration block
are unchanged. The 2.6.1 goldens (tests/golden/rev261/) reproduce under rev261compat.law261; with FLAG_WOP_LPF clear
the 2.6.2 law is 2.6.1's tick for tick; the FIR's corner inputs (study section 3.9), the prime on every reset path and
the cross rule's accept and refuse cases hold.
"""
import hashlib
import json
import math
import os
import random
from fractions import Fraction

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import consts as C
import lkas_model as L
import r8_props as RP
import rev261compat as R261
import rev262compat as R262
import scenarios as S
from helpers import Rig

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV261 = os.path.join(GOLD, "rev261")
WOP_BYTES = set(range(0x08C, 0x0A2))     # wop_h0..wop_h10 (2.6.2), wop_f (2.6.1) is 0x08C..0x08F


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def test_ids():
  assert C.BUILD_ID == 0x0C and C.CAL_VERSION == 8 and C.CAL_LENGTH == 4156 and C.STATE_USED == 0x0A2
  assert C.WOP_FIR_W == (17, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1) and C.WOP_FIR_SHIFT == 6 and C.WOP_NH == 11
  assert all(C.STATE_FIELDS[f"wop_h{k}"] == (0x08C + 2 * k, "s16") for k in range(11))
  assert "wop_f" not in C.STATE_FIELDS and not hasattr(C, "WOP_F_BOUND") and not hasattr(C, "WOP_LPF_SHIFT")
  assert C.FLAG_WOP_LPF == 0x1 and C.FFCAP_KV_RULE
  # the weights are 64 x 0.25 x 0.75^k, truncated (the 2.6.0 IIR's impulse response, cut after 12 taps)
  assert [math.floor(64 * 0.25 * 0.75 ** k + 0.5) for k in range(12)][:3] == [16, 12, 9]
  assert sum(C.WOP_FIR_W) == 64


def test_r8k_block_unchanged():
  """The owner-confirmed block is byte-identical to the one 2.6.1 built (CAL_VERSION 8, CAL_ID 0xA07B, sha256 pinned),
  and 2.6.2 accepts it (validate_cal and the cave's own check)."""
  blob = C.serialise_cal(CS.load("cal_target_r8k"), for_car=True)
  assert C.cal_id_of(blob) == 0xA07B
  assert hashlib.sha256(blob).hexdigest() == "073e5e61cbe4ced50b862be69bf2e96b97225d5facdbb214d3adf9247ec62e3a"
  assert A.AngleRef(cal_blob=blob).cal.ok()
  with R261.law261():
    assert C.serialise_cal(CS.load("cal_target_r8k"), for_car=True) == blob


# ---- 2.6.1 goldens under law261 ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV261) if f.startswith("ticks_")))
def test_rev261_ticks_reproduced_under_law261(fn):
  doc = load(fn, REV261)
  with R261.law261():
    assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV261) if f.startswith("seed_")))
def test_rev261_seed_reproduced_under_law261(fn):
  doc = load(fn, REV261)
  with R261.law261():
    assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


def _flag_set(cal):
  return bool(S.make_ref(cal_overrides=cal).cal.s32("flags") & C.FLAG_WOP_LPF)


def test_attribution_against_261():
  """Under 2.6.2 a 2.6.1 golden is byte-identical (IDENT included: same BUILD, same blocks) unless its calibration has
  FLAG_WOP_LPF set and the run steers (the first difference is then at or after the first STEERING tick), or its
  calibration breaks the kv term of ffcap_le_auth (2.6.1's kv corner calibrations: every call is then CAL_INVALID or
  NO_REQUEST). Both kinds occur."""
  changed, refused, same = [], [], []
  for fn in sorted(f for f in os.listdir(REV261) if f.startswith("ticks_")):
    doc = load(fn, REV261)
    try:
      with R262.law262():                    # revision 2.6.3: the 2.6.2 law (no feed-forward clamp)
        got = replay_doc(doc)
    except ValueError:                       # validate_cal refuses the 2.6.1 kv corner calibration to serialise
      refused.append(fn)
      continue
    exp = doc["expect"]
    if got == exp:
      same.append(fn)
      continue
    steers = [i for i, r in enumerate(exp) if r.get("reason") == C.R_STEERING]
    assert steers and _flag_set(doc["cal_overrides"]), fn
    first = next(i for i, (a, b) in enumerate(zip(got, exp)) if a != b)
    assert first >= steers[0], (fn, first, steers[0])
    changed.append(fn)
  assert same and changed
  assert sorted(refused) == ["ticks_kv_knots.json", "ticks_kv_max.json", "ticks_kv_round.json"], refused
  with R261.law261():                        # the same three serialise under 2.6.1
    for fn in refused:
      S.make_ref(cal_overrides=load(fn, REV261)["cal_overrides"])


def _trace(ref, inputs, mask=WOP_BYTES):
  out = []
  for inp in inputs:
    o = ref.tick(dict(inp))
    if not o["called"]:
      out.append(None)
      continue
    blk = ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
    out.append((o["reason"], o["slot"], o["slot_written"], o["tx_fast"], o["tx_slow"],
                bytes(b for i, b in enumerate(blk) if i not in mask)))
  return out


@pytest.mark.parametrize("cal", ["r8_clear", "r5", "fd_r5"])
@pytest.mark.parametrize("seed", range(2))
def test_flag_clear_is_261(cal, seed):
  """With FLAG_WOP_LPF clear both laws use raw w_op: random26 sequences give the same reason, slot, frames and state
  block (outside the filter words) on every tick under 2.6.1 (law261) and 2.6.2."""
  cals = dict(RP.R8_CALS, fd_r5="cal_fd_r5")
  assert not _flag_set(cals[cal])
  seq = RP.r8_sequence(random.Random(0x2620 + 13 * seed + sum(map(ord, cal))), 3000)
  with R261.law261():
    a = _trace(S.make_ref(cal_overrides=cals[cal]), seq)
  with R262.law262():                        # revision 2.6.3: the 2.6.2 law (no feed-forward clamp)
    b = _trace(S.make_ref(cal_overrides=cals[cal]), seq)
  assert a == b and sum(1 for x in a if x and x[0] == C.R_STEERING) > 200


# ---- the FIR itself: properties and the study's corner inputs (section 3.9) ------------------------------------------
@pytest.mark.parametrize("cal", sorted(RP.R8_CALS))
@pytest.mark.parametrize("seed", range(2))
def test_r8_properties_262(cal, seed):
  P = RP.probe_cls(A.AngleRef)
  P.n_checked = P.n_first = 0
  ref = S.make_ref(P, cal_overrides=RP.R8_CALS[cal])
  for inp in RP.r8_sequence(random.Random(0x2621 + 97 * seed), 2500):
    ref.tick(dict(inp))
  assert P.n_checked > 100 and P.n_first > 0


def fir_seq(seq, flags=C.FLAG_WOP_LPF):
  """stage_wop driven directly: the history primed with seq[0] (wop_reset), then one stage_wop per element. Returns
  the w_op list. Uses cal_target_r8 with `flags`."""
  ref = S.make_ref(cal_overrides=["cal_target_r8", {"flags": flags}])
  out = []
  for k, m in enumerate(seq):
    ref._snap = {(C.MOTOR_W, "s16"): m}
    if k == 0:
      ref.wop_reset()
    out.append(ref.stage_wop())
  ref._snap = None
  return out


def model(seq):
  """Independent model: exact rationals, round half away from zero, primed window."""
  h = [seq[0]] * 11
  out = []
  for m in seq:
    out.append(RP.fir_ref([m] + h))
    h = [m] + h[:-1]
  return out


def test_motor_w_0x8000_held():
  """MOTOR_W 0x8000 (-32768, w_op +32768) held: every w_op is exactly +32768; +32767 held: -32767."""
  assert fir_seq([-32768] * 30) == [32768] * 30 == model([-32768] * 30)
  assert fir_seq([32767] * 30) == [-32767] * 30 == model([32767] * 30)


def test_extremes_alternating_and_in_the_loop():
  """All taps at -32768 then +32767 and back, alternating: matches the model; the running sum stays within 2^21."""
  seq = ([-32768] * 12 + [32767] * 12) * 3 + [(-32768 if k % 2 else 32767) for k in range(40)]
  assert fir_seq(seq) == model(seq)
  for k in range(len(seq)):
    win = ([seq[0]] * 11 + seq)[k:k + 12][::-1]
    assert abs(sum(w * x for w, x in zip(C.WOP_FIR_W, win))) <= 1 << 21


def test_every_history_word_any_value_while_steering():
  """In the loop: every word poked to -32768 / +32767 on a steering call is accepted (no STATE_FAULT), w_op +32768 /
  -32767 (r8_props.check_wop_any_value)."""
  assert RP.check_wop_any_value(A.AngleRef)


def test_steady_small_values_reach_the_true_value():
  """-3 and -5 held (0.37 / 0.62 deg/s): the FIR gives w_op 3 / 5 from the first tick (primed) and on every tick; started
  from 0 it reaches 3 / 5 after 11 shifts. The 2.6.1 IIR's rtz dead band held them at 0 / 2 for ever."""
  for v in (-3, -5, 3, 5, -1, 1, -32, 32, -33, 33):
    assert fir_seq([v] * 30) == [-v] * 30
    assert fir_seq([0] + [v] * 30)[12:] == [-v] * 19
  with R261.law261():
    def iir(v):
      wf = 0
      for _ in range(200):
        wf = A.add(wf, A.rtz(A.sub(-v, wf), C.WOP_LPF_SHIFT))
      return wf
    assert (iir(-3), iir(-5)) == (0, 2)


def test_odd_symmetry():
  """w_op(-x) == -w_op(x) on 608 sequences: -3 / -5 single, held and alternating; 300 random full-range; 300 random
  small-range (x = -32768 has no mirror in s16 and is left out of the mirrored ones)."""
  rng = random.Random(0x2622)
  seqs = []
  for v in (3, 5):
    seqs += [[0] * 5 + [v] + [0] * 20, [v] * 26, [v if k % 2 else -v for k in range(26)], [0] * 3 + [v] * 23]
  seqs += [[rng.randint(-32767, 32767) for _ in range(40)] for _ in range(300)]
  seqs += [[rng.randint(-9, 9) for _ in range(40)] for _ in range(300)]
  assert len(seqs) == 608
  for q in seqs:
    a, b = fir_seq(q), fir_seq([-x for x in q])
    assert a == [-x for x in b] and a == model(q), q[:8]


def test_round_half_away_at_every_half():
  """S / 64 exactly on a half (S = 64 n + 32): rounded away from zero on both signs."""
  for n in (0, 1, 2, 100, 511):
    for sg in (1, -1):
      s = sg * (64 * n + 32)
      assert A.rtz(A.add(s, 32 if s >= 0 else -32), 6) == sg * (n + 1)
  # a history that gives S = +-32: m = +-2 with every other word 0 gives 17 x 2 = 34; m = 0, h0 = ... built directly:
  # the probe's exact-rational model is the reference on every steering tick (test_r8_properties_262)


def test_flag_clear_raw_and_history_still_shifts():
  seq = [7, -9, 120, -32768, 32767, 0, 4]
  assert fir_seq(seq, flags=0) == [-x for x in seq]
  ref = S.make_ref(cal_overrides=["cal_target_r8", {"flags": 0}])
  ref._snap = {(C.MOTOR_W, "s16"): 1}
  ref.wop_reset()
  for m in seq:
    ref._snap = {(C.MOTOR_W, "s16"): m}
    ref.stage_wop()
  ref._snap = None
  assert RP.hist(ref) == ([x for x in seq[::-1]] + [1] * 11)[:11]


def test_finite_memory_one_differing_read():
  """One read differs at tick i (any size, either sign): w_op differs on ticks i .. i + 11 at most and the history is
  equal again after tick i + 11 (the study's horizon; the 2.6.1 IIR kept 12.6 % of such differences for ever)."""
  rng = random.Random(0x2623)
  for _ in range(200):
    base = [rng.randint(-3000, 3000) for _ in range(60)]
    i = rng.randint(1, 40)
    alt = list(base)
    alt[i] += rng.choice([1, 2, 8, -1, -2, -8, 1500, -1500])
    a, b = fir_seq(base), fir_seq(alt)
    diff = [k for k in range(60) if a[k] != b[k]]
    assert not diff or (min(diff) >= i and max(diff) <= i + 11), (i, diff)


# ---- the prime on every reset path ------------------------------------------------------------------------------------
def _w(t):
  """A motor speed that changes on every tick (so a stale or zeroed history shows), -15..+15 units (under 2 deg/s, so
  the reference can re-latch after a re-initialised block); never 0 two ticks running."""
  return ((t * 7) % 31) - 15 or 9


def _probe_run(events, cal="cal_target_r8"):
  """A scripted run through the R1-R7 probe: events(t, rig) -> dict of Rig.tick overrides or a frame kind. Returns
  (resets, first steering ticks after a prime) seen by the probe."""
  P = RP.probe_cls(A.AngleRef)
  P.n_checked = P.n_first = P.n_reset = 0
  r = Rig(P, cal_blob=S.cal_blob(cal), speed_raw=140)
  r.latch_ref()
  for t in range(900):
    kind, ov = events(t)
    ov = dict(ov, motor_w=_w(t))
    if kind == "standby":
      r.standby(0, **ov)
    elif kind == "drive":
      r.drive(0, **ov)
    elif kind == "none":
      r.tick(None, **ov)
    elif kind == "torque":
      r.tick(A.torque_frame(r.nctr(), 0x800), **ov)
    elif kind == "badsum":
      r.tick(A.angle_frame(r.nctr(), C.MODE_DRIVE, 0, chk=0), **ov)
    elif kind == "proto":
      r.tick(A.angle_frame(r.nctr(), 3, 0), **ov)
    elif kind == "poke":
      r.ref.set("g_auth", C.Q16 + 1)
      r.drive(0, **ov)
  return P.n_reset, P.n_first


@pytest.mark.parametrize("path", ["arm", "mode_change", "hand_back_torque", "stock_exit", "invalid_sas", "stale",
                                  "bad_checksum", "protocol_fault", "state_fault"])
def test_prime_on_every_reset_path(path):
  """Each reset path, with the wheel moving (motor speed different on every tick), repeated: after every reset_loop
  every history word is that call's read, and the first steering tick after each prime has w_op == -MOTOR_W exactly
  (r8_props R5, R7 on every tick). Each path must re-engage at least 3 times."""
  def ev(t):
    if t < 30:
      return "standby", {}
    cyc, ph = divmod(t - 30, 120)
    if ph < 60:
      return "drive", {}
    k = {"arm": "standby", "mode_change": "standby", "hand_back_torque": "torque", "stock_exit": "drive",
         "invalid_sas": "drive", "stale": "none", "bad_checksum": "badsum", "protocol_fault": "proto",
         "state_fault": "poke"}[path]
    if path == "arm":
      return ("standby", {}) if ph < 90 else ("drive", {})
    if path == "stock_exit":
      return ("drive", {"lk_state": 4}) if ph < 70 else ("standby", {}) if ph < 90 else ("drive", {})
    if path == "invalid_sas":
      return "drive", ({"sas_invalid": 1} if ph < 64 else {})
    if path in ("stale", "bad_checksum"):
      return (k, {}) if ph < 100 else ("standby", {})
    if path == "protocol_fault":
      return (k, {}) if ph < 62 else ("standby", {})
    if path == "state_fault":
      return (k, {}) if ph == 60 else ("standby", {}) if ph < 100 else ("drive", {})
    return (k, {}) if ph < 90 else ("standby", {})
  resets, firsts = _probe_run(ev)
  assert resets > 30 and firsts >= 3, (path, resets, firsts)


# ---- the kv term of ffcap_le_auth ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["cal_target_r5", "cal_fd_r5", "cal_target_r8f", "cal_target_r8g", "cal_target_r8k",
                                  "cal_target_r8kx", "cal_target_r8", "cal_target_fb0"])
def test_existing_blocks_pass_the_kv_rule(name):
  cal = CS.load(name)
  C.validate_cal(cal)
  assert C.cross_field_fail(C.cal_getter(cal)) is None
  assert A.AngleRef(cal_blob=C.serialise_cal(cal)).cal.ok()
  for i in range(C.N_SPD):
    assert cal["ffcap_d"][i] + (cal["kv_sat"] if cal["kv_q16"][i] > 0 else 0) <= cal["auth_d"][i]


def _sealed(name):
  return A.AngleRef(cal_blob=S.sealed_blob("cal_target_r5", S.ffcap_kv_patches()[name])).cal


def test_kv_rule_refuses_and_accepts_in_the_cave_check():
  """The sealed r5 block one unit over through kv_sat is refused by the cave's check (ffcap_le_auth first; every other
  rule and every single range hold), and the 2.6.1 rule accepts it; the edge block (equality at the kv knot, F = A with
  kv_sat 300 where kv is 0) is accepted by both."""
  bad, edge = _sealed("cross_ffcap_kv"), _sealed("cross_ok_ffcap_kv_edge")
  assert bad.ranges_ok() and not bad.cross_ok() and not bad.ok()
  assert C.cross_field_fail(bad.get) == "ffcap_le_auth"
  assert C.cross_field_fail(bad.get, tuple(r for r in C.CROSS_RULES if r != "ffcap_le_auth")) is None
  assert edge.ok()
  with R261.law261():
    assert bad.ok() and edge.ok()


def test_kv_rule_goldens():
  doc = load("ticks_cross_ffcap_kv.json")
  assert all(r["reason"] == C.R_CAL_INVALID for r in doc["expect"][30:] if "reason" in r)
  doc = load("ticks_cross_ok_ffcap_kv_edge.json")
  assert sum(1 for r in doc["expect"] if r.get("reason") == C.R_STEERING) > 50


def test_kv_rule_validate():
  ok = {"auth_d": [300] * 6, "ffcap_d": [300, 300, 200, 300, 300, 300], "kv_q16": [0, 0, 1, 0, 0, 0], "kv_sat": 100}
  C.validate_cal(C.cal_values(ok))
  with pytest.raises(ValueError, match="kv_sat"):
    C.validate_cal(C.cal_values(dict(ok, kv_sat=101)))
  # the review's scenario (spec_review_261 finding 1): A = F = 300, kv 8000, kv_sat 600 is now refused
  with pytest.raises(ValueError):
    C.validate_cal(C.cal_values({"auth_d": [300] * 6, "ffcap_d": [300] * 6, "kv_q16": [8000] * 6, "kv_sat": 600}))


def test_knot_rule_is_a_knot_rule():
  """Judgement record (stage_ff docstring): at every knot of r8k |F| + kv term <= A; between the 80 knot (kv 4800) and
  the 120 knot (kv 0) F(v) + min(kv_sat, kv(v) x 40960 >> 16) reaches A(v) + 219 at v_raw 116. d_sat bounds D anyway."""
  ref = S.make_ref(cal_overrides="cal_target_r8k")
  worst = max((ref.ff_cap(v) + min(ref.cal.s32("kv_sat"), A.mul_shr(ref.interp("kv_q16", v), C.RATE_CAP_Q8, 16))
               - ref.auth_cap(v), v) for v in range(C.SPEED_MAX_RAW + 1))
  assert worst == (219, 116)
  for i in range(C.N_SPD):
    v = ref.cal.s32("spd_axis", i)
    assert ref.ff_cap(v) + min(ref.cal.s32("kv_sat"), A.mul_shr(ref.interp("kv_q16", v), C.RATE_CAP_Q8, 16)) \
        <= ref.auth_cap(v)
