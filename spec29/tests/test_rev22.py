"""Revision 2.2 (draft): jerk-limited reference rate, shaper bounds, outward-only taper freeze, speed handling, jump
budget, two counter-0 frames per restart; and the attribution of every golden change against the revision 2.1 vectors
kept in tests/golden/rev21/ (tests/rev21compat.py switches each change off)."""
import json
import os

import pytest

import cal_sources as CS
import negative_controls as NC
import rev21compat as RC
import rev22compat as R22
import test_properties as TP
from helpers import Rig, random_sequence, seeds
from scenarios import A, C
import scenarios as S

GOLD = os.path.join(os.path.dirname(__file__), "golden", "rev22")     # spec23: the 2.2 vectors are kept here
REV21 = os.path.join(os.path.dirname(__file__), "golden", "rev21")


@pytest.fixture(autouse=True)
def _as_rev22(monkeypatch):
  """spec23: this file tests revision 2.2 as rebuilt by rev22compat with every 2.3 change off, against the 2.2
  vectors (the negative-control detectors read them too)."""
  monkeypatch.setattr(NC, "GOLD", GOLD)
  with R22.compat(()):
    yield


def rev21_docs():
  return sorted(f for f in os.listdir(REV21) if f.startswith("ticks_"))


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=A.AngleRef):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def ctl(rows):
  return [(r.get("reason"), r.get("slot"), r.get("stock_writes")) for r in rows]


# ---- attribution against revision 2.1 ---------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", rev21_docs())
def test_rev21_golden_reproduced_with_every_change_off(fn):
  """With every 2.2 change switched off, 2.2 reproduces each 2.1 golden byte for byte (reason, slot, stock writes,
  both telemetry frames, refusals) on every tick."""
  doc = load(fn, REV21)
  with RC.compat():
    assert replay_doc(doc) == doc["expect"]


def attribution():
  """{change: {vector: (ticks with other reason/slot/stock writes, ticks with any other byte)}}, one change on."""
  docs = [(fn[6:-5], load(fn, REV21)) for fn in rev21_docs()]
  out = {}
  for ch in RC.CHANGES:
    res = {}
    with RC.compat((ch,)):
      for name, doc in docs:
        got = replay_doc(doc)
        c = sum(1 for a, b in zip(ctl(got), ctl(doc["expect"])) if a != b)
        t = sum(1 for a, b in zip(got, doc["expect"]) if a != b)
        if t:
          res[name] = (c, t)
    out[ch] = res
  return out


ALL21 = {fn[6:-5] for fn in os.listdir(REV21) if fn.startswith("ticks_")}
# control-path changes, per change (telemetry-only changes listed below)
CONTROL = {
  "rate_row": {"lock_and_clamp"},
  "bounds": {"law_and_inhibit", "lock_and_clamp", "rate_and_bad_frames", "gaps_release"},
  "freeze": {"clamp_decel"},
  "margin": set(), "speed_gate": set(), "jump_budget": set(), "restart2": set(), "wire": set(),
}
ANY = {
  "rate_row": {"lock_and_clamp", "ff_clip"},
  "bounds": ALL21 - {"angle_check", "ff_clip", "first_drive"},        # the named calibrations already had 250 / 819
  "freeze": {"clamp_decel"},
  "margin": ALL21,                    # CAL_ID on IDENT (rows changed) and TGT_CLAMP; no control change
  "speed_gate": set(), "jump_budget": set(),
  "restart2": ALL21, "wire": ALL21,
}


def test_every_golden_change_is_attributed():
  a = attribution()
  print("revision 2.1 vectors, per 2.2 change: (control ticks, any ticks)", a)
  for ch in RC.CHANGES:
    assert {k for k, (c, _) in a[ch].items() if c} == CONTROL[ch], ch
    assert set(a[ch]) == ANY[ch], ch


def test_rev21_control_path_under_full_22():
  """Under the full 2.2, which 2.1 vectors steer differently (reason/slot/stock writes)."""
  diff = {fn[6:-5] for fn in rev21_docs() if ctl(replay_doc(load(fn, REV21))) != ctl(load(fn, REV21)["expect"])}
  assert diff == set().union(*CONTROL.values())


# ---- item 1: reference rate by speed ----------------------------------------------------------------------------------
def test_rate_row_is_panda_jerk_rate_at_the_floor_speed():
  cv = C.cal_values()
  row = cv["rate_row"]
  for r in range(C.ROW_LEN):
    _, d = C.panda_angle_limits(C.eps_speed_to_panda_floor_ms(r))
    want = min(C.RATE_CAP_Q8, -(-d * 2097152 // 1000))       # d x 16 A x 128/s x 0.004 s x 256, rounded up
    assert row[r] == want
    assert row[r] <= C.RATE_CAP_Q8 and row[r] > 0
  assert all(b <= a for a, b in zip(row, row[1:]))            # never rises with speed
  assert row[216] * 1.5625 / 256 == pytest.approx(25.6, abs=0.01)   # 30 m/s: 25.6 deg/s (rounded up in Q8)


def test_rate_row_never_tighter_than_panda_boundary():
  """The reviewer's boundary method on the rate: for every EPS speed and every speed panda can then be using, panda's
  sustained target rate (per-frame delta at 128 frames/s) never exceeds min(rate_max, rate_row) of cal_first_drive."""
  cal = CS.load("cal_first_drive")
  for r in range(C.ROW_LEN):
    eps = min(cal["shaper_rate_max_q8"], cal["rate_row"][r])
    v0 = C.eps_speed_to_panda_floor_ms(r)
    for v in (v0, v0 + 0.01, v0 + 0.5, v0 + 2.0, v0 + 10.0):
      _, d = C.panda_angle_limits(v)
      assert eps * 1000 >= min(d * 2097152, C.RATE_CAP_Q8 * 1000), (r, v)


def test_override_release_closes_at_the_jerk_rate():
  """F6 vector: after the law releases at 30 m/s the reference moves at most 25.6 deg/s (2.1: 250 deg/s)."""
  doc = load("ticks_override_release.json")

  def max_rate(on):
    ctx = RC.compat(RC.CHANGES) if on else RC.compat()
    with ctx:
      ref = S.make_ref(cal_overrides=doc["cal_overrides"])
      rr, lat = [], []
      for inp in S.dec_inputs(doc["inputs"]):
        ref.tick(dict(inp))
        rr.append(ref.st("r_q8"))
        lat.append(ref.st("law_latched"))
    rel = next(t for t in range(300, 520) if not lat[t])
    return max(abs(b - a) for a, b in zip(rr[rel:520], rr[rel + 1:520])) * 1.5625 / 256
  assert max_rate(True) == pytest.approx(25.6, abs=0.01)
  assert max_rate(False) > 100


def test_engage_offset_is_slower_than_panda_already():
  """F7 vector: a 1 deg THETA offset at the first DRIVE closes at about 7.4 deg/s (the 20 rad/s shaper's peak for a
  1 deg step), the same in 2.1 and 2.2: below the rate row (25.6 deg/s) and below panda's 20 deg/s at 30 m/s."""
  doc = load("ticks_engage_offset.json")
  out = []
  for on in (True, False):
    with (RC.compat(RC.CHANGES) if on else RC.compat()):
      ref = S.make_ref(cal_overrides=doc["cal_overrides"])
      rr = []
      for inp in S.dec_inputs(doc["inputs"]):
        ref.tick(dict(inp))
        rr.append(ref.st("r_q8"))
      out.append(max(abs(b - a) for a, b in zip(rr[40:], rr[41:])) * 1.5625 / 256)
  assert out[0] == pytest.approx(out[1]) and 7.0 < out[0] < 7.6
  _, d = C.panda_angle_limits(30.0)
  assert out[0] < d * 10


# ---- item 4: outward-only freeze --------------------------------------------------------------------------------------
def test_unwinding_inside_the_taper_has_integral_action():
  doc = load("ticks_taper_unwind.json")
  i22, i21 = [], []
  for on, acc in ((True, i22), (False, i21)):
    with (RC.compat(RC.CHANGES) if on else RC.compat()):
      ref = S.make_ref(cal_overrides=doc["cal_overrides"])
      for inp in S.dec_inputs(doc["inputs"]):
        o = ref.tick(dict(inp))
        acc.append((o["i_q16"], o["d_pre"], ref.st("theta16")))
  assert all(i == 0 for i, _, _ in i21)                        # 2.1: frozen everywhere in the zone
  assert min(i for i, _, _ in i22[40:340]) < -50 * C.Q16      # 2.2: integrates while unwinding (inward)
  # outward phase: I winds out only while D points inward, and never grows while D points outward
  for (ia, _, _), (ib, db, th) in zip(i22[340:], i22[341:]):
    if db > 0:
      assert abs(ib) <= abs(ia)
    if ib > ia:
      assert db <= 0
  assert 0 <= i22[-1][0] <= TP_ISTEP(doc)                      # stopped within one step past D = 0


def TP_ISTEP(doc):
  return doc["cal_overrides"]["i_step_max_q16"]


def near_lock(seq, off16):
  """Shift a random sequence's wheel by off16 (1/16 deg, op sign) so it runs around the taper zone."""
  for inp in seq:
    inp["m_rel"] -= off16
    inp["m_abs"] -= off16
    inp["sas16"] += off16
  return seq


@pytest.mark.parametrize("cal", ["first_drive", "release", "pd"])
@pytest.mark.parametrize("off", [7000, -7000])
def test_properties_near_lock(cal, off):
  """All properties ((i)-(x) and the 2.2 rate and freeze checks) on random sequences around the taper zone."""
  for rng in seeds(4, base=0x10C):
    TP.run_seq(near_lock(random_sequence(rng, 800), off), ref=A.AngleRef(cal_blob=TP.CALS[cal]), check=TP._all_ok)


def near_lock_closed(seed, cal):
  """Closed loop through the toy plant at 5 km/h, the wheel starting at +437 deg: DRIVE targets that walk between
  400 and 480 deg at panda's delta, with random driver pushes both ways (the taper zone is 430-470 deg)."""
  import random
  rng = random.Random(seed)
  rp = S.Ramp(30)
  rp.cur = 4370
  goal = [4370]
  push = [0]

  def f(t, feed):
    if t % 60 == 0:
      goal[0] = rng.randint(4000, 4800)
      push[0] = rng.choice([0, 0, -300, 300, -900, 900])
    o = {"speed_raw": 10, "drv_raw": push[0]}
    o["frame"] = rp.to(C.MODE_STANDBY, 4370) if t < 40 else rp.to(C.MODE_DRIVE, goal[0])
    return o
  return S.run_closed([f] * 1500, ref=A.AngleRef(cal_blob=cal), th0=-4370 * 16 // 10)


@pytest.mark.parametrize("seed", range(4))
def test_freeze_property_near_lock_closed_loop(seed):
  """The freeze and rate properties on closed-loop runs in the taper zone, with both output signs there (so
  _freeze_ok is not vacuous)."""
  cal = C.serialise_cal(C.cal_values(S.TAPER_CAL))
  seq = near_lock_closed(seed, cal)
  TP.run_seq(seq, ref=A.AngleRef(cal_blob=cal), check=TP._all_ok)
  out = in_ = 0
  ref = A.AngleRef(cal_blob=cal)
  for inp in seq:
    o = ref.tick(dict(inp))
    if o.get("called") and o["reason"] == C.R_STEERING:
      th = ref.st("theta16") * C.A_PER_M16
      if ref.taper(th) < C.Q16 and th:
        out += o["d_pre"] * th > 0
        in_ += o["d_pre"] * th < 0
  assert out > 0 and in_ > 0, (out, in_)


# ---- item 5: speed ----------------------------------------------------------------------------------------------------
def test_speed_margin_derivation():
  assert C.CLAMP_SPEED_MARGIN_RAW == 7
  assert C.SPEED_SLEW_UP_KPH_S == pytest.approx(17.498, abs=1e-3)
  allowance = 2.0 + C.PANDA_VMIN_AGE_S * C.SPEED_SLEW_UP_KPH_S + C.SPEED_CONV_KPH   # 2.2's 2.0 km/h source offset
  assert allowance == pytest.approx(3.11, abs=0.01) and allowance > 2.27       # the reviewer's worst fuzz case


def test_rows_never_above_the_absolute_limits():
  cv = C.cal_values()
  assert max(cv["clamp_row"]) <= C.CAP_DEG * 10 and max(cv["rate_row"]) <= C.RATE_CAP_Q8


def test_speed_invalid_gates_without_latching():
  doc = load("ticks_speed_invalid.json")
  ins = S.dec_inputs(doc["inputs"])
  rows = doc["expect"]
  for i, r in zip(ins, rows):
    if i.get("speed_bad") and r["reason"] not in (C.R_NO_REQUEST,):
      assert r["reason"] == C.R_SPEED_INVALID
  assert rows[299]["reason"] == C.R_SPEED_INVALID and rows[340]["reason"] == C.R_STEERING
  fr = [A.decode_fast(bytes.fromhex(r["tx_6b2"])) for i, r in zip(ins, rows) if "tx_6b2" in r and i.get("speed_bad")]
  assert fr and all(f["armed"] == 1 and f["fault"] == 0 and f["reason"] == C.R_SPEED_INVALID for f in fr)
  pages = [(t, A.decode_slow(bytes.fromhex(r["tx_6b3"]))) for t, r in enumerate(rows) if "tx_6b3" in r]
  sp = {t: d for t, d in pages if d["page"] == C.PAGE_SPEED}
  phases = {(d["speed_bad"], d["speed_subst"]) for d in sp.values()}
  assert phases == {(0, 0), (1, 0), (1, 1)}
  assert any(d["speed_target"] == 200 and d["speed_used"] > 120 for d in sp.values())


def test_speed_flag_never_affects_stock_mode():
  """Property iii with the flag set on every tick: stock frames only, nothing written outside the block."""
  for rng in seeds(4, base=0x5BAD):
    seq = random_sequence(rng, 400, stock_only=True)
    for inp in seq:
      inp.update(speed_bad=1, speed_target=200)
    ref = A.AngleRef()
    for inp in seq:
      o = ref.tick(dict(inp))
      if o["called"]:
        assert not o["slot_written"] and not o["tx_pending"]


# ---- item 6: jump budget ----------------------------------------------------------------------------------------------
def worst_travel(budget, jr=80, stale=25, ticks=200):
  """Adversary at a constant speed: after k idle ticks, every tick sends the largest acceptable step. Returns the
  largest single step and the largest travel in any 25 consecutive ticks, over k = 0..40."""
  best_step = best_win = 0
  for k in range(41):
    credit, since, steps = 0, 0, []
    for t in range(ticks):
      since = min(since + 1, 255)
      credit = min(credit + jr, jr * stale)
      if t < k:
        steps.append(0)
        continue
      allow = max(credit, jr * min(since, stale)) if budget else jr * min(since, stale)
      steps.append(allow)
      credit, since = (allow - allow) if budget else 0, 0
    best_step = max(best_step, max(steps))
    best_win = max(best_win, max(sum(steps[i:i + 25]) for i in range(ticks - 24)))
  return best_step, best_win


def test_worst_accepted_travel_in_100ms_unchanged():
  assert worst_travel(False) == (25 * 80, 49 * 80)
  assert worst_travel(True) == (25 * 80, 49 * 80)


def test_budget_never_below_the_21_allowance():
  """On every DRIVE check of random runs (speed changing), the 2.2 allowance >= 2.1's jump_row x min(since, 25)."""
  n = [0]

  class Both(A.AngleRef):
    def jump_allow(self, v_raw):
      a = super().jump_allow(v_raw)
      old = A.mul(self.cal.u16("jump_row", v_raw), min(self.st("since_acc"), self.cal.s32("stale_ticks")))
      assert a >= old
      n[0] += a > old
      return a
  for rng in seeds(6, base=0x1B0D):
    S.replay(Both(), random_sequence(rng, 1500))
  assert n[0] > 0                                              # the budget did carry over somewhere


def test_burst_vector():
  doc = load("ticks_jump_burst.json")
  with RC.compat():
    old = replay_doc(doc)
  new = doc["expect"]
  assert [r["reason"] for r in new[198:201]] == [C.R_STEERING] * 3
  assert any(r.get("reason") == C.R_JUMP for r in old[198:230])          # 2.1 latched JUMP on the burst
  assert all(r.get("reason") != C.R_JUMP for r in new[:230])
  assert any(r.get("reason") == C.R_JUMP for r in new[230:300])          # oversize steps still latch


# ---- item 7: run restart ----------------------------------------------------------------------------------------------
def panda_fresh(ctrs):
  """panda's 0x6B2 rule (mazda.h 140-157): counter 0 -> streak 1; next(prev) -> streak + 1; else 0. Returns the
  streak after each frame."""
  out, prev, streak = [], ctrs[0], 2              # the old run was fresh (streak at its cap)
  for c in ctrs[1:]:
    if c == 0:
      streak = 1
    elif prev is not None and c == prev % 15 + 1:
      streak = min(streak + 1, 2)
    else:
      streak = 0
    prev = c
    out.append(streak)
  return out


def restart_seen(restart_frames, lost):
  """The old run ends on counter 15; the new run's frames 0..; `lost` = indices of new-run frames not received.
  True if the receiver can never take the first received new-run frame as continuous with the old run."""
  new = [0] * restart_frames + list(range(1, 15))
  rx = [15] + [c for i, c in enumerate(new) if i not in lost]
  st = panda_fresh(rx)
  # continuous across the restart = the first new-run frame received kept the old run's streak
  return not (rx[1] != 0 and st[0] == 2)


def test_one_lost_frame_cannot_hide_a_restart():
  for lost in range(4):
    assert restart_seen(C.CTR_RESTART_FRAMES, {lost})
  assert not restart_seen(1, {0})                              # the 2.1 case (F11)
  assert not restart_seen(2, {0, 1})                           # two losses still can


def test_restart_frames_on_the_wire():
  doc = load("ticks_gaps.json")
  rows = [r for r in doc["expect"] if "tx_6b2" in r]
  ctrs = [A.decode_fast(bytes.fromhex(r["tx_6b2"]))["ctr"] for r in rows]
  assert ctrs[:3] == [0, 0, 1]
  first_ident = [A.decode_slow(bytes.fromhex(r["tx_6b3"]))["page"] for r in rows[:3]]
  assert first_ident == [C.PAGE_IDENT, C.PAGE_IDENT, C.PAGE_SEQ[0]]


# ---- firmware report section 7 items ----------------------------------------------------------------------------------
def test_write_slot_saturation_is_unreachable():
  """Item 12: every value write_slot receives is already within +-32767 (release() and rate_limit() move from a
  previous value inside +-32768 toward a target inside +-32767 by at least 1 per tick, rl_slot >= 1 and rl_rel_slot >= 1
  or 0 = instant; CAL_INVALID writes 0). The ssat in write_slot stays as defence in depth."""
  worst = [0]

  class Probe(A.AngleRef):
    def write_slot(self, s, g=0):
      worst[0] = max(worst[0], abs(s))
      super().write_slot(s, g)
  for name in ("instant", "release", "first_drive"):
    for rng in seeds(6, base=0x51A7):
      seq = random_sequence(rng, 800)
      for k, inp in enumerate(seq):
        if k % 37 == 0:
          inp["slot_entry"] = -32768
      TP.run_seq(seq, ref=Probe(cal_blob=TP.CALS[name]))
  assert 0 < worst[0] <= C.S16_SYM


def test_tx_buffers_are_listed():
  assert sorted(C.ALLOWED_TX_WRITES) == [0xFFF8A966, 0xFFF8A968, 0xFFF8AB20, 0xFFF8AB28]
  assert C.TX_BUF_RANGE == (0xFFF8AB20, 0xFFF8AB2F)


def test_negative_controls_22_caught():
  for cls in (NC.RateTableIgnored, NC.TaperFreezeNever, NC.TaperFreezeEitherWay, NC.JumpBudgetNeverSpent,
              NC.JumpPerTickOnly, NC.SpeedFlagIgnored, NC.SingleZeroRestart):
    assert NC.detect_golden(cls), cls.__name__
