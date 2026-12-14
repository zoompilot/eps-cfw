"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.7 TRIAL (control/rev27_trial_2026-12-10): run with REV27=1 (tests/conftest.py). Identity, the 2.7 goldens
(tests/golden/rev27), H, the bounded hand-over latch, the stuck sensor, the hands-on level and its telemetry, the stock-rate slew,
the limits on every steering tick of every 2.7 scenario, the calibration cal_target_r9a, and the negative controls of
the new law (each mutant must break a golden AND a stated property).
"""
import json
import os
import struct

import pytest

import scenarios as S
from scenarios import A, C
import cal_sources as CS

GOLD = os.path.join(os.path.dirname(__file__), "golden", "rev27")
R27 = sorted(n for n in S.SCENARIOS if n.startswith("r27_"))
R27_STEER = [n for n in R27 if not n.startswith("r27_refuse")]
ALL = sorted(S.SCENARIOS)


def _doc(name):
  return json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))


_MASKED = {}


def _masked(cls):
  """Revision 2.8: the round-3/4 hand-over properties are properties of the LAW on rigs that hold the wheel still
  (open loop) or use the toy column; the tracking self-check (mandatory on 0x0E) rightly ends many of those runs after
  1 s. For them the law is replayed with the self-check masked (spec-only subclass; the C-against-spec goldens and the
  r28_* properties run it live)."""
  base = cls or A.AngleRef
  if base not in _MASKED:
    _MASKED[base] = type("NoTrack" + base.__name__, (base,), {"track_check": lambda self, *a: False})
  return _MASKED[base]


def _live(name):
  return name.startswith(("r28_", "r29_"))


def _trace(name, cls=None):
  """Replay a scenario's stored inputs; per tick: the outputs plus the state words the properties read (the
  self-check masked unless the scenario is a 2.8 one, _masked)."""
  doc = _doc(name)
  ref = S.make_ref(cls=cls if _live(name) else _masked(cls), cal_overrides=doc["cal_overrides"])
  rows = []
  for inp in S.dec_inputs(doc["inputs"]):
    prev_slot = ref.st("slot_consumed")
    o = ref.tick(dict(inp))
    st = ref.st
    rows.append(dict(o=o, inp=inp, prev=prev_slot, hands=st("hands"), latched=st("law_latched"),
                     gl=st("gl"), g_auth=st("g_auth"), r=st("r_q8"), rl=st("rl_slot"), lim=getattr(ref, "_lim", None),
                     dlim=getattr(ref, "_dlim", None), hi=st("hi_ctr"), reason=st("reason"), fast=bytes(o["tx_fast"]),
                     slow=bytes(o["tx_slow"]), pend=o["tx_pending"], steering=st("steering"),
                     blend=st("blend"), v=st("v_q8"), sc=st("slot_consumed"), gh=st("gh"), d=st("d_pre"), i=st("i_q16"), hc=st("h_ctr"), tgt=st("tgt_acc"), stk=ref.mem.rd(C.STOCK_OVR_CNT, "u16"), L=getattr(ref, "stock_l", 0), off=st("off_ctr"),
                     tc=st("tc_ctr"), tcf=st("tcf")))
  return ref, rows


def test_ids():
  assert (C.BUILD_ID, C.CAL_VERSION, C.LAYOUT_VERSION) == ((0x12, 12, 5) if C.REV30 else (0x11, 12, 4))   # revision 3.0: BUILD 0x12, layout 5, calibration v12 unchanged
  assert C.CAL_ADDR == 0x4F00C and C.CAL_LENGTH == 4084 and C.CAL_ADDR % 4 == 0
  assert C.CAL_ADDR + C.CAL_LENGTH + C.CAL_RESERVE == C.CAVE_END + 1 == 0x50000 and C.CAL_RESERVE == 0
  assert C.STATE_USED == (0x0BC if C.REV30 else 0x0B8) and C.STATE_FIELDS["tc_ctr"] == (0x0B0, "u16") and C.STATE_FIELDS["tcf"] == (0x0B2, "u8") and "yld" not in C.STATE_FIELDS and not any(k.startswith("yld") for k in C.CAL_OFFSETS)
  for dead in C.DEAD_27_SCALARS + C.DEAD_27_DERIVED + C.DEAD_27_TABLES + ("rl_d",):
    assert dead not in C.CAL_OFFSETS
  assert C.RL_Q10_MAX == C.MON_LIM == 169490 >> 5 == 5296
  assert C.REASON_NAMES[15] == "TRACK_FAULT" and C.R_TRACK_FAULT in C.LATCHED_FAULTS and C.REASON_NAMES[7] == "AUTHORITY_ZERO"


@pytest.mark.parametrize("name", ALL)
def test_golden_reproduced_at_build_0e(name):
  doc = _doc(name)
  ref = S.make_ref(cal_overrides=doc["cal_overrides"], fill=bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None)
  assert S.replay(ref, S.dec_inputs(doc["inputs"])) == doc["expect"]


# cal_target_r9a against cal_target_r8q, word for word: exactly these words differ or are new, with exactly these values
R9A_DIFF = {'auth_step_q16': 1311, 'law_up_q16': 524, 'law_hi': 768, 'law_latch_n': 188, 'law_release_n': 25,
            'w_ref_max': 6425, 'seed_n': 50, 'rl_q10': 5296, 'hands_t_on': 256, 'hands_t_off': 205, 'hands_n_on': 50,
            'h_lo': 614, 'h_k_q16': 214, 'h_n': 12}


def test_r9a_is_r8q_plus_exactly_the_listed_words():
  a, b = CS.load("cal_target_r8q"), CS.load("cal_target_r9a")
  diff = {k: b[k] for k in b if not k.startswith("_") and (k not in a or a[k] != b[k])}
  assert diff == R9A_DIFF
  assert set(a) - set(b) == set() and a["law_stock_n"] == b["law_stock_n"] == 134      # the default, in both
  blob = C.serialise_cal(b)
  assert len(blob) == 4084 and C.cal_id_of(blob) == 0x6073
  assert A.Cal(blob).ok()
  assert b["tc_n"] == 250 and b["ast_t"] == 0 and b["ast_a"] == [0] * 6   # 2.8: the self-check is on by default, ASSIST off


# revision 2.8: cal_target_r9b against cal_target_r9a, word for word
R9B_DIFF = {'law_stock_n': 120, 'ast_t': 256, 'ast_a': [14400, 8118, 2646, 1294, 574, 346]}


def test_r9b_is_r9a_plus_exactly_the_listed_words():
  a, b = CS.load("cal_target_r9a"), CS.load("cal_target_r9b")
  diff = {k: b[k] for k in b if not k.startswith("_") and (k not in a or a[k] != b[k])}
  assert diff == R9B_DIFF and set(a) - set(b) == set()
  blob = C.serialise_cal(b)
  assert len(blob) == 4084 and A.Cal(blob).ok() and C.cal_id_of(blob) == 0x13B7
  # round 5: owner-approved 2026-12-10 (confirmed_cals.DECISION_28), accepted for a car with the same bytes; r9a is not
  assert C.car_refusals(b) == [] and C.serialise_cal(b, for_car=True) == blob
  assert "owner confirmation pending" in [r[0] for r in C.car_refusals(a)]
  with pytest.raises(ValueError):
    C.serialise_cal(a, for_car=True)            # r9a: a proposal, owner confirmation pending


@pytest.mark.parametrize("tc_n", [0, C.TC_N_MAX + 1, 1000, 0xFFFF])
def test_r28_self_check_is_mandatory(tc_n):
  """Lead 2026-12-10: on BUILD 0x0E a block without the self-check (r9a-style tc_n 0) or with a count past the 1.0 s the
  acceptance table holds for is refused by the builder (validate_cal, both paths), by the for-car rule, and by the
  cave's own validation (ranges_ok / ok on a sealed block). The band and stall tables are code constants."""
  for name in ("cal_target_r9a", "cal_target_r9b"):
    c = dict(CS.load(name), tc_n=tc_n)
    with pytest.raises(ValueError):
      C.serialise_cal(c)
    with pytest.raises(ValueError):
      C.serialise_cal(c, for_car=True)
    assert ("no tracking self-check", ["tc_n"]) in C.car_refusals(c)
    blob = S.sealed_blob(name, {"tc_n": [[0, tc_n]]})          # the cave's own check: a sealed block (sum and id good)
    assert not A.Cal(blob).ranges_ok() and not A.Cal(blob).ok()
  assert C.CAL_BOUNDS["tc_n"][:2] == (1, C.TC_N_MAX) == (1, 250) and "tc_band_a" not in C.CAL_OFFSETS and "tc_stall_a" not in C.CAL_OFFSETS
  ok = dict(CS.load("cal_target_r9b"), ast_t=0, ast_a=[0] * 6)        # ASSIST stays optional
  assert A.Cal(C.serialise_cal(ok)).ok()


@pytest.mark.parametrize("field,val", [("rl_q10", 5297), ("rl_q10", 1023), ("h_n", 26),
                                       ("h_k_q16", 65537), ("h_lo", 127), ("h_dmin", 65), ("law_stock_n", 0),
                                       ("law_stock_n", 351)])
def test_bounds_refused(field, val):
  blob = S.sealed_blob("cal_target_r9a", {field: [[0, val]]})
  assert not A.Cal(blob).ranges_ok() and not A.Cal(blob).ok()
  with pytest.raises(ValueError):
    C.validate_cal(C.cal_values(dict(CS.overrides("cal_target_r9a")[0], **{field: val})))


def test_new_cross_rules():
  """hands_order; hand_over (round 4): law_stock_n + the release ramp from the FULL output (r9a: 1728 units at 8 per
  tick = 216 ticks) must be at or below 350. No credit for H, and the cave's own counter does not enter: law_latch_n
  is a feel word with its range row 1..188 only. r9a is 134 + 216 = 350 exactly; law_stock_n 135 is refused by the
  cave with every word in range (review 2 finding 2: the round-3 rule leaned on H, which h_dmin 2047 switched off;
  h_dmin is also bounded to 64 now)."""
  assert "hands_order" not in C.CROSS_RULES and "hands_t_off" not in C.CAL_OFFSETS     # 2.8 round 3: the press level left
  r9a = CS.load("cal_target_r9a")
  assert C.hand_over_ticks(r9a.__getitem__) == 350 == C.HAND_OVER_TICKS < C.STOCK_OVR_TICKS == 375
  cal = A.Cal(S.sealed_blob("cal_target_r9a", {"law_stock_n": [[0, 135]]}))
  assert cal.ranges_ok() and C.cross_field_fail(cal.get) == "hand_over" and not cal.ok() and C.hand_over_ticks(cal.get) == 351
  with pytest.raises(ValueError):
    C.validate_cal(C.cal_values(dict(CS.overrides("cal_target_r9a")[0], law_stock_n=135)))
  # neither H's words nor the own counter change the rule
  assert "law_latch_n" not in C.CAL_OFFSETS and "law_hi" not in C.CAL_OFFSETS     # owner 2026-12-10: own counter gone
  for patch in ({"h_k_q16": [[0, 0]]},
                {"h_lo": [[0, 767]], "h_dmin": [[0, 64]], "h_n": [[0, 25]], "h_up_q16": [[0, 65536]]}):
    cal = A.Cal(S.sealed_blob("cal_target_r9a", patch))
    assert cal.ok() and C.hand_over_ticks(cal.get) == 350
  # a slower release ramp needs a lower count: rl_release_d 7 is 247 ticks
  cal = A.Cal(S.sealed_blob("cal_target_r9a", {"rl_release_d": [[0, 7]]}))
  assert cal.ranges_ok() and C.cross_field_fail(cal.get) == "hand_over" and C.hand_over_ticks(cal.get) == 381
  assert A.Cal(S.sealed_blob("cal_target_r9a", {"rl_release_d": [[0, 7]], "law_stock_n": [[0, 103]]})).ok()


@pytest.mark.parametrize("name", sorted(S.r27_refuse_patches()))
def test_block_without_a_bounded_hand_over_never_steers(name):
  """The cave itself refuses it: CAL_INVALID from the magic init on, the slot never written away from 0."""
  doc = _doc(name)
  assert {r["reason"] for r in doc["expect"] if "reason" in r} == {C.R_CAL_INVALID}
  assert all(r.get("slot") in (None, 0) for r in doc["expect"])


def test_rate_is_stock_or_below_at_every_g():
  """Slot step x G <= 5296 (= floor(stock's step x 1024)) at every G the monitor accepts, and 15 at the car's 344
  (2.6.4: 14); rl_q10 = 5 << 10 gives 2.6.4's step exactly."""
  for g in list(range(C.MON_G_MIN, 2049)) + [4096, C.MON_G_MAX]:
    ginv = (1 << 24) // g
    step = max(1, (5296 * ginv) >> 24)
    assert step * g <= 5296 or step == 1
    assert (5120 * ginv) >> 24 == (5 * ginv) >> 14
  assert (5296 * ((1 << 24) // 344)) >> 24 == 15 and (5 * ((1 << 24) // 344)) >> 14 == 14


@pytest.mark.parametrize("name", R27_STEER)
def test_limits_on_every_tick(name):
  """Every steering tick of every 2.7 scenario: the reference inside the clamp, the slot step inside the stock-rate
  monitor's rule, the output inside min(d_max, stock limit, A(v)), the level 0, 1 or 3 (never 2), reason 7 exactly
  while latched."""
  _, rows = _trace(name)
  n_steer = 0
  for k, r in enumerate(rows):
    assert r["hands"] in (0, 1, 3)
    s, p, g = r["o"]["slot"], r["prev"], r["inp"]["G"]
    if r["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO) and r["o"]["slot_written"]:
      n_steer += 1
      if r["reason"] == C.R_STEERING:          # (latched: the reference is pinned to the wheel, as in 2.6.4)
        assert abs(r["r"]) <= r["lim"] * C.Q8, (k, "reference outside the clamp")
      toward0 = s == 0 or (0 < s <= p) or (p <= s < 0)
      assert toward0 or min(abs(s - p), abs(s)) * g <= C.MON_LIM, (k, s, p)
      assert abs(s) * g <= (r["dlim"] + 1) * 1024 + g, (k, "output above the limit")
      assert (r["reason"] == C.R_AUTHORITY_ZERO) == bool(r["latched"]) == (r["hands"] == 3), k
      assert r["gl"] == 0 if r["latched"] else r["gl"] > 0
  assert n_steer > 500


def test_fast_frame_reason_is_the_state_reason():
  """Interface contract 5.1: 0x6B2 carries no hands state; RUNNING is set on a zero made by H (reason STEERING)."""
  zero_running = 0
  for name in ("r27_push", "r27_latch", "r27_pinned_60"):
    _, rows = _trace(name)
    for r in rows:
      if r["pend"] & 1:
        f = A.decode_fast(r["fast"])
        assert f["reason"] == r["reason"] != 15 and f["running"] == (r["reason"] == C.R_STEERING)
        zero_running += f["running"] and r["gh"] == 0 and r["sc"] == 0
  assert zero_running > 100


def test_motor_and_law_pages():
  """Contract 5.1 / 5.2 on every sent page of five scenarios. Page MOTOR byte 6: bits 2:1 HANDS = 3 latched, 1 the
  debounced press, 0 none, never 2; bit 3 DRV_OPPOSE = H's input (round 4): steering, not latched, and the torque word above 614 units (24
  counts) against the pre-saturation demand (|demand| > 28) for more than 12 consecutive ticks (set also while the
  output is 0; never by a count of noise); bit 4 DRV_SIGN = T < 0; bits 7:5 = 0. Page LAW:
  byte 4 AUTH = min(authority, post-latch ramp, H gain) >> 8, byte 5 = LAW_LATCHED << 7 with bits 6:0 = 0."""
  lv, opp, held0 = set(), set(), 0
  for name in ("r27_push", "r27_latch", "r27_handover_60", "r27_handover_20", "r27_pinned_60"):
    _, rows = _trace(name)
    for r in rows:
      if not r["pend"] & 2:
        continue
      d = A.decode_slow(r["slow"])
      assert d["layout"] == C.LAYOUT_VERSION
      t = r["inp"]["drv_raw"]
      if d["page"] == C.PAGE_MOTOR:
        assert r["slow"][6] >> 5 == 0 and d["hands"] != 2
        # 2.8 round 3: HANDS is latched-only (3 or 0); bit 4 (DRV_SIGN) is 0
        assert d["hands"] == (3 if r["latched"] else 0) == r["hands"] and (r["slow"][6] >> 4) & 1 == 0
        assert d["drv_oppose"] == (1 if r["steering"] and not r["latched"] and r["hc"] > 12 else 0)
        if d["drv_oppose"]:        # H's input, spelled out: above 24 counts, against the demand, the demand above h_dmin
          assert abs(t) > 614 and t * r["d"] > 0 and abs(r["d"]) > 28
        lv.add(d["hands"]); opp.add(d["drv_oppose"])
        held0 += d["drv_oppose"] and r["sc"] == 0 and r["gh"] == 0
      if d["page"] == C.PAGE_LAW:
        # 2.8 round 3: bits 6:0 = SEEDS (no seed in these runs: 0)
        assert r["slow"][5] & 0x7F == d["seeds"] == 0 and d["law_latched"] == r["latched"]
        assert d["auth"] == min(255, min(r["g_auth"], r["gl"], r["gh"]) >> 8)
  assert lv == {0, 3} and opp == {0, 1} and held0 > 50


def test_hands_is_latched_only():
  """2.8 round 3 (CAVESPACE_AUDIT_2 a16): the HANDS press level (1, the debounced press) left with its words; the
  state and the wire carry 3 while latched and 0 otherwise, on every tick of r27_push and r27_latch."""
  for name in ("r27_push", "r27_latch"):
    _, rows = _trace(name)
    assert all(r["hands"] == (3 if r["latched"] else 0) for r in rows), name
    assert any(r["latched"] for r in rows) or name == "r27_push"


def test_latch_comes_only_from_stocks_counter():
  """2.8 round 3 (owner 2026-12-10): the cave's own raw counter is gone. In r27_latch (pushes of 28-48 counts, both
  ways, some dithered) every latch sets on the tick the cave reads stock's exit counter at law_stock_n (134), never
  earlier; the raw counter's state word is never written."""
  ref, rows = _trace("r27_latch")
  n = ref.cal.s32("law_stock_n")
  on = [k + 1 for k, (a, b) in enumerate(zip(rows, rows[1:])) if not a["latched"] and b["latched"]]
  for k in on:
    assert rows[k]["stk"] == n and rows[k - 1]["stk"] == n - 1
  assert all(r["hi"] == 0 for r in rows)


def test_helping_hand_keeps_full_output():
  """A hand pushing WITH the output at up to 47 counts, the output at the limit: never latched on those ticks with the
  latch on or off, the law gain full, the output still at the limit (2.6.4 cut it to zero above 25 counts)."""
  for name in ("r27_helping", "r27_helping_latch"):
    _, rows = _trace(name)
    helped = [r for r in rows if abs(r["inp"]["drv_raw"]) >= 768 and r["inp"]["drv_raw"] * r["prev"] > 0]
    assert len(helped) > 1000, name
    for r in helped:
      assert not r["latched"] and r["gl"] == C.Q16 and r["reason"] == C.R_STEERING and r["hi"] == 0, name
      assert abs(r["o"]["slot"]) * r["inp"]["G"] >= (r["dlim"] - 1) * 1024 - r["inp"]["G"], name   # at the limit
    # the opposing 31-count push after it (0.4 s): stock's counter never reaches law_stock_n, so no latch (2.8 round 3:
    # R9A_LATCH's quick own-counter latch is gone with the counter)
    assert not any(r["latched"] for r in rows)


# ---- negative controls of the new law: each mutant must change a golden and break a stated property ------------------




def _differs(cls, name):
  doc = _doc(name)
  if _live(name):
    return S.replay(S.make_ref(cls=cls, cal_overrides=doc["cal_overrides"]), S.dec_inputs(doc["inputs"])) != doc["expect"]
  inp = S.dec_inputs(doc["inputs"])
  return (S.replay(S.make_ref(cls=_masked(cls), cal_overrides=doc["cal_overrides"]), inp)
          != S.replay(S.make_ref(cls=_masked(None), cal_overrides=doc["cal_overrides"]), inp))


# --- engage blend: removed in 2.8 round 3 (eng_q8 was 0 at every knot of every 2.7 calibration) ---

def test_removed_options_have_no_effect_and_are_refused_for_the_car():
  """2.8 round 3: the engage blend table, the global scale, kff, mm_kt and the flags left the block. A calibration dict
  that still sets one of them runs exactly as one at the identity (r27_engage with eng_q8 set = r27_engage_noblend's
  law), and the for-car path refuses it; so does an authority table below the other limits (A(v) no longer tightens D)."""
  doc = _doc("r27_engage")
  inp = S.dec_inputs(doc["inputs"])
  assert (S.replay(S.make_ref(cls=_masked(None), cal_overrides=S.R9A_BLEND), inp)
          == S.replay(S.make_ref(cls=_masked(None), cal_overrides=S.R9A_NOBLEND), inp))
  base = CS.load("cal_target_r9b")
  assert C.car_refusals(base) == [r for r in C.car_refusals(base) if r[0] == "owner confirmation pending"]
  for k, v in (("eng_q8", [100] * 6), ("global_scale_q16", 32768), ("kff_q16", [2 * C.Q16] * 6), ("mm_kt_q16", 1),
               ("flags", 1), ("auth_d", [1500] * 6)):
    refs = C.car_refusals(dict(base, **{k: v}))
    assert ("option removed in 2.8 round 3 (identity required)", [k]) in refs, k
    with pytest.raises(ValueError):
      C.serialise_cal(dict(base, **{k: v}), for_car=True)
  for k in C.DEAD_28_SCALARS + C.DEAD_28_TABLES + C.DEAD_28_YLD:
    assert k not in C.CAL_OFFSETS


# --- H: torque mode's opposing-hand rule in the EPS ---

def test_h_gain_pinned_values():
  """r27_h (wheel held, demand at the limit): pushes against the demand of 10, 24, 30, 33, 37, 44 counts from ticks
  300, 600, ... for 150 ticks. Expected from the calibration by hand (h_lo 614, h_k 214 / 65536 per unit, h_n 12,
  h_up 1311): gain full for the first 12 ticks of every push, then 65536, 65536, 65536 - 154 x 214 = 32580,
  65536 - 231 x 214 = 16102, 0, 0 at once; after the push +1311 per tick, full again 50 ticks later. The 40-count
  push WITH the demand leaves it full. Reason STEERING throughout, never latched (pushes of 0.6 s)."""
  _, rows = _trace("r27_h")
  for half, base in ((0, 300), (1, 3100)):
    for k, want in enumerate((65536, 65536, 32580, 16102, 0, 0)):
      a = base + k * 300
      assert all(r["gh"] == 65536 for r in rows[a:a + 12]), (half, k)
      assert all(r["gh"] == want for r in rows[a + 12:a + 150]), (half, k)
      assert [rows[a + 150 + j]["gh"] for j in (0, 1)] == [min(65536, want + 1311), min(65536, want + 2622)]
      assert rows[a + 150 + 49]["gh"] == 65536
    assert all(r["gh"] == 65536 for r in rows[base + 1800:base + 2100])           # the helping hand
  assert all(r["reason"] == C.R_STEERING and not r["latched"] for r in rows if r["steering"])
  # gain 0: revision 2.9 (tester drive incident 50 s) the slot falls at the release rate while H holds the gain below
  # full (24 slot units per tick at G 344; 2.8: the normal slew, 15)
  a = 300 + 4 * 300 + 12
  assert rows[a - 1]["sc"] == -2565 and [rows[a + j]["sc"] for j in (0, 1, 2, 100)] == [-2541, -2517, -2493, -141]
  _, off = _trace("r27_h_off")
  assert all(r["gh"] == C.Q16 for r in off if r["steering"])


def test_h_is_in_the_auth_byte():
  _, rows = _trace("r27_h")
  seen = set()
  for r in rows:
    if r["pend"] & 2:
      d = A.decode_slow(r["slow"])
      if d["page"] == C.PAGE_LAW:
        assert d["auth"] == min(255, min(r["g_auth"], r["gl"], r["gh"]) >> 8)
        seen.add(d["auth"])
  assert {0, 62, 127, 255} <= seen          # 0, 16102 >> 8, 32580 >> 8, full


def test_inertia_spikes_cost_no_output():
  """r27_spikes: 30-count spikes of 1, 2, 3 and 6 ticks (4 to 24 ms) each way during a 300 deg/s wheel sweep with
  the demand op-positive: H's gain stays full on every tick, nothing latches, the counter never passes 6."""
  _, rows = _trace("r27_spikes")
  st = [r for r in rows[400:] if r["steering"]]
  assert len(st) == 1380 and all(r["gh"] == 65536 and not r["latched"] for r in st)
  assert max(r["hc"] for r in st) == 6 and sum(1 for r in st if r["hc"] > 0) == 27


def test_release_after_h_is_bumpless():
  """r27_release: 40 counts against the demand for 500 ticks, then off. While H holds the gain below full the
  integrator does not move (pinned words); the gain comes back by 1311 per tick; no slot step is above the 15-unit
  slew; the reason stays STEERING and nothing latches."""
  _, rows = _trace("r27_release")
  for a, i_want in ((400, -6602880), (1600, -7011228)):      # 2.9: the second hold starts from a different state
    seg = rows[a:a + 1200]
    assert all(r["i"] == i_want for r in seg[14:550])
    assert [seg[j]["gh"] for j in (499, 500, 501, 549)] == [0, 1311, 2622, 65536]
    assert seg[499]["sc"] == 0 and max(abs(y["sc"] - x["sc"]) for x, y in zip(seg[499:], seg[500:])) == 15
    assert all(r["reason"] == C.R_STEERING and not r["latched"] for r in seg)


# --- bounded hand-over (round 3) ---

# Stock's own exit in these tests is the harness model of lkas_override 0x4AD8A as decompiled (AngleRef.
# stock_override_model: |T| low-passed with k 412, counting while the filtered value is above 768 and T is strictly
# opposite to the slot the previous tick left, restarting otherwise, firing at 375), run every tick before the cave,
# which reads its counter. r["stk"] is that counter as the cave read it.

# per level (28, 31, 34, 40, 60 counts held 5 s against a demand at the limit, wheel held): the tick of the push the
# latch sets on (None: never), the tick from which the delivered slot is 0 for good, stock's count at its highest
HANDOVER = {
  "r27_handover_20": [(217, 317, 33), (214, 262, 80), (210, 257, 135), (201, 246, 179)],
  "r27_handover_60": [(217, 260, 0), (214, 231, 49), (None, 201, 79), (None, 195, 128)],
  "r27_handover_110": [(217, 260, 0), (214, 231, 49), (None, 201, 79), (None, 195, 128)],
  "r27_handover_noh": [(217, 323, 39), (214, 320, 138), (210, 316, 194), (201, 307, 240)],
}
# the same with the cave's OWN counter mutated never to fire: only the stock-counter trigger is left
# revision 2.9: at 40 and 60 counts the slot falls at the release rate while H cuts, so it is at 0 sooner (60 km/h:
# 137 / 131 ticks, 2.8 201 / 195) and stock's count peaks lower (15 / 64, 2.8 79 / 128); at 20 km/h the 40-count hold
# no longer latches (2.8: at 256, stock 152)
HANDOVER_STOCK_ONLY = {
  "r27_handover_20": [(418, 506, 222), (316, 350, 168), (None, 191, 69), (None, 196, 129)],
  "r27_handover_60": [(418, 461, 177), (316, 333, 151), (None, 137, 15), (None, 131, 64)],
  "r27_handover_110": [(418, 461, 177), (316, 333, 151), (None, 137, 15), (None, 131, 64)],
  "r27_handover_noh": [(418, 524, 240), (316, 422, 240), (256, 362, 240), (201, 307, 240)],
}




@pytest.mark.parametrize("name", sorted(HANDOVER))
def test_held_opposing_hand_ends_bounded(name):
  """Every steady hold above stock's 30 counts (31, 34, 40, 60 counts) ends with the slot at 0 for good: latched, or
  held at zero by H (40 and 60 counts at speed, where the slot is down before either counter is). Stock's count
  (filtered model) is pinned per level; the worst is 240 (no H). The same holds with the cave's own counter mutated
  never to fire: the stock-counter trigger alone bounds it (worst 240). 28 counts is scaled by H and held."""
  for cls, table in ((None, HANDOVER_STOCK_ONLY),):
    _, rows = _trace(name, cls)
    seg = rows[300:1550]
    assert not any(r["latched"] for r in seg) and max(r["stk"] for r in seg) == 0 and seg[-1]["sc"] != 0     # 28 counts
    for k, (latch, zero, stock) in enumerate(table[name], 1):
      seg = rows[300 + k * 1500:300 + k * 1500 + 1250]
      tl = next((j for j, r in enumerate(seg) if r["latched"]), None)
      tz = next((j for j, r in enumerate(seg) if r["sc"] == 0 and all(q["sc"] == 0 for q in seg[j:])), None)
      assert (tl, tz, max(r["stk"] for r in seg)) == (latch, zero, stock), (cls, k)
      assert seg[-1]["sc"] == 0 and (seg[-1]["latched"] or seg[-1]["gh"] == 0)
      if tl is not None:
        assert seg[tl]["stk"] == 134 and seg[tl - 1]["stk"] == 133
    assert max(r["stk"] for r in rows) <= 240 < C.HAND_OVER_TICKS
  # six 0.4 s pushes of 34 counts 0.6 s apart: stock's count restarts in every gap, never a latch
  _, rows = _trace(name)
  assert not any(r["latched"] for r in rows[7800:])


# per pattern of S.WOBBLES: the tick of the hold the cave latches on, stock's count at its highest, the cave's own
# raw counter at its highest
WOBBLE = {
  "r27_wobble_20": [(417, 196, 20), (418, 184, 20), (404, 199, 3), (434, 218, 108), (304, 171, 88), (354, 347, 10),
                    (234, 347, 12), (229, 347, 12), (None, 12, 12), (219, 316, 188), (187, 180, 188), (476, 178, 156),
                    (239, 104, 188)],
  "r27_wobble_60": [(417, 163, 20), (418, 154, 20), (404, 166, 3), (434, 175, 108), (304, 140, 88), (354, 240, 10),
                    (234, 240, 12), (229, 240, 12), (None, 12, 12), (219, 209, 188), (733, 165, 183), (476, 154, 156),
                    (239, 104, 188)],
}
WOBBLE["r27_wobble_110"] = WOBBLE["r27_wobble_60"]
# with the cave's own counter mutated never to fire (patterns 9, 10 and 12 are the ones it used to end)
WOBBLE_STOCK_ONLY = {n: t[:9] + [(250, 347 if n.endswith("_20") else 240, 213), (241, 192, 242) if n.endswith("_20") else (733, 165, 183),
                                 (476, 178 if n.endswith("_20") else 154, 156), (None, 104, 255)] for n, t in WOBBLE.items()}
# revision 2.9 (the fast fall while H cuts): per pattern (latch tick, stock's highest count); the 34 +- 10 sine and the
# alternating sides no longer latch at 60 / 110 km/h (stock's count peaks at 103 and 119); the worst stays 347 at 20 km/h
WOBBLE_STOCK_ONLY = {
  "r27_wobble_20": [(417, 187), (418, 168), (404, 195), (434, 201), (304, 142), (354, 347), (234, 347), (229, 347), (None, 12),
                    (250, 347), (733, 207), (476, 168), (None, 104)],
  "r27_wobble_60": [(417, 160), (418, 151), (404, 164), (434, 168), (None, 103), (354, 240), (234, 240), (229, 240), (None, 12),
                    (250, 240), (None, 119), (476, 151), (None, 104)],
}
WOBBLE_STOCK_ONLY["r27_wobble_110"] = WOBBLE_STOCK_ONLY["r27_wobble_60"]
WOBBLE_BY_STOCK = {"r27_wobble_20": 11, "r27_wobble_60": 9, "r27_wobble_110": 9}


@pytest.mark.parametrize("name", sorted(WOBBLE))
def test_wobbling_and_pulsed_hands_never_reach_stocks_exit(name):
  """Review 2 finding 1. Hands that keep stock's filtered |T| above 30 counts while the cave's raw leaky counter stays
  low (squares around 30, sines, 40 to 48 ms pulses that also defeat H's persistence, a dip every 52 ms, alternating
  sides, noise, a hold with release gaps): the cave latches on the tick it reads stock's counter at 134 (or earlier on
  its own counter) and stock's count never passes 134 + the 216-tick release ramp = 350 (worst seen 347, the pulses
  at 20 km/h where the output is at the parking-speed ceiling). 127/0 pulses never latch and need not: stock's own
  count restarts on every zero sample (12 at most). The same bound with the cave's own counter mutated never to fire:
  the guarantee is the stock-counter trigger's alone (the 33/14 hold then never latches: stock's count restarts in
  every 104 ms gap and peaks at 104)."""
  for cls, table, n_stock in ((None, WOBBLE_STOCK_ONLY, WOBBLE_BY_STOCK[name]),):
    _, rows = _trace(name, cls)
    by_stock = 0
    for k, want in enumerate(table[name]):
      seg = rows[300 + k * S.WOB_PERIOD:300 + (k + 1) * S.WOB_PERIOD]
      tl = next((j for j, r in enumerate(seg) if r["latched"]), None)
      assert (tl, max(r["stk"] for r in seg)) == want[:2], (cls, k, S.WOBBLES[k][0])
      if tl is not None and seg[tl]["stk"] >= 134:
        assert seg[tl]["stk"] == 134 and seg[tl - 1]["stk"] == 133      # latched by stock's counter, on the tick it reads 134
        by_stock += 1
    assert by_stock == n_stock, by_stock
    assert max(r["stk"] for r in rows) <= 347 < C.HAND_OVER_TICKS < C.STOCK_OVR_TICKS


def test_stock_counter_trigger_and_release_boundary():
  """r27_stockn: stock's counter forced. 133 for 100 ticks does not latch, 134 does on that tick (index 400). The
  release counts ticks with |T| strictly below law_toff 384: 24 ticks at 383, then 384 restarts the count (0), then
  383 releases on its 25th tick (index 508). A helping hand of 40 counts with stock's counter at 133 never latches."""
  _, rows = _trace("r27_stockn")
  edges = [k + 1 for k, (a, b) in enumerate(zip(rows, rows[1:])) if a["latched"] != b["latched"]]
  assert edges == [400, 508] and rows[399]["stk"] == 133 and rows[400]["stk"] == 134 and rows[400]["hi"] == 0
  assert [rows[k]["off"] for k in (453, 454, 483, 484, 507)] == [24, 0, 0, 1, 24]
  assert not any(r["latched"] for r in rows[900:1200]) and all(r["stk"] == 133 for r in rows[900:1200])


def test_r28_stock_latch_and_release_boundary_live():
  """The same boundary as r27_stockn with the self-check live (wheel and target at 0): latch on tick 400 (stock's
  counter 134), release on tick 508, no TRACK_FAULT. This is the golden that catches neg_r27_toff_boundary in C."""
  _, rows = _trace("r28_stockn_live")
  edges = [k + 1 for k, (a, b) in enumerate(zip(rows, rows[1:])) if a["latched"] != b["latched"]]
  assert edges == [400, 508] and rows[400]["stk"] == 134 and rows[399]["stk"] == 133
  assert _first(rows, C.R_TRACK_FAULT) is None


def test_negative_toff_boundary_caught_live():
  assert _differs(ToffBoundary, "r28_stockn_live") and _differs(StockLatchOffByOne, "r28_stockn_live")


def test_disengage_resets_h_state():
  """reset_loop: the persistence counter, H's gain, the hands level and the latch counter do not survive a
  disengage (review 2 finding 6: the first of these had no test). r27_disengage: 8 ticks of a 40-count hand against
  the demand, standby, the hand back at tick 480 and there at the re-engage (500): H again waits more than 12 ticks."""
  doc = _doc("r27_disengage")
  ref, seen = S.make_ref(cls=_masked(None), cal_overrides=doc["cal_overrides"]), []
  for inp in S.dec_inputs(doc["inputs"]):
    ref.tick(dict(inp))
    seen.append((ref.st("steering"), ref.st("h_ctr"), ref.st("gh"), ref.st("hands"), ref.st("hi_ctr")))
  assert seen[409][:2] == (1, 10) and not seen[410][0]
  off = next(k for k in range(408, 500) if not seen[k][0])
  assert all(x[1:] == (0, C.Q16, 0, 0) for x in seen[off:500])
  on = next(k for k in range(500, 700) if seen[k][0])
  assert on == 500 and [seen[k][1] for k in (500, 511, 512)] == [1, 12, 13] and seen[511][2] == C.Q16 and seen[512][2] == 0


class HCtrNotReset(A.AngleRef):
  def reset_loop(self, theta_a):
    c = self.st("h_ctr")
    super().reset_loop(theta_a)
    self.set("h_ctr", c)


def test_negative_h_ctr_not_reset_is_caught():
  assert _differs(HCtrNotReset, "r27_disengage")


def test_backstop_pushes_latch_only_on_stocks_counter():
  """r27_backstop (target 20 deg, 31 / 35 / 45-count pushes against it for 1 s, closed loop, self-check masked): with
  the own counter gone a latch, if any, sets on the tick stock's counter reads 134, and stock's count stays below
  HAND_OVER_TICKS. The builder's hand-over rule rests on law_stock_n alone."""
  _, rows = _trace("r27_backstop")
  on = [k + 1 for k, (a, b) in enumerate(zip(rows, rows[1:])) if not a["latched"] and b["latched"]]
  for k in on:
    assert rows[k]["stk"] == 134 and rows[k - 1]["stk"] == 133
  assert max(r["stk"] for r in rows) < C.HAND_OVER_TICKS
  cal = dict(CS.load("cal_target_r9a"))
  assert ("no bounded hand-over", ["law_stock_n"]) not in C.car_refusals(cal)
  assert ("no bounded hand-over", ["law_stock_n"]) in C.car_refusals(dict(cal, law_stock_n=135))


# --- stuck torque sensor, nobody holding (round 3) ---
# per level (20, -20, 31, -31, 40, -40, full scale, -full scale): latched at the end, the slot at the end, the lowest
# H gain, the largest |reference - target| in A (160 per deg) on unlatched ticks
PINNED = {
  "r27_pinned_20": [(0, 199, 65536, 480), (0, 196, 65536, 480), (0, -20, 27016, 480), (1, 0, 27016, 480),
                    (0, 0, 0, 480), (0, 0, 0, 480), (0, 0, 0, 480), (0, 0, 0, 480)],
  "r27_pinned_60": [(0, -38, 65536, 480), (0, -23, 65536, 480), (0, -38, 27016, 480), (1, 0, 27016, 480),
                    (0, -29, 0, 480), (0, 0, 0, 480), (0, -38, 0, 480), (0, 0, 0, 480)],
  "r27_pinned_110": [(0, -8, 65536, 777), (0, 11, 65536, 777), (0, -7, 27016, 777), (1, 0, 27016, 693),
                     (0, 5, 0, 777), (0, 0, 0, 777), (0, 2, 0, 777), (0, 0, 0, 777)],      # 2.9: two end slots (fast fall)
}


@pytest.mark.parametrize("name", sorted(PINNED))
def test_pinned_torque_word_cannot_steer(name):
  """A torque word pinned at 20, 31, 40 counts or full scale with nobody holding: the reference is never moved by it
  (|reference - target| stays at the shaper's own lag behind the 10 deg target steps: 3.0 deg, 4.9 deg at 110 km/h,
  never more at any level); the only effect is on the gain, which is cut, never raised: full below 24 counts, cut
  while the demand is against the phantom hand, one sign latched at 31 counts. HANDS is 1 (3 when
  latched), never 2. Stock's count stays below 150."""
  _, rows = _trace(name)
  for k, want in enumerate(PINNED[name]):
    seg = rows[100 + k * 700 + 150:100 + (k + 1) * 700]
    got = (seg[-1]["latched"], seg[-1]["sc"], min(r["gh"] for r in seg), max(abs(r["r"] // 256 - r["tgt"]) for r in seg if not r["latched"]))
    assert got == want, (k, got)
    assert all(r["hands"] == (3 if r["latched"] else 0) for r in seg) and max(r["stk"] for r in seg) < 150


# ---- negative controls of the round-3 law: each mutant must change the named golden ---------------------------------
class HDirectionBlind(A.AngleRef):
  def stage_h(self):
    d = self.st("d_pre")
    tm = self.rd(C.DRIVER_T, "s16")
    self.set("d_pre", abs(d) if tm > 0 else -abs(d))
    g = super().stage_h()
    self.set("d_pre", d)
    return g


class HDirectionInverted(A.AngleRef):
  def stage_h(self):
    d = self.st("d_pre")
    self.set("d_pre", -d)
    g = super().stage_h()
    self.set("d_pre", d)
    return g


class HRemoved(A.AngleRef):
  def stage_h(self):
    return C.Q16


def _with_word(self, name, val, fn):
  old = self.cal.s32
  self.cal.s32 = lambda n, i=0: val if n == name else old(n, i)
  try:
    return fn()
  finally:
    del self.cal.s32


class HUpAtOnce(A.AngleRef):
  def stage_h(self):
    return _with_word(self, "h_up_q16", C.Q16, super().stage_h)


class HNoDmin(A.AngleRef):
  def stage_h(self):
    return _with_word(self, "h_dmin", 0, super().stage_h)


class HNoPersistence(A.AngleRef):
  def stage_h(self):
    return _with_word(self, "h_n", 0, super().stage_h)


class HIntegratorNotFrozen(A.AngleRef):
  def stage_loop(self, theta_a, v_raw):
    gh = self.st("gh")
    self.set("gh", C.Q16)
    try:
      return super().stage_loop(theta_a, v_raw)
    finally:
      self.set("gh", gh)


class HZeroFastRelease(A.AngleRef):
  """Gain 0 by H takes the latch's release ramp (the round-2 behaviour) instead of the normal slew."""
  def stage_output(self, d, gain, taper_k, theta_a):
    if gain == 0:
      self.set("sat_last", 0)
      return self.release()
    return super().stage_output(d, gain, taper_k, theta_a)


def _with_words(self, vals, fn):
  old = self.cal.s32
  self.cal.s32 = lambda n, i=0: vals[n] if n in vals else old(n, i)
  try:
    return fn()
  finally:
    del self.cal.s32




class StockLatchRemoved(A.AngleRef):
  """Round 3's law: only the cave's own raw leaky counter."""
  def stage_law27(self, theta_a):
    return _with_word(self, "law_stock_n", 1 << 20, lambda: A.AngleRef.stage_law27(self, theta_a))


class StockLatchOffByOne(A.AngleRef):
  def stage_law27(self, theta_a):
    return _with_word(self, "law_stock_n", 135, lambda: A.AngleRef.stage_law27(self, theta_a))


class ToffBoundary(A.AngleRef):
  def stage_law27(self, theta_a):
    return _with_word(self, "law_toff", 385, lambda: A.AngleRef.stage_law27(self, theta_a))


class GainResetWhileLatched(A.AngleRef):
  def stage_law27(self, theta_a):
    g = super().stage_law27(theta_a)
    if self.st("law_latched"):
      self.set("gh", C.Q16)
    return g


class OpposeNoThreshold(A.AngleRef):
  """DRV_OPPOSE as built in round 3: any torque with the demand's sign, no level, no persistence."""
  def wire_hands(self):
    t, d = self.rd(C.DRIVER_T, "s16"), self.st("d_pre")
    opp = 1 if self.st("steering") and t * d > 0 and abs(d) > 28 else 0
    return self.st("hands") | (opp << 2) | ((1 if t < 0 else 0) << 3)




class OpposeOnSlot(A.AngleRef):
  """DRV_OPPOSE from the delivered slot (the round-2 meaning): reads 0 while the hand holds the output at zero."""
  def wire_hands(self):
    t, sc = self.rd(C.DRIVER_T, "s16"), self.st("slot_consumed")
    return self.st("hands") | ((1 if t * sc < 0 else 0) << 2) | ((1 if t < 0 else 0) << 3)


@pytest.mark.parametrize("cls,name", [
  (HDirectionBlind, "r27_h"), (HDirectionInverted, "r27_h"), (HRemoved, "r27_h"), (HUpAtOnce, "r27_h"),
  (HNoDmin, "r27_release"), (HNoPersistence, "r27_spikes"), (HIntegratorNotFrozen, "r27_backstop"),
  (HIntegratorNotFrozen, "r27_pinned_60"),
  (HZeroFastRelease, "r27_h"), (StockLatchRemoved, "r27_handover_60"), (StockLatchRemoved, "r27_handover_20"),
  (StockLatchRemoved, "r27_latch"), (StockLatchRemoved, "r27_wobble_20"), (StockLatchRemoved, "r27_pinned_60"),
  (OpposeOnSlot, "r27_handover_60"), (OpposeNoThreshold, "r27_push"), (StockLatchRemoved, "r27_wobble_60"),
  (StockLatchRemoved, "r27_stockn"), (StockLatchOffByOne, "r27_stockn"), (StockLatchOffByOne, "r27_wobble_20"),
  (ToffBoundary, "r27_stockn")])
def test_negative_mutants_are_caught(cls, name):
  assert _differs(cls, name)


def test_gain_word_is_not_reset_while_latched():
  """Review 2 finding 6, the near-equivalent mutant: no output differs (the post-latch ramp is slower than H's), so it
  is pinned on the state word: while latched gh keeps the value it had, the mutant shows full."""
  def latched_gh(cls):
    _, rows = _trace("r27_handover_60", cls)
    return {r["gh"] for r in rows if r["latched"]}
  assert latched_gh(None) == {27016, 10752} and latched_gh(GainResetWhileLatched) == {65536}
  assert not _differs(GainResetWhileLatched, "r27_handover_60")


def test_without_the_stock_counter_latch_stocks_exit_fires():
  """Why the trigger is there, and since 2.8 round 3 the only latch: without it the wobbling and pulsed hands run
  stock's count to 375 (stock's own exit fires), and so does a steady 31-count hold."""
  _, rows = _trace("r27_wobble_60", StockLatchRemoved)
  fired = [k for k in range(len(S.WOBBLES)) if max(r["stk"] for r in rows[300 + k * S.WOB_PERIOD:300 + (k + 1) * S.WOB_PERIOD]) >= C.STOCK_OVR_TICKS]
  assert fired == [0, 1, 2, 3, 5, 6, 7, 9, 11]      # 2.9: the 34 +- 10 sine (4) no longer reaches it (the fast fall)
  _, rows = _trace("r27_handover_60", StockLatchRemoved)
  assert max(r["stk"] for r in rows[300 + 1500:300 + 1500 + 1250]) == C.STOCK_OVR_TICKS
  assert not any(r["latched"] for r in rows)


# ---- revision 2.8: the tracking self-check, the assisting hand, the engage reference gate ----
def _first(rows, reason):
  return next((t for t, r in enumerate(rows) if r["o"]["reason"] == reason), None)


def test_r28_dead_output_trips_and_latches():
  """Dead output at 60 km/h: TRACK_FAULT once the counter reaches tc_n; latched (reason 15 to the end of the DRIVE
  stream, no steering again) and the slot ramped to 0 at the release slew; the counter never above TC_CTR_BOUND."""
  ref, rows = _trace("r28_track_dead_60")
  t = _first(rows, C.R_TRACK_FAULT)
  assert t is not None and rows[t - 1]["tc"] == ref.cal.s32("tc_n") - 1
  assert all(r["o"]["reason"] == C.R_TRACK_FAULT and not r["steering"] for r in rows[t:])
  assert rows[-1]["sc"] == 0 and max(r["tc"] for r in rows) <= C.TC_CTR_BOUND
  for a, b in zip(rows[t - 1:], rows[t:]):
    assert abs(b["sc"]) <= abs(a["sc"])


@pytest.mark.parametrize("name", ["r28_track_dead_5", "r28_track_stall_60", "r28_hand_closed_16", "r28_hand_closed_25",
                                  "r28_hand_closed_35", "r28_counter_push_22"])
def test_r28_excused_cases_never_trip(name):
  """Standstill-speed dead output (stall excuse below TC_V0), the wheel at the ceiling and already turned toward the
  reference by more than tc_stall_a (stall excuse), and (2.8 round 4) a real held wheel: the toy column answering the
  output, a steady 16 / 25 / 35-count hand against it (the hand excuse, scaled with the hand): no TRACK_FAULT."""
  ref, rows = _trace(name)
  assert _first(rows, C.R_TRACK_FAULT) is None and rows[-1]["steering"]


_NEEDS_HH = pytest.mark.skipif(not S.HAVE_HELPING_HAND, reason="drive-log replay data (tests/data) not present")


@pytest.mark.parametrize("name", [pytest.param("r28_helping_hand", marks=_NEEDS_HH), "r28_backstop_ff0"])
def test_r28_assisting_and_backstop_hands_never_trip(name):
  """2.8 round 3 (owner rule: an assisting hand never faults). The drive-3 replay "helping hand 80-83" (a 35-39-count
  hand leading the wheel up to 9 deg past the reference while the reference feed-forward holds the turn) and the
  backstop pushes (31, 35, 45 counts) on a feed-forward that fits the toy column: no TRACK_FAULT, counter below tc_n."""
  ref, rows = _trace(name)
  assert _first(rows, C.R_TRACK_FAULT) is None, name
  assert max(r["tc"] for r in rows) < ref.cal.s32("tc_n"), name


@_NEEDS_HH
def test_r28_helping_hand_needs_the_feed_forward_bound():
  """The control for the test above: with the feed-forward excuse taken away (track_check sees FF = 0, so a hand-led
  error with the output pushing away is never explained) the helping-hand replay trips. The bound is what keeps it."""
  class NoFF(A.AngleRef):
    def stage_ff(self, v_raw):
      x = super().stage_ff(v_raw)
      self._ffo = 0
      return x

    def stage_assist(self, theta_a, v_raw):
      # revision 2.9: ASSIST judged on the target too also explains this replay; the control isolates the bound
      was, C.REV29 = C.REV29, False
      try:
        return super().stage_assist(theta_a, v_raw)
      finally:
        C.REV29 = was
  ref, rows = _trace("r28_helping_hand", cls=NoFF)
  assert _first(rows, C.R_TRACK_FAULT) is not None


def test_r28_wrong_way_trips():
  # 2.8 round 4: r28_track_held_60 / held_far_60 (the wheel rigid under full output and a 15.6-count hand reading)
  # are the pinned-sensor signals. Review finding 3's scaling made them trip; the owner's driver hold (finding 4: 15
  # counts or more against the output holds the counter; sensor faults are stock's to diagnose) excuses them again.
  # test_r28_driver_hold_excuses_15_counts covers them
  for name in ("r28_track_wrongway", "r28_track_closed", "r28_track_held11_60"):
    ref, rows = _trace(name)
    assert _first(rows, C.R_TRACK_FAULT) is not None, name


def test_r28_assist_holds_gain_and_never_counts():
  """While ASSIST is set: H's gain is full, the own latch counter does not rise, the demand before gain is never
  against the direction of travel, and the wheel is past the reference by at most ast_a(v)."""
  for name in ("r28_assist_30", "r28_assist_60"):
    ref, rows = _trace(name)
    n = 0
    for a, b in zip(rows, rows[1:]):
      if b["tcf"] & 1 and b["steering"] and not b["latched"]:
        n += 1
        assert b["hi"] <= a["hi"] and b["d"] * (1 if b["r"] > 0 else -1) >= 0, name
    assert n > 300, name


def test_r28_counter_torque_still_latches():
  """The same scenarios: the 40-count hand against the output still ends in the hand-over latch (AUTHORITY_ZERO)."""
  ref, rows = _trace("r28_assist_30")
  assert _first(rows, C.R_AUTHORITY_ZERO) is not None and any(r["latched"] for r in rows)


def test_r28_ref_gate_refuses_a_start_with_the_sas_off():
  """SAS 3 deg off THETA (above latch_tol16): DRIVE asked, ANGLE_INVALID, no steering, until the SAS is back within
  1 deg; steering then goes on with the SAS 3 deg off (start-only gate); after STANDBY it is refused again."""
  ref, rows = _trace("r28_ref_gate")
  assert all(not r["steering"] and r["o"]["reason"] == C.R_ANGLE_INVALID for r in rows[352:600])
  assert rows[620]["steering"] and all(r["steering"] for r in rows[900:1100])
  assert all(not r["steering"] for r in rows[1205:])


def test_r28r5_gate_edge_is_its_own_tolerance():
  """Round 5 (review finding 1): the gate tolerance is GATE_TOL16 (2.25 deg), not latch_tol16 (1.5 deg at r9b). 37
  sixteenths off: refused for the whole stretch; 36 off: the run starts; the rest as r28_ref_gate."""
  lt = S.make_ref(cal_overrides=S.R9B).cal.s32("latch_tol16")
  assert C.GATE_TOL16 == 36 and lt == 24 and lt < C.GATE_TOL16 < lt + C.DR_ADD16
  ref, rows = _trace("r28_r5_gate_edge")
  assert all(not r["steering"] and r["o"]["reason"] == C.R_ANGLE_INVALID for r in rows[352:600])
  assert rows[620]["steering"] and all(r["steering"] for r in rows[900:1100])
  assert all(not r["steering"] for r in rows[1205:])
  assert ref.st("dr_ctr") == 0


def test_r28r5_trip_count_survives_a_state_fault():
  """Round 5 (review finding 2): after two trips, tc_trips cleared in place (t 3000), a STATE_FAULT re-init (t 4000)
  and the kept pair broken (t 5500): the EPS never arms or steers again. The STATE_FAULT does happen and re-inits the
  block (tc_trips 0 after it), and the kept pair is what holds the fault; broken, it counts as TC_TRIPS_MAX."""
  ref, rows = _trace("r28_r5_trips_kept")
  on = [k for k in range(1, len(rows)) if rows[k]["o"]["reason"] == C.R_TRACK_FAULT and rows[k - 1]["o"]["reason"] != C.R_TRACK_FAULT]
  assert any(r["o"]["reason"] == C.R_STATE_FAULT for r in rows[4000:4010])
  assert not any(r["steering"] for r in rows[on[1]:]) and len(on) >= 2
  assert rows[-1]["o"]["reason"] == C.R_TRACK_FAULT and ref.st("armed") == 0
  assert ref.st("tk") == 0 and ref.st("tk_cmp") == 0xFD and ref.tk_count() == C.TC_TRIPS_MAX
  # a fresh block (the boot RAM march: all zero) reads as no trips and steers
  fresh = S.make_ref(cal_overrides=S.R9B)
  assert fresh.st("tk") == 0 and fresh.tk_count() == C.TC_TRIPS_MAX     # before the first call: the zero pattern
  fresh.tick(A.default_inputs())
  assert (fresh.st("tk"), fresh.st("tk_cmp")) == (0, 0xFF) and fresh.tk_count() == 0


def test_r9b_confirmed_pin():
  """Round 5 (owner approval 2026-12-10, confirmed_cals.DECISION_28): cal_target_r9b is accepted for a car, its block
  equals the pinned set field by field, the 16 approved words carry the confirmed tag, and the CAL_ID is 0x13B7 (the
  re-tagging changed no byte). A single word off its pinned value is refused again."""
  import confirmed_cals as K
  cal = CS.load("cal_target_r9b")
  assert C.car_refusals(cal) == []
  blob = C.serialise_cal(cal, for_car=True)
  assert C.cal_id_of(blob) == 0x13B7
  assert all(cal[k] == v for k, v in K.CONFIRMED["cal_target_r9b"].items()) and len(K.CONFIRMED["cal_target_r9b"]) == len(C.CAL_DEFAULT)
  _, t = CS.overrides("cal_target_r9b")
  assert all(t[k].startswith(K.CONFIRMED_TAG + " cal_target_r9b:") for k in CS.R9B_APPROVED) and len(CS.R9B_APPROVED) == 16
  o, t = CS.overrides("cal_target_r9b")
  o = dict(o, tc_n=200)
  bad = C.cal_values(o, tags=t)
  assert ("owner confirmation pending", ["tc_n"]) in C.car_refusals(bad)


def test_r28_engage_after_full_scale_torque():
  """Angle mode straight after a full-scale stock torque request: the slot word holds stock's full-scale value (both
  signs) up to the tick DRIVE is accepted; the cave's first slots are its own (the rate limit from the slot it finds),
  no fault, and with a hand opposing at 40 counts the hand-over still latches before stock's 375."""
  for sgn in (1, -1):
    ref = S.make_ref(cal_overrides=S.R9B)
    feed, rp = S.Feed(), S.Ramp(3)
    first = None
    for t in range(900):
      inp = A.default_inputs()
      inp.update({"speed_raw": 120, "motor_w": S._noise(t), "drv_raw": sgn * 1024 if t >= 300 else 0})
      if t < 250:
        inp["slot_entry"] = sgn * C.STOCK_OUT_CLAMP
      fr = rp.to(C.MODE_STANDBY, 0) if t < 240 else rp.to(C.MODE_DRIVE, sgn * 200)
      inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
      prev = ref.st("slot_consumed")
      o = ref.tick(inp)
      if ref.st("steering") and first is None:
        first = t
        assert abs(ref.st("slot_consumed") - prev) <= ref.st("rl_slot") or ref.st("slot_consumed") == 0
      assert o["reason"] not in C.LATCHED_FAULTS
    assert first is not None


def test_r28_trip_cycle_holds_after_the_second_trip():
  """2.8 round 4 (review finding 1): a fault that does not clear, with openpilot answering each TRACK_FAULT by STANDBY
  then DRIVE: two trips in the power cycle, not one every ~1.1 s. The first behaves as before (STANDBY clears it and
  re-arms); from the second the fault stays at reason 15, never ARMED or steering again, for the rest of the 30 s.
  A power-up (a fresh state block) starts from 0."""
  ref, rows = _trace("r28_trip_cycle")
  on = [k for k in range(1, len(rows)) if rows[k]["o"]["reason"] == C.R_TRACK_FAULT and rows[k - 1]["o"]["reason"] != C.R_TRACK_FAULT]
  assert len(on) == 2, on
  assert any(r["steering"] for r in rows[on[0]:on[1]])          # the first trip re-armed and steered again
  assert all(r["o"]["reason"] == C.R_TRACK_FAULT and not r["steering"] for r in rows[on[1]:])
  assert ref.st("tc_trips") == C.TC_TRIPS_MAX and ref.st("armed") == 0 and ref.st("fault") == C.R_TRACK_FAULT
  assert S.make_ref(cal_overrides=_doc("r28_trip_cycle")["cal_overrides"]).st("tc_trips") == 0


def test_r28_drift_drops_the_reference():
  """2.8 round 4 (review finding 6): a 4-deg SAS walk-off at 1 deg / s, under the mismatch monitor's 6 deg: ANGLE_MISMATCH
  from the quiet drift count after |theta - SAS| > 3 deg for 250 quiet ticks, the reference dropped, and DRIVE refused
  (ANGLE_INVALID) while the SAS still disagrees; the SAS agreeing again: re-latched, the count at 0, steering to the end."""
  ref, rows = _trace("r28_drift")
  k = next(i for i, r in enumerate(rows) if r["o"]["reason"] == C.R_ANGLE_MISMATCH)
  over = [i for i, r in enumerate(rows[:k]) if abs(r["inp"]["sas16"]) > 48]
  assert over and k - over[0] >= C.DR_N - 1 and k - over[0] < C.DR_N + 10, (k, over[:1])
  back = next(i for i in range(k, len(rows)) if rows[i]["steering"])
  assert all(not r["steering"] for r in rows[k:2200]) and back > 2200
  assert rows[2199]["o"]["reason"] == C.R_ANGLE_INVALID
  assert all(r["steering"] for r in rows[back:]) and ref.st("ref_latched") == 1 and ref.st("dr_ctr") == 0


@pytest.mark.parametrize("name", ["r28_track_held_60", "r28_track_held_far_60", "r28_counter_push_22"])
def test_r28_driver_hold_excuses_15_counts(name):
  """2.8 round 4 (owner decision on review finding 4): a hand reading of 15 counts or more (TC_HOLD_T 384) pushing the
  wheel away from the reference against an output toward it holds the counter: no TRACK_FAULT, and on every tick
  where the hold applies the counter neither rises nor falls."""
  ref, rows = _trace(name)
  assert _first(rows, C.R_TRACK_FAULT) is None and rows[-1]["steering"], name
  assert max(r["tc"] for r in rows) < ref.cal.s32("tc_n")


# ---- revision 2.9 (tester drives 2026-12-11) --------------------------------------------------------------------------
def test_r29_ids_and_stall_table():
  assert C.BUILD_ID == (0x12 if C.REV30 else 0x11) and C.REV29
  assert C.TC_STALL_A == (0, 6400, 960, 544, 544, 480) and C.CODE_TABLES["tc_stall_a"] == C.TC_STALL_A


def test_r29_assist_judged_on_the_target():
  """r29_assist_target: ticks with ASSIST while the shaped reference is still on the other side of ast_db (the target
  alone makes it); on every ASSIST tick the demand is not against the hand, and while the slot is against the hand it
  falls by at least min(|slot|, rl_rel_slot) a tick (the release rate), never past 0 further than the normal step."""
  ref, rows = _trace("r29_assist_target")
  only_c = [r for r in rows if r["tcf"] & 1 and r["r"] // 256 > C.AST_DB]
  assert len(only_c) > 0
  rr = ref.st("rl_rel_slot")
  n_fast = 0
  for a, b in zip(rows, rows[1:]):
    if not b["steering"] or not (b["tcf"] & 1):
      continue
    tm = b["inp"].get("drv_raw", 0)
    assert not ((tm > 0 and b["d"] > 0) or (tm < 0 and b["d"] < 0))          # no demand against the hand
    if (tm > 0 and a["sc"] < 0) or (tm < 0 and a["sc"] > 0):
      assert abs(b["sc"]) <= max(0, abs(a["sc"]) - rr) or abs(b["sc"]) <= b["rl"]
      n_fast += 1
  assert n_fast > 0


def test_r29_release_on_an_assisting_hand():
  """r29_latch_assist (30 and 8 km/h, H off): latched on the forced stock count at tick 400 with the slot at the limit
  against the hand; while latched the reference follows the target (not pinned to the held wheel); ASSIST ticks while
  the slot is still against the hand do not count (off_ctr 0); from the first ASSIST tick with the slot at 0 the latch
  releases after law_release_n ticks, the hand still on, stock's count 0, and the output then goes the hand's way."""
  for name in ("r29_latch_assist_30", "r29_latch_assist_8"):
    ref, rows = _trace(name)
    assert rows[399]["latched"] == 0 and rows[400]["latched"] == 1 and rows[400]["sc"] < 0
    t_rel = next(t for t in range(401, len(rows)) if not rows[t]["latched"])
    against = [t for t in range(401, t_rel) if rows[t]["tcf"] & 1 and rows[t - 1]["sc"] < 0]
    assert len(against) > 20 and all(rows[t]["off"] == 0 for t in against)
    first = next(t for t in range(401, t_rel) if rows[t]["tcf"] & 1 and rows[t - 1]["sc"] >= 0)
    assert t_rel - first == ref.cal.s32("law_release_n") - 1 and rows[t_rel]["inp"]["drv_raw"] == 1024 and rows[t_rel]["stk"] == 0
    assert len({r["r"] for r in rows[400:t_rel]}) > 10 and min(r["r"] for r in rows[400:t_rel]) // 256 < -C.AST_DB
    assert rows[-1]["sc"] > 0 and not any(r["latched"] for r in rows[t_rel:]) and _first(rows, C.R_TRACK_FAULT) is None


def test_r29_stall_table_from_the_cars():
  """r29_stall_55: the wheel held 6 deg out at the limit at 55 km/h is a stall (no count; the 2.8 table counted it and
  tripped); at 3 deg it is not, and trips."""
  ref, rows = _trace("r29_stall_55")
  assert max(r["tc"] for r in rows[:1500]) == 0
  t = _first(rows, C.R_TRACK_FAULT)
  assert t is not None and 1500 + ref.cal.s32("tc_n") - 5 <= t <= 1500 + ref.cal.s32("tc_n") + 60


class R29Stall28(A.AngleRef):
  def track_check(self, *a):
    was = C.CODE_TABLES["tc_stall_a"]
    C.CODE_TABLES["tc_stall_a"] = (0, 6400, 2400, 960, 640, 480)
    try:
      return A.AngleRef.track_check(self, *a)
    finally:
      C.CODE_TABLES["tc_stall_a"] = was


class R29AssistTargetIgnored(A.AngleRef):
  def stage_assist(self, theta_a, v_raw):
    c, self._c = self._c, 0
    try:
      return A.AngleRef.stage_assist(self, theta_a, v_raw)
    finally:
      self._c = c


class R29NoAssistRelease(A.AngleRef):
  def stage_law27(self, theta_a):
    f = self.st("tcf")
    if self.st("law_latched"):
      self.set("tcf", 0)
    try:
      return A.AngleRef.stage_law27(self, theta_a)
    finally:
      self.set("tcf", f)


class R29NoFastFall(A.AngleRef):
  def fast_fall(self, p):
    return False


class R29RefPinned(A.AngleRef):
  def stage_law27(self, theta_a):
    g = A.AngleRef.stage_law27(self, theta_a)
    if self.st("law_latched"):
      self.set("r_q8", A.mul(theta_a, C.Q8))
      self.set("v_q8", 0)
    return g


@pytest.mark.parametrize("cls,name", [
  (R29Stall28, "r29_stall_55"), (R29AssistTargetIgnored, "r29_assist_target"), (R29NoAssistRelease, "r29_latch_assist_30"),
  (R29NoFastFall, "r29_assist_target"), (R29NoFastFall, "r27_h"), (R29RefPinned, "r29_latch_assist_30"),
  (R29RefPinned, "r27_stockn")])
def test_r29_negative_mutants_are_caught(cls, name):
  assert _differs(cls, name)
