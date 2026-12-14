"""Revision 2 behaviour: feed-forward, i_max table, stock-limit saturation, shaper deceleration, release bound,
telemetry layout 2, G-derived cache, calibration rules, named calibrations, and the revision 1 equivalence proof."""
import json
import os
import struct
import sys

import pytest

import rev21compat as RC

import cal_sources as CS
import test_properties as TP
from helpers import Rig, random_sequence, seeds
from scenarios import A, C
import scenarios as S

GOLD = os.path.join(os.path.dirname(__file__), "golden")
FF_OV = CS.overrides("cal_target_ff")[0]


# ---- named calibrations and calibration rules -------------------------------------------------------------------------
@pytest.mark.parametrize("name", sorted(CS.SOURCES))
def test_named_cal_validates_and_is_refused_for_car(name):
  cal = CS.load(name)
  C.serialise_cal(cal)
  # revision 2.5: the lock is settled (owner); seed_n is owner-pending except in the two owner-confirmed r5 sets, which
  # were accepted (test_rev25.test_rev5_cals_confirmed_and_accepted). Revision 2.6.1, owner 2026-12-08 (confirmed_cals
  # DECISION_261): r5 carries kv 0 (confirmed), and cal_target_r8k is confirmed exactly as built (CAL_ID 0xA07B), so the
  # three serialise for a car (the car path still needs the proof stamp and the owner decision file, builder 5.x).
  # Revision 2.6.3, owner 2026-12-08 (confirmed_cals DECISION_263): cal_target_r8n is confirmed too.
  # Revision 2.6.4, owner pre-signature 2026-12-09: cal_target_r8p (pinned, not chosen) and cal_target_r8q (final)
  if name in ("cal_fd_r5", "cal_target_r5", "cal_target_r8k", "cal_target_r8n", "cal_target_r8p", "cal_target_r8q"):
    assert C.car_refusals(cal) == []
    C.serialise_cal(cal, for_car=True)
    return
  want = {"cal_first_drive": "^owner confirmation pending: seed_n$",
          "cal_low_authority": "^owner confirmation pending: seed_n; test calibration: d_max, rl_release_d$",
          "cal_fd_v3": "^owner confirmation pending: .*auth_d, ffcap_d, seed_n$",
          "cal_target_v3": "^owner confirmation pending: .*auth_d, ffcap_d, seed_n$",
          # 2.6.0: the proposals derived from cal_target_r5 (only the changed fields are pending)
          "cal_target_fb0": "^owner confirmation pending: ", "cal_target_fb0_1205": "^owner confirmation pending: ",
          "cal_target_r8": "^owner confirmation pending: ", "cal_target_r8f": "^owner confirmation pending: ",
          # 2.6.1: the kv merge's proposals
          "cal_target_r8g": "^owner confirmation pending: ", 
          "cal_target_r8kx": "^owner confirmation pending: ",
          # 2.6.3: the 400 deg/s comparison (TEST ONLY, not confirmed)
          "cal_target_r8m": "^owner confirmation pending: w_ref_max, kv_q16, kv_sat; test calibration: "}.get(
    name, "^placeholders not replaced: latch_tol16, mm_tol16, mm_ticks$")
  with pytest.raises(ValueError, match=want):
    C.serialise_cal(cal, for_car=True)


def test_first_drive_values():
  cal = CS.load("cal_first_drive")
  # revision 2.1: owner 2026-12-05, at least stock authority (test_rev21.test_first_drive_owner_values)
  assert cal["rl_d"] == 5 and cal["rl_release_d"] == 8 and cal["d_max"] == C.STOCK_OUT_CLAMP
  assert cal["global_scale_q16"] == C.Q16
  assert cal["ks_q16"] == [0] * C.N_SPD and cal["kf_d"] == [0] * C.N_SPD
  assert cal["i_max_q16"] == [50 * C.Q16] * C.N_SPD
  assert cal["law_t1"] == cal["law_t2"]                       # WP5 no-shelf
  assert C.pending_owner(cal) == ["seed_n"]                    # revision 2.5: the engage wait
  assert "owner 2026-12-05" in cal["_tags"]["rl_d"]
  assert (cal["mm_tol16"], cal["mm_kw_q16"], cal["mm_ticks"], cal["mm_kt_q16"]) == (96, 2611, 10, 0)
  assert (cal["latch_tol16"], cal["latch_w_max"]) == (24, 40)
  assert C.placeholders(cal) == []


def test_cal_sources_match_cal_wp4():
  """The copied WP4 numbers still equal control/cal_wp4.py (needs numpy; the spec itself does not)."""
  pytest.importorskip("numpy")
  ctl = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "control")
  sys.path.insert(0, ctl)
  try:
    import cal_wp4 as K
  except Exception as e:                                       # noqa: BLE001  (WP4 tooling may lag the spec)
    pytest.skip(f"cal_wp4 not importable: {e}")
  # A = cal_low_authority: WP4 A as WP4 wrote it (d_max 552, rl_release 4); cal_first_drive now differs from it
  # only by the owner's authority values (d_max, rl_release_d)
  for name, cs in (("A", "cal_low_authority"), ("B", "cal_next"), ("C", "cal_target")):
    w = K.overrides_named(name)
    mine = CS.overrides(cs)[0]
    for k, v in w.items():
      if k == "i_max_q16":
        assert mine[k] == [v] * C.N_SPD, (name, k)
      else:
        assert mine[k] == v, (name, k, mine[k], v)
  assert CS.KS_C == K.KS_C and CS.KF_C == K.KF_C


def test_placeholders_by_tag_not_by_value():
  d = C.cal_values()
  assert "law_up_q16" in C.placeholders(d)
  moved = C.cal_values({"law_up_q16": 300})
  assert "law_up_q16" in C.placeholders(moved)                 # a new value alone does not make it chosen
  chosen = C.cal_values(tags={"law_up_q16": "[WP5]"})
  assert "law_up_q16" not in C.placeholders(chosen)            # chosen although equal to the default


BAD = {
  "gap2_shelf0": {"law_t0": 100, "law_t1": 102, "law_t2": 200, "law_t3": 300, "law_shelf_q16": 0, "law_hi": 300},
  "gap1": {"law_t0": 100, "law_t1": 101},
  "law_hi_769": {"law_hi": 769},
  "t3_over": {"law_t3": 800, "law_hi": 700},
  "rl_d_0": {"rl_d": 0},
  "release_bound": {"rl_release_d": 1, "d_max": 552, "global_scale_q16": C.Q16},
  "release_bound_2": {"rl_release_d": 4, "global_scale_q16": C.Q16},   # d_max 2208 -> 1724 / 4 = 431 ticks
  "table_short": {"ks_q16": [0] * 5},
  "table_scalar": {"i_max_q16": 64 * C.Q16},
  "table_negative": {"ks_q16": [0, 0, -1, 0, 0, 0]},
  "kf_over_dmax": {"kf_d": [0, 0, 0, 0, 0, 3000]},
  "imax_over_dmax": {"i_max_q16": [3000 * C.Q16] * 6},
  "knee_0": {"ff_knee_q8": 0},
  # revision 2.2 item 3: shaper bounds (and the 2.1 defaults, which validated before)
  "acc_820": {"shaper_acc_max_q8": 820},
  "acc_3277_old_default": {"shaper_acc_max_q8": 3277},
  "acc_0": {"shaper_acc_max_q8": 0},
  "rate_251": {"shaper_rate_max_q8": 40961},
  "rate_500_old_default": {"shaper_rate_max_q8": 320 * 256},
  "rate_row_over_cap": {"rate_row": [40961] * 601},
  "rate_row_zero": {"rate_row": [0] + [100] * 600},
  # revision 2.3 P1 / P2: A(v) only tightens, F(v) <= A(v), known flags only
  "auth_over_dmax": {"auth_d": [2208, 2208, 2209, 2208, 2208, 2208]},
  "auth_over_dmax_552": {"d_max": 552, "rl_release_d": 8, "auth_d": [552, 552, 552, 553, 552, 552]},
  "auth_zero": {"auth_d": [0, 300, 300, 300, 300, 300]},
  "ffcap_over_auth": {"auth_d": [300] * 6, "ffcap_d": [300, 300, 301, 300, 300, 300]},
  "ffcap_negative": {"ffcap_d": [0, 0, -1, 0, 0, 0]},
  "flag_unknown": {"flags": 4},
  # revision 2.4 B: the red team's calbound cases (verify/redteam/rt_bare.py) and the CAL_BOUNDS edges
  "rt_rl_d_big": {"rl_d": 0x7FFFFFFF},
  "rt_gains_max": {"kpo_q16": [0x7FFFFFFF] * 6, "kpi_q16": [0x7FFFFFFF] * 6, "w_ref_max": 0x7FFFFFFF,
                   "ew_sat": 0x7FFFFFFF, "e_sat_a": 0x7FFFFFFF},
  "rt_rate_a2w_big": {"rate_a2w_q8": 0x7FFFFFFF, "kff_q16": [0x7FFFFFFF] * 6},
  "rt_mm_off": {"mm_tol16": 0x7FFFFFFF, "latch_tol16": 0x7FFFFFFF},
  "rt_ki_max": {"ki_q16": [0x7FFFFFFF] * 6, "i_step_max_q16": 0x7FFFFFFF},
  "rt_auth_step_big": {"auth_step_q16": 0x7FFFFFFF},
  "rt_taper_slope_big": {"taper_slope_q16": 0x7FFFFFFF},
  "rt_ks_max": {"ks_q16": [0x7FFFFFFF] * 6},
  "rt_pd_max": {"flags": 1, "kp_pd_q16": [0x7FFFFFFF] * 6, "kd_pd_q16": [0x7FFFFFFF] * 6},
  "rt_mm_ticks_256": {"mm_ticks": 256},
  "rt_rej_max_256": {"rej_max": 256},
  "rt_stale_250": {"stale_ticks": 250},
  "rt_g_window": {"g_min": 69, "g_max": 32767},
  "rl_d_17": {"rl_d": 17},
  "mm_tol_0": {"mm_tol16": 0},
  "mm_tol_15": {"mm_tol16": 15},
  "mm_tol_161": {"mm_tol16": 161},
  "latch_tol_7": {"latch_tol16": 7},
  "latch_tol_33": {"latch_tol16": 33},
  "mm_ticks_26": {"mm_ticks": 26},
  "kpo_over": {"kpo_q16": [16 * C.Q16 + 1] * 6},
  "w_ref_max_over": {"w_ref_max": 16385},
  "e_sat_over": {"e_sat_a": 131072},
  "i_step_over": {"i_step_max_q16": 32 * C.Q16 + 1},
  "auth_tight_23": {"auth_d": [1, 300, 2208, 1, 2208, 300], "ffcap_d": [0, 300, 2208, 1, 0, 300], "flags": 3},
  "cap_slope_steep": {"rl_d": 5, "auth_d": [277, 277, 1108, 692, 415, 277], "ffcap_d": [277, 277, 1108, 692, 415, 277]},
  # revision 2.6.1: the kv words inside their bounds (consts.KV_MAX_Q16, KV_SAT_MAX), never negative
  "kv_over": {"kv_q16": [0, 0, C.KV_MAX_Q16 + 1, 0, 0, 0], "kv_sat": 300},
  "kv_negative": {"kv_q16": [4800, 4800, -1, 0, 0, 0], "kv_sat": 300},
  "kv_sat_over": {"kv_q16": [4800] * 6, "kv_sat": C.KV_SAT_MAX + 1},
  "kv_sat_negative": {"kv_q16": [4800] * 6, "kv_sat": -1},
  # revision 2.6.2: the kv term of ffcap_le_auth, one unit over A at the one knot where kv > 0
  "ffcap_kv_over_auth": {"auth_d": [300] * 6, "ffcap_d": [300, 300, 200, 300, 300, 300], "kv_q16": [0, 0, 1, 0, 0, 0],
                         "kv_sat": 101},
  "ffcap_kv_max_over": {"kv_q16": [C.KV_MAX_Q16] * 6, "kv_sat": C.KV_SAT_MAX},   # 2.6.1's GOOD kv_edges
  # revision 2.6.4 (P1, P3): the stock rate and the confirmed release are ceilings, the cascade gains are positive
  "r264_rl_d_6": {"rl_d": 6},
  "r264_rl_d_16": {"rl_d": 16},                              # 2.6.3's GOOD rl_d_16
  "r264_rl_release_9": {"rl_release_d": 9},
  "r264_rl_release_64": {"rl_release_d": 64},
  "r264_kpo_zero": {"kpo_q16": [0] * 6},
  "r264_kpo_zero_one_knot": {"kpo_q16": [32768, 32768, 32768, 0, 32768, 32768]},
  "r264_kpi_zero": {"kpi_q16": [0] * 6},
  "r264_kpi_zero_one_knot": {"kpi_q16": [3277, 3277, 3277, 3277, 3277, 0]},
}
GOOD = {
  "gap3_shelf0": {"law_t0": 100, "law_t1": 103, "law_t2": 200, "law_t3": 300, "law_shelf_q16": 0, "law_hi": 300},
  "release_ok": {"rl_release_d": 8},                         # 1724 / 8 = 216 + 32 = 248 <= 250
  "release_instant": {"rl_release_d": 0},
  "scale_cuts_release": {"rl_release_d": 4, "global_scale_q16": C.Q16 // 4},   # 431 / 4 = 108
  "acc_819_rate_250": {"shaper_acc_max_q8": 819, "shaper_rate_max_q8": 40960},
  "rate_row_flat_cap": {"rate_row": [40960] * 601},
  # 2.3's auth_tight [1, 300, 2208, 1, 2208, 300] breaks the 2.4 cap-slope rule (BAD auth_tight_23); same shape, legal.
  # Revision 2.6.4: the default rl_d is 5 (was 8), so the cap-slope rule allows less fall per knot: 1400 / 1100 became
  # 900 / 700 (the 2.6.3 form refuses under 2.6.4's default)
  "auth_tight": {"auth_d": [1, 300, 900, 1, 700, 300], "ffcap_d": [0, 300, 900, 1, 0, 300], "flags": 3},
  "auth_default_552": {"d_max": 552, "rl_release_d": 8},      # A and F default to d_max at every knot
  # revision 2.4: the edges of CAL_BOUNDS and the reshaped fd_v3 cap are accepted
  "mm_edges_lo": {"mm_tol16": 16, "latch_tol16": 8, "mm_ticks": 1},
  "rl_d_16": {"rl_d": 16},                                   # 2.6.3 and before (rev263compat); 2.6.4: BAD
  # revision 2.6.4: the new edges themselves
  "r264_rl_d_5": {"rl_d": 5},
  "r264_rl_d_1": {"rl_d": 1},
  "r264_kp_edges": {"kpo_q16": [1] * 6, "kpi_q16": [1] * 6},
  "cap_slope_reshaped": {"rl_d": 5, "auth_d": [277, 277, 991, 692, 415, 277], "ffcap_d": [277, 277, 991, 692, 415, 277]},
  # revision 2.6.1: the kv bounds themselves, kv without saturation room and saturation without kv
  # revision 2.6.2: F(v) lowered by kv_sat so the kv term of ffcap_le_auth holds (2.6.1's form is BAD ffcap_kv_max_over)
  "kv_edges": {"kv_q16": [C.KV_MAX_Q16] * 6, "kv_sat": C.KV_SAT_MAX,
               "ffcap_d": [a - C.KV_SAT_MAX for a in C.cal_values()["auth_d"]]},
  "kv_sat_0": {"kv_q16": [C.KV_MAX_Q16] * 6, "kv_sat": 0},
  "kv_0_sat": {"kv_q16": [0] * 6, "kv_sat": C.KV_SAT_MAX},
  # revision 2.6.2: equality at the kv knot, and F = A at the knots where kv is 0 (the gate)
  "ffcap_kv_edge": {"auth_d": [300] * 6, "ffcap_d": [300, 300, 200, 300, 300, 300], "kv_q16": [0, 0, 1, 0, 0, 0],
                    "kv_sat": 100},
}


def check_validator(fn):
  """Returns the names a validator gets wrong (BAD accepted or GOOD refused)."""
  wrong = []
  # 2.6.1's kv cases are skipped inside law260 (no kv fields); every other case always runs (rate_row is derived,
  # not in CAL_DEFAULT); 2.6.2's ffcap_kv cases are skipped inside law261 (2.6.1's ffcap_le_auth has no kv term)
  # revision 2.6.4: the r264_ cases need the 2.6.4 bounds, rl_d_16 the 2.6.3 ones (rev263compat restores them)
  r264 = C.CAL_BOUNDS["rl_d"][1] == 5
  here = lambda k, ov: (all(f in C.CAL_DEFAULT for f in ov if f in C.KV_TABLES + C.KV_SCALARS)   # noqa: E731
                        and (C.FFCAP_KV_RULE or not k.startswith("ffcap_kv"))
                        and (r264 or not k.startswith("r264_")) and (not r264 or k != "rl_d_16"))
  for k, ov in BAD.items():
    if not here(k, ov):
      continue
    try:
      fn(C.cal_values(ov))
      wrong.append(k)
    except ValueError:
      pass
  for k, ov in GOOD.items():
    if not here(k, ov):
      continue
    try:
      fn(C.cal_values(ov))
    except ValueError:
      wrong.append(k)
  return wrong


def test_validate_cal_rules():
  assert check_validator(C.validate_cal) == []


def test_gap2_slope_really_overflows():
  """The arithmetic behind LAW_MIN_GAP = 3: shelf 0 and t1 - t0 = 2 gives 2^31, one above s32."""
  assert (C.Q16 << 16) // 2 == 1 << 31 and (C.Q16 << 16) // 3 < 1 << 31


def test_release_bound_is_what_the_firmware_does():
  """Measured: from the largest slot cal_first_drive can reach at G 344, a law latch then the release reach 0 within
  release_bound_ticks."""
  cal = CS.load("cal_first_drive")
  ov = {k: v for k, v in cal.items() if k in C.CAL_DEFAULT}
  ov.update(kpi_q16=[4 * C.Q16] * C.N_SPD, ki_q16=[0] * C.N_SPD)
  r = Rig(cal=ov, speed_raw=20)
  r.arm_and_drive(400, tgt=800)
  s0 = r.last["slot"]
  assert abs(s0) >= A.mul_shr(552, A.recip24(344), C.SLOT_SHIFT) - 1
  n = 0
  while r.last["slot"] != 0:
    r.drive(800, drv_raw=-1000)                               # a driver push: law falls, latches, release ramps
    n += 1
    assert n <= C.release_bound_ticks(C.cal_values(ov)), n
  assert n > 100                                              # the ramp, not an instant drop


# ---- feed-forward -------------------------------------------------------------------------------------------------------
class NoFF(A.AngleRef):
  def stage_ff(self, v_raw):
    return 0


@pytest.mark.parametrize("name", sorted(S.SCENARIOS))
def test_zero_ff_tables_equal_no_ff_code(name):
  """With all-zero KS/KF tables the feed-forward code changes nothing at all (every output, every byte)."""
  fn, fill, cal = S.SCENARIOS[name]
  if isinstance(cal, (list, tuple)) and cal and cal[0] == "@sealed":   # revision 2.5.2: a sealed edit of a source
    ov = CS.overrides(cal[1])[0]
  elif isinstance(cal, (list, tuple)):
    ov = dict(CS.overrides(cal[0])[0], **cal[1])
  else:
    ov = CS.overrides(cal)[0] if isinstance(cal, str) else (cal or {})
  if any(ov.get(k) and max(ov[k]) for k in ("ks_q16", "kf_d")):
    pytest.skip("scenario uses feed-forward")
  inputs = fn()
  a = S.replay(S.make_ref(cal_overrides=cal, fill=fill), inputs)
  b = S.replay(S.make_ref(NoFF, cal_overrides=cal, fill=fill), inputs)
  assert a == b


def ff_rig(**inp):
  r = Rig(cal=FF_OV, **inp)
  r.latch_ref()
  return r


def test_ff_uses_shaped_reference_only_and_is_odd():
  r = ff_rig()
  for v_raw in (0, 30, 100, 200, 600):
    for rq8, vq8 in ((0, 0), (160 * 256 * 10, 0), (-5000 * 256, 300), (123456, -900), (7 * 256, 50000)):
      r.ref.set("r_q8", rq8)
      r.ref.set("v_q8", vq8)
      base = r.ref.stage_ff(v_raw)
      for k, val in ((C.M_REL, 999), (C.MOTOR_W, -3000), (C.DRIVER_T, 2000), (C.SAS, 77)):
        r.ref.mem.wr(k, "s16", val)
        assert r.ref.stage_ff(v_raw) == base
      r.ref.set("r_q8", -rq8)
      r.ref.set("v_q8", -vq8)
      assert r.ref.stage_ff(v_raw) == -base
      if rq8 > 0 and vq8 >= 0:
        assert base > 0                                       # op sign: a target to the left pushes left


def test_ff_friction_term_saturates_at_the_knee():
  r = ff_rig()
  r.ref.set("r_q8", 0)
  kf = r.ref.interp("kf_d", 40)
  knee = r.ref.cal.s32("ff_knee_q8")
  for vq8, want in ((knee, kf), (10 * knee, kf), (knee // 2, None), (-knee, -kf), (0, 0)):
    r.ref.set("v_q8", vq8)
    got = r.ref.stage_ff(40)
    assert abs(got - (want if want is not None else kf // 2)) <= 1, (vq8, got, want)


def test_ff_alone_is_bounded_and_rate_limited():
  """Fault view: a wrong accepted target with KS at C+FF size and the wheel held. The feed-forward makes torque
  without waiting for error, but the slot still climbs at rl_slot per tick and stops at min(d_max, stock limit)."""
  r = ff_rig(speed_raw=60)
  r.standby(0)
  b = A.mul_shr(min(C.STOCK_OUT_CLAMP, C.stock_limit(60)), A.recip24(344), C.SLOT_SHIFT)
  prev, peak = 0, 0
  for k in range(1200):
    o = r.drive(min(4000, 5 * (k + 1)))                     # target walks toward 400 deg (panda-legal steps)
    s = o["slot"]
    assert abs(s - prev) <= r.st("rl_slot") and abs(s) <= b, (k, s)
    prev, peak = s, max(peak, abs(s))
  assert peak == b


def test_ff_inside_the_gain():
  """Authority 0 -> no feed-forward torque; latched law -> release, whatever the FF tables say."""
  r = ff_rig(speed_raw=40, m_rel=-3200, m_abs=-3200, sas16=3200)   # wheel at +200 deg: KS x r is large at engage
  r.ref.tick(dict(r.inp, frame=None))
  r.standby(2000)
  o = r.drive(2000)
  assert r.st("g_auth") == r.ref.cal.s32("auth_step_q16") and abs(o["slot"]) <= r.st("rl_slot")
  x_bound = A.mul_shr(A.mul_shr(r.ref.d_limit()[0], r.st("g_auth"), 16), C.Q16, 16)
  assert abs(o["slot"]) <= A.mul_shr(x_bound, r.st("ginv"), C.SLOT_SHIFT) + 1
  for _ in range(60):
    o = r.drive(2000, drv_raw=-2000)
  assert r.st("law_latched") == 1 and o["slot"] == 0


# ---- i_max table, stock limit, shaper ----------------------------------------------------------------------------------
def test_i_max_table_follows_speed():
  ov = dict(S.HOT_CAL, ki_q16=[4000] * 6, i_step_max_q16=32 * C.Q16, i_max_q16=[q * C.Q16 for q in (300, 300, 300, 20, 20, 20)])
  r = Rig(cal=ov, speed_raw=20)
  r.arm_and_drive(10, tgt=0)
  r.ref.mem.wr(C.M_REL, "s16", 16)                         # hold a small error: the integrator winds
  for _ in range(300):
    r.drive(0, m_rel=16, m_abs=0, sas16=-16)
  assert abs(r.st("i_q16")) > 100 * C.Q16
  o = r.drive(0, m_rel=16, m_abs=0, sas16=-16, speed_raw=200)
  assert abs(o["i_q16"]) <= 20 * C.Q16                       # clamped at once, frozen or not


@pytest.mark.parametrize("bad", [0, -1, -32768, 1725, 32767])
def test_stock_limit_word_never_widens(bad):
  r = Rig(cal=S.HOT_CAL, speed_raw=20)
  r.arm_and_drive(200, tgt=300, stock_lim=bad)
  assert r.ref.d_limit() == (C.STOCK_TABLE_MAX, True)
  assert abs(r.last["slot"]) <= A.mul_shr(C.STOCK_TABLE_MAX, r.st("ginv"), C.SLOT_SHIFT)


def test_stock_limit_clip_freezes_integrator_and_flags():
  r = Rig(cal=dict(S.HOT_CAL, ki_q16=[2000] * 6), speed_raw=120)       # stock limit 862 < d_max 2208
  o = r.arm_and_drive(300, tgt=500)
  b = A.mul_shr(862, r.st("ginv"), C.SLOT_SHIFT)
  assert abs(o["slot"]) == b and o["id_flags"] & C.ID_STOCK_CLIP and o["id_flags"] & C.ID_D_SAT
  i0 = r.st("i_q16")
  r.drive(500)
  assert r.st("i_q16") == i0                                  # frozen against the stock limit, not against d_max


def test_stock_limit_value_is_previous_tick():
  r = Rig(cal=S.HOT_CAL, speed_raw=20)
  r.arm_and_drive(50, tgt=300)
  r.drive(300, speed_raw=120)
  assert r.ref.mem.rd(C.STOCK_LIM, "s16") == 862
  r.ref.mem.wr(C.STOCK_LIM, "s16", 1724)
  r.ref.tick(dict(r.inp, frame=None, called=False))
  assert r.ref.mem.rd(C.STOCK_LIM, "s16") == C.STOCK_LIM_RESET


def test_shaper_decelerates_into_the_clamp():
  """A far target at low acc_max: the reference reaches the clamp edge with a small last step, never beyond it."""
  ov = dict(S.HOT_CAL, shaper_acc_max_q8=200)
  r = Rig(cal=ov, speed_raw=200)
  r.arm_and_drive(5, tgt=0)
  lim8 = min(r.ref.cal.u16("clamp_row", 200) * C.A_PER_TGT, r.ref.cal.s32("cap_a")) * C.Q8
  vs, hit = [], None
  for k in range(3000):
    r.drive(min(8000, 2 * (k + 1)), m_rel=0, m_abs=0, sas16=0)
    vs.append(r.st("v_q8"))
    assert abs(r.st("r_q8")) <= lim8
    if lim8 - r.st("r_q8") < C.Q8:      # 2.3: at margin 4 (clamp 211 at raw 200) the integer shaper parks 3/256 A short
      hit = k                             # of the edge (it reached it exactly at 2.2's 216); within one A, never beyond
      break
  assert hit is not None
  peak = max(vs)
  assert peak > 10 * 200                                      # it was moving fast
  assert max(abs(b - a) for a, b in zip(vs, vs[1:])) <= 2 * 200   # never a one-tick stop from speed


# ---- telemetry layout 2 -------------------------------------------------------------------------------------------------
def frames(o):
  return A.decode_fast(o["tx_fast"]), A.decode_slow(o["tx_slow"])


def test_armed_bit():
  r = Rig()
  r.latch_ref()
  o = r.standby(0)
  assert frames(o)[0]["armed"] == 1
  for _ in range(5):
    o = r.drive(0)
  o = r.drive(0, lk_state=5)                                   # stock inhibit disarms
  # revision 2.1: the disarming tick itself sends a closing frame with ARMED = 0
  assert o["tx_pending"] and frames(o)[0]["armed"] == 0
  r2 = Rig()
  r2.latch_ref()
  r2.standby(0)
  o = r2.tick(A.angle_frame(r2.nctr(), 3, 0))                  # protocol fault: closing frame at once
  assert o["tx_pending"] and frames(o)[0]["armed"] == 0 and frames(o)[0]["fault"] == 1


def test_counter_restarts_after_a_gap():
  r = Rig()
  r.latch_ref()
  ctrs = []
  for k in range(60):
    o = r.standby(0) if k < 2 else r.drive(0)
    if o["tx_pending"]:
      ctrs.append(frames(o)[0]["ctr"])
  # revision 2.2: the first two frames of a run carry counter 0
  assert ctrs[:2] == [0, 0] and 0 not in ctrs[2:] and ctrs[2:17] == list(range(1, 16)) and ctrs[17] == 1
  r.drive(0, lk_torque_on=0, fade_state=0)                    # predicted gap
  for _ in range(10):
    r.ref.tick(dict(r.inp, frame=A.angle_frame(r.nctr(), C.MODE_DRIVE, 0), called=False))
  o = r.drive(0)
  f, sl = frames(o)
  assert o["tx_pending"] == 3 and f["ctr"] == 0 and sl["ctr"] == 0 and sl["page"] == C.PAGE_IDENT
  assert f["armed"] == 0 and sl["build"] == C.BUILD_ID


def test_pages_carry_the_identification_data():
  cal = CS.load("cal_first_drive")
  blob = C.serialise_cal(cal)
  r = Rig(cal_blob=blob, speed_raw=60)
  r.arm_and_drive(3, tgt=0)
  seen = {}
  for k in range(40):
    o = r.drive(30, motor_cmd=-1234, drv_raw=-77)
    if o["tx_pending"]:
      sl = A.decode_slow(o["tx_slow"])
      seen[sl["page"]] = (sl, o, dict(i=r.st("i_q16"), d=r.st("d_pre")))
      assert sl["slot"] == o["slot"]                           # the slot at the 0x6B2 rate
  assert set(seen) == set(range(6))
  sp = seen[C.PAGE_SPEED][0]
  assert (sp["speed_bad"], sp["speed_subst"], sp["speed_target"], sp["speed_used"]) == (0, 0, 60, 60)
  assert seen[C.PAGE_IDENT][0]["cal_id"] == C.cal_id_of(blob) and seen[C.PAGE_IDENT][0]["build"] == C.BUILD_ID
  assert seen[C.PAGE_MOTOR][0]["motor_cmd"] == -1234
  assert seen[C.PAGE_TBAR][0]["tbar"] == 77
  sl, o, stt = seen[C.PAGE_LOOP]
  assert sl["i_units"] == A.rtz(stt["i"], 16) and sl["d_pre"] == max(-2047, min(2047, stt["d"]))


def test_cal_id_changes_with_the_calibration():
  ids = {C.cal_id_of(C.serialise_cal(CS.load(n))) for n in CS.SOURCES}
  assert len(ids) == len(CS.SOURCES)
  b = C.serialise_cal(CS.load("cal_first_drive"))
  assert struct.unpack_from(">i", b, C.CAL_OFFSETS["cal_id"][0])[0] == C.cal_id_of(b)
  assert A.Cal(b).ok()


# ---- G-derived cache ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("field,val", [("ginv", 12345), ("ginv", -1), ("ginv", 1 << 30), ("g_cached", 500),
                                       ("rl_slot", 30000), ("rl_rel_slot", 30000)])
def test_corrupted_g_cache_is_repaired_next_tick(field, val):
  def run(corrupt):
    r = Rig(cal=dict(S.HOT_CAL, rl_release_d=8), speed_raw=20)
    r.arm_and_drive(60, tgt=200)
    if corrupt:
      r.ref.set(field, val)
    return [r.drive(200)["slot"] for _ in range(20)] + [r.standby(0)["slot"] for _ in range(20)]
  assert run(True) == run(False)


# ---- revision 1 equivalence -------------------------------------------------------------------------------------------
class Rev1Behaviour(A.AngleRef):
  """Revision 2 code with the three intended behaviour changes switched back: no stock-limit saturation (change 3),
  the revision 1 hard stop at the clamp (change 4), and the release step rounded down. Feed-forward, the i_max
  table, the G cache check and telemetry are revision 2 code."""

  def d_limit(self):
    return self.cal.s32("d_max"), False

  def stage_shaper(self, c_a):
    r, v = self.st("r_q8"), self.st("v_q8")
    e = A.sub(A.mul(c_a, C.Q8), r)
    acc = A.sub(A.mul_shr(self.cal.s32("shaper_k1"), e, 16), A.mul_shr(self.cal.s32("shaper_k2"), v, 16))
    acc = A.ssat(acc, self.cal.s32("shaper_acc_max_q8"))
    v = A.ssat(A.add(v, acc), self.cal.s32("shaper_rate_max_q8"))
    r = A.add(r, v)
    lim8 = A.mul(self._lim, C.Q8)
    if r > lim8 or r < -lim8:
      r = A.ssat(r, lim8)
      v = 0
    self.set("r_q8", r)
    self.set("v_q8", v)

  def g_ok(self):
    ok = super().g_ok()
    rel = self.cal.s32("rl_release_d")
    if ok and rel > 0:
      self.set("rl_rel_slot", max(1, A.mul_shr(rel, self.st("ginv"), C.SLOT_SHIFT)))
    return ok


@pytest.fixture
def as_rev21():
  """The revision 1 attribution runs against revision 2.1 behaviour (every 2.2 change off, tests/rev21compat.py)."""
  with RC.compat():
    yield


def rev1_docs():
  d = os.path.join(GOLD, "rev1")
  return sorted(f for f in os.listdir(d) if f.startswith("ticks_"))


def strip_tx(rows):
  return [{k: v for k, v in r.items() if not k.startswith("tx_")} for r in rows]


def replay_rev1(fn, cls, monkeypatch):
  doc = json.load(open(os.path.join(GOLD, "rev1", fn)))
  monkeypatch.setattr(C, "validate_cal", lambda cal: None)   # revision 1 calibrations, e.g. rl_release_d 3 at d_max 2208
  ov = dict(doc["cal_overrides"] or {})
  ov.update(ks_q16=[0] * C.N_SPD, kf_d=[0] * C.N_SPD, i_max_q16=[64 * C.Q16] * C.N_SPD)   # revision 1's scalar 64
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  ref = S.make_ref(cls, cal_overrides=ov, fill=fill)
  return strip_tx(S.replay(ref, S.dec_inputs(doc["inputs"]))), strip_tx(doc["expect"])


@pytest.mark.parametrize("fn", rev1_docs())
def test_rev1_golden_unchanged_with_zero_ff(fn, as_rev21, monkeypatch):
  """Every revision 1 golden vector (reason, slot, stock writes on every tick) is reproduced by revision 2 with
  all-zero feed-forward tables and the flat i_max table, once changes 3, 4 and the release rounding are switched
  back. Only the telemetry bytes (layout 2) differ."""
  got, want = replay_rev1(fn, Rev1Behaviour, monkeypatch)
  assert got == want


def rev1_diff_summary(monkeypatch):
  """Per revision 1 scenario: ticks whose reason/slot differ under the full revision 2 (for REPORT.md)."""
  out = {}
  for fn in rev1_docs():
    got, want = replay_rev1(fn, A.AngleRef, monkeypatch)
    out[fn] = sum(1 for a, b in zip(got, want) if a != b)
  return out


def test_rev1_full_rev2_differences_are_attributed(as_rev21, monkeypatch):
  diff = rev1_diff_summary(monkeypatch)
  print("revision 1 scenarios, ticks differing under full revision 2:", diff)
  # Only gaps_release differs, and only through the release rounding: none of the revision 1 scenarios reaches the
  # stock limit (scale 25 %, or HOT_CAL at 10 km/h where the limit is 1724) or decelerates into the clamp.
  assert {k for k, v in diff.items() if v} == {"ticks_gaps_release.json"}

  class OnlyRounding(A.AngleRef):
    def g_ok(self):
      ok = A.AngleRef.g_ok(self)
      rel = self.cal.s32("rl_release_d")
      if ok and rel > 0:
        self.set("rl_rel_slot", max(1, A.mul_shr(rel, self.st("ginv"), C.SLOT_SHIFT)))
      return ok
  got, want = replay_rev1("ticks_gaps_release.json", OnlyRounding, monkeypatch)
  assert got == want


# ---- coverage of the new behaviour in the property runs ---------------------------------------------------------------
def test_rev2_features_exercised():
  seen = {"ff": 0, "stock_clip": 0, "shaper_clamp": 0, "rl": 0, "steer": 0}
  for rng in seeds(20):
    ref = A.AngleRef(cal_blob=TP.CALS["ff_clip"])
    for inp in random_sequence(rng, 400):
      o = ref.tick(dict(inp))
      if o.get("reason") != C.R_STEERING:
        continue
      seen["steer"] += 1
      f = o["id_flags"]
      seen["stock_clip"] += bool(f & C.ID_STOCK_CLIP)
      seen["shaper_clamp"] += bool(f & C.ID_SHAPER_CLAMP)
      seen["rl"] += bool(f & C.ID_RL_ACTIVE)
      seen["ff"] += ref.stage_ff(A.sat(inp["speed_raw"], 0, 600)) != 0
  assert all(v > 0 for v in seen.values()), seen


# ---- global scale knob -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name,v_raw,x_cap", [("cal_low_authority", 20, 552), ("cal_low_authority", 120, 552),
                                              ("cal_first_drive", 20, 1724), ("cal_first_drive", 120, 862)])
def test_authority_cap_is_a_calibration_choice(name, v_raw, x_cap):
  """Revision 2.1: cal_first_drive (d_max 2208, scale 100 %) is capped by the stock limit table itself (1724 at
  10 km/h, 862 at 60 km/h); the test calibration cal_low_authority by d_max 552. A wheel held far from the target
  saturates D."""
  cal = CS.load(name)
  ov = {k: v for k, v in cal.items() if k in C.CAL_DEFAULT}
  ov.update(kpi_q16=[4 * C.Q16] * C.N_SPD)
  r = Rig(cal=ov, speed_raw=v_raw)
  r.arm_and_drive(1500, tgt=300 if v_raw == 20 else 40, m_rel=0, m_abs=0, sas16=0)
  assert abs(r.last["slot"]) == A.mul_shr(x_cap, r.st("ginv"), C.SLOT_SHIFT)


# ---- sensor check (revision 2 item 11, angle_tol) ----------------------------------------------------------------------
def mm_rig(cal=None, **inp):
  r = Rig(cal=cal if cal is not None else {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT},
          **inp)
  r.latch_ref()
  r.standby(0)
  return r


def test_flat_check_is_revision1_with_zero_k():
  """mm_kw = mm_kt = 0 and latch_w_max 32767 are the defaults: the tolerance is mm_tol16 whatever the rate/torque."""
  r = Rig()
  for w, t in ((0, 0), (32767, 32767), (-32768, -32768)):
    r.ref.mem.wr(C.MOTOR_W, "s16", w)
    r.ref.mem.wr(C.DRIVER_T, "s16", t)
    assert r.ref.mm_tol() == C.CAL_DEFAULT["mm_tol16"][0]


def test_rate_term_widens_the_tolerance():
  r = mm_rig()
  for w in (0, 4016, -4016, 32767):                           # 0, 500, -500, ~4080 deg/s
    r.ref.mem.wr(C.MOTOR_W, "s16", w)
    assert r.ref.mm_tol() == 96 + A.rtz(2611 * abs(min(w, 32767) if w != -32768 else 32767), 16)
  r.ref.mem.wr(C.MOTOR_W, "s16", 4016)                        # 500 deg/s: + 10 deg (20 ms)
  assert r.ref.mm_tol() == 96 + 160


def test_parking_turn_lag_does_not_fault_but_a_flip_does():
  """SAS lagging the motor angle by 20 ms at 600 deg/s (12 deg) for 1 s: no fault with S1, a fault with a flat
  6 deg check. A sign-flipped feedback at 5 deg/s faults with S1 within 1 s."""
  def run(cal):
    r = mm_rig(cal)
    th = 0
    w = round(600 / 0.1245)                                    # native units, motor angle rising
    for k in range(250):
      th += round(600 * 0.004 * 16)
      lag = th - round(600 * 0.020 * 16)
      o = r.standby(0, m_rel=th, m_abs=th, sas16=-lag, motor_w=w)
    return r.st("ref_latched")                                 # STANDBY clears the latched fault; the unlatch stays
  s1 = {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT}
  assert run(s1) == 1
  assert run(dict(s1, mm_kw_q16=0)) == 0                       # flat 6 deg: false ANGLE_MISMATCH in the parking turn
  r = mm_rig(s1)
  th = 0
  for k in range(250):
    th += 1 if k % 3 == 0 else 0                             # ~5 deg/s
    o = r.standby(0, m_rel=th, m_abs=th, sas16=th, motor_w=40)   # SAS moves the opposite way: sign flip
    if r.st("ref_latched") == 0:
      break
  assert r.st("ref_latched") == 0 and k * 0.004 < 1.0


def test_still_wheel_latch_gate():
  ov = {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT}
  r = Rig(cal=ov, motor_w=41)                                  # just above 5 deg/s: never latches
  for _ in range(200):
    r.tick()
  assert r.st("ref_latched") == 0
  o = r.drive(0)
  assert o["reason"] in (C.R_ANGLE_INVALID, C.R_MODE_SWITCH_PENDING, C.R_NO_REQUEST)
  for _ in range(ov["latch_ticks"]):
    r.tick(motor_w=40)
  assert r.st("ref_latched") == 1


def test_invalid_sas_holds_the_mismatch_count():
  ov = {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT}
  r = mm_rig(ov)
  for k in range(60):                                          # 20 deg mismatch, the valid flag flickers every other tick
    r.standby(0, m_rel=0, m_abs=0, sas16=320, sas_invalid=k % 2)
  assert r.st("ref_latched") == 0                              # counted across the invalid ticks


def check_mm_hold(cls):
  """Property probe: mismatch with an invalid SAS on alternate ticks must still unlatch within 2 x mm_ticks."""
  ov = {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT}
  r = Rig(cls, cal=ov)
  r.latch_ref()
  for k in range(2 * ov["mm_ticks"] + 2):
    r.tick(m_rel=0, m_abs=0, sas16=320, sas_invalid=k % 2)
  return r.st("ref_latched") == 0


def test_mm_hold_probe_passes_on_the_spec():
  assert check_mm_hold(A.AngleRef)
