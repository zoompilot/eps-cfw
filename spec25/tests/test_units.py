"""Unit tests, one group per stage of the tick."""
import json
import os
import random
import struct

import pytest

from helpers import Rig
from scenarios import A, C

GOLD = os.path.join(os.path.dirname(__file__), "golden")


# ---- integer helpers --------------------------------------------------------------------------------------------------
def test_rtz_is_toward_zero_and_differs_from_floor():
  assert A.rtz(-1, 10) == 0 and (-1 >> 10) == -1
  assert A.rtz(-1025, 10) == -1 and A.rtz(1025, 10) == 1
  for x in range(-5000, 5000, 7):
    assert A.rtz(x, 4) == int(x / 16)


def test_q10_matches_lkas_output_idiom():
  # 0x4A494 cmp/pz; 0x4A49C add 0x3FF when negative; 0x4A4A4 shad -10
  for x in (-1, -1023, -1024, -1025, -2047, 0, 1023, 1024, 5000, -5000):
    fw = (x + 0x3FF if x < 0 else x) >> 10
    assert A.rtz(x, 10) == fw


def test_recip24_exact_for_every_g():
  for g in range(1, 32768):
    assert A.recip24(g) == (1 << 24) // g


def test_mul_shr_saturates_and_mul_checks():
  assert A.mul_shr(A.S32_MAX, A.S32_MAX, 0) == A.S32_MAX
  assert A.mul_shr(-A.S32_MAX, A.S32_MAX, 0) == -A.S32_MAX
  with pytest.raises(A.WidthError):
    A.mul(1 << 20, 1 << 20)


def test_rate_limit_function():
  assert A.rate_limit(100, 0, 10) == 10
  assert A.rate_limit(-100, 0, 10) == -10
  assert A.rate_limit(5, 0, 10) == 5
  assert A.rate_limit(0, 50, 10) == 40


# ---- protocol --------------------------------------------------------------------------------------------------------
def test_logged_frames_checksum():
  # logged_243.json (24 0x243 payloads from recorded drives) is drive data and is not in this repository; point
  # EPS_LOGGED_243 at your own copy (a JSON list of {"src", "drive", "hex"}) to run this test.
  p = os.environ.get("EPS_LOGGED_243", "")
  if not p:
    pytest.skip("EPS_LOGGED_243 not set (logged frames are drive data, not in this repository)")
  rows = json.load(open(p))
  assert len(rows) == 24
  for r in rows:
    b = bytes.fromhex(r["hex"])
    assert A.frame_checksum(b) == b[7], r
    f = A.parse_243(b)
    assert f["p8"] == 0x800 and f["pa"] == 0x800 and f["pc"] == 0   # stock camera and today's openpilot


def test_build_parse_roundtrip():
  rng = random.Random(1)
  for _ in range(2000):
    kw = dict(ctr=rng.randrange(16), req=rng.randrange(4096), b2=rng.randrange(256), p7=rng.randrange(4),
              p8=rng.randrange(4096), pa=rng.randrange(4096), pc=rng.randrange(4), p13=rng.randrange(2))
    b = A.build_243(**kw)
    f = A.parse_243(b)
    for k in ("ctr", "req", "b2", "p7", "p8", "pa", "pc", "p13"):
      assert f[k] == kw[k]
    assert A.frame_checksum(b) == b[7]


def test_angle_frame_bits():
  b = A.angle_frame(3, C.MODE_DRIVE, -456)
  f = A.parse_243(b)
  assert f["req"] == 0x800 and f["p8"] >> 8 == 0x5 and (f["p8"] >> 6) & 3 == 2 and (f["p8"] >> 2) & 0xF == 0
  assert (b[3] >> 2) & 0xF == 0x5                       # marker sits in byte3 bits 5:2 (DBC bit 29 BIT_1 = 0)
  t = ((f["p8"] & 3) << 12) | f["pa"]
  assert t - 0x4000 == -456
  for tgt in (C.TARGET_MIN, -1, 0, 1, C.TARGET_MAX):
    f = A.parse_243(A.angle_frame(0, 2, tgt))
    t = ((f["p8"] & 3) << 12) | f["pa"]
    assert (t - 0x4000 if t & 0x2000 else t) == tgt


def test_frames_m1_golden():
  import gen_golden
  assert json.load(open(os.path.join(GOLD, "frames_m1.json"))) == gen_golden.frame_vectors()


def test_today_torque_frame_has_no_marker():
  f = A.parse_243(A.torque_frame(1, 0x9A0))
  assert f["p8"] >> 8 == 0x8 and f["p8"] >> 8 != C.MARKER


# ---- calibration -----------------------------------------------------------------------------------------------------
def test_cal_block_roundtrip_and_sum():
  blob = C.serialise_cal()
  assert len(blob) == C.CAL_LENGTH
  assert sum(struct.unpack(f">{len(blob) // 2}H", blob)) & 0xFFFF == 0
  cal = A.Cal(blob)
  assert cal.ok()
  assert cal.s32("auth_step_q16") == 772 and cal.s32("shaper_k1") == 419 and cal.s32("stale_ticks") == 25
  assert cal.s32("global_scale_q16") == 16384
  bad = bytearray(blob)
  bad[100] ^= 1
  assert not A.Cal(bytes(bad)).ok()


def test_cal_for_car_refuses_placeholders():
  with pytest.raises(ValueError):
    C.serialise_cal(for_car=True)


@pytest.mark.parametrize("ov", [{"law_hi": 800}, {"law_t3": 769}, {"law_floor_q16": 1}, {"d_max": 3000},
                                {"g_min": 60}, {"global_scale_q16": 70000}, {"rl_d": 0}])
def test_cal_validation_rejects(ov):
  with pytest.raises(ValueError):
    C.serialise_cal(C.cal_values(ov))


def test_authority_ramp_is_85_ticks():
  s = C.CAL_DEFAULT["auth_step_q16"][0]
  assert s * 84 < C.Q16 <= s * 85


# ---- stage 0: magic --------------------------------------------------------------------------------------------------
def test_magic_init_zeroes_block():
  r = Rig()
  r.ref.mem.wr_bytes(C.STATE_BASE, bytes([0xA5]) * C.STATE_SIZE)
  r.tick()
  blk = r.ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
  assert blk[C.STATE_USED:] == bytes(C.STATE_SIZE - C.STATE_USED)
  assert r.st("magic") == C.STATE_MAGIC and r.st("last_ctr") == 0xFF


def test_cal_invalid_never_steers():
  blob = bytearray(C.serialise_cal())
  struct.pack_into(">i", blob, 4, 1)                     # version 1 (revision 1 block)
  r = Rig(cal_blob=bytes(blob))
  for _ in range(30):
    r.tick()
  assert r.st("ref_latched") == 0                       # revision 2.5: no latch attempt without a valid calibration
  r.standby(50)
  o = None
  for _ in range(120):
    o = r.drive(50)
  assert o["reason"] == C.R_CAL_INVALID and o["slot"] == 0 and r.st("steering") == 0


@pytest.mark.parametrize("g", [0, -5, 50, 127, 1025, 30000])
def test_g_out_of_range_never_steers(g):
  r = Rig(G=g)
  o = r.arm_and_drive(100, tgt=50)
  assert o["reason"] == C.R_CAL_INVALID and o["slot"] == 0


# ---- stage 2: intake ------------------------------------------------------------------------------------------------
def test_good_frame_requires_flags_and_moved_counter():
  r = Rig()
  r.latch_ref()
  r.standby(0)
  assert r.st("armed") == 1
  # Same counter again with fresh rx flags: stock flags it repeated; our own check would too.
  ctr = r.ctr
  r.tick(A.angle_frame(ctr, C.MODE_STANDBY, 99))
  assert r.st("tgt_acc") == 0
  # Bad checksum: fields overwritten in P but ignored by the cave.
  r.tick(A.angle_frame(r.nctr(), C.MODE_STANDBY, 99, chk=0))
  assert r.st("tgt_acc") == 0
  # Stale fields (no frame this tick) are never taken.
  r.tick(None)
  assert r.st("tgt_acc") == 0
  r.tick(A.angle_frame(r.nctr(), C.MODE_STANDBY, 99))
  assert r.st("tgt_acc") == 99 * 16


def test_own_counter_check_without_stock_repeat_flag():
  r = Rig()
  r.standby(5)
  # Force P as if stock had not flagged the repeat: same counter, rx new, no error bits.
  m = r.ref.mem
  r.ref.load_inputs(dict(r.inp, frame=A.angle_frame(r.ctr, C.MODE_STANDBY, 77)))
  m.wr(C.P_ERR, "u8", 0)
  r.ref.fw_tick()
  assert r.st("tgt_acc") == 5 * 16


@pytest.mark.parametrize("kw", [dict(mode=0), dict(mode=3), dict(reserved=1), dict(reserved=8), dict(pc=1),
                                dict(pc=2)])
def test_protocol_errors_latch_and_standby_clears(kw):
  r = Rig()
  r.arm_and_drive(10)
  mode = kw.pop("mode", C.MODE_DRIVE)
  o = r.tick(A.angle_frame(r.nctr(), mode, 0, **kw))
  assert o["reason"] == C.R_PROTOCOL and o["slot"] == 0 and o["slot_written"]
  o = r.drive(0)
  assert o["reason"] == C.R_PROTOCOL
  r.standby(0)
  o = r.drive(0)
  assert o["reason"] == C.R_STEERING


def test_marker_with_request_not_zero_is_stock():
  r = Rig()
  r.arm_and_drive(50, tgt=30)
  o = r.tick(A.angle_frame(r.nctr(), C.MODE_DRIVE, 30, req=0x801))
  assert o["mode_class"] == 0
  assert not o["slot_written"] and o["reason"] == C.R_NO_REQUEST
  assert all(C.STATE_BASE <= a < C.STATE_BASE + C.STATE_SIZE for a, _ in o["writes"])
  o = r.drive(30)
  assert o["reason"] == C.R_MODE_SWITCH_PENDING       # back to angle frames: STANDBY needed again


def test_drive_without_standby_is_pending():
  r = Rig()
  r.latch_ref()
  for _ in range(20):
    o = r.drive(0)
  assert o["reason"] == C.R_MODE_SWITCH_PENDING and o["slot"] == 0


def test_drive_standby_drive():
  r = Rig()
  r.arm_and_drive(120, tgt=0)
  assert r.st("g_auth") == C.Q16
  o = r.standby(0)
  assert o["reason"] == C.R_NO_REQUEST and o["slot"] == 0 and r.st("g_auth") == 0 and r.st("steering") == 0
  r.drive(0)
  assert r.st("g_auth") == 772 and r.st("steering") == 1


def test_stale_latches_until_standby():
  r = Rig()
  r.arm_and_drive(20)
  for i in range(24):
    o = r.tick(None)
    assert o["reason"] == C.R_STEERING, i
  o = r.tick(None)
  assert o["reason"] == C.R_STALE and o["slot"] == 0
  o = r.drive(0)
  assert o["reason"] == C.R_STALE
  r.standby(0)
  assert r.drive(0)["reason"] == C.R_STEERING


def test_jump_three_rejects_fault():
  r = Rig(speed_raw=200)
  r.arm_and_drive(20, tgt=0)
  big = 200                                             # 20 deg at 100 km/h
  for k in range(2):
    o = r.drive(big)
    assert o["reason"] == C.R_STEERING and r.st("rej") == k + 1 and r.st("tgt_acc") == 0
  o = r.drive(big)
  assert o["reason"] == C.R_JUMP and o["slot"] == 0


def test_jump_two_rejects_then_accept_no_fault():
  r = Rig(speed_raw=200)
  r.arm_and_drive(20, tgt=0)
  r.drive(200)
  r.drive(200)
  o = r.drive(1)
  assert o["reason"] == C.R_STEERING and r.st("rej") == 0 and r.st("tgt_acc") == 16


def test_jump_allowance_scales_with_ticks_since_accept():
  r = Rig(speed_raw=200)
  r.arm_and_drive(20, tgt=0)
  per_tick = C.cal_values()["jump_row"][200]
  for _ in range(4):
    r.tick(None)
  o = r.drive(0)
  tgt01 = (per_tick * 5) // 16                         # 5 ticks since the last accept
  r2 = Rig(speed_raw=200)
  r2.arm_and_drive(20, tgt=0)
  for _ in range(4):
    r2.tick(None)
  r2.drive(tgt01)
  assert r2.st("tgt_acc") == tgt01 * 16 and o["reason"] == C.R_STEERING


# ---- stage 3: feedback ----------------------------------------------------------------------------------------------
def test_reference_latch_needs_25_agreeing_ticks():
  r = Rig(m_rel=100, m_abs=40, sas16=-40)
  for i in range(24):
    r.tick()
    assert r.st("ref_latched") == 0
  r.tick()
  assert r.st("ref_latched") == 1 and r.st("ref_m16") == 60
  assert r.st("theta16") == -40                         # op sign: -(m_rel - ref)


@pytest.mark.parametrize("ov", [dict(abs_ok=False), dict(sas_invalid=1), dict(sas16=200)])
def test_reference_not_latched_when_invalid_or_disagreeing(ov):
  kw = dict(m_rel=0, m_abs=0, sas16=0)
  kw.update(ov)
  r = Rig(**kw)
  for _ in range(60):
    r.tick()
  assert r.st("ref_latched") == 0
  r.standby(0)
  assert r.drive(0)["reason"] == C.R_ANGLE_INVALID


def test_mismatch_faults_and_unlatches():
  r = Rig()
  r.arm_and_drive(10)
  for _ in range(24):
    o = r.drive(0, sas16=500)
  assert o["reason"] == C.R_STEERING
  o = r.drive(0, sas16=500)
  assert o["reason"] == C.R_ANGLE_MISMATCH and r.st("ref_latched") == 0 and o["slot"] == 0


def test_reference_does_not_move_with_abs_angle():
  r = Rig()
  r.arm_and_drive(5)
  ref = r.st("ref_m16")
  r.drive(0, m_abs=300)                                 # stock learner re-centres: ignored once latched
  assert r.st("ref_m16") == ref


# ---- gate -------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ov", [dict(lk_state=5), dict(lk_state=7), dict(variant=0), dict(variant=5),
                                dict(fault_word=0x200), dict(fault_word=0x400)])
def test_stock_inhibit(ov):
  r = Rig()
  r.arm_and_drive(100, tgt=50)
  o = r.drive(50, **ov)
  assert o["reason"] == C.R_STOCK_INHIBIT and o["slot"] == 0 and r.st("g_auth") == 0
  assert r.st("armed") == 0 and r.st("req_mode") == 0 and r.st("rej") == 0
  o = r.drive(50)
  assert o["reason"] == C.R_MODE_SWITCH_PENDING and o["slot"] == 0  # disarmed: STANDBY needed again
  r.standby(50)
  o = r.drive(50)
  assert o["reason"] == C.R_STEERING and r.st("g_auth") == 772   # ramps from 0 again


def test_sas_invalid_gates():
  r = Rig()
  r.arm_and_drive(20)
  o = r.drive(0, sas_invalid=1)
  assert o["reason"] == C.R_ANGLE_INVALID and o["slot"] == 0


# ---- clamp, shaper ----------------------------------------------------------------------------------------------------
def test_clamp_limits_target_and_flags():
  r = Rig(speed_raw=200)
  r.arm_and_drive(5, tgt=0)
  lim = C.cal_values()["clamp_row"][200]
  r.standby(lim + 50)
  r.drive(lim + 50)
  assert r.st("clamp_flag") == 1
  assert abs(r.st("r_q8") >> 8) <= lim * 16


def test_shaper_step_overshoot_below_one_a():
  # Linear part has real poles 0.940 and 0.894 (no overshoot); rtz rounding of the damping term leaves < 1 A.
  r = Rig(speed_raw=120)
  r.arm_and_drive(2, tgt=0)
  r.standby(0)
  ref = r.ref
  ref.set("steering", 1)
  ref.set("r_q8", 0)
  ref.set("v_q8", 0)
  ref._lim = 100000
  rs = []
  for _ in range(200):
    ref.stage_shaper(800)
    rs.append(ref.st("r_q8"))
  assert max(rs) <= 801 * 256 and abs(rs[-1] - 800 * 256) < 256
  assert all(b >= a for a, b in zip(rs[:150], rs[1:150]))


# ---- authority, fade ----------------------------------------------------------------------------------------------------
def test_authority_ramp_and_fade_advance():
  r = Rig(fade_state=1, fade_gain=100, fade_integ=1000)
  r.latch_ref()
  r.standby(0)
  o = r.standby(0)
  assert o["fade_gain"] == 100 and o["fade_integ"] == 1000           # STANDBY never touches the fade
  gs = []
  for k in range(90):
    # revision 2.4: stock moves the fade to state 2 (full) once the cave forced it, as fade_sm does; a fade held in
    # state 1 below full under a steering cave is the gap witness (only lkas_reset_ctrl produces it)
    o = r.drive(0) if k == 0 else r.drive(0, fade_state=2, fade_gain=C.FADE_FULL_GAIN, fade_integ=C.FADE_FULL_INTEG)
    gs.append(r.st("g_auth"))
  assert gs[83] < C.Q16 and gs[84] == C.Q16
  assert o["fade_gain"] == C.FADE_FULL_GAIN and o["fade_integ"] == C.FADE_FULL_INTEG


def test_fade_untouched_when_state_not_1():
  r = Rig(fade_state=2, fade_gain=0x123, fade_integ=0x456)
  o = r.arm_and_drive(50)
  assert o["fade_gain"] == 0x123 and o["fade_integ"] == 0x456
  assert {a for a, _ in o["writes"]} - set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)) == {C.SLOT}


# ---- law -------------------------------------------------------------------------------------------------------------
def test_law_gt_shape():
  ref = A.AngleRef()
  cv = C.cal_values()
  assert ref.law_gt(0) == C.Q16 and ref.law_gt(cv["law_t0"]) == C.Q16
  assert ref.law_gt(cv["law_t1"]) == cv["law_shelf_q16"] == ref.law_gt(cv["law_t2"])
  assert ref.law_gt(cv["law_t3"]) == cv["law_floor_q16"] == ref.law_gt(5000)
  last = C.Q16
  for t in range(0, 1000):
    g = ref.law_gt(t)
    assert g <= last
    last = g


def test_law_latch_after_13_ticks_and_release_after_50():
  r = Rig()
  r.arm_and_drive(100, tgt=0)
  hi = C.cal_values()["law_hi"]
  for i in range(12):
    r.drive(0, drv_raw=hi + 1)
    assert r.st("law_latched") == 0
  o = r.drive(0, drv_raw=-(hi + 1))
  assert r.st("law_latched") == 1 and o["reason"] == C.R_AUTHORITY_ZERO and o["slot"] == 0
  for i in range(49):
    o = r.drive(0, drv_raw=0)
    assert r.st("law_latched") == 1
  o = r.drive(0, drv_raw=0)
  assert r.st("law_latched") == 0


def test_law_latch_pins_reference_to_wheel():
  r = Rig()
  r.arm_and_drive(100, tgt=100)
  hi = C.cal_values()["law_hi"]
  for _ in range(13):
    r.drive(100, drv_raw=hi + 50, m_rel=-80)
  assert r.st("law_latched") == 1
  assert r.st("r_q8") == (80 - r.st("ref_m16")) * 10 * 256 and r.st("v_q8") == 0 and r.st("i_q16") == 0


# ---- output ----------------------------------------------------------------------------------------------------------
def test_output_scaling_and_sign():
  r = Rig(G=344)
  r.arm_and_drive(100)
  ref = r.ref
  ref.set("slot_consumed", 0)
  ref.set("rl_slot", 30000)
  s = ref.stage_output(1000, C.Q16, C.Q16, 0)
  # D 1000 x 25 % = 250 output units -> slot -250 * 1024 / 344 (native sign)
  assert s == -A.rtz(250 * A.recip24(344), 14) and abs(s + 250 * 1024 / 344) < 1.5


def test_taper_outward_only():
  r = Rig()
  ref = r.ref
  cv = C.cal_values()
  z = cv["taper_zero_a"]
  assert ref.taper(0) == C.Q16 and ref.taper(z) == 0 and ref.taper(-z - 5) == 0
  assert 0 < ref.taper(z - 3000) < C.Q16
  r.arm_and_drive(10)
  ref.set("slot_consumed", 0)
  ref.set("rl_slot", 30000)
  assert ref.stage_output(1000, C.Q16, 0, z) == 0                # outward at the zero point: nothing
  assert ref.stage_output(-1000, C.Q16, 0, z) != 0               # back toward centre: untapered


# ---- telemetry -------------------------------------------------------------------------------------------------------
def test_telemetry_cadence_and_checksums():
  r = Rig()
  r.latch_ref()
  pend, pages = [], []
  for _ in range(18):
    o = r.standby(0)
    pend.append(o["tx_pending"])
    if o["tx_pending"] & 1:
      assert A.decode_fast(o["tx_fast"])["chk_ok"]
    if o["tx_pending"] & 2:
      d = A.decode_slow(o["tx_slow"])
      assert d["chk_ok"] and d["layout"] == C.LAYOUT_VERSION
      pages.append(d["page"])
      if d["page"] == C.PAGE_IDENT:
        assert d["build"] == C.BUILD_ID
  assert [p & 1 for p in pend] == [1, 0, 0] * 6
  assert [p >> 1 for p in pend] == [1, 0, 0] * 6          # layout 2: 0x6B3 at the 0x6B2 rate
  # revision 2.2: a restart starts with CTR_RESTART_FRAMES IDENT pages (counter 0), then PAGE_SEQ from its start
  assert pages == [C.PAGE_IDENT] * C.CTR_RESTART_FRAMES + list(C.PAGE_SEQ[:6 - C.CTR_RESTART_FRAMES])


def test_no_telemetry_in_stock_mode():
  r = Rig()
  for i in range(30):
    o = r.tick(A.torque_frame(r.nctr(), 0x900))
    assert o["tx_pending"] == 0 and not o["slot_written"]


# ---- call gaps ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ov", [dict(lk_torque_on=0, fade_state=0), dict(lk_torque_on=2, fade_state=0),
                                dict(lk_torque_on=0, fade_state=0, buzz=0)])
def test_predicted_gap_resets_to_stock_mode(ov):
  r = Rig()
  r.arm_and_drive(100, tgt=30)
  o = r.drive(30, **ov)                                  # last cave tick before a gap
  assert o["reason"] == C.R_STOCK_INHIBIT and o["slot"] == 0
  assert r.st("mode_class") == 0 and r.st("armed") == 0 and r.st("last_ctr") == 0xFF
  assert r.st("slot_consumed") == 0 and r.st("since_good") == 0
  for _ in range(500):                                   # gap: frames keep arriving, cave not called
    r.tick(A.angle_frame(r.nctr(), C.MODE_DRIVE, 3000), called=False)
  o = r.drive(30)                                        # re-entry with DRIVE frames: never steers
  assert o["reason"] == C.R_MODE_SWITCH_PENDING and o["slot"] == 0
  r.standby(30)
  assert r.drive(30)["reason"] == C.R_STEERING


@pytest.mark.parametrize("ov", [dict(lk_torque_on=1, fade_state=0), dict(lk_torque_on=0, fade_state=3),
                                dict(lk_torque_on=0, fade_state=0, buzz=1)])
def test_no_gap_predicted_when_path_stays_on(ov):
  r = Rig()
  r.arm_and_drive(50)
  o = r.drive(0, **ov)
  assert r.st("armed") == 1 and o["reason"] == C.R_STEERING


def test_reentry_tick_with_good_frame_is_silent_until_marker():
  r = Rig()
  r.arm_and_drive(50, tgt=30)
  r.drive(30, lk_torque_on=0, fade_state=0)
  r.tick(A.torque_frame(r.nctr(), 0x900), called=False)
  o = r.tick(A.torque_frame(r.nctr(), 0x900))
  assert not o["slot_written"] and o["mode_class"] == 0


# ---- release rate ------------------------------------------------------------------------------------------------
def test_release_rate_ramps_down_without_sign_change():
  r = Rig(cal={"rl_release_d": 4, "d_max": 862, "kpi_q16": [4 * C.Q16] * C.N_SPD, "global_scale_q16": C.Q16}, speed_raw=20)
  r.arm_and_drive(300, tgt=300)
  s0 = r.last["slot"]
  assert s0 < -100
  rr = r.st("rl_rel_slot")
  assert rr == A.rtz(4 * A.recip24(344) + (1 << 14) - 1, 14)       # rounded up (revision 2)
  prev = s0
  for k in range(1000):
    o = r.standby(300)
    assert o["slot"] == min(0, prev + rr)
    prev = o["slot"]
    if prev == 0:
      break
  assert k + 1 == -(s0 // rr) or k + 1 == (-s0 + rr - 1) // rr


def test_release_rate_on_law_latch():
  r = Rig(cal={"rl_release_d": 4, "d_max": 862, "kpi_q16": [4 * C.Q16] * C.N_SPD, "global_scale_q16": C.Q16}, speed_raw=20)
  r.arm_and_drive(300, tgt=300)
  hi = C.cal_values()["law_hi"]
  for _ in range(13):
    o = r.drive(300, drv_raw=hi + 1)
  assert o["reason"] == C.R_AUTHORITY_ZERO
  prev = o["slot"]
  o = r.drive(300, drv_raw=hi + 1)
  assert o["slot"] == min(0, prev + r.st("rl_rel_slot"))


def test_release_instant_by_default_and_on_cal_invalid():
  r = Rig()
  r.arm_and_drive(100, tgt=30)
  assert r.standby(30)["slot"] == 0
  r2 = Rig(cal={"rl_release_d": 4, "d_max": 862})
  r2.arm_and_drive(100, tgt=30)
  assert r2.drive(30, G=5000)["slot"] == 0          # G out of range: CAL_INVALID, instant
