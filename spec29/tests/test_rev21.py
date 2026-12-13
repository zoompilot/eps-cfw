"""Revision 2.1 (spec amendment 2.1): input snapshot, transmit path and refusals, closing frame, receiver rules,
owner calibration decisions, PD golden; and the attribution of every golden change against the revision 2 vectors
kept in tests/golden/rev2/."""
import json
import os

import pytest

import cal_sources as CS
import negative_controls as NC
import rev21compat as RC
from helpers import Rig
from scenarios import A, C
import scenarios as S

GOLD = os.path.join(os.path.dirname(__file__), "golden")
REV2 = os.path.join(GOLD, "rev2")


def rev2_docs():
  return sorted(f for f in os.listdir(REV2) if f.startswith("ticks_"))


@pytest.fixture
def as_rev21():
  """Revision 2.2 with every 2.2 change switched off (tests/rev21compat.py): the revision 2.1 behaviour these
  attribution tests were written against."""
  with RC.compat():
    yield


def replay_doc(doc, cls=A.AngleRef):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  ref = S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill)
  return S.replay(ref, S.dec_inputs(doc["inputs"]))


class Rev2Telemetry(A.AngleRef):
  """Revision 2.1 with the closing frame switched off (frames on the divider only, as revision 2)."""

  def stage_telemetry(self, force=False):
    if self.st("mode_class") == 0:          # revision 2 never sent in stock mode
      return None
    return A.AngleRef.stage_telemetry(self, False)


def strip_tx(rows):
  return [{k: v for k, v in r.items() if not k.startswith("tx_")} for r in rows]


# ---- attribution against revision 2 ----------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", rev2_docs())
def test_rev2_golden_reproduced_exactly_without_the_two_wire_changes(fn, as_rev21, monkeypatch):
  """With BUILD_ID back at 0x02 and the closing frame off, revision 2.1 reproduces every revision 2 golden byte for
  byte (reason, slot, stock writes and both telemetry frames on every tick). The revision 2 first-drive vectors replay
  on cal_low_authority, which holds exactly the revision 2 cal_first_drive values (same cal_id 0x17F3). So the input
  snapshot and the transmit model change nothing, and the closing frame and BUILD_ID are the only wire changes."""
  doc = json.load(open(os.path.join(REV2, fn)))
  monkeypatch.setattr(C, "BUILD_ID", 0x02)
  assert replay_doc(doc, Rev2Telemetry) == doc["expect"]


@pytest.mark.parametrize("fn", rev2_docs())
def test_rev2_control_path_unchanged(fn, as_rev21):
  """Under the full revision 2.1, reason, slot and stock writes equal revision 2 on every tick of every vector."""
  doc = json.load(open(os.path.join(REV2, fn)))
  assert strip_tx(replay_doc(doc)) == strip_tx(doc["expect"])


def closing_summary(monkeypatch):
  """Per revision 2 vector: ticks whose telemetry differs once the closing frame is on (BUILD_ID held at 0x02), and
  the number of closing frames sent off the divider."""
  monkeypatch.setattr(C, "BUILD_ID", 0x02)
  out = {}
  for fn in rev2_docs():
    doc = json.load(open(os.path.join(REV2, fn)))
    got = replay_doc(doc)
    diff = sum(1 for a, b in zip(got, doc["expect"]) if a != b)
    extra = sum(1 for a, b in zip(got, doc["expect"]) if "tx_6b2" in a and "tx_6b2" not in b)
    out[fn] = (diff, extra)
  return out


def test_closing_frame_changes_are_the_ones_listed(as_rev21, monkeypatch):
  s = closing_summary(monkeypatch)
  print("revision 2 vectors, (ticks with other telemetry, closing frames off the divider):", s)
  changed = {k for k, (d, _) in s.items() if d}
  assert changed == CLOSING_CHANGED, changed
  assert all(e > 0 for k, (d, e) in s.items() if d)        # every change starts with a closing frame


CLOSING_CHANGED = {"ticks_faults.json", "ticks_gaps.json", "ticks_gaps_release.json", "ticks_law_and_inhibit.json"}


def test_gaps_golden_now_closes_with_armed_zero():
  """The case opendbc_port REPORT_layout2 4.3 found: revision 2 sent ARMED = 1 on tick 99 and nothing on the
  disarming tick 100. Revision 2.1 sends a frame on tick 100 with ARMED = 0 and reason STOCK_INHIBIT."""
  old = json.load(open(os.path.join(REV2, "ticks_gaps.json")))["expect"]
  new = json.load(open(os.path.join(GOLD, "ticks_gaps.json")))["expect"]
  assert A.decode_fast(bytes.fromhex(old[99]["tx_6b2"]))["armed"] == 1 and "tx_6b2" not in old[100]
  f = A.decode_fast(bytes.fromhex(new[100]["tx_6b2"]))
  assert f["armed"] == 0 and f["reason"] == C.R_STOCK_INHIBIT and new[101] == {"called": False}


# ---- input snapshot (item 1) -----------------------------------------------------------------------------------------
def test_snapshot_is_the_firmware_tick_in():
  """29 stock words (2.1's 27 + revision 2.2's 0xFFF8A13A and 0xFFF8A168 appended), the fields of the firmware's
  struct tick_in in its order (cave/cave.h, v_raw etc. derived)."""
  n = len(A.SNAPSHOT)
  assert n in (29, 33, 36, 37) and len(set(A.SNAPSHOT)) == n         # 2.5: + the seed block magic and count pair
  assert A.SNAPSHOT[0] == (C.P_RX, "u8") and A.SNAPSHOT[26] == (C.MOTOR_CMD, "s16")
  assert A.SNAPSHOT[27:29] == ((C.SPEED_TARGET, "s16"), (C.SPEED_BAD, "u8"))
  if n == 33:                         # revision 2.4: the gap detector's words and the fade gain, appended
    assert A.SNAPSHOT[29:] == ((C.TICK_T0, "u16"), (C.TICK_C50, "u16"), (C.FADE_GAIN, "s16"), (C.CRC_PTR_B, "u32"))


def test_interrupt_after_entry_changes_nothing():
  assert NC.detect_snapshot(A.AngleRef) == []
  assert NC.detect_snapshot(NC.LiveReads) == ["probe:input_snapshot"]


def test_a_read_outside_the_snapshot_is_a_spec_bug():
  class ReadsFadeGain(A.AngleRef):
    def stage_authority(self):
      self.rd(C.FADE_INTEG, "s32")      # revision 2.4: FADE_GAIN is in the snapshot now; the integrator is not
  r = Rig(ReadsFadeGain)
  r.latch_ref()
  r.standby(0)
  with pytest.raises(KeyError):
    r.drive(0)


# ---- closing frame (item 3) ------------------------------------------------------------------------------------------
def steer_rig(**inp):
  r = Rig(**inp)
  r.arm_and_drive(40, tgt=0)
  while r.st("tx_c3") != 1:                 # next tick is NOT a divider tick
    r.drive(0)
  return r


def test_closing_frame_on_a_predicted_gap():
  r = steer_rig()
  last = r.st("ctr_fast")
  o = r.drive(0, lk_torque_on=0, fade_state=0)
  f, sl = A.decode_fast(o["tx_fast"]), A.decode_slow(o["tx_slow"])
  assert o["tx_pending"] == 3 and f["armed"] == 0 and f["reason"] == C.R_STOCK_INHIBIT and f["running"] == 0
  assert f["ctr"] == sl["ctr"] == last % 15 + 1                # an ordinary continuous frame


def test_closing_frame_on_an_inhibit_then_divider_restarts():
  r = steer_rig()
  o = r.drive(0, lk_state=5)
  f = A.decode_fast(o["tx_fast"])
  assert o["tx_pending"] == 3 and f["armed"] == 0 and f["reason"] == C.R_STOCK_INHIBIT
  gaps = [r.drive(0, lk_state=5)["tx_pending"] for _ in range(6)]
  assert gaps == [0, 0, 3, 0, 0, 3]                            # next periodic frame 3 ticks after the closing one


def test_closing_frame_on_a_fault():
  r = steer_rig()
  o = r.tick(A.angle_frame(r.nctr(), 3, 0))                    # protocol fault
  f = A.decode_fast(o["tx_fast"])
  assert o["tx_pending"] == 3 and f["fault"] == 1 and f["armed"] == 0 and f["reason"] == C.R_PROTOCOL


def test_closing_frame_when_a_torque_frame_ends_angle_mode():
  r = steer_rig()
  o = r.tick(A.torque_frame(r.nctr(), 0x900))
  f = A.decode_fast(o["tx_fast"])
  assert o["tx_pending"] == 3 and f["armed"] == 0 and f["reason"] == C.R_NO_REQUEST and o["writes"] == [
    w for w in o["writes"] if C.STATE_BASE <= w[0] < C.STATE_BASE + C.STATE_SIZE]
  assert all(r.tick(A.torque_frame(r.nctr(), 0x900))["tx_pending"] == 0 for _ in range(20))


def test_no_closing_frame_when_nothing_was_armed():
  r = Rig()
  r.latch_ref()
  for _ in range(30):
    o = r.tick(A.torque_frame(r.nctr(), 0x900), lk_torque_on=0 if _ == 29 else 1, fade_state=0 if _ == 29 else 2)
    assert o["tx_pending"] == 0


def test_closing_frame_property_catches_the_revision2_behaviour():
  assert "property:call_gaps" in NC.detect_gaps(NC.NoClosingFrame)
  assert not NC.detect_gaps(A.AngleRef)


# ---- receiver rules (item 4) and refused transmits (items 2, 6) ------------------------------------------------------
class Receiver:
  """The receiver contract of protocol_m1.md 3 (revision 2.1 wording; panda implements it): counter 0 starts a
  sequence and is never fresh alone; a jumped frame (and the first counter ever seen) counts for nothing, two
  continuous frames after it are needed; DRIVE only while the latest such 0x6B2 shows ARMED, REF_LATCHED, no FAULT."""

  def __init__(self):
    self.prev, self.streak, self.ok = None, 0, False

  def frame(self, b):
    f = A.decode_fast(b)
    if not f["chk_ok"]:
      return self.ok
    c = f["ctr"]
    if c == C.CTR_RESTART:
      self.streak = 1
    elif self.prev is not None and c == self.prev % 15 + 1:
      self.streak = min(self.streak + 1, 2)
    else:
      self.streak = 0
    self.prev = c
    self.ok = bool(f["armed"] and f["ref_latched"] and not f["fault"] and self.streak >= 2)
    return self.ok


def bus(rows):
  """[(tick, 0x6B2 bytes)] actually on the bus: handed to can_transmit and not refused."""
  return [(t, bytes.fromhex(r["tx_6b2"])) for t, r in enumerate(rows)
          if "tx_6b2" in r and C.TX_HANDLE_FAST not in r.get("tx_refused", [])]


def test_refused_transmit_leaves_the_control_path_unchanged():
  """Revision 2.5.4 (was "changes no cave state" up to 2.5.3): a refused frame changes no control record; only a 0x6B2
  refused as busy hands its counter and page back (tests/test_rev254.py has those ticks one by one)."""
  doc = json.load(open(os.path.join(GOLD, "ticks_tx_refused.json")))
  plain = [{k: v for k, v in i.items() if k not in ("tx_refuse", "tx_pend_fast", "tx_pend_slow")}
           for i in S.dec_inputs(doc["inputs"])]
  base = S.replay(S.make_ref(), plain)
  strip = lambda rows: [{k: v for k, v in r.items() if not k.startswith("tx_")} for r in rows]  # noqa: E731
  assert strip(doc["expect"]) == strip(base)
  refused = [r["tx_refused"] for r in doc["expect"] if "tx_refused" in r]
  assert [C.TX_HANDLE_FAST] in refused and [C.TX_HANDLE_SLOW] in refused and [2, 1] in refused
  assert NC.detect_golden(NC.TxRefusalChangesState) == ["golden:tx_refused"]


def test_receiver_sees_a_refused_frame_as_a_jump():
  """A 0x6B2 refused with its mailbox free (tick 120: offline or group off, so no hand-back) is a jump on the wire."""
  doc = json.load(open(os.path.join(GOLD, "ticks_tx_refused.json")))
  rows = doc["expect"]
  assert rows[120].get("tx_refused") == [C.TX_HANDLE_FAST] and doc["inputs"][120]["tx_pend_fast"] == 0xFFFF
  rx = Receiver()
  states = [(t, rx.frame(b), A.decode_fast(b)["ctr"]) for t, b in bus(rows)]
  # the first frame after it is a jump: not fresh, then fresh again after two more
  after = [s for s in states if s[0] > 120][:3]
  assert [ok for _, ok, _ in after] == [False, False, True], after
  # both counter-0 frames of the run were refused (ticks 0, 3), so the first frame on the bus is counter 1: the first
  # counter ever seen only seeds the sequence, never fresh
  assert states[0][2] == 1 and not states[0][1]


def test_receiver_never_fresh_after_the_closing_frame():
  for name in ("gaps", "gaps_release", "faults", "law_and_inhibit"):
    rows = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))["expect"]
    rx = Receiver()
    ok = False
    for t, r in enumerate(rows):
      if not r.get("called", True):
        assert not ok, (name, t)
      if "tx_6b2" in r:
        ok = rx.frame(bytes.fromhex(r["tx_6b2"]))


# ---- calibrations (item 5) --------------------------------------------------------------------------------------------
def test_first_drive_refused_only_for_the_lock_angle():
  """Revision 2.5: the lock is settled (owner 2026-12-07); cal_first_drive is now refused only on seed_n (the 125-tick
  engage wait is the lead's default for it, confirmed by the owner only inside the r5 sets)."""
  cal = CS.load("cal_first_drive")
  assert C.car_refusals(cal) == [("owner confirmation pending", ["seed_n"])]
  with pytest.raises(ValueError, match=r"^owner confirmation pending: seed_n$"):
    C.serialise_cal(cal, for_car=True)
  assert not any(cal["_tags"][k].startswith(C.OPEN) for k in ("lock_a", "cap_a", "taper_zero_a"))


def test_first_drive_owner_values():
  cal = CS.load("cal_first_drive")
  assert (cal["d_max"], cal["global_scale_q16"], cal["rl_release_d"], cal["rl_d"]) == (C.STOCK_OUT_CLAMP, C.Q16, 8, 5)
  for k in ("d_max", "global_scale_q16", "rl_release_d", "rl_d"):
    assert "[owner 2026-12-05]" in cal["_tags"][k] and C.PENDING_OWNER not in cal["_tags"][k]
  assert all("owner accepted 2026-12-05" in cal["_tags"][k] for k in cal["_tags"] if k.startswith("law_"))
  assert C.release_bound_ticks(cal) == 232 <= C.RELEASE_BOUND_TICKS
  # rl_release_d 4 at this authority breaks the bound (the owner's reason for 8)
  ov = {k: v for k, v in cal.items() if k in C.CAL_DEFAULT}
  ov["rl_release_d"] = 4
  with pytest.raises(ValueError, match="release"):
    C.validate_cal(C.cal_values(ov))


def test_low_authority_is_test_only_and_is_the_revision2_first_drive():
  cal = CS.load("cal_low_authority")
  assert (cal["d_max"], cal["rl_release_d"]) == (552, 4)
  assert ("test calibration", ["d_max", "rl_release_d"]) in C.car_refusals(cal)
  with RC.compat():                                                  # 2.1 layout and rows: revision 2's CAL_ID
    assert RC.legacy_cal_id(C.serialise_cal(CS.load("cal_low_authority"))) == 0x17F3
  assert "cal_first_drive_gain25" not in CS.SOURCES


def test_open_and_test_only_tags_are_refused_by_rule():
  ov = {k: v for k, v in CS.load("cal_first_drive").items() if k in C.CAL_DEFAULT}
  tags = dict(CS.load("cal_first_drive")["_tags"])
  for k in ("lock_a", "cap_a", "taper_zero_a", "seed_n"):
    tags[k] = "[lead] chosen for this test only"
  assert C.car_refusals(C.cal_values(ov, tags=tags)) == []
  tags["rej_max"] = C.TEST_ONLY + " x"
  assert C.car_refusals(C.cal_values(ov, tags=tags)) == [("test calibration", ["rej_max"])]
  tags["rej_max"] = "[open] x"
  assert C.car_refusals(C.cal_values(ov, tags=tags)) == [("open", ["rej_max"])]


# ---- PD golden (item 6) -----------------------------------------------------------------------------------------------
def test_pd_golden_steers_on_the_pd_structure():
  doc = json.load(open(os.path.join(GOLD, "ticks_pd_loop.json")))
  assert doc["cal_overrides"] == {"flags": C.FLAG_LOOP_PD}
  steer = [r for r in doc["expect"] if r.get("reason") == C.R_STEERING]
  assert len(steer) > 150 and any(r["slot"] for r in steer)
  cascade = S.replay(S.make_ref(cal_overrides={"flags": 0}), S.dec_inputs(doc["inputs"]))
  assert strip_tx(cascade) != strip_tx(doc["expect"])     # a build that ignored the flag fails this vector
