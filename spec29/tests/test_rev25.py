"""Revision 2.5 (draft): the engage-seed routine (engage_seed.py, second hook on literal 0x48C00), the permit pair,
calibration v6 (seed_n), lock 484 / cap 470, the CALL_GAP disarm (car-port finding 1), the named inert release bound,
the control rev5 calibrations; and the proof that with the new feature unused 2.5 equals 2.4 tick for tick
(tests/rev24compat.py, vectors in tests/golden/rev24/)."""
import contextlib
import json
import os

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import engage_seed as ES
import lkas_model as L
import proof_scenarios as PS
import rev24compat as R24
import seed_scenarios as SS
from scenarios import A, C
import scenarios as S

HERE = os.path.dirname(os.path.abspath(__file__))
GOLD = os.path.join(HERE, "golden")
REV24 = os.path.join(GOLD, "rev24")


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def rev24_docs():
  return sorted(f for f in os.listdir(REV24) if f.startswith("ticks_"))


def replay_doc(doc):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def ctl(rows):
  return [(r.get("reason"), r.get("slot"), r.get("stock_writes")) for r in rows]


# ---- 24-compat: with the new feature unused, 2.5 = 2.4 tick for tick ---------------------------------------------------
@pytest.mark.parametrize("fn", rev24_docs())
def test_rev24_golden_reproduced_with_every_change_off(fn):
  doc = load(fn, REV24)
  with R24.compat():
    assert replay_doc(doc) == doc["expect"]


# Which 2.5 change may alter which 2.4 vector, and how. "wire" (BUILD 0x07), "lock" (cal_id) and "calv6" (layout,
# cal_id) change IDENT bytes only. "gaparm" changes control on the gap vectors: ARMED 0 on a CALL_GAP frame and the
# reason of the next call (MODE_SWITCH_PENDING -> NO_REQUEST: the STANDBY on the gap call no longer arms).
INTENDED_CTL = {"gaparm": {"alias50", "pathb_gap", "unpred_gap"}, "scrub": {"cal_flip"}}
BYTES_ONLY = {"wire", "lock", "calv6", "gaparm", "scrub"}
NO_EFFECT = {"permit", "seedtele", "block", "caltotal"}


def attribution():
  out = {}
  for ch in R24.CHANGES:
    diffs = {}
    for fn in rev24_docs():
      doc = load(fn, REV24)
      with R24.compat((ch,)):
        got = replay_doc(doc)
      a = sum(x != y for x, y in zip(ctl(got), ctl(doc["expect"])))
      b = sum(x != y for x, y in zip(got, doc["expect"]))
      if a or b:
        diffs[fn[6:-5]] = (a, b)
    out[ch] = diffs
  return out


def test_attribution_against_rev24():
  att = attribution()
  for ch in NO_EFFECT:
    assert att[ch] == {}, ch                       # unused seed: the permit pair and its telemetry byte change nothing
  for ch, diffs in att.items():
    ctl_changed = {v for v, (a, _) in diffs.items() if a}
    assert ctl_changed <= INTENDED_CTL.get(ch, set()), (ch, ctl_changed)
    assert ch in BYTES_ONLY or not diffs, ch
  assert {v for v, (a, _) in att["gaparm"].items() if a} == INTENDED_CTL["gaparm"]


def test_all_changes_on_is_rev25():
  """All switches on = the 2.5 code: every 2.5 golden (tests/golden/rev25/, BUILD 0x07; revision 2.5.1 moved the
  current goldens to BUILD 0x08) reproduces inside compat(CHANGES)."""
  rev25 = os.path.join(GOLD, "rev25")
  for fn in sorted(f for f in os.listdir(rev25) if f.startswith("ticks_")):
    doc = load(fn, rev25)
    with R24.compat(R24.CHANGES):
      assert replay_doc(doc) == doc["expect"], fn


def test_gap_frame_disarmed():
  """Car-port finding 1: every reason-12 0x6B2 shows ARMED 0 (2.4: alias50 t 200 / 670 and stress showed 1)."""
  n = 0
  for fn in sorted(f for f in os.listdir(GOLD) if f.startswith("ticks_")):
    for r in load(fn)["expect"]:
      if r.get("reason") == C.R_CALL_GAP and "tx_6b2" in r:
        f = A.decode_fast(bytes.fromhex(r["tx_6b2"]))
        assert f["armed"] == 0 and f["ctr"] == 0, fn
        n += 1
  assert n > 100


def cal_o(cal):
  return dict(CS.overrides(cal)[0]) if isinstance(cal, str) else dict(CS.overrides(cal[0])[0], **cal[1])


def cal_n(cal):
  return cal_o(cal)["seed_n"]


# ---- the seed goldens --------------------------------------------------------------------------------------------------
def seed_docs():
  return sorted(f for f in os.listdir(GOLD) if f.startswith("seed_"))


@pytest.mark.parametrize("fn", seed_docs())
def test_seed_golden(fn):
  doc = load(fn)
  assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


def test_seed_goldens_cover():
  assert {f[5:-5] for f in seed_docs()} == set(SS.SEED_SCENARIOS)


EXPECT_SEEDS = {"stop_go_125": 1, "stop_go_25": 1, "stop_go_off": 0, "long_stop": 1, "override_exit": 0,
                "first_ignition": 0, "stock_frames": 0, "flap_125": 5, "flap_25": 5, "f211": 2, "speed_bad": 1,
                "cal_corrupt": 0, "stop_then_override": 1, "block_flip": 0}


def test_seed_golden_outcomes():
  for name, n in EXPECT_SEEDS.items():
    doc = load(f"seed_{name}.json")
    wrote = [r["wrote"] for r in doc["expect"] if r["wrote"] is not None]
    assert len(wrote) == n, name
    seed_n = cal_n(doc["cal"])
    assert all(w == C.DEB_LIMIT - seed_n for w in wrote), name
    for r in doc["expect"]:
      assert "seed_writes" not in r or r["seed_writes"] == [f"0x{C.DEB_CTR:08X}"], name
      assert set(r.get("stock_writes", ())) <= {f"0x{C.FADE_GAIN:08X}", f"0x{C.FADE_INTEG:08X}"}, name


def test_stock_frames_identity():
  """With stock (torque) frames only the routine writes nothing, ever, and the run equals the routine-absent run on every
  stock word (the stock literal back in place)."""
  fn, _ = SS.SEED_SCENARIOS["stock_frames"]
  _, recs = fn()
  assert all(r["seed"]["wrote"] is None and r["seed"]["writes"] == [] for r in recs)
  prof, n = SS.stop_go(200, 1000)
  _, recs0 = L.run("cal_first_drive", n, prof, torque_frames=True, seed_on=False)
  key = lambda rs: [(r["lk"], r["ctr"], r["gain"], r["called"], r["reason"], r["slot"]) for r in rs]
  assert key(recs) == key(recs0)


# ---- closed-loop properties ----------------------------------------------------------------------------------------------
def gate_runs_ok(recs, n):
  """Every 3 -> 4 transition follows at least n consecutive qualifying gate ticks (the 4-tick included)."""
  bad = []
  for i, r in enumerate(recs):
    if r["lk"] == 4 and (i == 0 or recs[i - 1]["lk"] == 3):
      k = 0
      while i - k >= 0 and recs[i - k]["q"]:
        k += 1
      if k < n:
        bad.append((r["t"], k))
  return bad


def flap_delivered_ok(recs):
  """In the flap runs: no CALL_GAP; the delivered magnitude never rises faster than the rate limit (in slot units at
  G = 344, +1 for the fade rounding). Returns the largest rise."""
  assert not any(r["reason"] == C.R_CALL_GAP for r in recs)
  rises = [abs(b["delivered"]) - abs(a["delivered"]) for a, b in zip(recs, recs[1:]) if a["called"] and b["called"]]
  return max(rises)


@pytest.mark.parametrize("name", ["stop_go_125", "stop_go_25", "long_stop", "flap_125", "flap_25", "f211", "speed_bad"])
def test_gate_never_shorter_than_n(name):
  fn, cal = SS.SEED_SCENARIOS[name]
  _, recs = fn()
  n = cal_n(cal)
  assert gate_runs_ok(recs, n) == []
  seeds = [r["t"] for r in recs if r["seed"]["wrote"] is not None]
  st4 = [r["t"] for i, r in enumerate(recs) if r["lk"] == 4 and recs[i - 1]["lk"] == 3]
  if name in ("stop_go_125", "stop_go_25", "long_stop", "flap_125", "flap_25"):
    assert [t + n - 1 for t in seeds] == st4                       # flag on the N-th qualifying tick, seed tick = 1st


@pytest.mark.parametrize("name", ["flap_125", "flap_25"])
def test_flap_reentry_no_step(name):
  """6 -> 3 -> 6 inside the fade tail. openpilot releases lateral below 0.3 m/s and state 3 disarms the cave, so at every
  re-entry the delivered output is already 0 and stays 0 until a DRIVE is accepted again; after that it rises at the
  rate limit only."""
  fn, cal = SS.SEED_SCENARIOS[name]
  _, recs = fn()
  cal_v = C.cal_values(cal_o(cal))
  rl_slot = -(-cal_v["rl_d"] * 1024 // 344)
  assert flap_delivered_ok(recs) <= rl_slot + 1
  reentries = [r["t"] for i, r in enumerate(recs) if r["lk"] == 6 and recs[i - 1]["lk"] == 4]
  assert len(reentries) == 5
  for t in reentries:
    assert 0 < recs[t]["gain"] < C.FADE_FULL_GAIN                       # re-entry inside the fade tail
    assert recs[t - 1]["delivered"] == recs[t]["delivered"] == 0
    d = L.first(recs, lambda r: r["frame_mode"] == C.MODE_DRIVE, t)
    assert all(r["delivered"] == 0 for r in recs[t:d])


# ---- fallback: any failure, corruption or doubt gives the stock 750 ------------------------------------------------------
BASE = (SS.T25, 200, 300)          # N = 25: the shortest debounce, the most sensitive case


def _run(events):
  cal, stop, after = BASE
  prof, n = SS.stop_go(stop, after)
  return L.run(cal, n, prof, events=events)


@pytest.fixture(scope="module")
def base_run():
  _, recs = _run(None)
  ts = next(r["t"] for r in recs if r["seed"]["wrote"] is not None)
  return recs, ts


REDUNDANT = {C.STATE_BASE + C.STATE_FIELDS["magic"][0], C.STATE_BASE + C.STATE_FIELDS["permit"][0],
             C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0]}


def flip_cases():
  for a, k in ES.SEED_SNAPSHOT:
    for b in range({"u8": 8, "u16": 16, "u32": 32}[k]):
      yield ("read", a, k, 1 << b)
  for b in range(16):
    yield ("r14", None, None, 1 << b)


def test_read_flips_at_the_seed_tick(base_run):
  """Every bit of every word the routine reads, flipped in its read on the seed tick (and on the tick before):
  - the gate is never shorter than N, and the routine's only write is DEB_CTR = 750 - N;
  - a flip of a redundant word (main magic, permit pair) never seeds;
  - no flip makes the routine write on a tick where the unflipped routine did not, except flips of a word the gate
    re-checks itself (state, the 0x211 bytes, the speed register: the gate zeroes the counter on the same tick) or of a
    single stock word that has no redundancy (SPEED_BAD, the 0x243 parse words, TICK_C50): those are listed."""
  recs0, ts = base_run
  n = 25
  counts = {"cases": 0, "no_seed": 0, "seed": 0, "extra_write": 0}
  extra = set()
  for kind, a, k, x in flip_cases():
    for t in (ts, ts - 1):
      ev = (lambda tt, a=a, k=k, x=x, t=t: {"seed_flip": (a, k, x)} if tt == t else None) if kind == "read" else \
           (lambda tt, x=x, t=t: {"r14_xor": x} if tt == t else None)
      _, recs = _run(ev)
      counts["cases"] += 1
      assert gate_runs_ok(recs, n) == []
      for r in recs:
        assert r["seed"]["writes"] in ([], [(C.DEB_CTR, 2)])
        assert r["seed"]["wrote"] in (None, C.DEB_LIMIT - n)
      w = recs[t]["seed"]["wrote"]
      if a in REDUNDANT:
        assert w is None
      if w is None:
        counts["no_seed"] += 1
      else:
        counts["seed"] += 1
        if recs0[t]["seed"]["wrote"] is None:
          counts["extra_write"] += 1
          extra.add(a if a is not None else "r14")
  allowed = {C.LK_STATE, *C.F211, C.SPEED_BAD, C.DEB_CTR, C.P_RX, C.P_ERR, C.P_CTR, C.P_PC, C.P_REQ, C.P_P8, "r14"}
  assert extra <= allowed, extra
  test_read_flips_at_the_seed_tick.counts = counts


def test_flash_flips_never_seed():
  """Every bit of seed_n and seed_n_cmp in flash flipped before the stop: no seed on any later tick (pair broken, or the
  block sum fails and the permit falls with CAL_INVALID)."""
  off = C.CAL_OFFSETS["seed_n"][0]
  cases = 0
  for byte in range(off, off + 4):
    for b in range(8):
      _, recs = _run(lambda t, byte=byte, b=b: {"cal_poke": [[byte, 1 << b]]} if t == SS.PRE + SS.DECEL + 50 else None)
      assert all(r["seed"]["wrote"] is None for r in recs[SS.PRE + SS.DECEL + 50:])
      assert gate_runs_ok(recs, C.DEB_LIMIT) == []
      cases += 1
  assert cases == 32


def test_own_block_flips_never_seed():
  """Every bit of the routine's block (0x1C bytes used) flipped during the stop: the block re-initialises (pair or magic
  broken) and, the stop latch lost, no seed follows: the stock 750. Bits of unused bytes change nothing."""
  cases = seeded = 0
  for off in range(C.SEED_USED):
    for b in range(8):
      _, recs = _run(lambda t, off=off, b=b: {"seed_poke": [[off, 1 << b]]} if t == SS.PRE + SS.DECEL + 100 else None)
      ws = [r["t"] for r in recs if r["seed"]["wrote"] is not None]
      assert gate_runs_ok(recs, 25) == []
      if ws:
        seeded += 1
      cases += 1
  assert cases == 8 * C.SEED_USED and seeded == 0


def test_main_block_flip_of_permit_drops_seed(base_run):
  """A RAM flip of either permit word on the seed tick (before the routine runs): no seed that tick; the main cave
  rewrites the pair at the end of its call, so the routine may seed one tick later, still never below N."""
  _, ts = base_run
  cases = 0
  for f in ("permit", "permit_cmp"):
    for b in range(16):
      _, recs = _run(lambda t, f=f, b=b: {"poke": [[f, 1 << b]]} if t == ts else None)
      assert recs[ts]["seed"]["wrote"] is None and recs[ts]["seed"]["why"] == "permit"
      assert gate_runs_ok(recs, 25) == []
      cases += 1
  assert cases == 32


# ---- unit: the routine alone -----------------------------------------------------------------------------------------------
def _armed_ref(seed_n=25):
  ref = S.make_ref(cal_overrides=["cal_target_r5", {"seed_n": seed_n}])
  m = ref.mem
  m.wr(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32", C.STATE_MAGIC)
  m.wr(C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16", C.SEED_PERMIT_YES)
  m.wr(C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16", ~C.SEED_PERMIT_YES & 0xFFFF)
  return ref


def _frame(m, ctr, angle=True):
  m.wr(C.P_RX, "u8", C.P_RX_NEW)
  m.wr(C.P_ERR, "u8", 0)
  m.wr(C.P_CTR, "u8", ctr)
  m.wr(C.P_PC, "u8", 0)
  m.wr(C.P_REQ, "u16", C.REQ_ZERO if angle else 0x900)
  m.wr(C.P_P8, "u16", (C.MARKER << 8) | (C.MODE_STANDBY << 6) if angle else 0x800)


class Unit:
  def __init__(self, seed_n=25):
    self.ref = _armed_ref(seed_n)
    self.s = ES.EngageSeed(self.ref)
    self.c50 = 49
    self.ctr = 0

  def call(self, state, speed, frame=True, angle=True, c50_jump=False):
    m = self.ref.mem
    self.c50 = (self.c50 - (2 if c50_jump else 1)) % 50
    m.wr(C.TICK_C50, "u16", self.c50)
    m.wr(C.LK_STATE, "u8", state)
    if frame:
      self.ctr = (self.ctr + 1) % 16
      _frame(m, self.ctr, angle)
    else:
      m.wr(C.P_RX, "u8", 0)
    return self.s.tick(speed)

  def stopped_then(self, frames=8):
    self.call(3, 0)                    # init
    for _ in range(frames):
      self.call(6, 10)
    self.call(6, 0)                    # the drop-out tick: latch
    return self


def test_unit_seed_and_conditions():
  u = Unit().stopped_then()
  assert u.call(3, 2)["wrote"] == C.DEB_LIMIT - 25
  assert u.call(3, 2)["why"] == "counter" or u.s.mem.rd(C.DEB_CTR, "u16") < C.DEB_LIMIT - 25
  u = Unit().stopped_then()
  assert u.call(3, 1)["why"] == "speed"
  assert u.call(4, 2)["why"] == "state"


def test_unit_frames_and_freshness():
  u = Unit().stopped_then(frames=2)
  assert u.call(3, 2)["why"] == "frames"                           # 2 + drop tick + seed tick = 4 good frames < K = 5
  u = Unit().stopped_then()
  for _ in range(C.SEED_FRESH_TICKS):
    u.call(3, 0, frame=False)
  assert u.call(3, 2, frame=False)["why"] == "stale_frames"
  u = Unit().stopped_then()
  u.call(3, 0, angle=False)                                        # one torque frame restarts the count
  assert u.call(3, 2)["why"] == "frames"


def test_unit_continuity():
  u = Unit().stopped_then()
  assert u.call(3, 2, c50_jump=True)["why"] == "frames"            # passes ran without the call: history dropped


def test_unit_latch():
  u = Unit()
  u.call(3, 0)
  for _ in range(8):
    u.call(6, 10)
  assert u.call(3, 2)["why"] == "no_stop"                          # left 6 without the speed drop-out
  u = Unit().stopped_then()
  u.call(6, 3)                                                     # back in 6 rolling: latch cleared
  assert u.call(3, 2)["why"] == "no_stop"


def test_unit_off_and_magic():
  u = Unit(seed_n=750).stopped_then()
  assert u.call(3, 2)["why"] == "counter"                          # 750 = off: never writes
  u = Unit().stopped_then()
  u.ref.mem.wr(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32", 0)
  assert u.call(3, 2)["why"] == "main_magic"


# ---- handshake timing (STANDBY -> DRIVE after a stop) ------------------------------------------------------------------------
def handshake(cal, n, stop):
  prof, ticks = SS.stop_go(stop, 1000)
  _, recs = L.run([cal, {"seed_n": n}], ticks, prof)
  w1 = L.first(recs, lambda r: r["word"] >= 2, SS.PRE + SS.DECEL)
  st6 = L.first(recs, lambda r: r["lk"] == 6, w1)
  drv = L.first(recs, lambda r: r["frame_mode"] == C.MODE_DRIVE, st6)
  tq = L.first(recs, lambda r: r["delivered"] != 0, st6)
  return st6 - w1, drv - w1, tq - w1


HANDSHAKE = {  # (cal, N, stop ticks): (state 6, first DRIVE frame, first torque), ticks from the first 1 km/h tick
  ("cal_first_drive", 25, 200): (25, 40, 47), ("cal_first_drive", 125, 200): (125, 140, 147),
  ("cal_first_drive", 750, 200): (750, 767, 774), ("cal_first_drive", 25, 2700): (25, 47, 54),
  ("cal_first_drive", 125, 2700): (125, 147, 154), ("cal_first_drive", 750, 2700): (750, 772, 779),
  ("cal_target_r5", 25, 200): (25, 40, 40), ("cal_target_r5", 125, 200): (125, 140, 140),
  ("cal_target_r5", 25, 2700): (25, 47, 47), ("cal_target_r5", 125, 2700): (125, 147, 147),
}


@pytest.mark.parametrize("key", sorted(HANDSHAKE))
def test_handshake_timing(key):
  assert handshake(*key) == HANDSHAKE[key]


# ---- calibration ---------------------------------------------------------------------------------------------------------
def test_cal_v6_layout():
  assert C.CAL_VERSION == 6 and C.CAL_LENGTH == 4128 and C.CAL_OFFSETS["seed_n"][0] == 4122
  blob = C.serialise_cal(C.cal_values({}))
  off = C.CAL_OFFSETS["seed_n"][0]
  n, nc = int.from_bytes(blob[off:off + 2], "big"), int.from_bytes(blob[off + 2:off + 4], "big")
  assert n == 750 and n ^ nc == 0xFFFF


def test_seed_n_bounds():
  for v in (24, 751, 0):
    with pytest.raises(ValueError):
      C.serialise_cal(C.cal_values({"seed_n": v}))
  for v in (25, 125, 750):
    C.serialise_cal(C.cal_values({"seed_n": v}))


def test_rev5_cals_confirmed_and_accepted():
  """Owner 2026-12-07: cal_fd_r5 / cal_target_r5 are accepted for a car exactly as pinned in confirmed_cals."""
  import confirmed_cals as K
  for name in ("cal_fd_r5", "cal_target_r5"):
    cal = CS.load(name)
    C.validate_cal(cal)
    assert {k: cal[k] for k in C.CAL_DEFAULT} == K.CONFIRMED[name]
    assert C.car_refusals(cal) == []
    C.serialise_cal(cal, for_car=True)
    assert cal["auth_d"] == [2208] * C.N_SPD and cal["flags"] == 0 and cal["seed_n"] == 125


def _bump(v):
  if isinstance(v, list):
    return [v[0] + (1 if v[0] < 2 ** 30 else -1)] + list(v[1:])
  return v + 1 if v < 2 ** 30 else v - 1


def test_confirmed_negative_control():
  """Any single changed value of a confirmed calibration, in any field (tagged confirmed or not), is refused again."""
  n = 0
  for name in ("cal_fd_r5", "cal_target_r5"):
    for k in C.CAL_DEFAULT:
      cal = CS.load(name)
      cal[k] = _bump(cal[k])
      assert k in dict(C.car_refusals(cal)).get("owner confirmation pending", []), (name, k)
      n += 1
    cal = CS.load(name)
    cal["seed_n"] = 25                                  # the 0.1 s engage wait is not confirmed
    with pytest.raises(ValueError, match="owner confirmation pending: seed_n"):
      C.serialise_cal(cal, for_car=True)
    cal = CS.load(name)
    cal["_tags"] = dict(cal["_tags"], kpo_q16=cal["_tags"]["kpo_q16"].replace(name, "cal_other"))
    assert len(dict(C.car_refusals(cal))["owner confirmation pending"]) == len(C.CAL_DEFAULT)   # two or unknown sets
  assert n == 2 * len(C.CAL_DEFAULT)


def test_older_cals_stay_refused():
  for name in ("cal_first_drive", "cal_fd_v3", "cal_target_v3"):
    with pytest.raises(ValueError, match="owner confirmation pending"):
      C.serialise_cal(CS.load(name), for_car=True)


def test_lock_settled():
  cal = C.cal_values({})
  assert cal["lock_a"] == 484 * C.A_PER_DEG and cal["cap_a"] == cal["taper_zero_a"] == 470 * C.A_PER_DEG
  for k in ("lock_a", "cap_a", "taper_zero_a"):
    assert "[open]" not in C.CAL_DEFAULT[k][1] and "control/rev4/REPORT.md" in C.CAL_DEFAULT[k][1]


def test_inert_bound_named():
  for name in CS.SOURCES:
    cal = CS.load(name)
    steer_last, slot_zero = C.inert_release_bound(cal, "repeat_ctr")
    assert steer_last == cal["stale_ticks"] + C.INERT_RX_TICKS - 1
    assert slot_zero == steer_last + max(C.release_ticks_max(cal), 1)
    ms = C.inert_release_bound_ms(cal, "repeat_ctr")
    assert ms == (8 + 4 * cal["stale_ticks"], 8 + 4 * cal["stale_ticks"] + 8 * max(C.release_ticks_max(cal), 1))
  assert C.inert_release_bound_ms(CS.load("cal_first_drive"), "repeat_ctr") == (108, 1836)


# ---- proof-suite scenario list ----------------------------------------------------------------------------------------------
def test_proof_scenarios_listed():
  names = [s["name"] for s in PS.SCENARIOS]
  assert len(names) == len(set(names))
  for need in ("gap_n1", "gap_n5", "gap_n250", "slow_calls", "cal_flip_runtime", "state_flip", "stop_go_seed_125",
               "stop_go_seed_25", "stock_frames_stop_identity"):
    assert need in names
  for s in PS.SCENARIOS:
    assert s["check"] and s["where"] and s["rev"] in ("2.4", "2.5")


# ---- revision 2.5: the model is total on any calibration content (firmware finding 2) ----------------------------------------
CORNERS = (0, -1, 1, 0x7FFFFFFF, -0x80000000, 0x40000000, 0x0000FFFF)


def _extreme_base():
  doc = load("ticks_cal_extreme.json")
  inputs = S.dec_inputs(doc["inputs"])
  for x in inputs:
    x.pop("cal_poke", None)
  return inputs


def _poke_word(blob, name, i, value):
  off, kind, _ = C.CAL_OFFSETS[name]
  if kind == "u16":
    blob[off + 2 * i:off + 2 * i + 2] = (value & 0xFFFF).to_bytes(2, "big")
  else:
    blob[off + 4 * i:off + 4 * i + 4] = (value & 0xFFFFFFFF).to_bytes(4, "big")


def test_total_on_runtime_corruption():
  """Every word of fw_range_table() set to each corner value at t 300 while steering (126 x 7 cases; 133 x 7 from
  revision 2.6.1), 100 more ticks
  with STANDBY and DRIVE frames: no WidthError or SpecError, and every call from the first one that reads the word
  out of range reports CAL_INVALID with slot 0 ."""
  import copy
  inputs = _extreme_base()
  ref0 = S.make_ref(cal_overrides="cal_first_drive")
  S.replay(ref0, inputs[:300])
  n = 0
  for name, i in A.Cal.range_words():
    for v in CORNERS:
      ref = copy.deepcopy(ref0)
      _poke_word(ref.cal.blob, name, i, v)
      out = S.replay(ref, inputs[300:400])
      bad = [k for k, r in enumerate(out) if r.get("reason") == C.R_CAL_INVALID]
      if bad:
        assert all(r.get("reason") == C.R_CAL_INVALID and r.get("slot") in (0, None) for r in out[bad[0]:]), (name, i, v)
      n += 1
  assert n == (133 if C.REV261_LAYOUT else 126) * len(CORNERS)      # revision 2.6.1: + kv_q16 (6) and kv_sat


def test_single_bit_flips_detected_within_66_calls():
  """Every bit of every fw_range_table word flipped at t 300 while steering (126 words, 4016 bits; 2.6.1: 133 words,
  4240 bits): CAL_INVALID
  within 66 calls (out-of-range flips of a word read on that call: on that call), never a WidthError. (A multi-bit
  change can keep the u16 sum, e.g. 0x00010000 -> 0x00000001; the claim is for single flips, as in 2.4.)"""
  import copy
  inputs = _extreme_base()
  ref0 = S.make_ref(cal_overrides="cal_first_drive")
  S.replay(ref0, inputs[:300])
  worst = n = 0
  for name, i in A.Cal.range_words():
    off, kind, _ = C.CAL_OFFSETS[name]
    size = 2 if kind == "u16" else 4
    for b in range(8 * size):
      ref = copy.deepcopy(ref0)
      ref.cal.blob[off + size * i + (size - 1 - b // 8)] ^= 1 << (b % 8)
      out = S.replay(ref, inputs[300:368])
      first = next(k for k, r in enumerate(out) if r.get("reason") == C.R_CAL_INVALID)
      assert first <= 65, (name, i, b)
      worst = max(worst, first)
      n += 1
  assert n == (4240 if C.REV261_LAYOUT else 4016)   # 125 (2.6.1: 132) s32 words and seed_n (u16)
  test_single_bit_flips_detected_within_66_calls.worst = worst


def test_total_on_corrupt_blocks_at_init():
  """Random and corner blocks (magic, version and length kept so the content checks are what fails): no WidthError,
  CAL_INVALID with slot 0 on every called tick."""
  import random
  rng = random.Random(25)
  inputs = _extreme_base()[:120]
  good = bytearray(C.serialise_cal(CS.load("cal_first_drive")))
  n = 0
  for case in range(60):
    blob = bytearray(good)
    for name, i in rng.sample(A.Cal.range_words(), rng.randint(1, 20)):
      _poke_word(blob, name, i, rng.choice(CORNERS) if case % 2 else rng.getrandbits(32) - (1 << 31))
    if case % 5 == 0:
      blob[16:C.CAL_LENGTH] = bytes(rng.getrandbits(8) for _ in range(C.CAL_LENGTH - 16))
    ref = S.make_ref(cal_overrides="cal_first_drive")
    ref.cal.blob[:] = blob
    out = S.replay(ref, inputs)
    assert all(r.get("reason") in (C.R_CAL_INVALID, None) for r in out), case
    assert all(r.get("slot") in (0, None) for r in out), case
    n += 1
  assert n == 60


def test_live_words_checked_before_use():
  """Every word the steering path reads was range-checked on that call: steer() raises SpecError otherwise; the whole
  golden set replays without it (test_all_changes_on_is_rev25), and the sets cover every word arithmetic reads."""
  covered = set(C.IO_WORDS) | set(C.STEER_WORDS) | set(C.KNOT_TABLES) | {"spd_recip_q16"}
  table = {n for n, _, _, _ in C.fw_range_table()}
  assert table - covered == {"ff_knee_q8", "lock_a", "seed_n"}   # not read by the cave's arithmetic (seed_n: the seed
                                                                  # routine, complement-checked)


@pytest.mark.parametrize("cls", ["NoBeforeUse25", "NoCalTotal25"])
def test_cal_mutants_25_caught(cls):
  """Each 2.5 calibration-check mutant fails on the cal_extreme inputs with the flip moved to t 305 (out of the rotation
  window of that call): a WidthError, or another record than the spec's."""
  import negative_controls as NC
  doc = load("ticks_cal_extreme.json")
  inputs = S.dec_inputs(doc["inputs"])
  inputs[305]["cal_poke"] = inputs[300].pop("cal_poke")
  spec = S.replay(S.make_ref(cal_overrides=doc["cal_overrides"]), inputs)
  assert spec[305]["reason"] == C.R_CAL_INVALID
  try:
    got = S.replay(S.make_ref(getattr(NC, cls), cal_overrides=doc["cal_overrides"]), inputs)
  except Exception:                   # WidthError: the arithmetic left the width proof
    return
  assert got != spec
