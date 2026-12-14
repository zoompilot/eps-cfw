"""Revision 2.4 (draft): call-gap detector and wall-clock staleness (A), bounded calibration and the width proof (B),
range check and rolling sum of the block in the cave (C), state invariants (D); and the attribution of every golden
change against the revision 2.3 vectors kept in tests/golden/rev23/ (tests/rev23compat.py switches each change off)."""
import json
import os
import random
import struct

import pytest

import cal_sources as CS
import negative_controls as NC
import rev23compat as R23
import rev24compat as R24  # noqa: F401
import test_properties as TP
import width_proof as WP
from helpers import Rig, random_sequence, seeds
from scenarios import A, C
import scenarios as S

HERE = os.path.dirname(os.path.abspath(__file__))
GOLD = os.path.join(HERE, "golden", "rev24")     # spec25: the 2.4 vectors are kept here; 2.4 = 2.5 with every change off


@pytest.fixture(autouse=True)
def _rev24(monkeypatch):
  monkeypatch.setattr(NC, "GOLD", GOLD)
  with R24.compat(()):
    yield
REV23 = os.path.join(HERE, "golden", "rev23")


def rev23_docs():
  return sorted(f for f in os.listdir(REV23) if f.startswith("ticks_"))


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=A.AngleRef):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def ctl(rows):
  return [(r.get("reason"), r.get("slot"), r.get("stock_writes")) for r in rows]


# ---- attribution against revision 2.3 ---------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", rev23_docs())
def test_rev23_golden_reproduced_with_every_change_off(fn):
  """With every 2.4 change off, 2.4 reproduces each 2.3 golden byte for byte on every tick."""
  doc = load(fn, REV23)
  with R23.compat():
    assert replay_doc(doc) == doc["expect"]


def attribution():
  """{change: {vector: (ticks with another reason/slot/stock write, ticks with any other byte)}}, one change on."""
  out = {}
  for ch in R23.CHANGES:
    diffs = {}
    for fn in rev23_docs():
      doc = load(fn, REV23)
      with R23.compat((ch,)):
        got = replay_doc(doc)         # a named calibration is re-derived from cal_sources (the v3 reshape)
      a = sum(x != y for x, y in zip(ctl(got), ctl(doc["expect"])))
      b = sum(x != y for x, y in zip(got, doc["expect"]))
      if a or b:
        diffs[fn[6:-5]] = (a, b)
    out[ch] = diffs
  return out


# What every 2.4 change does to the 2.3 vectors [measured]. Only the calibration reshape changes control; calv5 and
# wire change the IDENT page bytes (cal_id, BUILD_ID) and so every vector's telemetry, never its control.
INTENDED = {"gapdet": set(), "stalet": set(), "fade0": set(), "fwrange": set(), "scrub": set(), "sanity": set(),
            "bounds": {"auth_knot_transit", "auth_wrong_target", "release_from_cap"}}


def test_attribution_only_intended_differences():
  att = attribution()
  for ch, want in INTENDED.items():
    assert set(att[ch]) == want, (ch, att[ch])
  for ch in ("calv5", "wire"):
    assert all(a == 0 for a, _ in att[ch].values()), (ch, att[ch])      # telemetry bytes only
    assert att[ch], ch


def test_noop_proof_random_sequences():
  """With no gap (every tick called, nominal 4 ms ticks, the 200 ms counter running), no flipped word, the stock fade
  as stock keeps it on called ticks (full, or fading out: a gain below full in states 0 / 1 exists only after a skipped
  tick or a new activation, which are the gaps and fade0 cases), and a calibration valid under both 2.3 and 2.4, every 2.4 tick equals the
  2.3 tick (all behaviour switches off, BUILD_ID and CAL_VERSION on, so the bytes compare): property, 8 calibrations x
  12 seeds x 400 ticks."""
  cals = {k: v for k, v in TP.CALS.items()}
  for name, blob in sorted(cals.items(), key=lambda kv: kv[0]):
    for rng in seeds(12, base=0x24B0):
      seq = random_sequence(rng, 400)
      for inp in seq:
        if inp["fade_state"] in (0, 1):
          inp.update(fade_state=2, fade_gain=0x400, fade_integ=0x2000000)
      runs = []
      for ctx in (None, ("calv5", "wire")):
        if ctx is None:
          ref = A.AngleRef(cal_blob=blob)
          runs.append(S.replay(ref, seq))
        else:
          with R23.compat(ctx):
            ref = A.AngleRef(cal_blob=blob)
            runs.append(S.replay(ref, seq))
      assert runs[0] == runs[1], name


# ---- A: the call-gap detector ----------------------------------------------------------------------------------------
def detector(prev_c, prev_t0, c, t0, steering, gain=0x400, fade=2, lk=6, crc=None):
  """crc = (previous, current) CRC_PTR_B values; default: consecutive."""
  ref = A.AngleRef()
  ref.tick(dict(A.default_inputs(), frame=None))
  p_crc, crc_now = crc or (C.CRC_B_LO + 5 * C.CRC_B_STEP, C.CRC_B_LO + 6 * C.CRC_B_STEP)
  ref.set("tick_ok", 1)
  ref.set("tick_c50", prev_c)
  ref.set("tick_t0", prev_t0)
  ref.set("crc_b", p_crc)
  ref.mem.wr(C.CRC_PTR_B, "u32", crc_now)
  ref.set("steering", steering)
  ref.mem.wr(C.TICK_C50, "u16", c)
  ref.mem.wr(C.TICK_T0, "u16", t0)
  ref.mem.wr(C.FADE_GAIN, "s16", gain)
  ref.mem.wr(C.FADE_STATE, "u8", fade)
  ref.mem.wr(C.LK_STATE, "u8", lk)
  return ref.stage_ticks()


def gap_words(n, dt=C.TICK_CNT, c0=30, t00=1000, i0=100):
  """The tick words seen by a call that follows the previous one after n skipped main ticks of dt counts each:
  (prev C50, prev T0, C50, T0, (prev CRC_PTR_B, CRC_PTR_B))."""
  k = n + 1
  crc = lambda i: C.CRC_B_LO + C.CRC_B_STEP * (i % C.CRC_B_PERIOD)
  return c0, t00, (c0 - k) % C.TICK_C50_PERIOD, (t00 + k * dt) & 0xFFFF, (crc(i0), crc(i0 + k))


def blind(n, dt=C.TICK_CNT):
  """Analytic blind set (fade witness not applicable): both pass counters wrapped a whole number of times and the u16
  time remainder looks like a tick."""
  k = n + 1
  return (n % C.TICK_C50_PERIOD == 0 and n % C.CRC_B_PERIOD == 0
          and C.TICK_CNT <= (k * dt) & 0xFFFF <= C.CALL_DT_MAX)


def test_detector_no_gap_never_fires():
  for dt in (C.TICK_CNT, 6000, C.CALL_DT_MAX):
    for c0 in range(C.TICK_C50_PERIOD):
      pc, pt, c, t, crc = gap_words(0, dt, c0=c0, i0=c0 * 41 + C.CRC_B_PERIOD - 1)
      assert not detector(pc, pt, c, t, steering=1, crc=crc), (dt, c0)


@pytest.mark.parametrize("steering", (0, 1))
def test_detector_table(steering):
  """Every gap of 1..5000 skipped ticks at the nominal tick: detected (no n <= 5000 is a multiple of 51200), and while
  steering after path A also by the fade witness alone; then the analytic blind set on the multiples of 51200 up to
  50 x 51200 against the detector itself."""
  for n in range(1, 5001):
    pc, pt, c, t, crc = gap_words(n)
    assert detector(pc, pt, c, t, steering, gain=0 if steering else 0x400, fade=0 if steering else 2, crc=crc), n
  for m in range(1, 51):
    n = m * C.TICK_C50_PERIOD * C.CRC_B_PERIOD // 2      # lcm(50, 2048) = 51200
    for dt in (C.TICK_CNT, 5003, 5011):
      pc, pt, c, t, crc = gap_words(n, dt)
      got = detector(pc, pt, c, t, steering=0, crc=crc)
      assert got == (not blind(n, dt)), (n, dt)


def test_detector_overruns():
  """A call period above CALL_DT_MAX (8 ms) is a gap; 22..29 ms (the red team's stress) always is."""
  for dt in range(C.CALL_DT_MAX + 1, 40000, 97):
    pc, pt, c, t, crc = gap_words(0, dt)
    assert detector(pc, pt, c, t, steering=0, crc=crc), dt
  for ms in range(22, 30):
    pc, pt, c, t, crc = gap_words(0, ms * 1250)
    assert detector(pc, pt, c, t, steering=0, crc=crc), ms


def test_detector_crc_wrap_accepted():
  for last in (C.CRC_B_HI, C.CRC_B_HI - C.CRC_B_STEP):      # period 2048 or 2047 [open]: both wraps are a pass
    pc, pt, c, t, _ = gap_words(0)
    assert not detector(pc, pt, c, t, steering=0, crc=(last, C.CRC_B_LO))
  pc, pt, c, t, _ = gap_words(0)
  assert detector(pc, pt, c, t, steering=0, crc=(C.CRC_B_LO, C.CRC_B_LO + 2 * C.CRC_B_STEP))


def test_detector_fade_witness_ignores_stock_exits():
  pc, pt, c, t, crc = gap_words(0)
  assert not detector(pc, pt, c, t, steering=1, gain=0x3C0, fade=3, crc=crc)    # fade-out: STOCK_INHIBIT
  assert not detector(pc, pt, c, t, steering=1, gain=0, fade=0, lk=7, crc=crc)  # hard-fault exit: STOCK_INHIBIT
  assert detector(pc, pt, c, t, steering=1, gain=0, fade=0, crc=crc)            # LKAS 6 with the fade zeroed


def test_gap_vectors():
  """unpred_gap: each resume shows CALL_GAP with counter 0 and ARMED 0, slot 0, no steering before STANDBY; the first
  steering slot after it is within rl_slot of 0."""
  doc = load("ticks_unpred_gap.json")
  ex = doc["expect"]
  for s, n in S.GAP_EPISODES:
    r = ex[s + n]
    assert r["reason"] == C.R_CALL_GAP and r["slot"] == 0
    f = A.decode_fast(bytes.fromhex(r["tx_6b2"]))
    assert f["ctr"] == 0 and f["armed"] == 0
    k = s + n + 1
    while ex[k].get("reason") != C.R_STEERING:
      k += 1
    assert k >= s + n + 40                        # the STANDBY at resume + 40
    assert abs(ex[k]["slot"]) <= 30


def test_stress_and_rep3_never_steer_through_gaps():
  for name in ("gap_rep3", "stress"):
    doc = load(f"ticks_{name}.json")
    ins, ex = S.dec_inputs(doc["inputs"]), doc["expect"]
    steer_in_overrun = [i for i, (inp, r) in enumerate(zip(ins, ex))
                        if inp.get("tick_dt", C.TICK_CNT) > C.CALL_DT_MAX and r.get("reason") == C.R_STEERING]
    assert steer_in_overrun == [], name


def test_alias50_blind_case_documented():
  ex = load("ticks_alias50.json")["expect"]
  assert ex[200]["reason"] == C.R_CALL_GAP                                       # A: the CRC pass counter
  assert ex[350]["reason"] == C.R_STEERING and abs(ex[350]["slot"]) <= 30     # B: blind, steers from slot 0
  assert ex[550]["reason"] == C.R_CALL_GAP                                       # C: steering, the fade witness
  assert ex[670]["reason"] == C.R_CALL_GAP                                       # D: the 200 ms counter only


def test_pathb_gaps_detected_without_fade_witness():
  doc = load("ticks_pathb_gap.json")
  ex = doc["expect"]
  for s, n in ((200, 50), (400, 300), (900, 1000)):
    assert ex[s + n]["reason"] == C.R_CALL_GAP and ex[s + n]["slot"] == 0
  ref = S.make_ref(NC.FadeWitnessOff, cal_overrides="cal_first_drive")
  assert S.replay(ref, S.dec_inputs(doc["inputs"])) == ex                    # the counters alone suffice


def test_stale_in_wall_clock():
  ex = load("ticks_stale_clock.json")["expect"]
  first = next(i for i, r in enumerate(ex) if r.get("reason") == C.R_STALE)
  last_frame = 297
  assert (first - last_frame) * 9000 >= 25 * C.TICK_CNT > (first - 1 - last_frame) * 9000


def test_fade_reentry_continues_from_delivered_output():
  doc = load("ticks_fade_reentry.json")
  ins, ex = S.dec_inputs(doc["inputs"]), doc["expect"]
  t = next(i for i in range(401, 480) if ex[i]["reason"] == C.R_STEERING)
  prev = ex[t - 1]["slot"]
  delivered = (abs(prev) * ins[t]["fade_gain"] >> 10) * (1 if prev >= 0 else -1)
  rl = A.mul_shr(CS.load("cal_first_drive")["rl_d"], A.recip24(344), C.SLOT_SHIFT)
  assert abs(ex[t]["slot"] - delivered) <= rl


# ---- B: bounds and the width proof -------------------------------------------------------------------------------------
def test_width_proof_rows_cover_every_site_and_fit():
  missing, over = WP.check()
  assert missing == [] and over == []


def test_redteam_calbound_cases_refused():
  base = CS.load("cal_fd_v3")
  big = 0x7FFFFFFF
  cases = {"rl_d_big": {"rl_d": big}, "auth_step_big": {"auth_step_q16": big},
           "gains_max": {"kpo_q16": [big] * 6, "kpi_q16": [big] * 6, "w_ref_max": big, "ew_sat": big, "e_sat_a": big},
           "rate_a2w_big": {"rate_a2w_q8": big, "kff_q16": [big] * 6}, "mm_off": {"mm_tol16": big, "latch_tol16": big},
           "ki_max": {"ki_q16": [big] * 6, "i_step_max_q16": big}, "taper_slope_big": {"taper_slope_q16": big}}
  for k, ov in cases.items():
    with pytest.raises(ValueError):
      C.validate_cal(dict(base, **ov))


def raw_block(words):
  """A block with the default calibration's bytes, the named words overwritten (no validate_cal), the sum re-fixed."""
  buf = bytearray(C.serialise_cal())
  for name, vals in words.items():
    off, kind, n = C.CAL_OFFSETS[name]
    vals = vals if isinstance(vals, list) else [vals] * n
    for i, v in enumerate(vals):
      struct.pack_into(">i" if kind == "s32" else ">H", buf, off + (4 if kind == "s32" else 2) * i, v)
  struct.pack_into(">H", buf, C.CAL_LENGTH - 2, 0)
  s = sum(struct.unpack(f">{C.CAL_LENGTH // 2}H", bytes(buf))) & 0xFFFF
  struct.pack_into(">H", buf, C.CAL_LENGTH - 2, (-s) & 0xFFFF)
  return bytes(buf)


def corner_block(pick):
  """Every word of fw_range_table() at the end pick(name, i) chooses ('lo' / 'hi'); G window kept 64..4096 so the
  cave runs. In range word by word, cross-field rules ignored (a block the rolling sum has not yet caught)."""
  d_max = C.STOCK_OUT_CLAMP if pick("d_max", 0) == "hi" else 1
  words = {"d_max": d_max}
  for name, n, lo, hi in C.fw_range_table():
    if name in ("d_max", "g_min", "g_max"):
      continue
    lo_v = 0 if lo is None else lo
    hi_v = (d_max << 16 if name == "i_max_q16" else d_max) if hi is None else hi
    if name == "auth_d":
      lo_v = 1
    words[name] = [hi_v if pick(name, i) == "hi" else lo_v for i in range(n)]
  words.update(g_min=64, g_max=4096)
  return raw_block(words)


def random_valid_cal(rng):
  """A calibration validate_cal accepts, with words drawn across their CAL_BOUNDS ranges."""
  while True:
    cal = C.cal_values()
    for name, (lo, hi, _) in C.CAL_BOUNDS.items():
      if name not in cal:
        continue      # a 2.7-only word (rl_q10, hands, H, eng_q8): not in the 2.6.4 block this mode builds; no draw used
      if name.startswith("law_") or name in ("flags", "d_max", "g_min", "g_max") or rng.random() < 0.4:
        continue
      lo_v = lo(cal) if callable(lo) else lo
      hi_v = hi(cal) if callable(hi) else hi
      if isinstance(cal[name], list):
        cal[name] = [rng.choice([lo_v, hi_v, rng.randint(lo_v, hi_v)]) for _ in cal[name]]
      else:
        cal[name] = rng.choice([lo_v, hi_v, rng.randint(lo_v, hi_v)])
    cal["flags"] = rng.randrange(4)
    cal["ffcap_d"] = [min(f, a) for f, a in zip(cal["ffcap_d"], cal["auth_d"])]
    cal["taper_zero_a"] = min(cal["taper_zero_a"], cal["cap_a"])
    cal["cap_a"] = min(cal["cap_a"], cal["lock_a"])
    cal["taper_zero_a"] = min(cal["taper_zero_a"], cal["cap_a"])
    try:
      C.validate_cal(cal)
      return cal
    except ValueError:
      continue


def width_run(blob, rng, n=300):
  ref = A.AngleRef(cal_blob=blob)
  steer = 0
  for seq in (random_sequence(rng, n), TP._unpred_gap_sequence(rng, n)):
    for inp in seq:
      o = ref.tick(dict(inp))           # WidthError fails the test
      steer += o.get("reason") == C.R_STEERING
  return ref, steer


def test_width_corners():
  """The all-upper and all-lower blocks, and 30 random lo/hi mixes, under adversarial sequences: no WidthError."""
  total = 0
  for k, pick in enumerate([lambda n, i: "hi", lambda n, i: "lo"]):
    ref, st = width_run(corner_block(pick), random.Random(k))
    assert ref.cal.ranges_ok()
    total += st
  for k in range(30):
    rng = random.Random(0x24C0 + k)
    choice = {}
    blob = corner_block(lambda n, i: choice.setdefault((n, i), rng.choice(("lo", "hi"))))
    total += width_run(blob, rng)[1]
  assert total > 0


def test_width_random_validated():
  steer = 0
  for k in range(25):
    rng = random.Random(0x24D0 + k)
    cal = random_valid_cal(rng)
    steer += width_run(C.serialise_cal(cal), rng)[1]
  assert steer > 0


def test_interp_frac_sat_is_a_noop():
  """On validated axes the fraction is already in 0..Q16 - 1 (the saturation never acts)."""
  rng = random.Random(0x24E0)
  for _ in range(300):
    ax = [0] + sorted(rng.sample(range(1, C.SPEED_MAX_RAW + 1), C.N_SPD - 1))
    rec = [C.Q16 // (b - a) for a, b in zip(ax, ax[1:])]
    for v in range(0, C.SPEED_MAX_RAW + 1):
      for i in range(C.N_SPD - 1):
        if v < ax[i + 1]:
          assert 0 <= (v - ax[i]) * rec[i] < C.Q16 and 0 <= (ax[i + 1] - v) * rec[i] <= C.Q16
          break


def test_cap_slope_rule_and_reshape():
  """The rule: |dA| x slew / dx <= rl_d per segment (slew 0.280 counts/tick rising, 0.140 falling [read]); the v3
  proposals satisfy it after the minimal reshape (knots only lowered)."""
  for name in ("cal_fd_v3", "cal_target_v3"):
    cal = CS.load(name)
    assert C.cap_slope_excess(cal["spd_axis"], cal["auth_d"], cal["rl_d"]) <= 0
  fd = CS.load("cal_fd_v3")
  assert fd["auth_d"] == [277, 277, 991, 692, 415, 277]
  with R23.compat(()):
    old = CS.load("cal_fd_v3")["auth_d"]
  assert all(n <= o for n, o in zip(fd["auth_d"], old)) and old != fd["auth_d"]


# ---- C: calibration checks in the cave ---------------------------------------------------------------------------------
def test_scrub_catches_random_single_bit_flips():
  """Any single flipped bit changes the u16 sum [derived: +-2^k, k < 16, never 0 mod 2^16]; 400 sampled bits, each
  caught within 17 calls (or at once by the range check)."""
  rng = random.Random(0x24F0)
  for _ in range(400):
    r = Rig(cal_blob=C.serialise_cal(CS.load("cal_first_drive")))
    r.tick()
    byte = rng.randrange(C.CAL_LENGTH)
    r.ref.cal.blob[byte] ^= 1 << rng.randrange(8)
    for _ in range(17):
      r.tick()
    assert r.st("cal_state") == 2, byte


def test_scrub_period():
  assert -(-(C.CAL_LENGTH // 2) // C.SCRUB_HALFWORDS) == 9


def test_cal_flip_vectors():
  ex = load("ticks_cal_flip.json")["expect"]
  first = next(i for i, r in enumerate(ex) if r.get("reason") == C.R_CAL_INVALID)
  assert 300 < first <= 317 and all(r["reason"] == C.R_CAL_INVALID and r["slot"] == 0 for r in ex[first:])
  ex = load("ticks_cal_flip_dmax.json")["expect"]
  assert ex[300]["reason"] == C.R_CAL_INVALID and ex[300]["slot"] == 0


# ---- D: state invariants -----------------------------------------------------------------------------------------------
FLIPS = [("slot_consumed", 0x8000), ("slot_cmp", 1), ("g_auth", 1 << 31), ("gl", 1 << 31), ("i_q16", 1 << 30),
         ("v_q8", 1 << 20), ("r_q8", 1 << 30), ("tgt_acc", 1 << 24), ("ref_m16", 1 << 20), ("armed", 2),
         ("steering", 4), ("law_latched", 8), ("fault", 1)]


@pytest.mark.parametrize("field,x", FLIPS, ids=[f for f, _ in FLIPS])
def test_state_flip_caught(field, x):
  r = Rig(cal=dict(S.HOT_CAL), speed_raw=20)
  r.arm_and_drive(80, tgt=200)
  assert r.last["reason"] == C.R_STEERING
  o = r.drive(200, poke=[[field, x]])
  assert o["reason"] == C.R_STATE_FAULT and o["slot"] == 0
  r.drive(200)
  assert r.st("magic") == C.STATE_MAGIC and r.st("armed") == 0     # re-initialised; STANDBY needed


def test_state_check_never_trips_on_reachable_states():
  """No STATE_FAULT on any property sequence (random, predicted and unpredicted gaps) for every named calibration."""
  for name, blob in TP.CALS.items():
    for rng in seeds(6, base=0x2500):
      for seq in (random_sequence(rng, 400), TP._gap_sequence(rng, 400), TP._unpred_gap_sequence(rng, 400)):
        ref = A.AngleRef(cal_blob=blob)
        for inp in seq:
          o = ref.tick(dict(inp))
          assert o.get("reason") != C.R_STATE_FAULT, name


def test_state_flip_vector():
  ex = load("ticks_state_flip.json")["expect"]
  for t in (300, 520, 740):
    assert ex[t]["reason"] == C.R_STATE_FAULT and ex[t]["slot"] == 0


# ---- negative controls -------------------------------------------------------------------------------------------------
def test_negative_controls_24_caught():
  for cls in (NC.GapDetectorOff, NC.TimerOff, NC.FadeWitnessOff, NC.GapKeepsArmed, NC.StaleInCalls,
              NC.FadeForceNoRef, NC.FadeEntryZero, NC.NoScrub, NC.ScrubSumOnly, NC.NoRangeCheck, NC.NoStateCheck,
              NC.StateFaultNoReinit):
    assert NC.detect_golden(cls), cls.__name__
  assert NC.detect_golden(NC.CounterOff) and NC.detect_golden(NC.CrcWitnessOff)
  for fn in (NC.validate_no_bounds, NC.validate_no_cap_slope, NC.validate_no_mm_floor):
    assert NC.detect_validator(fn), fn.__name__


def test_identity():
  assert C.BUILD_ID == 0x06 and C.CAL_VERSION == 5 and C.LAYOUT_VERSION == 4
  assert C.R_CALL_GAP == 12 and C.R_STATE_FAULT == 13 and C.STATE_USED <= C.STATE_SIZE
