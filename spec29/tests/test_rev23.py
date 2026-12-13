"""Revision 2.3 (draft): output authority by speed A(v) (P1), feed-forward cap F(v) (P2), speed margin 4, calibration
v4 at 0x4E000, the control rev3 calibrations, AUTH_CLIP telemetry; and the attribution of every golden change against
the revision 2.2 vectors kept in tests/golden/rev22/ (tests/rev22compat.py switches each change off)."""
import ast
import fractions
import json
import os
import random
import subprocess
import sys

import pytest

import cal_sources as CS
import negative_controls as NC
import rev22compat as R22
import rev23compat as R23
import test_properties as TP
from helpers import random_sequence, seeds
from scenarios import A, C
import scenarios as S

HERE = os.path.dirname(os.path.abspath(__file__))
GOLD = os.path.join(HERE, "golden", "rev23")     # spec24: the 2.3 vectors are kept here
REV22 = os.path.join(HERE, "golden", "rev22")


@pytest.fixture(autouse=True)
def _as_rev23(monkeypatch):
  """spec24: this file tests revision 2.3 as rebuilt by rev23compat with every 2.4 change off, against the 2.3
  vectors (the negative-control detectors read them too)."""
  monkeypatch.setattr(NC, "GOLD", GOLD)
  with R23.compat(()):
    yield
EPS = os.path.dirname(os.path.dirname(HERE))
while not os.path.isdir(os.path.join(EPS, "control", "rev3")) and os.path.dirname(EPS) != EPS:
  EPS = os.path.dirname(EPS)      # the 2.7 trial copy of the spec sits deeper (control/rev27_trial_2026-12-10/spec27)
REV3 = os.path.join(EPS, "control", "rev3")


def rev22_docs():
  return sorted(f for f in os.listdir(REV22) if f.startswith("ticks_"))


ALL22 = {fn[6:-5] for fn in rev22_docs()}


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=A.AngleRef, cal=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  cal = doc["cal_overrides"] if cal is None else cal
  return S.replay(S.make_ref(cls, cal_overrides=cal, fill=fill), S.dec_inputs(doc["inputs"]))


def ctl(rows):
  return [(r.get("reason"), r.get("slot"), r.get("stock_writes")) for r in rows]


def overrides_of(doc):
  cal = doc["cal_overrides"]
  return dict(CS.overrides(cal)[0]) if isinstance(cal, str) else dict(cal or {})


# ---- attribution against revision 2.2 ---------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", rev22_docs())
def test_rev22_golden_reproduced_with_every_change_off(fn):
  """With every 2.3 change switched off, 2.3 reproduces each 2.2 golden byte for byte on every tick."""
  doc = load(fn, REV22)
  with R22.compat():
    assert replay_doc(doc) == doc["expect"]


def attribution():
  """{change: {vector: (control ticks, any ticks)}} with one change on (auth / ffcap measured on top of calv4)."""
  docs = [(fn[6:-5], load(fn, REV22)) for fn in rev22_docs()]
  out = {}
  for ch, on, base in (("auth", ("auth", "calv4"), ("calv4",)), ("ffcap", ("ffcap", "calv4"), ("calv4",)),
                       ("margin", ("margin",), ()), ("calv4", ("calv4",), ()), ("wire", ("wire",), ())):
    res = {}
    for name, doc in docs:
      with R22.compat(base):
        ref_rows = replay_doc(doc) if base else doc["expect"]
      with R22.compat(on):
        got = replay_doc(doc)
      c = sum(1 for a, b in zip(ctl(got), ctl(ref_rows)) if a != b)
      t = sum(1 for a, b in zip(got, ref_rows) if a != b)
      if t:
        res[name] = (c, t)
    out[ch] = res
  return out


CONTROL = {"auth": set(), "ffcap": set(), "margin": {"override_release"}, "calv4": set(), "wire": set()}
ANY = {
  "auth": set(), "ffcap": set(),       # no-ops at their defaults (A = F = d_max, FLAG_FF_CAP clear): byte-identical
  "margin": ALL22,                     # CAL_ID on IDENT (rows changed); TGT_CLAMP; override_release's second phase
  "calv4": ALL22,                      # CAL_ID on IDENT only (block layout and version)
  "wire": ALL22,                       # layout nibble 4, BUILD 5 on IDENT
}


def test_every_golden_change_is_attributed():
  a = attribution()
  print("revision 2.2 vectors, per 2.3 change: (control ticks, any ticks)", a)
  for ch in CONTROL:
    assert {k for k, (c, _) in a[ch].items() if c} == CONTROL[ch], ch
    assert set(a[ch]) == ANY[ch], ch


def test_calv4_changes_only_the_cal_id():
  """calv4 alone: every differing tick is a page IDENT frame whose only differing bytes are CAL_ID and the checksum."""
  for fn in rev22_docs():
    doc = load(fn, REV22)
    with R22.compat(("calv4",)):
      got = replay_doc(doc)
    for a, b in zip(got, doc["expect"]):
      if a != b:
        assert {k for k in a if a.get(k) != b.get(k)} == {"tx_6b3"}, fn
        x, y = bytes.fromhex(a["tx_6b3"]), bytes.fromhex(b["tx_6b3"])
        assert A.decode_slow(x)["page"] == C.PAGE_IDENT and x[:5] == y[:5], fn


def test_rev22_control_path_under_full_23():
  diff = {fn[6:-5] for fn in rev22_docs() if ctl(replay_doc(load(fn, REV22))) != ctl(load(fn, REV22)["expect"])}
  assert diff == set().union(*CONTROL.values())


# ---- item 1 (P1): no-op proof -------------------------------------------------------------------------------------------
def _with_tables(doc, auth=None, ffcap=None, flags_or=0):
  ov = overrides_of(doc)
  d_max = C.cal_values(ov)["d_max"]
  if auth is not None:
    ov["auth_d"] = auth(d_max)
  if ffcap is not None:
    ov["ffcap_d"] = ffcap(d_max)
  if flags_or:
    ov["flags"] = ov.get("flags", 0) | flags_or
  return ov


@pytest.mark.parametrize("fn", rev22_docs())
def test_auth_noop_tables_are_byte_identical(fn):
  """Every entry >= min(d_max, STOCK_TABLE_MAX) (the stock table maximum, or d_max when that is lower): byte-identical
  to the same calibration with the default table, on every 2.2 vector, so (with calv4-only == 2.2 but for CAL_ID) A
  changes nothing. Three no-op tables: the default (d_max), the stock table maximum, and a random mix."""
  doc = load(fn, REV22)
  base = replay_doc(doc)
  rng = random.Random(fn)
  for auth in (lambda d: [min(d, C.STOCK_TABLE_MAX)] * C.N_SPD,
               lambda d: [rng.randint(min(d, C.STOCK_TABLE_MAX), d) for _ in range(C.N_SPD)]):
    ov = _with_tables(doc, auth=auth)
    got = replay_doc(doc, cal=ov)
    # CAL_ID differs with the table; compare everything else
    assert strip_ident(got) == strip_ident(base), fn


def strip_ident(rows):
  out = []
  for r in rows:
    r = dict(r)
    if "tx_6b3" in r and A.decode_slow(bytes.fromhex(r["tx_6b3"]))["page"] == C.PAGE_IDENT:
      r["tx_6b3"] = r["tx_6b3"][:10]
    out.append(r)
  return out


# ---- item 2 (P2): flag clear is a no-op; flag set with F = d_max differs only where |FF| > d_max ------------------------
@pytest.mark.parametrize("fn", rev22_docs())
def test_ffcap_flag_clear_is_noop(fn):
  doc = load(fn, REV22)
  ov = _with_tables(doc, auth=lambda d: [d] * C.N_SPD, ffcap=lambda d: [0] * C.N_SPD)
  assert strip_ident(replay_doc(doc, cal=ov)) == strip_ident(replay_doc(doc))


def test_ffcap_at_dmax_differs_only_where_ff_exceeds_dmax():
  """F = A = d_max with FLAG_FF_CAP set is NOT a no-op in general: F <= A <= d_max, and the feed-forward can exceed d_max
  before the sum is saturated (ff_clip reaches |FF| 4892 > 2208). Every other 2.2 vector is unchanged."""
  diff = set()
  for fn in rev22_docs():
    doc = load(fn, REV22)
    ov = _with_tables(doc, flags_or=C.FLAG_FF_CAP)
    if strip_ident(replay_doc(doc, cal=ov)) != strip_ident(replay_doc(doc)):
      diff.add(fn[6:-5])
  assert diff == {"ff_clip"}


# ---- interpolation of the caps ----------------------------------------------------------------------------------------
def exact(ys, ax, v):
  if v >= ax[-1]:
    return fractions.Fraction(ys[-1])
  i = max(k for k in range(len(ax) - 1) if ax[k] <= v)
  return fractions.Fraction(ys[i]) + fractions.Fraction(ys[i + 1] - ys[i]) * fractions.Fraction(v - ax[i], ax[i + 1] - ax[i])


@pytest.mark.parametrize("seed", range(12))
def test_cap_interpolation_never_rounds_up(seed):
  """lower knot <= interp_floor <= exact line at every speed 0..600, equal at every knot, less than 2 units below it
  (the reciprocal floor(2^16 / L) loses at most 0.4 x 39 / 2^16 of the fraction, the product's floor under 1 unit)."""
  rng = random.Random(seed)
  ys = [rng.randint(1, C.STOCK_OUT_CLAMP) for _ in range(C.N_SPD)]
  ref = A.AngleRef(cal_blob=C.serialise_cal(C.cal_values({"auth_d": ys})))
  ax = C.CAL_DEFAULT["spd_axis"][0]
  for v in range(C.SPEED_MAX_RAW + 1):
    got, ex = ref.auth_cap(v), exact(ys, ax, v)
    i = max(k for k in range(len(ax)) if ax[k] <= v)
    lo = min(ys[i], ys[min(i + 1, len(ys) - 1)])
    assert lo <= got <= ex and ex - got < 2, (v, got, ex)        # floored reciprocal + floored product: < 2 units
    if v in ax:
      assert got == ys[ax.index(v)]


def test_gain_interpolation_would_round_up():
  """Why the caps have their own interpolation: the gain tables' interp() rounds a falling segment UP past the line."""
  ys = [2208, 300, 1700, 3, 900, 2]
  ref = A.AngleRef(cal_blob=C.serialise_cal(C.cal_values({"auth_d": ys})))
  ax = C.CAL_DEFAULT["spd_axis"][0]
  assert any(ref.interp("auth_d", v) > exact(ys, ax, v) for v in range(C.SPEED_MAX_RAW + 1))


# ---- P1 / P2 behaviour ---------------------------------------------------------------------------------------------------
def steady_wrong_target(name, v_raw, ticks=500):
  """Largest steady |output| (output units, from the slot) under a persistent wrong target, wheel stuck at 0."""
  ref = S.make_ref(cal_overrides=name)
  goal = min(600, ref.cal.u16("clamp_row", v_raw))
  rp = S.Ramp(max(1, C.panda_angle_limits(v_raw / 7.2)[1]))      # panda-legal steps at this speed
  ticks = max(ticks, 40 + goal * 3 // rp.step + 300)
  inputs = S.open_loop(ticks, lambda t: v_raw, lambda t: rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, goal))
  last = []
  for inp in inputs:
    o = ref.tick(dict(inp))
    last.append(o)
  tail = last[-50:]
  assert len({o["slot"] for o in tail}) == 1 and all(o["reason"] == C.R_STEERING for o in tail), (name, v_raw)
  return ref._x, abs(tail[-1]["slot"]), ref


WRONG_SPEEDS_KMH = (0, 10, 20, 30, 40, 50, 60, 70, 80, 100, 120, 140)


def wrong_target_table(name):
  rows = []
  for kmh in WRONG_SPEEDS_KMH:
    v = 2 * kmh
    x, slot, ref = steady_wrong_target(name, v)
    rows.append(dict(kmh=kmh, v_raw=v, x=abs(x), slot=slot, A=ref.auth_cap(v), stock=C.stock_limit(v),
                     d_max=ref.cal.s32("d_max")))
  return rows


@pytest.mark.parametrize("name", ["cal_fd_v3", "cal_target_v3"])
def test_wrong_target_steady_output_is_the_cap(name):
  """The largest steady output from a persistent wrong target equals min(A(v), stock limit, d_max) at every speed. It
  equals A(v) everywhere except around 50 km/h, where both tables are above the stock limit (862 units from 50 km/h)
  and the stock limit binds."""
  stock_binds = []
  for r in wrong_target_table(name):
    want = min(r["A"], r["stock"], r["d_max"])
    assert r["x"] == want, r
    assert r["slot"] == A.mul_shr(want, A.recip24(344), C.SLOT_SHIFT), r
    if want < r["A"]:
      stock_binds.append(r["kmh"])
  assert stock_binds == [50], stock_binds


def test_wrong_target_golden_holds_each_cap():
  doc = load("ticks_auth_wrong_target.json")
  ref = S.make_ref(cal_overrides=doc["cal_overrides"])
  ginv = A.recip24(344)
  for k, v in enumerate(S.WRONG_SPEEDS):
    end = doc["expect"][(k + 1) * S.WRONG_PHASE - 1]
    assert abs(end["slot"]) == A.mul_shr(ref.auth_cap(v), ginv, C.SLOT_SHIFT), (k, v, end)
    sl = A.decode_slow(bytes.fromhex(next(r["tx_6b3"] for r in reversed(doc["expect"][:(k + 1) * S.WRONG_PHASE])
                                          if "tx_6b3" in r)))
    assert sl["auth_clip"] == 1 and sl["stock_clip"] == 0 and sl["d_sat"] == 1, (k, sl)


def test_knot_transit_never_steps_and_lags_only_while_falling():
  """auth_knot_transit: |slot - previous| <= rl_slot on every steering tick (no step), and above the cap only while
  falling at the full rate (the cap of cal_fd_v3 falls faster than rl_d on the 20-40 km/h segment)."""
  doc = load("ticks_auth_knot_transit.json")
  ref = S.make_ref(cal_overrides=doc["cal_overrides"])
  ginv = A.recip24(344)
  rl = A.mul_shr(ref.cal.s32("rl_d"), ginv, C.SLOT_SHIFT)
  prev, lag, worst = 0, 0, 0
  for inp, o in zip(S.dec_inputs(doc["inputs"]), doc["expect"]):
    if o.get("reason") == C.R_STEERING:
      s = o["slot"]
      assert abs(s - prev) <= rl + 1
      b = A.mul_shr(ref.auth_cap(inp["speed_raw"]), ginv, C.SLOT_SHIFT)
      if abs(s) > b:
        assert abs(prev) - abs(s) >= rl - 1, (inp["speed_raw"], s, prev, b)
        lag += 1
        worst = max(worst, abs(s) - b)
    prev = o["slot"] if o.get("slot") is not None else prev
  assert lag > 0
  print("knot transit: ticks above the cap", lag, "worst excess (slot units)", worst)


def auth_follow_excess(cal_name, slew_raw_per_tick=C.SPEED_SLEW_DN_Q15 / 32768):
  """Worst average fall of A(v) per tick at the stock speed slew, minus rl_d (output units/tick): > 0 means the output
  lags a falling cap (follows it at rl_d), <= 0 means it keeps up on average."""
  cal = CS.load(cal_name)
  ax, ys = cal["spd_axis"], cal["auth_d"]
  worst = -1e9
  for i in range(C.N_SPD - 1):
    slope = abs(ys[i + 1] - ys[i]) / (ax[i + 1] - ax[i])
    # falling speed lowers A on a rising segment (down-slew 0.280); rising speed on a falling one (up-slew 0.140)
    rate = C.SPEED_SLEW_DN_Q15 / 32768 if ys[i + 1] > ys[i] else C.SPEED_SLEW_UP_Q15 / 32768
    worst = max(worst, slope * rate - cal["rl_d"])
  return worst


def test_follow_excess_of_the_rev3_tables():
  """cal_fd_v3's 20-40 km/h segment (277 -> 1108 units) falls at 5.8 units/tick under full braking, above rl_d 5:
  the output lags there (still never a step). cal_target_v3's steepest (415 -> 1108) falls at 4.85: keeps up."""
  assert auth_follow_excess("cal_fd_v3") == pytest.approx(0.817, abs=0.01)
  assert auth_follow_excess("cal_target_v3") < 0


def test_release_starts_from_the_capped_value():
  doc = load("ticks_release_from_cap.json")
  ref = S.make_ref(cal_overrides=doc["cal_overrides"])
  b = A.mul_shr(ref.auth_cap(216), A.recip24(344), C.SLOT_SHIFT)
  rows = doc["expect"]
  k = next(i for i, r in enumerate(rows) if i > 40 and r["reason"] == C.R_NO_REQUEST)
  assert abs(rows[k - 1]["slot"]) == b
  rr = A.mul_shr(ref.cal.s32("rl_release_d"), A.recip24(344), C.SLOT_SHIFT) + 1     # rounded up (release())
  assert abs(rows[k]["slot"]) == b - rr and all(abs(r["slot"]) <= b for r in rows[k:])


def test_ffcap_golden_binds():
  """ffcap_bind: the feed-forward reaches +-F(10 km/h) = 207 units and is held there while KS x r is about 1800."""
  doc = load("ticks_ffcap_bind.json")
  ref = S.make_ref(cal_overrides=doc["cal_overrides"])
  ffs, raw = [], []
  base = A.AngleRef.stage_ff
  for inp in S.dec_inputs(doc["inputs"]):
    ref.tick(dict(inp))
    if ref.st("steering"):
      ffs.append(ref._ff)
      raw.append(A.mul_shr(ref.interp("ks_q16", 20), A.rtz(ref.st("r_q8"), 8), 16))
  f = ref.interp_floor("ffcap_d", 20)
  assert f == 207 and max(abs(x) for x in ffs) == f and max(raw) > 5 * f and base is A.AngleRef.stage_ff


@pytest.mark.parametrize("seed", range(16))
def test_properties_random_auth_and_ffcap_tables(seed):
  """P1 / P2 properties (with all the others) on random tables, random d_max and FLAG_FF_CAP, random sequences."""
  rng = random.Random(1000 + seed)
  base = CS.overrides(rng.choice(["cal_first_drive", "cal_fd_v3", "cal_target_v3"]))[0]
  d_max = base.get("d_max", C.STOCK_OUT_CLAMP)
  auth = [rng.choice([1, rng.randint(1, 400), rng.randint(1, d_max), d_max]) for _ in range(C.N_SPD)]
  ff = [rng.randint(0, a) for a in auth]
  ov = dict(base, auth_d=auth, ffcap_d=ff, flags=(base.get("flags", 0) & C.FLAG_LOOP_PD) | rng.choice([0, C.FLAG_FF_CAP]))
  cal = C.serialise_cal(C.cal_values(ov))
  for r in seeds(3, base=0x2300 + seed):
    TP.run_seq(random_sequence(r, 400), ref=A.AngleRef(cal_blob=cal), check=TP._all_ok)


# ---- item 3: speed margin ----------------------------------------------------------------------------------------------
def test_speed_margin_derivation():
  same = C.PANDA_VMIN_AGE_S * C.SPEED_SLEW_UP_KPH_S + C.SPEED_CONV_KPH
  assert C.SPEED_SOURCE_OFFSET_KPH == 0 and same == pytest.approx(1.11, abs=0.01)
  assert C.CLAMP_SPEED_MARGIN_RAW == 4 == -(-same // 0.5) + C.SPEED_BYPASS_ALLOW_RAW


ROWS = {  # m/s: (clamp 0.1 deg, jump A/tick, rate deg/s) at margin 7 (2.2) and 4 (2.3)
  10: ((1623, 288, 217.6), (1473, 256, 192.0)),
  15: ((657, 128, 89.6), (620, 128, 89.6)),
  20: ((374, 80, 51.2), (360, 80, 51.2)),
  30: ((193, 48, 25.6), (189, 48, 25.6)),
}


def rows_at(margin):
  saved = C.CLAMP_SPEED_MARGIN_RAW
  C.CLAMP_SPEED_MARGIN_RAW = margin
  try:
    cl, jp = C.gen_clamp_and_jump()
    rr = C.gen_rate_row()
  finally:
    C.CLAMP_SPEED_MARGIN_RAW = saved
  return {v: (cl[int(v * 7.2)], jp[int(v * 7.2)], round(rr[int(v * 7.2)] * 1.5625 / 256, 1)) for v in ROWS}


def test_rows_before_and_after():
  old, new = rows_at(7), rows_at(4)
  for v, (o, n) in ROWS.items():
    assert old[v] == o and new[v] == n, (v, old[v], new[v])


def rows_tighter_than_panda(margin, allow_kph=C.PANDA_VMIN_AGE_S * C.SPEED_SLEW_UP_KPH_S + C.SPEED_CONV_KPH):
  """Speeds where the rows (clamp or jump or rate) at `margin` are tighter than panda's limits at the lowest speed
  panda can hold while the EPS reads v (EPS at most allow_kph above panda's vehicle_speed.min)."""
  saved = C.CLAMP_SPEED_MARGIN_RAW
  C.CLAMP_SPEED_MARGIN_RAW = margin
  try:
    cl, jp = C.gen_clamp_and_jump()
    rr = C.gen_rate_row()
  finally:
    C.CLAMP_SPEED_MARGIN_RAW = saved
  bad = []
  for v in range(C.SPEED_MAX_RAW + 1):
    a, d = C.panda_angle_limits(max(0.0, v * 0.5 - allow_kph) / 3.6)
    if (cl[v] < min(a, C.CAP_DEG * 10) or jp[v] < d * C.A_PER_TGT
            or rr[v] < min(C.rate_q8_of_delta(d), C.RATE_CAP_Q8)):
      bad.append(v)
  return bad


def test_margin_rows_never_tighter_than_panda():
  assert rows_tighter_than_panda(4) == [] and rows_tighter_than_panda(3) == []


@pytest.mark.parametrize("margin", [0, 1, 2])
def test_negative_control_margin_too_small(margin):
  """Negative control for item 3: a margin below the 1.11 km/h derivation gives rows tighter than panda somewhere."""
  assert rows_tighter_than_panda(margin)


# ---- item 4: calibration layout -----------------------------------------------------------------------------------------
def test_calibration_layout():
  assert (C.CAL_VERSION, C.BUILD_ID, C.LAYOUT_VERSION, C.CAL_ADDR) == (4, 0x05, 4, 0x4E000)
  assert C.CAL_LENGTH == 4124 and C.CAL_HEADROOM == 4068 and C.CODE_HEADROOM_BUILD4 == 3188
  assert C.CAL_ADDR + C.CAL_LENGTH <= 0x50000 and C.CAL_ADDR % 4 == 0 and C.CAL_ADDR > 0x4D38B
  off, kind, n = C.CAL_OFFSETS["rate_row"]
  assert off <= 0x4F000 - C.CAL_ADDR < off + 2 * n            # the stock word 0x0004F000 now names a rate_row byte
  for name in ("auth_d", "ffcap_d"):
    assert C.CAL_OFFSETS[name][1:] == ("s32", C.N_SPD)
  assert C.CAL_OFFSETS["auth_d"][0] == C.CAL_OFFSETS["i_max_q16"][0] + 4 * C.N_SPD
  assert C.CAL_OFFSETS["clamp_row"][0] == C.CAL_OFFSETS["ffcap_d"][0] + 4 * C.N_SPD


# ---- item 5: calibration sources ----------------------------------------------------------------------------------------
def rev3_literals(fn):
  tree = ast.parse(open(os.path.join(REV3, fn)).read())
  out = {}
  for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
      try:     # plain literals and list arithmetic such as [20.0] * 6 (local files of this project, no names)
        out[node.targets[0].id] = eval(compile(ast.Expression(node.value), fn, "eval"), {"__builtins__": {}})
      except Exception:
        pass
  return out


def test_copied_rev3_numbers_match_the_sources():
  p = rev3_literals("cal_perf_v2.py")
  for k, mine in (("KD", "kd"), ("KP", "kp"), ("KI", "ki"), ("KS", "ks"), ("KF", "kf"), ("I_MAX", "i_max")):
    assert p[k] == CS.PERF_V2[mine], k
  for name in ("cal_fd_v3", "cal_target_v3"):
    q = rev3_literals(f"{name}.py")
    assert q["AUTH"] == CS.AUTH_COUNTS[name], name
    src = open(os.path.join(REV3, f"{name}.py")).read()
    assert "KP[5] = 6.0" in src and "FFCAP = [a / 2 for a in AUTH]" in src and CS.KP120_V3 == 6.0


def test_rev3_overrides_match_by_running_them_on_spec22():
  """Run control/rev3's own overrides() against spec22 (where they were written) in a subprocess and compare every
  value they set with this file's cal_fd_v3 / cal_target_v3 (A, F and the flag are new in 2.3)."""
  spec22 = os.path.join(EPS, "spec22")
  code = ("import sys, json; sys.path[:0] = [%r, %r]; import consts, cal_sources; import cal_fd_v3, cal_target_v3; "
          "print(json.dumps({n: m.overrides() for n, m in (('cal_fd_v3', cal_fd_v3), ('cal_target_v3', cal_target_v3))}))"
          % (spec22, REV3))
  out = json.loads(subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True, check=True,
                                  cwd=REV3).stdout)
  for name, theirs in out.items():
    mine = CS.overrides(name)[0]
    for k, v in theirs.items():
      assert mine[k] == v, (name, k, mine[k], v)


@pytest.mark.parametrize("name", ["cal_fd_v3", "cal_target_v3"])
def test_counts_to_units_round_trip(name):
  for counts, table in ((CS.AUTH_COUNTS[name], "auth_d"), ([a / 2 for a in CS.AUTH_COUNTS[name]], "ffcap_d")):
    units = CS.load(name)[table]
    for c, u in zip(counts, units):
      assert u * CS.COUNTS_PER_UNIT <= c < (u + 1) * CS.COUNTS_PER_UNIT, (table, c, u)


@pytest.mark.parametrize("name", ["cal_fd_v3", "cal_target_v3"])
def test_rev3_cals_refused_for_a_car_on_two_rules(name):
  rules = dict(C.car_refusals(CS.load(name)))
  assert set(rules) == {"owner confirmation pending", "open"}
  assert {"auth_d", "ffcap_d", "kpo_q16", "kpi_q16", "ki_q16", "flags"} <= set(rules["owner confirmation pending"])
  assert "lock_a" in rules["open"]


def test_earlier_cals_keep_noop_tables():
  for name in ("cal_first_drive", "cal_low_authority", "cal_next", "cal_target", "cal_target_ff"):
    cal = CS.load(name)
    assert cal["auth_d"] == [cal["d_max"]] * C.N_SPD and not cal["flags"] & C.FLAG_FF_CAP, name


# ---- telemetry ----------------------------------------------------------------------------------------------------------
def test_byte1_never_carries_shaper_clamp_and_motor_page_does():
  seen_auth = seen_shaper = 0
  for fn in sorted(os.listdir(GOLD)):
    if not fn.startswith("ticks_"):
      continue
    for r in load(fn)["expect"]:
      if "tx_6b3" in r:
        b = bytes.fromhex(r["tx_6b3"])
        d = A.decode_slow(b)
        assert d["layout"] == 4
        seen_auth += d["auth_clip"]
        if d["page"] == C.PAGE_MOTOR:
          assert b[6] in (0, 1)
          seen_shaper += b[6]
  assert seen_auth and seen_shaper


def test_negative_controls_23_caught():
  for cls in (NC.AuthCapIgnored, NC.AuthRoundsUp, NC.AuthAfterRateLimit, NC.AuthOutsideAntiWindup,
              NC.AuthClipAsStock, NC.FFCapIgnored, NC.FFCapOnTotal, NC.ShaperClampInByte1):
    assert NC.detect_golden(cls), cls.__name__
  assert NC.detect_validator(NC.validate_no_auth_bound)
