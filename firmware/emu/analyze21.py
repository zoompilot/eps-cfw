"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 3 analysis (spec named by EPS_SPEC_DIR; revision 2.3: run23.sh), over results/p3/DRIVE/ (all three
drives). Prints one JSON document and writes results/proof3_23.json. Revision 2.2 added the stock speed path
(speed_path) and reason 11 produced through it (speed_scenario). Revision 2.3: EPS_P3=p3fd analyses the runs of the
second test image (cal_fd_v3, run23.sh with CAL=fd) into results/proof3_23_fd.json, the stock-image and noise runs
still read from results/p3; and cap_check measures P1 in the whole firmware: |0xFFF85038| and the motor command delta
0xFFF850DE (test minus the stock image fed the same frames) against min(d_max, stock limit, A(v)) at each tick's speed.

Per drive, stock frames:
  identity      test image with the cave at zero cycles (set_free) vs the stock image: monitor rows, CAN TX, registers
  timing        test image at real timing vs stock, and the noise baselines (stock + a delay-only "cave" of the same
                cost, noise139 = 559 cycles, and twice that, noise278) vs stock: TX shift, monitor columns, and every
                differing TX payload classified bit by bit against opendbc mazda_2017.dbc (counter, checksum, state or
                fault field differing = FAILURE; checksum differing together with data = consequent)
  fault bitmap  0xFFF81040-57 per monitor tick, test vs stock (cx5_0 has a stock blip before state 6)
Per drive that reaches state 6 (M1 frames): spec agreement and telemetry (refusals accounted), inertness sweep,
gap scenarios (gap_silence, override_torque: closing frame, slot, 0x5038/0x503C/0x50DE across the gap), leaving
angle mode (back_to_torque vs the stock image fed the same frames), refused transmits (refuse).
usage: python3 analyze21.py
"""
import collections
import json
import os
import pickle
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cavemu import A, C, SPEC_ID  # noqa: E402

P3 = os.environ.get("EPS_P3", "p3")
R = os.path.join(os.path.dirname(HERE), "results", P3)
R_STOCK = os.path.join(os.path.dirname(HERE), "results", "p3")      # stock image and noise baselines
IMAGE = os.path.join(os.path.dirname(HERE), "images", {"p3fd": "test_fd_v3.bin", "p3_24": "test24_first_drive.bin",
                                                       "p3_24fd": "test24_fd_v3.bin"}.get(P3, "test_first_drive.bin"))
OUT_JSON = {"p3fd": "proof3_23_fd.json", "p3_24": "proof3_24.json", "p3_24fd": "proof3_24_fd.json"}.get(P3, "proof3_23.json")
MB_6B2, MB_6B3 = 0x35, 0x36
REASON = {getattr(C, k): k[2:] for k in dir(C) if k.startswith("R_")}
STATE6_T = {"279": 36.496, "cx5_0": 19.668, "29a": None}
STANDBY_S, BAD_AFTER_S, SILENCE_S, OVERRIDE_S = 0.6, 3.0, 2.0, 2.0
LOGCOL = {3: "slot 5094", 4: "fade 5056", 5: "5038", 6: "503C", 7: "504E", 8: "50DC", 9: "50DE", 10: "19F4", 11: "19F6",
          12: "19F8", 13: "502C", 14: "5030", 15: "5032", 16: "504C", 1: "LK state"}

# opendbc mazda_2017.dbc, the three EPS frames (name, start, length, motorola, class)
DBC = {
  0x086: [("CTR", 22, 4, 1, "counter"), ("NEW_SIGNAL_4", 23, 1, 1, "unknown"), ("CTR_2", 28, 3, 0, "counter"),
          ("STEER_ANGLE_ROUGH", 26, 11, 1, "sensor"), ("NEW_SIGNAL_5", 18, 3, 1, "unknown"),
          ("STEER_ANGLE", 7, 16, 1, "sensor"), ("NEW_SIGNAL_1", 63, 2, 1, "unknown"), ("NEW_SIGNAL_3", 55, 8, 1, "unknown"),
          ("NEW_SIGNAL_2", 47, 8, 1, "unknown")],
  0x240: [("NEW_SIGNAL_1", 23, 4, 1, "unknown"), ("NEW_SIGNAL_3", 47, 1, 1, "unknown"), ("SENSOR1", 39, 8, 1, "sensor"),
          ("STEER_TORQUE_MOTOR", 46, 16, 1, "sensor"), ("NEW_SIGNAL_2", 62, 4, 1, "unknown"),
          ("NEW_SIGNAL_4", 15, 8, 1, "unknown"), ("STEER_TORQUE_SENSOR", 7, 8, 1, "sensor")],
  0x241: [("STEER_ANGLE_RATE", 23, 16, 1, "sensor"), ("CTR", 7, 4, 1, "counter"), ("LKAS_REQUEST", 3, 12, 1, "echo"),
          ("LKAS_EFFECTIVE", 39, 10, 1, "output"), ("HANDS_OFF_5_SECONDS", 51, 1, 1, "state"),
          ("LKAS_BLOCK", 50, 1, 0, "state"), ("LKAS_TRACK_STATE", 52, 1, 1, "state"), ("LKAS_FAULT", 53, 1, 1, "fault"),
          ("CHKSUM", 63, 8, 1, "checksum")],
}
FAIL_CLASSES = ("counter", "state", "fault")


def sig_bits(start, length, motorola):
  """DBC bit positions (byte * 8 + bit, bit 0 = LSB of the byte), MSB first for Motorola, LSB first for Intel."""
  out, byte, bit = [], start // 8, start % 8
  if not motorola:
    return [start + i for i in range(length)]
  for _ in range(length):
    out.append(byte * 8 + bit)
    if bit == 0:
      byte, bit = byte + 1, 7
    else:
      bit -= 1
  return out


BITMAP = {}
for _id, sigs in DBC.items():
  for name, st, ln, mo, cls in sigs:
    for p in sig_bits(st, ln, mo):
      BITMAP[(_id, p)] = (name, cls)


def sig_value(data, start, length, motorola):
  v = 0
  bits = sig_bits(start, length, motorola)
  if not motorola:
    bits = bits[::-1]
  for p in bits:
    v = (v << 1) | ((data[p // 8] >> (p % 8)) & 1)
  return v


def load(drv, name):
  base = R_STOCK if name.startswith(("stock", "noise")) else R
  p = os.path.join(base, drv, name + ".pkl")
  return pickle.load(open(p, "rb")) if os.path.exists(p) else None


def mb_id(mb):
  return int.from_bytes(mb[0:2], "big") >> 2


def by_mailbox(r):
  out = collections.defaultdict(list)
  for t, j, mb in r["tx"]:
    out[j].append((t, bytes(mb)))
  return out


def classify_payload_diffs(a, b, t_from=None):
  """Every TX frame of b that differs from a (matched in order per mailbox): which signals, which class."""
  F = a["F"]
  A_, B_ = by_mailbox(a), by_mailbox(b)
  per_sig = collections.Counter()
  per_id = collections.Counter()
  mags = collections.defaultdict(list)
  failures, unexplained, n_frames, n_diff, shifts = [], [], 0, 0, []
  for j in sorted(set(A_) | set(B_)):
    if j in (MB_6B2, MB_6B3):
      continue
    xa, xb = A_.get(j, []), B_.get(j, [])
    if len(xa) != len(xb):
      failures.append(f"mailbox {j:#x}: {len(xa)} vs {len(xb)} frames")
    for (ta, ma), (tb, mbb) in zip(xa, xb):
      if t_from is not None and ta / F < t_from:
        continue
      n_frames += 1
      shifts.append((tb - ta) / F * 1e6)
      if ma == mbb:
        continue
      if ma[:6] != mbb[:6]:
        failures.append(f"mailbox {j:#x} t {ta / F:.4f}: header {ma[:6].hex()} vs {mbb[:6].hex()}")
        continue
      n_diff += 1
      fid = mb_id(ma)
      da, db = ma[6:14], mbb[6:14]
      per_id[hex(fid)] += 1
      sigs = {}
      for p in range(64):
        if ((da[p // 8] ^ db[p // 8]) >> (p % 8)) & 1:
          name, cls = BITMAP.get((fid, p), (f"unmapped bit {p}", "unmapped"))
          if fid == 0x240 and name in ("SENSOR1", "NEW_SIGNAL_3"):
            # one 9-bit quantity, byte 4 then byte 5 bit 7 (0x7FFF -> 0x807F is +1 LSB) [inferred from the diffs]
            name, cls = "SENSOR1:NEW_SIGNAL_3 (9 bit)", "sensor"
          sigs[name] = cls
      data_changed = any(c not in ("checksum",) for c in sigs.values())
      for name, cls in sigs.items():
        per_sig[f"{hex(fid)} {name} ({cls})"] += 1
        if cls in FAIL_CLASSES or (cls == "checksum" and not data_changed):
          failures.append(f"{hex(fid)} t {ta / F:.4f}: {name} ({cls}) differs: {da.hex()} vs {db.hex()}")
        elif cls in ("unknown", "unmapped"):
          unexplained.append(f"{hex(fid)} t {ta / F:.4f}: {name}: {da.hex()} vs {db.hex()}")
        elif cls in ("sensor", "output", "echo"):
          if name.startswith("SENSOR1:"):
            va, vb = (da[4] << 1) | (da[5] >> 7), (db[4] << 1) | (db[5] >> 7)
          else:
            spec = next(s for s in DBC[fid] if s[0] == name)
            va, vb = sig_value(da, spec[1], spec[2], spec[3]), sig_value(db, spec[1], spec[2], spec[3])
          mags[f"{hex(fid)} {name}"].append(vb - va)
  shifts.sort()
  return {"frames_compared": n_frames, "payloads_differ": n_diff, "by_id": dict(per_id), "by_signal": dict(per_sig),
          "raw_delta_by_signal": {k: {"n": len(v), "min": min(v), "max": max(v),
                                      "abs<=1": sum(1 for x in v if abs(x) <= 1), "abs<=2": sum(1 for x in v if abs(x) <= 2)}
                                  for k, v in mags.items()},
          "tx_shift_us": {"min": round(shifts[0], 2), "median": round(shifts[len(shifts) // 2], 2),
                          "max": round(shifts[-1], 2)} if shifts else None,
          "FAILURES": failures[:20], "n_failures": len(failures), "unexplained": unexplained[:10],
          "n_unexplained": len(unexplained)}


def identity(a, b):
  out = {"ticks": (len(a["log"]), len(b["log"])), "t6": (a["t6"], b["t6"])}
  n = min(len(a["log"]), len(b["log"]))
  diff = [i for i in range(n) if a["log"][i] != b["log"][i]]
  out["log_rows_differ"] = len(diff) + abs(len(a["log"]) - len(b["log"]))
  out["tx_equal"] = a["tx"] == b["tx"]
  out["tx_counts"] = (len(a["tx"]), len(b["tx"]))
  ra = [(x[0], x[1][8:16], x[2], x[3], x[5], x[6]) for x in a["regs_in"]]
  rb = [(x[0], x[1][8:16], x[2], x[3], x[5], x[6]) for x in b["regs_in"]]
  out["regs_in_callee_saved_equal"] = ra == rb
  out["regs_in_count"] = (len(ra), len(rb))
  out["regs_ret_equal"] = a["regs_ret"] == b["regs_ret"]
  rd = [0xFFF80000 + i for i in range(0x10000) if a["ram"][i] != b["ram"][i] and not 0x5D00 <= i < 0x6000]
  out["ram_bytes_differ_outside_cave_block"] = len(rd)
  out["ram_differ_ranges"] = ranges(rd)
  if "ext" in a and "ext" in b:
    out["ext_rows_differ"] = sum(1 for x, y in zip(a["ext"], b["ext"]) if x != y)
  return out


def ranges(addrs):
  out = []
  for x in addrs:
    if out and x == out[-1][1] + 1:
      out[-1][1] = x
    else:
      out.append([x, x])
  return [f"{lo:#x}-{hi:#x}" for lo, hi in out][:10]


def monitor_diff(a, b, t_from=None):
  n = min(len(a["log"]), len(b["log"]))
  cols = collections.Counter()
  rows = 0
  for i in range(n):
    if t_from is not None and a["log"][i][0] < t_from:
      continue
    d = [c for c, (x, y) in enumerate(zip(a["log"][i], b["log"][i])) if c and x != y]
    rows += bool(d)
    for c in d:
      cols[LOGCOL.get(c, c)] += 1
  dt = [(b["log"][i][0] - a["log"][i][0]) * 1e6 for i in range(n)]
  return {"rows_differ": rows, "columns": dict(cols),
          "monitor_time_shift_us": (round(min(dt), 1), round(max(dt), 1)) if dt else None}


def fault_bitmap(a, b):
  """Per monitor tick, the 24-byte stock fault bitmap 0xFFF81040: non-zero ticks in each run and equality."""
  n = min(len(a["ext"]), len(b["ext"]))
  nz_a = [i for i in range(len(a["ext"])) if any(a["ext"][i][3])]
  nz_b = [i for i in range(len(b["ext"])) if any(b["ext"][i][3])]
  neq = [i for i in range(n) if a["ext"][i][3] != b["ext"][i][3]]

  def span(ix, r):
    return (round(r["log"][ix[0]][0], 3), round(r["log"][ix[-1]][0], 3), len(ix)) if ix else None
  out = {"stock_nonzero_ticks": span(nz_a, a), "test_nonzero_ticks": span(nz_b, b), "ticks_differ": len(neq)}
  if neq:
    i = neq[0]
    out["first_difference"] = (round(a["log"][i][0], 4), a["ext"][i][3].hex(), b["ext"][i][3].hex())
  vals = collections.Counter(a["ext"][i][3].hex() for i in nz_a)
  out["stock_bitmap_values"] = dict(vals.most_common(4))
  out["test_bitmap_values"] = dict(collections.Counter(b["ext"][i][3].hex() for i in nz_b).most_common(4))
  return out


def armed(p):
  return (p[5] >> 1) & 1


def m1_check(r):
  calls = r["calls"]
  out = {"cave_calls": len(calls), "spec_mismatch_calls": r["mismatch"], "first": r["first_mismatch"],
         "stray_writes": r["stray"][:5], "api_writes": [(hex(a), n) for a, n in r["api_writes"]],
         "stack_depth": r["stack_depth"], "isr_changed_inputs": len(r.get("isr_changed", [])),
         "reasons": {REASON.get(k, k): v for k, v in collections.Counter(c.get("ref_reason") for c in calls).items()}}
  exp = {MB_6B2: [], MB_6B3: []}
  refused = collections.Counter()
  for c in calls:
    if c.get("ref_tx") and c["ref_tx"][0]:
      p, fast, slow = c["ref_tx"]
      rf = c.get("refused_injected", ())
      # revision 2.5.4: the spec's transmit step says what was handed over (after a 0x6B2 hand-back, no 0x6B3)
      sent_ref, refused_ref = c.get("ref_tx_send", (None, None))
      if p & 1:
        (refused.update(["0x6B2"]) if 2 in rf else exp[MB_6B2].append((c["t"], fast)))
      if p & 2 and (sent_ref is None or 1 in sent_ref or 1 in refused_ref):
        (refused.update(["0x6B3"]) if 1 in rf else exp[MB_6B3].append((c["t"], slow)))
      elif p & 2:
        refused.update(["0x6B3 not handed over (hand-back)"])
  F = r["F"]
  bym = by_mailbox(r)
  for j, nm in ((MB_6B2, "0x6B2"), (MB_6B3, "0x6B3")):
    got = [(t, mb[6:14]) for t, mb in bym.get(j, [])]
    e = exp[j]
    same = sum(1 for (te, de), (tg, dg) in zip(e, got) if de == dg)
    lat = sorted((tg / F - te) * 1e3 for (te, de), (tg, dg) in zip(e, got))
    out[nm] = {"expected_sent": len(e), "sent": len(got), "in_order_equal": same, "refused": refused[nm],
               "latency_ms": (round(lat[0], 3), round(lat[len(lat) // 2], 3), round(lat[-1], 3)) if lat else None}
  t6 = r["t6"] or 0
  post = [row for row in r["log"] if row[0] >= t6]
  out["monitor_words_nonzero_rows"] = sum(1 for row in r["log"] if row[10] or row[11] or row[12])
  out["fault_bitmap_nonzero_ticks_after_t6"] = sum(1 for row, e in zip(r["log"], r["ext"]) if row[0] >= t6 and any(e[3]))
  out["fault_bitmap_end"] = r["ram"][0x1040:0x1058].hex()
  out["lk_state_after_t6"] = dict(collections.Counter(row[1] for row in post))
  slots = [c["slot"] for c in calls]
  out["slot_range"] = (min(slots), max(slots)) if slots else None
  out["slot_nonzero_calls"] = sum(1 for c in calls if c["slot"] != 0)
  out["cycles_incl_isr_max"] = max((c["cycles"] for c in calls), default=None)
  out["wwatch_overflow"] = r.get("wwatch_overflow")
  return out


def inert(r, t_bad):
  calls = [c for c in r["calls"] if c["t"] >= t_bad]
  out = {"calls_after_bad_start": len(calls), "spec_mismatch_calls": r["mismatch"], "stray_writes": r["stray"][:3],
         "reasons_after": {REASON.get(k, k): v for k, v in collections.Counter(c.get("ref_reason") for c in calls).items()}}
  nz = [c for c in calls if c["slot"] != 0]
  out["last_nonzero_slot_ms_after_bad_start"] = round((nz[-1]["t"] - t_bad) * 1e3, 1) if nz else 0
  out["steering_calls_after_100ms"] = sum(1 for c in calls if c["t"] > t_bad + 0.1 and c.get("ref_reason") == C.R_STEERING)
  out["tx_6b2_after"] = sum(1 for t, mb in by_mailbox(r).get(MB_6B2, []) if t / r["F"] >= t_bad)
  out["monitor_words_nonzero_rows"] = sum(1 for row in r["log"] if row[10] or row[11] or row[12])
  out["lk_state_after"] = dict(collections.Counter(row[1] for row in r["log"] if row[0] >= t_bad))
  return out


def call_gaps(r, t_from):
  """(last call before, first call after) for every gap in the cave calls; a gap still open at the end of the run
  ends at the last monitor row."""
  ts = [c["t"] for c in r["calls"]]
  out = [(ts[i - 1], ts[i]) for i in range(1, len(ts)) if ts[i] - ts[i - 1] > 0.006 and ts[i] >= t_from]
  if ts and r["log"][-1][0] - ts[-1] > 0.006 and ts[-1] >= t_from:
    out.append((ts[-1], r["log"][-1][0]))
  return out


def gap_scenario(r, st, t_ev):
  """A call gap after t_ev: the closing frame on the bus, slot and the stock motor words across the gap."""
  F = r["F"]
  gaps = call_gaps(r, t_ev - 0.5)
  out = {"gaps": [(round(a, 4), round(b, 4), round((b - a) * 1e3, 1)) for a, b in gaps][:6],
         "lk_state_sequence_after_event": seq([row[1] for row in r["log"] if row[0] >= t_ev - 0.1]),
         "predicate_C21_5055_505D_sequence": seq([e[:3] for row, e in zip(r["log"], r["ext"]) if row[0] >= t_ev - 0.1])}
  if not gaps:
    out["note"] = "no call gap occurred"
    return out
  g0, g1 = gaps[0]
  calls = r["calls"]
  k = max(i for i, c in enumerate(calls) if c["t"] <= g0 + 1e-9)
  last = calls[k]
  fr = [(t / F, mb[6:14]) for t, mb in by_mailbox(r).get(MB_6B2, [])]
  fr3 = [(t / F, mb[6:14]) for t, mb in by_mailbox(r).get(MB_6B3, [])]
  before = [x for x in fr if x[0] <= g0 + 0.002]
  out["last_call_before_gap"] = {"t": round(last["t"], 4), "reason": REASON.get(last.get("ref_reason")),
                                 "tx_pending": last["ref_tx"][0] if last.get("ref_tx") else None,
                                 "slot_written": last["slot"], "spec_mismatch": bool(last.get("errs"))}
  if before:
    t_l, p = before[-1]
    out["last_0x6B2_before_gap"] = {"t": round(t_l, 4), "ms_after_last_call": round((t_l - last["t"]) * 1e3, 3),
                                    "ARMED": armed(p), "reason": REASON.get(p[6] >> 4), "ctr": p[6] & 0xF,
                                    "is_from_last_call": abs(t_l - last["t"]) < 0.002}
    prev = before[-2] if len(before) > 1 else None
    out["previous_0x6B2"] = {"t": round(prev[0], 4), "ARMED": armed(prev[1]), "ctr": prev[1][6] & 0xF} if prev else None
  out["0x6B2_during_gap"] = sum(1 for t, _ in fr if g0 + 0.002 < t < g1)
  out["0x6B3_during_gap"] = sum(1 for t, _ in fr3 if g0 + 0.002 < t < g1)
  aft = [x for x in fr if x[0] >= g1]
  if aft:
    out["first_0x6B2_after_gap"] = {"t": round(aft[0][0], 4), "ctr": aft[0][1][6] & 0xF, "ARMED": armed(aft[0][1])}
  # stock words per monitor tick around the gap start, test and stock image (same frames)
  idx = [i for i, row in enumerate(r["log"]) if g0 - 0.02 <= row[0] <= g0 + 0.2]
  out["rows_around_gap(t,state,slot,5038,503C,50DE)"] = [
    (round(r["log"][i][0], 4), r["log"][i][1], r["log"][i][3], r["log"][i][5], r["log"][i][6], r["log"][i][9]) for i in idx[:60]]
  if st is not None:
    sidx = [i for i, row in enumerate(st["log"]) if g0 - 0.02 <= row[0] <= g0 + 0.2]
    out["stock_image_same_frames(t,state,slot,5038,503C,50DE)"] = [
      (round(st["log"][i][0], 4), st["log"][i][1], st["log"][i][3], st["log"][i][5], st["log"][i][6], st["log"][i][9])
      for i in sidx[:60]]
  return out


def seq(xs):
  """Run-length encoding."""
  out = []
  for x in xs:
    if out and out[-1][0] == x:
      out[-1][1] += 1
    else:
      out.append([x, 1])
  return [(str(x), n) for x, n in out][:20]


def back_to_torque(r, st, t_back):
  F = r["F"]
  out = {}
  for j, nm in ((MB_6B2, "0x6B2"), (MB_6B3, "0x6B3")):
    after = [(t / F, mb[6:14]) for t, mb in by_mailbox(r).get(j, []) if t / F >= t_back]
    out[nm + "_after_switch"] = [(round(t, 4), p.hex()) for t, p in after[:4]]
    out[nm + "_count_after_switch"] = len(after)
  calls = [c for c in r["calls"] if c["t"] >= t_back]
  t_stock = next((c["t"] for c in calls if c.get("ref_reason") == C.R_NO_REQUEST), None)
  out["first_stock_mode_call"] = round(t_stock, 4) if t_stock else None
  if t_stock:
    for j, nm in ((MB_6B2, "0x6B2"), (MB_6B3, "0x6B3")):
      fr = [(t / F, mb[6:14]) for t, mb in by_mailbox(r).get(j, [])]
      aft = [x for x in fr if x[0] >= t_stock - 1e-4]
      prev = [x for x in fr if x[0] < t_stock - 1e-4]
      out[nm + "_from_first_stock_call"] = len(aft)
      if nm == "0x6B2" and aft:
        p = aft[0][1]
        out["closing_0x6B2"] = {"t": round(aft[0][0], 4), "ms_after_call": round((aft[0][0] - t_stock) * 1e3, 3),
                                "ARMED": armed(p), "RUNNING": (p[5] >> 3) & 1, "reason": REASON.get(p[6] >> 4),
                                "ctr": p[6] & 0xF, "prev_ctr": prev[-1][1][6] & 0xF if prev else None,
                                "ms_since_prev_frame": round((aft[0][0] - prev[-1][0]) * 1e3, 2) if prev else None}
  out["reasons_after_switch"] = seq([REASON.get(c.get("ref_reason")) for c in calls])
  out["slot_after_switch_first_10"] = [c["slot"] for c in calls[:10]]
  if st is not None:
    out["monitor_vs_stock_image_after_switch"] = monitor_diff(st, r, t_back)
    # when do the monitor rows become identical to the stock image fed the same frames, and stay so
    n = min(len(st["log"]), len(r["log"]))
    ix = [i for i in range(n) if st["log"][i][0] >= t_back]
    last_diff = max((i for i in ix if st["log"][i][1:] != r["log"][i][1:]), default=None)
    out["monitor_values_identical_from"] = round(st["log"][last_diff + 1][0], 4) if last_diff is not None and last_diff + 1 < n else "switch"
    out["tx_vs_stock_image_after_switch"] = classify_payload_diffs(st, r, t_back)
    out["tx_vs_stock_image_after_convergence"] = classify_payload_diffs(
      st, r, st["log"][last_diff + 1][0] + 0.02 if last_diff is not None and last_diff + 1 < n else t_back)
  return out


def refuse(r):
  calls = r["calls"]
  inj = [c for c in calls if c.get("refused_injected")]
  out = {"calls_with_refusal": len(inj),
         "refused_by_handle": dict(collections.Counter(h for c in inj for h in c["refused_injected"]))}
  F = r["F"]
  fr = [(t / F, mb[6:14]) for t, mb in by_mailbox(r).get(MB_6B2, [])]
  ctr_jumps = collections.Counter()
  for (t0, a), (t1, b) in zip(fr, fr[1:]):
    ca, cb = a[6] & 0xF, b[6] & 0xF
    exp = 1 if ca >= 15 else ca + 1
    if cb != exp and cb != 0:
      ctr_jumps[(cb - ca) % 15] += 1
  out["0x6B2_counter_jumps(step:count)"] = dict(ctr_jumps)
  out["api_writes"] = [(hex(a), n) for a, n in r["api_writes"]]
  return out


def transition(r, t_from, kind="exit"):
  """The motor command at a stock transition after t_from: kind "exit" = first tick LK state leaves 6; kind "gap" =
  first tick the cave is not called (injected skip). Rows: t, LK state, 5055, slot 5094, fade 5056, 5038, 503C, 50DE."""
  log, ext = r["log"], r["ext"]
  i0 = None
  if kind == "exit":
    i0 = next((i for i in range(1, len(log)) if log[i][0] >= t_from and log[i - 1][1] == 6 and log[i][1] != 6), None)
  else:
    g = r.get("gap_inject", {}).get("ticks") or []
    if g:
      i0 = next((i for i in range(len(log)) if log[i][0] >= g[0][0]), None)
  if i0 is None:
    return {"note": "no transition"}
  rows = [(round(log[i][0], 4), log[i][1], ext[i][1], log[i][3], log[i][4], log[i][5], log[i][6], log[i][9])
          for i in range(max(0, i0 - 3), min(len(log), i0 + 40))]
  pre = log[i0 - 1][5]
  d = [abs(log[i][5] - log[i - 1][5]) for i in range(i0, min(len(log), i0 + 60))]
  thr = abs(pre) * 0.1
  t_small = next((log[i][0] - log[i0][0] for i in range(i0, min(len(log), i0 + 3000)) if abs(log[i][5]) <= thr), None)
  return {"t": round(log[i0][0], 4), "5038_before": pre, "5038_step_on_first_tick": log[i0][5] - pre,
          "max_tick_step_next_60": max(d) if d else None,
          "ms_to_10pct": round(t_small * 1e3, 1) if t_small is not None else None,
          "rows(t,state,5055,slot,fade,5038,503C,50DE)": rows[:30]}


def stress_summary(r):
  """Load stress view of one run: main-loop pacing, watchdog, faults, LK state, CAN cadence, stack, boot."""
  F = r["F"]
  out = {"slow": r.get("slow"), "burn": r.get("burn"), "stop": r["reason"], "ticks": len(r["log"])}
  ps = r.get("passes", [])
  if ps:
    slack = sorted((b - a) * 1e3 for a, b in ps[25:])
    per = [(ps[i][1] - ps[i - 1][1]) * 1e3 for i in range(26, len(ps))]
    out["passes"] = len(ps)
    out["slack_ms_min_p1_median"] = (round(slack[0], 3), round(slack[len(slack) // 100], 3), round(slack[len(slack) // 2], 3))
    out["pass_period_ms_max"] = round(max(per), 3) if per else None
    out["passes_over_4.05ms"] = sum(1 for p in per if p > 4.05)
    t6 = r["t6"] or 1e9
    s6 = sorted((b - a) * 1e3 for a, b in ps if a >= t6)
    out["slack_ms_min_after_t6"] = round(s6[0], 3) if s6 else None
  out["wdt"] = r.get("wdt")
  out["sp_min"] = (hex(r["sp_min"][0]), hex(r["sp_min"][1])) if r.get("sp_min") else None
  out["monitor_words_nonzero_rows"] = sum(1 for row in r["log"] if row[10] or row[11] or row[12])
  nz = [(row[0], e[3]) for row, e in zip(r["log"], r["ext"]) if any(e[3])]
  out["fault_bitmap_first_nonzero"] = (round(nz[0][0], 3), nz[0][1].hex()) if nz else None
  out["fault_bitmap_nonzero_ticks"] = len(nz)
  out["fault_bitmap_end"] = r["ram"][0x1040:0x1058].hex()
  out["lk_states"] = seq([row[1] for row in r["log"]])
  cad = {}
  for j, lst in by_mailbox(r).items():
    ts = [t / F for t, _ in lst]
    iv = sorted((b - a) * 1e3 for a, b in zip(ts, ts[1:]) if a > 1.0)
    if iv:
      cad[hex(j)] = {"n": len(ts), "interval_ms_min_median_max": (round(iv[0], 3), round(iv[len(iv) // 2], 3), round(iv[-1], 3))}
  out["can_tx_cadence"] = cad
  if r["calls"]:
    out["cave_first_call"] = (round(r["calls"][0]["t"], 3), r["calls"][0]["cycles"])
    out["cave_cycles_max_incl_isr"] = max(c["cycles"] for c in r["calls"])
    out["spec_mismatch_calls"] = r["mismatch"]
  return out


def motor_follow(r, t_from, t_to):
  """M1 steering: slot (cave output) vs 0xFFF85038 / 0xFFF850DE vs emulated motor iq, per monitor tick."""
  rows = [(row, e) for row, e in zip(r["log"], r["ext"]) if t_from <= row[0] < t_to and len(e) > 5]
  if not rows:
    return None
  sl = [row[3] for row, e in rows]
  m38 = [row[5] for row, e in rows]
  de = [row[9] for row, e in rows]
  iq = [e[5] for row, e in rows]

  def corr(a, b):
    n = len(a); ma, mb = sum(a) / n, sum(b) / n
    sa = sum((x - ma) ** 2 for x in a) ** 0.5; sb = sum((y - mb) ** 2 for y in b) ** 0.5
    return round(sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb), 3) if sa and sb else None

  def lagcorr(a, b, k):
    return corr(a[:len(a) - k] if k else a, b[k:])
  calls = [c for c in r["calls"] if t_from <= c["t"] < t_to]
  slot_written = [c["slot"] for c in calls]
  return {"ticks": len(rows), "slot_at_monitor_range": (min(sl), max(sl)),
          "slot_written_by_cave_range": (min(slot_written), max(slot_written)) if slot_written else None,
          "5038_range": (min(m38), max(m38)), "50DE_range": (min(de), max(de)),
          "iq_range": (round(min(iq), 3), round(max(iq), 3)),
          "corr_slot_vs_5038_lag0..3": [lagcorr(sl, m38, k) for k in range(4)],
          "slot_x_fade_vs_5038_mean_abs_diff": round(sum(abs(row[3] * row[4] / 1024 - row[5]) for row, e in rows) / len(rows), 1),
          "corr_5038_vs_50DE_lag0..3": [lagcorr(m38, de, k) for k in range(4)],
          "corr_5038_vs_iq_lag0..3": [lagcorr(m38, iq, k) for k in range(4)],
          "corr_50DE_vs_iq_lag0..3": [lagcorr(de, iq, k) for k in range(4)]}


def cap_check(r, stock, t_from):
  """Revision 2.3 P1 in the whole firmware. For each monitor row after t_from, the cave call of that tick (the last call
  at or before the row) gives the speed v_raw and the stock limit the cave read; the bound is
  min(d_max, stock limit, floor(exact A(v_raw))) in output units. Measured: |0xFFF85038 test - 0xFFF85038 stock| (the
  LKAS motor command lkas_output builds from the slot, minus what the stock image commands on the same frames) and
  |0xFFF850DE test - 0xFFF850DE stock| (same frames, same row) against it.
  A tick above the bound is attributed to P1b when the cave's slot magnitude fell on that call (a falling cap is
  followed through the rate limit, never stepped)."""
  import test_properties as TP
  if not r or not r["calls"]:
    return None
  blob = open(IMAGE, "rb").read()[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH]
  cal = A.Cal(blob)
  d_max = cal.s32("d_max")
  s16 = lambda v: v - 65536 if v >= 32768 else v                       # noqa: E731
  calls = r["calls"]
  ci, prev_slot = 0, {}
  for k in range(1, len(calls)):
    prev_slot[k] = calls[k - 1]["slot"]
  out = {"rows (angle-mode calls)": 0, "steer_rows": 0, "auth_binds_rows": 0, "max_abs_5038": 0, "max_5038_minus_bound": None,
         "rows_5038_over_bound": 0, "rows_over_bound_slot_falling": 0, "rows_over_bound_not_falling": 0,
         "max_d50DE_minus_bound": None, "rows_d50DE_over_bound": 0, "rows_d50DE_over_bound_plus5": 0,
         "max_ratio_5038_to_bound": 0.0, "worst": None, "bound_range": None, "speed_raw_range": None,
         "ratio_5038_to_x_from_slot": None}
  bmin = bmax = vmin = vmax = None
  ratios = []
  for i, row in enumerate(r["log"]):
    t = row[0]
    if t < t_from:
      continue
    while ci + 1 < len(calls) and calls[ci + 1]["t"] <= t:
      ci += 1
    c = calls[ci]
    if c["t"] > t or t - c["t"] > 0.006:
      continue
    if not any(ad <= C.SLOT < ad + n for ad, n in c["writes"]):
      continue                                       # stock mode: the motor command is stock's own LKAS output
    snap = c["inputs"]
    v_raw = A.sat(s16(snap[C.SPEED]), 0, C.SPEED_MAX_RAW)
    lim = s16(snap[C.STOCK_LIM])
    lim = lim if 1 <= lim <= C.STOCK_TABLE_MAX else C.STOCK_TABLE_MAX
    a = TP.exact_cap(cal, "auth_d", v_raw)
    bound = min(d_max, lim, a)
    out["rows (angle-mode calls)"] += 1
    # the cave's share of the motor command: 0xFFF85038 test minus 0xFFF85038 of the stock image fed the same frames
    # (the stock image's own LKAS output, e.g. still fading out after the switch to M1, is not the cave's)
    m = abs(row[5] - (stock["log"][i][5] if stock and i < len(stock["log"]) else 0))
    steering = c.get("ref_reason") == C.R_STEERING
    out["steer_rows"] += steering
    out["auth_binds_rows"] += steering and a < min(d_max, lim)
    bmin = bound if bmin is None else min(bmin, bound); bmax = bound if bmax is None else max(bmax, bound)
    vmin = v_raw if vmin is None else min(vmin, v_raw); vmax = v_raw if vmax is None else max(vmax, v_raw)
    out["max_abs_5038"] = max(out["max_abs_5038"], m)
    ex = m - bound
    if out["max_5038_minus_bound"] is None or ex > out["max_5038_minus_bound"]:
      out["max_5038_minus_bound"] = ex
      out["worst"] = {"t": t, "5038": row[5], "5038_stock": stock["log"][i][5] if stock and i < len(stock["log"]) else None, "bound": bound, "A_exact_floor": a, "stock_lim": lim, "v_raw": v_raw,
                      "slot": c["slot"], "reason": REASON.get(c.get("ref_reason"))}
    if bound:
      out["max_ratio_5038_to_bound"] = max(out["max_ratio_5038_to_bound"], round(m / bound, 4))
    if m > bound:
      out["rows_5038_over_bound"] += 1
      if abs(c["slot"]) < abs(prev_slot.get(ci, 1 << 20)):
        out["rows_over_bound_slot_falling"] += 1
      else:
        out["rows_over_bound_not_falling"] += 1
    g = s16(snap[C.G_ADDR])
    x_slot = -c["slot"] * g / 1024
    if steering and abs(x_slot) > 50 and row[4] == 1024:
      ratios.append(row[5] / x_slot)
    if stock and i < len(stock["log"]):
      d = abs(row[9] - stock["log"][i][9])
      e2 = d - bound
      if out["max_d50DE_minus_bound"] is None or e2 > out["max_d50DE_minus_bound"]:
        out["max_d50DE_minus_bound"] = e2
      out["rows_d50DE_over_bound"] += d > bound
      out["rows_d50DE_over_bound_plus5"] += d > bound + 5
  out["bound_range"], out["speed_raw_range"] = (bmin, bmax), (vmin, vmax)
  if ratios:
    ratios.sort()
    out["ratio_5038_to_x_from_slot"] = {"n": len(ratios), "min": round(ratios[0], 4), "median": round(ratios[len(ratios) // 2], 4),
                                        "max": round(ratios[-1], 4)}
  return out


SPD_COLS = ("A168", "A152", "A13A", "A13E", "A14C", "A1A0", "A05E", "AD4C", "ABE4")


def speed_path(r):
  """Revision 2.2: the stock speed path per monitor tick (loop.py spd rows): how often 0xFFF8A168 is set, when, and
  which condition (status 0xFFF8A152 != 3, bit 22 of 0xFFF8A14C, supply window 0xFFF8A1A0 == 0); and whether the
  EPS speed buffer 0xFFF8ABE4..7 holds bytes 0-3 of the last 0x202 frame before that tick."""
  if not r or not r.get("spd"):
    return None
  F = r["F"]
  rows = list(zip(r["log"], r["spd"]))
  set_ticks = [(row[0], sp) for row, sp in rows if sp[0]]
  runs, cur = [], None
  for row, sp in rows:
    if sp[0] and cur is None:
      cur = [row[0], row[0], 0, collections.Counter()]
    if sp[0]:
      cur[1] = row[0]
      cur[2] += 1
      cur[3].update([c for c, on in (("status!=3", sp[1] != 3), ("bit22", sp[4] & 0x400000), ("window", sp[5] == 0)) if on]
                    or ["none of the three"])
    elif cur is not None:
      runs.append(cur)
      cur = None
  if cur is not None:
    runs.append(cur)
  f202 = r.get("frames202", [])
  ts = [t / F for t, d in f202]
  import bisect
  match = miss = 0
  first_frame_t = ts[0] if ts else None
  for row, sp in rows:
    i = bisect.bisect_right(ts, row[0]) - 1
    if i < 0:
      continue
    if bytes(f202[i][1][:4]) == sp[8] or (i > 0 and bytes(f202[i - 1][1][:4]) == sp[8]):
      match += 1
    else:
      miss += 1
  first_ok = next((row[0] for row, sp in rows if not sp[0]), None)
  return {"ticks": len(rows), "a168_set_ticks": len(set_ticks),
          "a168_set_after_first_clear": sum(1 for t, sp in set_ticks if first_ok is not None and t > first_ok),
          "first_tick_a168_clear_s": first_ok,
          "runs": [(round(a, 4), round(b, 4), n, dict(c)) for a, b, n, c in runs],
          "status_values": dict(collections.Counter(sp[1] for row, sp in rows)),
          "a13a_200_ticks": sum(1 for row, sp in rows if sp[2] == 200 and sp[0]),
          "abe4_equals_last_0x202_bytes0to3": (match, miss), "first_0x202_s": first_frame_t}


def decode_speed_pages(r, t0, t1):
  out = []
  F = r["F"]
  for t, mb in by_mailbox(r).get(MB_6B3, []):
    if t0 <= t / F < t1:
      d = A.decode_slow(bytes(mb[6:14]))
      if d.get("page") == C.PAGE_SPEED:
        out.append((round(t / F, 4), d["speed_bad"], d["speed_subst"], d["speed_target"], d["speed_used"]))
  return out


def speed_scenario(r, stock, t_bad, win=1.5):   # win: the longest window (the 0.5 s runs are covered by it)
  """Reason 11 produced by the stock speed path: when 0xFFF8A168 rises and falls, what the cave did (reasons, slot),
  page SPEED, the resume, and the stock-side words against the stock image fed the same frames."""
  if not r:
    return None
  t_end = t_bad + win + 3.0
  calls = [c for c in r["calls"] if t_bad - 0.2 <= c["t"] < t_end]
  rs = [(round(c["t"], 4), c.get("ref_reason"), c["slot"], c["inputs"].get(C.SPEED_BAD), c["inputs"].get(C.SPEED_TARGET))
        for c in calls]
  r11 = [x for x in rs if x[1] == C.R_SPEED_INVALID]
  out = {"m1_info": r.get("m1_info"), "spec": m1_check(r), "speed_path": speed_path(r)}
  if r11:
    i0 = next(i for i, x in enumerate(rs) if x[1] == C.R_SPEED_INVALID)
    i1 = max(i for i, x in enumerate(rs) if x[1] == C.R_SPEED_INVALID)
    seg = rs[i0:i1 + 1]
    zero_at = next((x[0] for x in seg if x[2] == 0), None)
    out["reason11"] = {"first_s": r11[0][0], "last_s": r11[-1][0], "calls": len(r11),
                       "calls_in_span_not_11": sum(1 for x in seg if x[1] != C.R_SPEED_INVALID),
                       "every_11_call_had_a168_set": all(x[3] for x in r11),
                       "slot_at_first_11": seg[0][2], "slot_reaches_0_s": zero_at,
                       "ms_to_0": round((zero_at - r11[0][0]) * 1e3, 1) if zero_at is not None else None,
                       "slot_nonzero_after_reaching_0": sum(1 for x in seg if zero_at is not None and x[0] > zero_at and x[2] != 0),
                       "slot_monotone_toward_0": all(abs(b[2]) <= abs(a[2]) for a, b in zip(seg, seg[1:])),
                       "a13a_values": sorted({x[4] for x in r11})[:8]}
    after = rs[i1 + 1:]
    st_ = next((k for k, x in enumerate(after) if x[1] == C.R_STEERING), None)
    if st_ is not None:
      res = after[st_:st_ + 60]
      steps = [abs(b[2] - a[2]) for a, b in zip(res, res[1:])]
      out["resume"] = {"first_steering_s": res[0][0], "ms_after_last_11": round((res[0][0] - r11[-1][0]) * 1e3, 1),
                       "reasons_between": dict(collections.Counter(REASON.get(x[1], x[1]) for x in after[:st_])),
                       "slot_first_steering": res[0][2], "max_slot_step_first_60": max(steps) if steps else None,
                       "slots_first_10": [x[2] for x in res[:10]]}
    pre = [c for c in r["calls"] if t_bad - 1.0 <= c["t"] < r11[0][0] and c.get("ref_reason") == C.R_STEERING]
    out["steady_steering_slot_step_max_before"] = max((abs(b["slot"] - a["slot"]) for a, b in zip(pre, pre[1:])), default=None)
  out["page_speed"] = decode_speed_pages(r, t_bad - 0.5, t_end)
  out["page_speed_bad_frames"] = sum(1 for x in out["page_speed"] if x[1])
  if stock and stock.get("spd"):
    n = min(len(r["spd"]), len(stock["spd"]))
    lo = next(i for i, row in enumerate(r["log"]) if row[0] >= t_bad - 0.5)
    hi = next((i for i, row in enumerate(r["log"]) if row[0] >= t_end), n)
    dif = collections.Counter()
    for i in range(lo, min(hi, n)):
      for k, nm in enumerate(SPD_COLS[:8]):
        if r["spd"][i][k] != stock["spd"][i][k]:
          dif[nm] += 1
      if r["log"][i][1] != stock["log"][i][1]:
        dif["LK state"] += 1
      if r["ext"][i][0] != stock["ext"][i][0]:
        dif["C21"] += 1
      if r["ext"][i][3] != stock["ext"][i][3]:
        dif["fault bitmap"] += 1
    out["stock_side_vs_stock_image"] = {"ticks_compared": min(hi, n) - lo, "differing_ticks_per_word": dict(dif),
                                        "stock_speed_path": speed_path(stock),
                                        "stock_lk_states": dict(collections.Counter(row[1] for row in stock["log"]
                                                                                    if t_bad - 0.5 <= row[0] < t_end)),
                                        "test_lk_states": dict(collections.Counter(row[1] for row in r["log"]
                                                                                   if t_bad - 0.5 <= row[0] < t_end))}
  return out


def main():
  res = {"spec_id": SPEC_ID}
  st = {}
  for f in sorted(os.listdir(os.path.join(R, "279"))) if os.path.isdir(os.path.join(R, "279")) else []:
    if f.startswith("stress_"):
      r = pickle.load(open(os.path.join(R, "279", f), "rb"))
      st[f[7:-4]] = stress_summary(r)
      if "m1" in f or "burn" in f:
        st[f[7:-4]]["motor_follow_DRIVE"] = motor_follow(r, 36.496 + 1.0 + STANDBY_S + 0.2, 46.0)
  res["stress_279"] = st
  for drv in ("279", "cx5_0", "29a"):
    D = res[drv] = {}
    st, fr, tm = load(drv, "stock"), load(drv, "test_free"), load(drv, "test_timed")
    n1, n2 = load(drv, "noise139"), load(drv, "noise278")
    if st:
      D["stock_t6"] = st["t6"]
      D["stock_lk_states"] = seq([row[1] for row in st["log"]])
      D["stock_telemetry_frames"] = (len(by_mailbox(st).get(MB_6B2, [])), len(by_mailbox(st).get(MB_6B3, [])))
    if st and fr:
      D["identity_free_vs_stock"] = identity(st, fr)
      D["test_free_spec"] = m1_check(fr)
      D["fault_bitmap_free_vs_stock"] = fault_bitmap(st, fr)
    D["speed_path_stock"] = speed_path(st)
    D["speed_path_test_timed"] = speed_path(tm)
    if st and tm:
      D["test_timed_spec"] = m1_check(tm)
      D["timed_vs_stock"] = {"monitor": monitor_diff(st, tm), "tx": classify_payload_diffs(st, tm)}
      D["fault_bitmap_timed_vs_stock"] = fault_bitmap(st, tm)
    for nm, nz in (("noise139", n1), ("noise278", n2)):
      if st and nz:
        D[nm + "_vs_stock"] = {"monitor": monitor_diff(st, nz), "tx": classify_payload_diffs(st, nz),
                               "cave_cycles_incl_isr": (min(c["cycles"] for c in nz["calls"]),
                                                        sorted(c["cycles"] for c in nz["calls"])[len(nz["calls"]) // 2])
                               if nz["calls"] else None}
        D["fault_bitmap_" + nm + "_vs_stock"] = fault_bitmap(st, nz)
    if tm and n1:
      D["timed_vs_noise139"] = {"monitor": monitor_diff(n1, tm), "tx": classify_payload_diffs(n1, tm)}
    if tm and tm["calls"]:
      D["timed_cave_cycles_incl_isr"] = (min(c["cycles"] for c in tm["calls"]),
                                         sorted(c["cycles"] for c in tm["calls"])[len(tm["calls"]) // 2])
    t6 = STATE6_T[drv]
    if t6 is None:
      continue
    t_sw = t6 + 1.0
    t_bad = t_sw + STANDBY_S + BAD_AFTER_S
    g = load(drv, "m1_good")
    if g:
      D["m1_good"] = m1_check(g)
    sm = load(drv, "stock_m1_good")
    if sm:
      D["stock_image_m1_frames"] = {"lk_state_after_t6": dict(collections.Counter(row[1] for row in sm["log"] if row[0] >= t6)),
                                    "monitor_words_nonzero_rows": sum(1 for row in sm["log"] if row[10] or row[11] or row[12]),
                                    "fault_bitmap_nonzero_ticks_after_t6": sum(1 for row, e in zip(sm["log"], sm["ext"]) if row[0] >= t6 and any(e[3]))}
    for v in ("bad_checksum", "repeat_ctr", "wrong_marker", "reserved_bits", "pc_poison", "mode_invalid", "req_nonzero"):
      r = load(drv, "m1_" + v)
      if r:
        D.setdefault("inert", {})[v] = inert(r, t_bad)
    for v in ("gap_silence", "override_torque"):
      r = load(drv, "m1_" + v)
      if r:
        D[v] = {"spec": m1_check(r), "gap": gap_scenario(r, load(drv, "stock_m1_" + v), t_bad)}
    r = load(drv, "m1_back_to_torque")
    if r:
      D["back_to_torque"] = {"spec": m1_check(r), "switch": back_to_torque(r, load(drv, "stock_m1_back_to_torque"), t_bad)}
    r = load(drv, "m1_refuse")
    if r:
      D["refuse"] = {"spec": m1_check(r), "refusals": refuse(r)}
    # review item 3: the motor command at a call gap / stock exit, test (slot non-zero) vs stock (own LKAS torque)
    pairs = {"forced_skip_r9": (("m1_gap_inject_unpredicted", "gap"), ("stock_torque_gap", "gap")),
             "forced_skip_predicted": (("m1_gap_inject_predicted", "gap"), ("stock_torque_gap", "gap")),
             "exit_flag_bit1_state3": (("m1_exit_inject", "exit"), ("stock_torque_exit_inject", "exit")),
             "exit_flag_bit3_state7_C21_2": (("m1_exit_inject_hard", "exit"), ("stock_torque_exit_inject_hard", "exit")),
             "frame_loss_gap_silence": (("m1_gap_silence", "exit"), ("stock_torque_silence", "exit"))}
    for k, ((tn, tk), (sn, sk)) in pairs.items():
      a, b = load(drv, tn), load(drv, sn)
      if a or b:
        D.setdefault("call_gap_equivalence", {})[k] = {
          "test": {"spec": m1_check(a), "step": transition(a, t_bad, tk)} if a else None,
          "stock": {"step": transition(b, t_bad, sk), "fault_bitmap_nonzero_ticks": sum(1 for e in b["ext"] if any(e[3]))} if b else None}
    for tn, sn in (("m1_spin", "stock_spin_log"),):
      a, b = load(drv, tn), load(drv, sn)
      if a or b:
        D["overspeed_spin"] = {
          nm: {"spec": m1_check(x) if nm == "test" else None,
               "fault_bitmap_nonzero_ticks": sum(1 for e in x["ext"] if any(e[3])),
               "fault_bitmap_values": sorted({e[3].hex() for e in x["ext"] if any(e[3])}),
               "monitor_words_nonzero_rows": sum(1 for row in x["log"] if row[10] or row[11] or row[12]),
               "lk_states_after_t_bad": seq([row[1] for row in x["log"] if row[0] >= t_bad]),
               "spin": (x.get("m1_info") or {}).get("spin_window_virtual_s")} for nm, x in (("test", a), ("stock", b)) if x}
    for v in ("speed_status", "speed_status_long", "speed_silence_long"):   # 2.4: speed_silence dropped (see loop.py)
      r = load(drv, "m1_" + v)
      if r:
        D["reason11_" + v] = speed_scenario(r, load(drv, "stock_m1_" + v), t_bad)
    g = load(drv, "m1_good")
    if g:
      D["motor_follow_m1_good"] = motor_follow(g, t_bad + 0.2, t_bad + 8.0)
    # revision 2.3: P1 measured in the whole firmware, on every M1 run of this image that steers
    for v in ("good", "override_torque", "refuse", "spin", "speed_status", "back_to_torque"):
      r = load(drv, "m1_" + v)
      if r:
        # stock reference: the same-variant stock run where one exists; refuse has none (the refusal is injected
        # into the cave's can_transmit calls, so the stock image on the same frames is stock_m1_good's run); spin
        # needs a stock_m1_spin run (spin_m1 frames on the stock image), to be added with the next proof 3 run
        ref = {"refuse": "stock_m1_good", "spin": "stock_m1_spin_m1"}.get(v, "stock_m1_" + v)
        D.setdefault("cap_check", {})[v] = cap_check(r, load(drv, ref), t6)
    ne = load(drv, "noise_else139")
    if st and ne:
      D["noise_else139_vs_stock"] = {"monitor": monitor_diff(st, ne), "tx": classify_payload_diffs(st, ne)}
      if tm:
        D["timed_vs_noise_else139"] = {"monitor": monitor_diff(ne, tm), "tx": classify_payload_diffs(ne, tm)}
  for nm in ("census_test_m1",):
    f = os.path.join(R, "279", nm + ".pkl")
    if os.path.exists(f):
      c = pickle.load(open(f, "rb"))
      res[nm] = {"writers": {f"{a:#x} {k}": sorted({(hex(pc), ad - a, n) for (pc, ad, n) in v}) for (a, k), v in c["seen"].items()},
                 "can_transmit_ctx": {f"PR {pr:#x} handle {h} IMASK {im} BL {bl}": n for (pr, h, im, bl), n in c["can_transmit_ctx"].items()},
                 "overflow": c["overflow"]}
  res["p3_dir"], res["image"] = P3, IMAGE
  json.dump(res, open(os.path.join(os.path.dirname(R), OUT_JSON), "w"),
            indent=1, default=str)
  print(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
  main()
