"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8, build-12 profile (spec 2.6.3): the ADOPTED amendment A86K2 to 8.6 refuse (criteria.md "Amendment A86K2",
proof/criteria_263_amendment_A86K2_ADOPTED.md; DECISIONS.md 2026-12-08, owner: "Yes to both"). It replaces the adopted
A86 parts (c) and (d) for the build-12 profile; parts (a), (b) and (e) and the A86 controls stay. evaluate.py imports
this module; it writes nothing itself.

K = 12 (the number of taps of the w_op FIR: a read is in the history through the entry of call i+11, gone at i+12).
The control part is evaluate.a86_control_offsets() (the state block minus ctr_fast, ctr_slow, tx_fast, tx_slow,
page_ix, tx_pending), as in A86 (d).

  (dK1) nothing between calls writes the control part: in each run the entry block of call j+1 equals the block after
        call j's fw_tick on every control byte (the refusal path runs between calls);
  (dK2) after a differing cave-read input at call i the control part may differ through the entry of call i+K-1 and
        must be equal at the entry of call i+K (the block after the last call counts as the entry of call n); a later
        differing read restarts the window; a differing read in the last K calls of a run fails (not observable);
  (dK3) d_pre and id_flags are left out of (dK2) only if, on every call of both runs, a different entry value of each
        (one bit flipped, cycling 0, 4, 9, 13, 18, 26) changes nothing in the post control part (the field itself
        aside) or the slot; otherwise they are counted in (dK2);
  (cK)  every tick where 0x5038 or the slot differs is a cave call with a differing cave-read input at that call or one
        of the K-1 calls before it (the window of dK2), and on it each run's own entry state with that run's own reads
        gives that run's slot through the spec; 0x5038 may not differ on a tick without a cave call; both runs equal
        the spec on every call (zero mismatches in the refuse and in the good run) and (dK1) holds. Part (b) is
        unchanged. No magnitude allowance: the sizes of the differences are reported, not judged.
"""
import os

K = 12
EXEMPT = ("d_pre", "id_flags")
BITS = (0, 4, 9, 13, 18, 26)
SIZE = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
PARTS = ("dK1_between_calls", "dK2_horizon", "dK3_exempt_dead")


def _tick(EV, cls, cal, pre, inputs, sizes):
  C = EV.C
  ref = cls(cal_blob=cal)
  m = ref.mem
  m.wr_bytes(C.STATE_BASE, bytes(pre))
  for a, v in inputs.items():
    m.wr_bytes(a, v.to_bytes(sizes[a], "big"))
  ref.fw_tick()
  return m.rd_bytes(C.STATE_BASE, C.STATE_SIZE), m.rd(C.SLOT, "s16")


def liveness(EV, cls, calls, rec, sizes, cal, fields):
  """Calls on which a different entry value of each field changes the post control part (the field aside) or the
  slot (a fw_tick that raises counts as a change). Entry blocks are the record's."""
  C = EV.C
  ctrl = set(EV.A86_CTRL)
  out = {}
  base = [_tick(EV, cls, cal, r["pre"], c["inputs"], sizes) for c, r in zip(calls, rec)]
  for nm in fields:
    off, kind = C.STATE_FIELDS[nm]
    n = SIZE[kind]
    changed, first = 0, None
    for j, (c, r) in enumerate(zip(calls, rec)):
      pre = bytearray(r["pre"])
      bits = BITS[: (2 if n == 1 else 4 if n == 2 else 6)]
      b = bits[j % len(bits)]
      pre[off + n - 1 - b // 8] ^= 1 << (b % 8)
      try:
        post, s = _tick(EV, cls, cal, pre, c["inputs"], sizes)
      except Exception:   # noqa: BLE001
        changed += 1
        first = first if first is not None else j
        continue
      p0, s0 = base[j]
      if s != s0 or any(post[o] != p0[o] for o in ctrl if not off <= o < off + n):
        changed += 1
        first = first if first is not None else j
    out[nm] = {"calls_where_entry_value_matters": changed, "first_call": first}
  return out


def dk1(EV, rr, rg):
  d1 = []
  for nm, rec in (("refuse", rr), ("good", rg)):
    for j in range(len(rec) - 1):
      dd = EV.a86_ctrl_diff(rec[j]["post"], rec[j + 1]["pre"])
      if dd:
        d1.append({"run": nm, "between_calls": (j, j + 1), "fields": dd})
  return d1


def judge_dk(EV, cr, cg, pr, pg, last_r, last_g, d1, live, k=K):
  """(dK1)-(dK3) from the entry blocks pr / pg, the blocks after the last call, the dK1 findings and the liveness."""
  nc = len(cr)
  rd = [cr[j]["inputs"] != cg[j]["inputs"] for j in range(nc)]
  exempt_ok = all(v["calls_where_entry_value_matters"] == 0 for v in live.values()) if live is not None else None
  skip = set(EXEMPT) if exempt_ok else set()
  entries = list(zip(pr, pg)) + [(last_r, last_g)]
  last, h, where, bad = None, {}, {}, []
  for j, (a, b) in enumerate(entries):
    if j > 0 and rd[j - 1]:
      last = j - 1
    for f in (f for f in EV.a86_ctrl_diff(a, b) if f not in skip):
      dist = (j - last) if last is not None else None
      if dist is None or dist > k - 1:
        bad.append({"entry_of_call": j, "field": f, "last_differing_read": last})
      d_ = dist if dist is not None else 10 ** 6
      if d_ > h.get(f, 0):
        h[f], where[f] = d_, (j, last)
  unobs = [i for i in range(nc) if rd[i] and i > nc - 1 - k]
  ok1, ok2, ok3 = not d1, not bad and not unobs, exempt_ok is not False
  return {"K": k, "calls": nc, "differing_reads": sum(rd), "exempt": sorted(skip),
          "dK1_between_calls": {"n": len(d1), "first": d1[:4], "ok": ok1},
          "dK2_horizon": {"h_by_field(max calls since the last differing read)": h, "where(entry,read)": where,
                          "violations_n": len(bad), "first": bad[:6], "differing_read_in_last_K_calls": unobs[:6],
                          "ok": ok2},
          "dK3_exempt_dead": {"liveness": live, "ok": ok3},
          "ok": ok1 and ok2 and ok3,
          "parts_failing": [p for p, o in zip(PARTS, (ok1, ok2, ok3)) if not o]}


def part_dk(EV, R, G, SR, SG, cls, k=K, with_live=True):
  """(dK) on the image's own runs; the side records are the runs' spec state per call (loopx --specside)."""
  cr, cg, rr, rg = R["calls"], G["calls"], SR["rec"], SG["rec"]
  live = None
  if with_live:
    fields = [f for f in EXEMPT if f in EV.C.STATE_FIELDS]
    lr = liveness(EV, cls, cr, rr, SR["sizes"], R["cal_blob_end"], fields)
    lg = liveness(EV, cls, cg, rg, SG["sizes"], G["cal_blob_end"], fields)
    live = {f: {"calls_where_entry_value_matters": lr[f]["calls_where_entry_value_matters"]
                + lg[f]["calls_where_entry_value_matters"], "refuse": lr[f], "good": lg[f]} for f in fields}
  return judge_dk(EV, cr, cg, [r["pre"] for r in rr], [r["pre"] for r in rg], rr[-1]["post"], rg[-1]["post"],
                  dk1(EV, rr, rg), live, k)


def part_ck(EV, R, G, SR, SG, cls, k=K):
  """(cK). R / G the timed refuse / good runs (calls, log, mismatch), SR / SG their side records."""
  cr, cg, rr, rg, sizes = R["calls"], G["calls"], SR["rec"], SG["rec"], SR["sizes"]
  nc = len(cr)
  rdi = [i for i in range(nc) if cr[i]["inputs"] != cg[i]["inputs"]]
  rds = set(rdi)
  n = min(len(R["log"]), len(G["log"]))
  rows = [t for t in range(n) if R["log"][t][5] != G["log"][t][5]]
  tick2i = {c["tick"]: i for i, c in enumerate(cr)}
  items, untraced = {}, []
  for t in rows:
    i = tick2i.get(t)
    if i is None:
      untraced.append({"row": t, "t": round(R["log"][t][0], 4), "why": "0x5038 differs on a tick with no cave call",
                       "5038(refuse,good)": (R["log"][t][5], G["log"][t][5])})
    else:
      items.setdefault(i, set()).add("0x5038")
  for i in range(nc):
    if cr[i]["slot"] != cg[i]["slot"]:
      items.setdefault(i, set()).add("slot")
  cal = R["cal_blob_end"]
  traced = []
  for i in sorted(items):
    t = cr[i]["tick"]
    sR, sG = cr[i]["slot"], cg[i]["slot"]
    reads = [j for j in range(i - k + 1, i + 1) if j in rds]
    own_r = EV.a86_spec_slot(cls, cal, rr[i]["pre"], cr[i]["inputs"], sizes)
    own_g = EV.a86_spec_slot(cls, cal, rg[i]["pre"], cg[i]["inputs"], sizes)
    in_win, by_spec = bool(reads), own_r == sR and own_g == sG
    traced.append({"call": i, "tick": t, "differs": sorted(items[i]), "slot(refuse,good)": (sR, sG),
                   "slot_difference": sR - sG,
                   "5038(refuse,good)": (R["log"][t][5], G["log"][t][5]) if t < n else None,
                   "5038_difference": (R["log"][t][5] - G["log"][t][5]) if t < n else None,
                   "differing_reads_in_window(calls)": reads,
                   "calls_since_last_differing_read": (i - reads[-1]) if reads else None,
                   "own_state_spec_slot(refuse,good)": (own_r, own_g), "ok": in_win and by_spec,
                   **({} if in_win and by_spec else
                      {"why": "no differing cave-read input within the last K calls" if not in_win
                       else "the spec from each run's own entry state and reads does not give its slot"})})
  d1 = dk1(EV, rr, rg)
  mm = (R["mismatch"], G["mismatch"])
  ok = not untraced and all(x["ok"] for x in traced) and mm == (0, 0) and not d1
  sd = [abs(x["slot_difference"]) for x in traced]
  md = [abs(x["5038_difference"]) for x in traced if x["5038_difference"] is not None]
  return {"rule": "every slot or 0x5038 difference is on a cave call within K calls of a differing cave-read input "
                  "and is given by each run's own entry state and reads through the spec; both runs equal the spec "
                  "on every call; (dK1) holds",
          "K": k, "rows_5038_differ": len(rows), "calls_slot_differ": sum(1 for i in items if "slot" in items[i]),
          "spec_mismatch_calls(refuse,good)": mm, "dK1_between_calls_n": len(d1), "untraced_rows": untraced,
          "items": traced, "items_failing": sum(1 for x in traced if not x["ok"]),
          "largest_slot_difference": max(sd) if sd else 0, "largest_5038_difference": max(md) if md else 0,
          "largest_calls_since_read": max((x["calls_since_last_differing_read"] or 0 for x in traced), default=0),
          "ok": ok}


def part_a_free(RF, GF, k=K):
  """Revision 3.1, part (a) by the bounded rule (owner ruling 2026-12-15, proof/ruling_2026-12-15_a86a_l6.md): the
  free-cave refuse / good pair judged as (cK) judges the timed pair, from the pair's own files (the free pair has no
  side records):
    - the two runs have the same cave calls, tick for tick;
    - every row where 0x5038 differs is the tick of a cave call whose slot differs too (0x5038 is stock's output of
      that call's slot: a 0x5038 difference with equal slots is not traced);
    - every call whose slot differs lies within K calls after (or on) a call with a differing cave-read input; a call
      that reads back the difference (MOTOR_CMD the tick after) is such a read;
    - both runs equal the spec on every call (loop.py's own reference, fed each run's own state and reads: mismatch
      0 and no call with an error), which is "given by each run's own entry state and reads through the spec".
  Exact equality stays in the result as information (rows_5038_differ)."""
  cr, cg = RF["calls"], GF["calls"]
  n = min(len(RF["log"]), len(GF["log"]))
  rows = [t for t in range(n) if RF["log"][t][5] != GF["log"][t][5]]
  same_calls = len(cr) == len(cg) and all(a["tick"] == b["tick"] for a, b in zip(cr, cg))
  out = {"rule": "revision 3.1 (ruling 2026-12-15): every free-cave slot or 0x5038 difference is on a cave call "
                 "within K calls of a differing cave-read input, a 0x5038 difference only with its call's slot "
                 "difference; both runs equal the spec on every call",
         "K": k, "rows": (len(RF["log"]), len(GF["log"])), "rows_5038_differ": len(rows),
         "exact_equality(info)": len(RF["log"]) == len(GF["log"]) and not rows,
         "first(t,refuse,good)": [(round(RF["log"][t][0], 4), RF["log"][t][5], GF["log"][t][5]) for t in rows[:6]],
         "same_call_ticks": same_calls, "spec_mismatch(refuse_free,good_free)": (RF["mismatch"], GF["mismatch"])}
  if not same_calls:
    return dict(out, ok=False, why="the two free-cave runs do not have the same cave calls")
  nc = len(cr)
  rds = [i for i in range(nc) if cr[i]["inputs"] != cg[i]["inputs"]]
  rset = set(rds)
  tick2i = {c["tick"]: i for i, c in enumerate(cr)}
  slot_d = {i for i in range(nc) if cr[i]["slot"] != cg[i]["slot"]}
  untraced, items = [], []
  for t in rows:
    i = tick2i.get(t)
    if i is None or i not in slot_d:
      untraced.append({"row": t, "t": round(RF["log"][t][0], 4), "5038(refuse,good)": (RF["log"][t][5], GF["log"][t][5]),
                       "why": "0x5038 differs on a tick with no cave call" if i is None
                              else "0x5038 differs on a call whose slot is equal in both runs"})
  for i in sorted(slot_d):
    reads = [j for j in range(i - k + 1, i + 1) if j in rset]
    errs = bool(cr[i].get("errs")) or bool(cg[i].get("errs"))
    t = cr[i]["tick"]
    items.append({"call": i, "tick": t, "slot(refuse,good)": (cr[i]["slot"], cg[i]["slot"]),
                  "5038(refuse,good)": (RF["log"][t][5], GF["log"][t][5]) if t < n else None,
                  "differing_reads_in_window(calls)": reads,
                  "calls_since_last_differing_read": (i - reads[-1]) if reads else None,
                  "refusal_active(refuse run)": bool(cr[i].get("refused_injected")),
                  "ok": bool(reads) and not errs,
                  **({} if reads and not errs else
                     {"why": "no differing cave-read input within the last K calls" if not reads
                      else "a run differs from the spec on this call"})})
  mm = (RF["mismatch"], GF["mismatch"])
  ok = (len(RF["log"]) == len(GF["log"]) and not untraced and all(x["ok"] for x in items) and mm == (0, 0)
        and not any(c.get("errs") for c in cr) and not any(c.get("errs") for c in cg))
  out.update({"calls": nc, "calls_with_differing_read": len(rds), "calls_slot_differ": len(slot_d),
              "untraced_rows": untraced[:20], "untraced_rows_n": len(untraced), "items": items[:40],
              "items_failing": sum(1 for x in items if not x["ok"]),
              "largest_slot_difference": max((abs(x["slot(refuse,good)"][0] - x["slot(refuse,good)"][1]) for x in items), default=0),
              "largest_calls_since_read": max((x["calls_since_last_differing_read"] or 0 for x in items), default=0),
              "ok": ok})
  return out


# ---- negative controls ---------------------------------------------------------------------------------------------
def replay(EV, cls, calls, rec, sizes, cal, between=None):
  """Spec replay: each call from the recorded entry block with the control bytes carried from the replay's own block
  after the previous call (and the between-calls writer, if any). Returns synthetic side records and calls (the slot
  of each replayed call) and the count of calls that differ from the record."""
  C = EV.C
  ctrl = EV.A86_CTRL
  st, out_rec, out_calls, differ = None, [], [], 0
  for j, c in enumerate(calls):
    pre = bytearray(rec[j]["pre"])
    if st is not None:
      for o in ctrl:
        pre[o] = st[o]
    post, s = _tick(EV, cls, cal, pre, c["inputs"], sizes)
    differ += post != rec[j]["post"] or s != c["slot"]
    nxt = bytearray(post)
    if between is not None:
      between(j, nxt)
    out_rec.append({"pre": bytes(pre), "post": bytes(post), "inputs": c["inputs"]})
    out_calls.append(dict(c, slot=s))
    st = bytes(nxt)
  # the side record's next entry is what the between-calls writer left
  for j in range(len(out_rec) - 1):
    nb = bytearray(out_rec[j + 1]["pre"])
    out_rec[j + 1]["pre"] = bytes(nb)
  return out_rec, out_calls, differ


def replay_pair(EV, R, G, SR, SG, cls, between_r=None, live=False, k=K):
  """(dK) on a spec replay of the pair (refuse side with the optional between-calls writer)."""
  cal = R["cal_blob_end"]
  C = EV.C
  ctrl = EV.A86_CTRL
  d1 = []

  def run(calls, rec, sizes, between, nm):
    st, pres, posts = None, [], []
    for j, c in enumerate(calls):
      pre = bytearray(rec[j]["pre"])
      if st is not None:
        for o in ctrl:
          pre[o] = st[o]
      post, _ = _tick(EV, cls, cal, pre, c["inputs"], sizes)
      nxt = bytearray(post)
      if between is not None:
        between(j, nxt)
      dd = EV.a86_ctrl_diff(bytes(post), bytes(nxt))
      if dd:
        d1.append({"run": nm, "between_calls": (j, j + 1), "fields": dd})
      pres.append(bytes(pre))
      posts.append(bytes(post))
      st = bytes(nxt)
    return pres, st
  pr, lr = run(R["calls"], SR["rec"], SR["sizes"], between_r, "refuse")
  pg, lg = run(G["calls"], SG["rec"], SG["sizes"], None, "good")
  if live:
    fields = [f for f in EXEMPT if f in C.STATE_FIELDS]
    a = liveness(EV, cls, R["calls"], [{"pre": p} for p in pr], SR["sizes"], cal, fields)
    b = liveness(EV, cls, G["calls"], [{"pre": p} for p in pg], SG["sizes"], cal, fields)
    lv = {f: {"calls_where_entry_value_matters": a[f]["calls_where_entry_value_matters"]
              + b[f]["calls_where_entry_value_matters"]} for f in fields}
  else:
    lv = {f: {"calls_where_entry_value_matters": 0, "note": "not measured (taken as dead)"} for f in EXEMPT
          if f in C.STATE_FIELDS}
  return judge_dk(EV, R["calls"], G["calls"], pr, pg, lr, lg, d1, lv, k)


def wop_13tap(EV):
  import negative_controls as NC
  return next(c for c in NC.VARIANTS if c.__name__ == "Wop13Tap")


def iir_on_history(EV):
  """The 2.6.1 IIR in the 2.6.2/2.6.3 block (wop_f s32 at 0x08C over wop_h0/wop_h1): infinite memory."""
  AR, C = EV.AR, EV.C
  wa = C.STATE_BASE + 0x08C

  class IirOnHistory(AR.AngleRef):
    def stage_wop(self):
      w_op = -self.rd(C.MOTOR_W, "s16")
      # 2.8 (round 3): the flags word left the block, the spec's flags() gives both options on; 2.6.x reads the word
      fl = self.flags() if hasattr(self, "flags") else self.cal.s32("flags")
      if fl & C.FLAG_WOP_LPF:
        wf = self.mem.rd(wa, "s32")
        w_op = AR.add(wf, AR.rtz(AR.sub(w_op, wf), 2))
        self.mem.wr(wa, "s32", w_op)
      self._wop = w_op
      return w_op

    def wop_reset(self):
      self.mem.wr(wa, "s32", 0)
  return IirOnHistory


def d_pre_live(EV):
  AR = EV.AR

  class DPreLive(AR.AngleRef):
    def fw_tick(self, *a, **k):
      self._dpre_in = self.st("d_pre")
      return super().fw_tick(*a, **k)

    def stage_loop(self, *a, **k):
      r = super().stage_loop(*a, **k)
      self.set("i_q16", AR.add(self.st("i_q16"), self._dpre_in & 1))
      return r
  return DPreLive


def controls(EV, R, G, SR, SG, cls, k=K):
  """The A86K2 negative controls on this image's drive-279 refuse/good pair. Each returns the 8.6 refuse verdict
  parts it would get (cK and dK); each must make the rule fail. Names as in the amendment."""
  C = EV.C
  cr, cg = R["calls"], G["calls"]
  nc_ = len(cr)
  rd = [cr[j]["inputs"] != cg[j]["inputs"] for j in range(nc_)]
  out = {}

  def put(name, ok, why, detail=None):
    out[name] = {"result": "pass" if ok else "fail", "what_fails": why, **(detail or {})}
  # cK1: a slot difference out of every window (a call 40+ calls from any differing read, slot +1 in the refuse run,
  # the side record and the 0x5038 row changed to match so only the window can see it)
  steer = [j for j in range(nc_) if cr[j]["slot"] != 0 and all(abs(j - i) > 40 for i in range(nc_) if rd[i])]
  if steer:
    j0 = steer[len(steer) // 2]
    R2 = dict(R, calls=list(cr), log=list(R["log"]))
    R2["calls"][j0] = dict(cr[j0], slot=cr[j0]["slot"] + 1)
    t0 = cr[j0]["tick"]
    row = list(R2["log"][t0])
    row[5] += 1
    R2["log"][t0] = tuple(row)
    v = part_ck(EV, R2, G, SR, SG, cls, k)
    put("A86K2_cK_out_of_window", v["ok"], "cK (no differing read in the window)",
        {"call": j0, "items_failing": v["items_failing"]})
  else:
    out["A86K2_cK_out_of_window"] = {"result": "not constructible"}
  # cK2: inside a window, a slot difference the spec does not give (slot +3 at the first differing read's call)
  if any(rd):
    i1 = next(i for i in range(nc_) if rd[i])
    R3 = dict(R, calls=list(cr))
    R3["calls"][i1] = dict(cr[i1], slot=cr[i1]["slot"] + 3)
    v = part_ck(EV, R3, G, SR, SG, cls, k)
    put("A86K2_cK_in_window_not_spec", v["ok"], "cK (own-state spec slot differs)",
        {"call": i1, "items_failing": v["items_failing"]})
  else:
    out["A86K2_cK_in_window_not_spec"] = {"result": "not constructible (no differing read)"}
  # cK3: the good run with one spec mismatch (both runs must equal the spec)
  v = part_ck(EV, R, dict(G, mismatch=1), SR, SG, cls, k)
  put("A86K2_cK_good_run_mismatch", v["ok"], "cK (good run not equal to the spec)")
  # dK: refusal path writes the history (wop_h0 += 1 between calls after every differing read), forgotten within K
  if "wop_h0" in C.STATE_FIELDS:
    h0 = C.STATE_FIELDS["wop_h0"][0]

    def hb_(j, b):
      if rd[j]:
        x = (int.from_bytes(b[h0:h0 + 2], "big", signed=True) + 1) & 0xFFFF
        b[h0:h0 + 2] = x.to_bytes(2, "big")
    v = replay_pair(EV, R, G, SR, SG, cls, between_r=hb_, k=k)
    put("A86K2_refusal_writes_hist", v["ok"], v["parts_failing"])
    v = replay_pair(EV, R, G, SR, SG, wop_13tap(EV), k=k)
    put("A86K2_wop_13tap", v["ok"], v["parts_failing"])
    # the IIR on a spike pair (the good run against itself with MOTOR_W + 1500 on 5 steering calls)
    gsteer = [j for j in range(len(cg)) if SG["rec"][j]["pre"][C.STATE_FIELDS["steering"][0]] == 1]
    picks = gsteer[200::max(1, (len(gsteer) - 400) // 5)][:5]
    cs = []
    for j, c in enumerate(cg):
      c2 = dict(c)
      if j in picks:
        inp = dict(c["inputs"])
        w = inp[C.MOTOR_W]
        w = w - 65536 if w >= 32768 else w
        inp[C.MOTOR_W] = max(-32768, min(32767, w + 1500)) & 0xFFFF
        c2["inputs"] = inp
      cs.append(c2)
    GS = dict(G, calls=cs)
    v = replay_pair(EV, GS, G, SG, SG, iir_on_history(EV), k=k)
    put("A86K2_iir_on_history_spike_pair", v["ok"], v["parts_failing"], {"spike_calls": picks})
    pos = replay_pair(EV, GS, G, SG, SG, cls, k=k)
    out["positive(information): spike pair on the true spec"] = {"dK_ok": pos["ok"],
                                                               "h": pos["dK2_horizon"]["h_by_field(max calls since the last differing read)"]}
  else:
    for n_ in ("A86K2_refusal_writes_hist", "A86K2_wop_13tap", "A86K2_iir_on_history_spike_pair"):
      out[n_] = {"result": "not constructible (no wop_h fields in this spec)"}
  io_ = C.STATE_FIELDS["i_q16"][0]
  far = [j for j in range(nc_) if SR["rec"][j]["pre"][C.STATE_FIELDS["steering"][0]] == 1
         and all(abs(j - i) > 40 for i in range(nc_) if rd[i])]
  jf = far[len(far) // 2] if far else None

  def flip(j, b):
    if j == jf:
      b[io_ + 3] ^= 1
  v = replay_pair(EV, R, G, SR, SG, cls, between_r=flip, k=k)
  put("A86K2_i_q16_flip_between_calls", v["ok"], v["parts_failing"], {"after_call": jf})
  v = replay_pair(EV, R, G, SR, SG, d_pre_live(EV), live=True, k=k)
  put("A86K2_d_pre_live", v["ok"], v["parts_failing"])
  # the adopted A86 (d) synthetic on the side records: i_q16 low bit at entry and after fw_tick of 4 calls, equal reads
  far4 = [i for i in range(5, nc_ - 6) if not any(rd[j] for j in range(i - 3, i + 6)) and cr[i]["slot"] != 0]
  if far4:
    i0 = far4[len(far4) // 2]
    S2 = dict(SR, rec=list(SR["rec"]))
    for j in range(i0, i0 + 4):
      s_ = dict(S2["rec"][j])
      for key in ("pre", "post"):
        b_ = bytearray(s_[key])
        b_[io_ + 3] ^= 1
        s_[key] = bytes(b_)
      S2["rec"][j] = s_
    v = part_dk(EV, R, G, S2, SG, cls, k, with_live=False)
    put("A86K2_syn_i_q16_flip(A86 d control)", v["ok"], v["parts_failing"])
  return out


def plain_replay_ok(EV, R, SR, cls):
  """The replay the controls rest on reproduces the recorded run (every call's post block and slot)."""
  _, _, differ = replay(EV, cls, R["calls"], SR["rec"], SR["sizes"], R["cal_blob_end"])
  return differ


if __name__ == "__main__":
  raise SystemExit(__doc__ + "\n(imported by evaluate.py; " + os.path.basename(__file__) + " has no command line)")
