#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP7 part B and D: boot images from reset in the emulator (worktree sh2a-eps-emu-angle, used read-only) and watch the
start-up and background integrity checks.

  boot_check.py variants TEST_IMG OUTDIR          negative-control images (+ manifest.json), from a TEST image
  boot_check.py boot IMG [IMG ...] --json OUT [--ms 6000] [--seg PKL] [--uds-at S]
                                                    boot from the reset vector with the logged drive's CAN frames,
                                                    record the checkpoints below; optionally inject a UDS
                                                    ReadDataByIdentifier F188 request on 0x730 and capture 0x738
  boot_check.py loopsum PKL [PKL ...]              summarise WP6 loop.py result files (cave refusal evidence)

Checkpoints (PCs from the listing [read]):
  0x5D0F8 application entry = *(0x20000), reached when the boot block's start-up window ends
  0x5D11E bsr to the 16-bit sum FUN_5CF50 (before the RAM test)
  0x5D0F6 sum matched (rts/n);  0x5D0F2 sum mismatched (bra back into the sum loop: re-sums forever)
  0x3C540 main loop pacing busy-wait (first hit = first main-loop tick)
  0x5C2FC / 0x5C3F0 CRC-32 block A / B residue compare (r10 / r1 against 0xC704DD7B)
  0x5C0B8 the CRC judge sets fault bit 0x20000000 in 0xFFF813E8
  0x4BB00 cave entry; 0x4A43A lkas_output entry
  revision 2.5, per image: the address the seed hook literal (consts.SEED_HOOK_LITERAL) holds in that image (stock:
  0x4B734 itself; M1: the seed entry) and consts.SEED_HOOK_STOCK 0x4B734, so a run shows the seed hook being reached
  and the stock function still being called through it
  V5.3: every boot run records coverage over the whole flash (0..0x60000): executed_pcs, cave2_pcs (0x5B1CC-0x5BFFF)
  and erased_pcs. Any executed PC that reads 0xFFFF fails `boot` (exit 1). variants adds cave2_flip and cal53_flip
  when the image carries region 2 (both inside SUM-16).
"""
import argparse
import hashlib
import json
import os
import pickle
import struct
import sys

sys.dont_write_bytecode = True                             # no __pycache__ in the read-only spec/firmware/emulator dirs
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "builder")]
import build_image as B  # noqa: E402

# inputs not in this repository (README "Inputs")
EMU = os.environ.get("SH2A_EMU", "")
SRAM = os.environ.get("EPS_STOCK_SRAM", "")
EEPROM = os.environ.get("EPS_STOCK_EEPROM", "")
SEG = os.path.join(os.environ.get("EPS_DRIVES_DIR", ""), "279.pkl")

APP_ENTRY, SUM_CALL, SUM_OK, SUM_BAD = 0x5D0F8, 0x5D11E, 0x5D0F6, 0x5D0F2
WAIT0 = 0x3C540
CRC_A_CMP, CRC_B_CMP, CRC_FAULT_SET = 0x5C2FC, 0x5C3F0, 0x5C0B8
CAVE, LKAS = 0x4BB00, 0x4A43A
FAULT_WORD, RESIDUE_TX = 0xFFF813E8, 0xFFF8197C
STOPS = (APP_ENTRY, SUM_CALL, SUM_OK, SUM_BAD, WAIT0, CRC_A_CMP, CRC_B_CMP, CRC_FAULT_SET, CAVE, LKAS)


def stops_for(img_path):
  """STOPS plus the seed hook's target in this image and the stock su function (revision 2.5)."""
  C = spec_mods()[0]
  img = open(img_path, "rb").read()
  extra = {struct.unpack_from(">I", img, C.SEED_HOOK_LITERAL)[0], C.SEED_HOOK_STOCK}
  return tuple(sorted(set(STOPS) | extra))
UDS_REQ, UDS_RSP = 0x730, 0x738
SUM_BAD_STOP = 3


def sha(b):
  return hashlib.sha256(b).hexdigest()


COV_TOP = 0x60000   # V5.3: coverage over the whole flash, so an executed PC in region 2 or on erased flash is seen


def erased_guard(cov, img):
  """V5.3: the executed PCs of a boot run (cpu.cov_on(COV_TOP)). With exceptions on, an erased PC (0xFFFF) is silent:
  the general illegal-instruction exception runs the application's handler. Every executed PC must read as code."""
  pcs = [2 * i for i in range(COV_TOP // 2) if cov[i]]
  erased = [p for p in pcs if img[p:p + 2] == b"\xff\xff"]
  r2 = [p for p in pcs if B.CR.R2_WINDOW[0] <= p < B.CR.R2_WINDOW[1]]
  return {"executed_pcs": len(pcs), "erased_pcs": [hex(p) for p in erased],
          "cave2_pcs": {"n": len(r2), "lo": hex(min(r2)) if r2 else None, "hi": hex(max(r2)) if r2 else None}}


def spec_mods():
  """(consts, cal_sources, reference_model) of the spec in use: EPS_SPEC_DIR, else eps_angle/spec (as the builder)."""
  b = B.Build(B.parse_args(["--checklist"]), log=lambda *a, **k: None)
  b.load_spec()
  print(f"boot_check: spec {b.spec_label} consts.py sha256 {b.consts_sha}", file=sys.stderr)
  return b.C, b.CS, b.A


# ---- variants --------------------------------------------------------------------------------------------------------
def variants(test_img, outdir):
  base = open(test_img, "rb").read()
  if not os.path.basename(test_img).startswith("TEST-ONLY-NOT-FOR-CAR_"):
    raise SystemExit("variants are made from a TEST image only")
  os.makedirs(outdir, exist_ok=True)
  C = spec_mods()[0]
  C_ADDR = C.CAL_ADDR                      # from the spec in use (2.3: 0x4E000), never a literal
  out = {}

  def emit(name, img, what):
    p = os.path.join(outdir, f"TEST-ONLY-NOT-FOR-CAR_neg_{name}.bin")
    open(p, "wb").write(img)
    seals = {n: okk for n, _, _, okk in B.verify_seals(img)}
    out[name] = {"file": os.path.basename(p), "sha256": sha(img), "what": what, "seals": seals,
                 "differs_from_test_image_at": [hex(i) for i in range(len(img)) if img[i] != base[i]][:8]}

  img = bytearray(base)
  img[0x4C000] ^= 0x01
  emit("cave_flip", bytes(img), "cave byte 0x4C000 bit 0 flipped after sealing; nothing re-sealed")
  seed = struct.unpack_from(">I", base, C.SEED_HOOK_LITERAL)[0]   # the seed entry, as this image's literal says
  if not C.CAVE_START < seed < C.CAL_ADDR:
    raise SystemExit(f"seed hook literal {C.SEED_HOOK_LITERAL:#x} holds {seed:#x}, not a cave address")
  img = bytearray(base)
  img[seed + 0x10] ^= 0x01
  emit("cave_flip_seed", bytes(img), f"seed trampoline byte {seed + 0x10:#x} bit 0 flipped after sealing; nothing re-sealed")
  img = bytearray(base)
  img[C_ADDR + 0x100] ^= 0x01
  emit("cal_flip", bytes(img), f"calibration byte {C_ADDR + 0x100:#x} bit 0 flipped after sealing; nothing re-sealed")
  img = bytearray(base)
  struct.pack_into(">I", img, 0x1FFE4, B.S.u32(base, 0x1FFE4) ^ 1)
  struct.pack_into(">H", img, 0x5FF80, B.sum16(img))
  emit("stale_crc_b", bytes(img), "CRC-32 B word 0x1FFE4 off by one bit (stale), SUM-16 re-sealed over it")
  img = bytearray(base)
  img[0x15000] ^= 0x01                      # data inside CRC block B changed, CRC not recomputed, sum re-sealed
  struct.pack_into(">H", img, 0x5FF80, B.sum16(img))
  emit("stale_crc_b_data", bytes(img), "byte 0x15000 in CRC-32 block B changed, CRC word left stale, SUM-16 re-sealed")
  img = bytearray(base)
  struct.pack_into(">H", img, 0x5FF80, B.S.u16(open(B.DEF_STOCK, "rb").read(), 0x5FF80))
  emit("stale_sum", bytes(img), "SUM-16 word 0x5FF80 left at the stock value 0x594A")
  img = bytearray(base)
  img[C_ADDR + 0x100] ^= 0x01
  struct.pack_into(">H", img, 0x5FF80, B.sum16(img))
  emit("cal_corrupt_resealed", bytes(img), f"calibration byte {C_ADDR + 0x100:#x} bit 0 flipped, CAL_ID and sum_fix NOT updated, "
       "image SUM-16 re-sealed: the boot checks pass, the cave's own calibration check must refuse")
  if B.CR.check_image(base, C):     # V5.3: region 2 and cal53 lie inside SUM-16 (outside CRC A/B)
    img = bytearray(base)
    img[B.CR.R2_ORG + 0x10] ^= 0x01
    emit("cave2_flip", bytes(img), f"region-2 byte {B.CR.R2_ORG + 0x10:#x} bit 0 flipped after sealing; nothing re-sealed")
    img = bytearray(base)
    img[B.CR.CAL53_ADDR + 4] ^= 0x01
    emit("cal53_flip", bytes(img), f"cal53 byte {B.CR.CAL53_ADDR + 4:#x} bit 0 flipped after sealing; nothing re-sealed")
  json.dump({"base": os.path.basename(test_img), "base_sha256": sha(base), "variants": out},
            open(os.path.join(outdir, "manifest.json"), "w"), indent=1, sort_keys=True)
  for k, v in out.items():
    print(k, v["sha256"][:12], v["seals"], v["what"])


# ---- boot probe ------------------------------------------------------------------------------------------------------
def uds_frames(t_s, F):
  """ISO-TP: single frame 03 22 F1 88 on 0x730 at t_s; flow control 30 00 00 sent 5 ms later and again every 50 ms
  for 0.3 s (the harness has no feedback path; the ECU ignores a flow control it is not waiting for) [inferred]."""
  fr = [(int(t_s * F), UDS_REQ, False, False, bytes.fromhex("0322F18800000000"), "uds")]
  for k in range(7):
    fr.append((int((t_s + 0.005 + 0.05 * k) * F), UDS_REQ, False, False, bytes.fromhex("3000000000000000"), "uds"))
  return fr


def boot(img_path, ms, seg, uds_at=None, plain=False):
  """plain=True: boot.Boot alone (stock EEPROM image and SRAM seed, no CAN replay, no companion/sensor models), as
  WP1's pc_sample.py. Used for images that hang in the start-up sum: with the replay models attached the emulator
  becomes very slow once the firmware stops servicing them."""
  sys.path.insert(0, EMU)
  import replay  # noqa: E402
  from replay import F  # noqa: E402
  stops = stops_for(img_path)
  if plain:
    return boot_plain(img_path, ms, F, stops)
  orig = replay.fill_capture_gaps
  if uds_at is not None:
    def wrapped(frames, *a, **kw):
      frames, holes = orig(frames, *a, **kw)
      frames = sorted(frames + uds_frames(uds_at, F), key=lambda f: f[0])
      return frames, holes
    replay.fill_capture_gaps = wrapped
  a = replay.make_parser().parse_args([seg, "--target", "mazda-cx5", "--img", img_path, "--sram-init",
                                       SRAM, "--eeprom", EEPROM, "--start", "0",
                                       "--dur", str(ms / 1000.0)])
  try:
    b, m, can, tx, sens, d = replay.setup(a, list(stops))
  finally:
    replay.fill_capture_gaps = orig
  cpu = b.cpu
  rd = cpu.read
  cov = cpu.cov_on(COV_TOP)
  ev = {"first": {}, "count": {s: 0 for s in stops}, "crc_a": [], "crc_b": [], "fault_set": []}

  def on_stop(bb, pc):
    t = bb.m.now() / F
    s = bb.cpu.s
    ev["count"][pc] += 1
    ev["first"].setdefault(pc, t)
    if pc == CRC_A_CMP and len(ev["crc_a"]) < 4:
      ev["crc_a"].append((t, s.r[10], s.r[2]))
    elif pc == CRC_B_CMP and len(ev["crc_b"]) < 4:
      ev["crc_b"].append((t, s.r[1], s.r[7]))
    elif pc == CRC_FAULT_SET and len(ev["fault_set"]) < 4:
      ev["fault_set"].append((t, rd(FAULT_WORD, 4)))
    elif pc == SUM_BAD and ev["count"][pc] >= SUM_BAD_STOP:
      # the start-up sum mismatched SUM_BAD_STOP times in a row and branched back into the sum loop each time: the
      # application never starts. Stop here; emulating the endless re-sum further adds nothing (and the watchdog
      # path makes it very slow in the emulator).
      ev["sum_hang"] = {"t": t, "mismatches": ev["count"][pc], "r2_stored": hex(s.r[2]), "r6_computed": hex(s.r[6])}
      return False
    return True

  end = int((a.boot + ms / 1000.0) * F)
  reason = None
  while m.now() < end:
    r = b.run(10**12, min(end, m.now() + int(0.25 * F)), on_stop=on_stop)
    if r != "virtual-time budget reached":
      reason = r
      break
  if "sum_hang" in ev:
    reason = (f"stopped by the harness: start-up SUM-16 mismatched {ev['sum_hang']['mismatches']} times "
              f"(stored {ev['sum_hang']['r2_stored']}, computed {ev['sum_hang']['r6_computed']}); "
              "each time 0x5D0F2 branched back into the sum loop")
  img = open(img_path, "rb").read()
  res = {"img": os.path.basename(img_path), "img_sha256": sha(img), "ms": ms, "boot_offset_s": a.boot,
         "reason": reason or "virtual-time budget reached", "t_end": m.now() / F,
         "first": {hex(k): round(v, 6) for k, v in sorted(ev["first"].items())},
         "count": {hex(k): v for k, v in ev["count"].items()},
         "crc_a": [(round(t, 4), hex(x), hex(y)) for t, x, y in ev["crc_a"]],
         "crc_b": [(round(t, 4), hex(x), hex(y)) for t, x, y in ev["crc_b"]],
         "fault_set": [(round(t, 4), hex(v)) for t, v in ev["fault_set"]],
         "fault_word_end": hex(rd(FAULT_WORD, 4)), "residue_tx_end": hex(rd(RESIDUE_TX, 4)),
         "pc_end": hex(cpu.s.pc), "sum_hang": ev.get("sum_hang"),
         "tx_ids": {}, "uds": None, **erased_guard(cov, img)}
  for t_, j, mb in tx:
    res["tx_ids"][str(j)] = res["tx_ids"].get(str(j), 0) + 1
  # TX payloads per mailbox: the distinct data bytes before and after the first CRC fault (or the last 1 s)
  tf = ev["fault_set"][0][0] if ev["fault_set"] else None
  if tf is not None:
    pre, post = {}, {}
    for t_, j, mb in tx:
      tt = t_ / F
      if tf - 1.0 <= tt < tf:
        pre.setdefault(str(j), set()).add(bytes(mb).hex())
      elif tf + 0.5 <= tt:
        post.setdefault(str(j), set()).add(bytes(mb).hex())
    res["tx_around_fault"] = {j: {"pre_distinct": len(pre.get(j, ())), "post_distinct": len(post.get(j, ())),
                                  "post_sample": sorted(post.get(j, ()))[:3], "pre_sample": sorted(pre.get(j, ()))[:3],
                                  "only_post": sorted(post.get(j, set()) - pre.get(j, set()))[:3]}
                              for j in sorted(set(pre) | set(post))}
  res["tx_last"] = {}
  for t_, j, mb in tx:
    res["tx_last"][str(j)] = bytes(mb).hex()
  if uds_at is not None:
    res["uds"] = uds_collect(tx, F, uds_at, can)
  return res


def boot_plain(img_path, ms, F, stops=STOPS):
  import boot as BT  # noqa: E402  (emulator worktree)
  import periph  # noqa: E402
  periph.EEPROM_IMAGE = open(EEPROM, "rb").read()
  periph.EEPROM_ERASED_READ = 0xFF
  b = BT.Boot(img_path, target="mazda-cx5", sram_path=SRAM, stops=list(stops))
  rd = b.cpu.read
  cov = b.cpu.cov_on(COV_TOP)
  ev = {"first": {}, "count": {s_: 0 for s_ in stops}}

  def on_stop(bb, pc):
    t = bb.m.now() / F
    ev["count"][pc] += 1
    ev["first"].setdefault(pc, t)
    if pc == SUM_BAD and ev["count"][pc] >= SUM_BAD_STOP:
      ev["sum_hang"] = {"t": t, "mismatches": ev["count"][pc], "r2_stored": hex(bb.cpu.s.r[2]),
                        "r6_computed": hex(bb.cpu.s.r[6])}
      return False
    return True
  end = int(ms / 1000.0 * F)
  reason = None
  while b.m.now() < end:
    r = b.run(10**12, min(end, b.m.now() + int(0.25 * F)), on_stop=on_stop)
    if r != "virtual-time budget reached":
      reason = r
      break
  if "sum_hang" in ev:
    reason = (f"stopped by the harness: start-up SUM-16 mismatched {ev['sum_hang']['mismatches']} times "
              f"(stored {ev['sum_hang']['r2_stored']}, computed {ev['sum_hang']['r6_computed']}); "
              "each time 0x5D0F2 branched back into the sum loop")
  img = open(img_path, "rb").read()
  return {"img": os.path.basename(img_path), "img_sha256": sha(img), "mode": "plain boot (no replay)", "ms": ms,
          "reason": reason or "virtual-time budget reached", "t_end": b.m.now() / F,
          "first": {hex(k): round(v, 6) for k, v in sorted(ev["first"].items())},
          "count": {hex(k): v for k, v in ev["count"].items()}, "sum_hang": ev.get("sum_hang"),
          "fault_word_end": hex(rd(FAULT_WORD, 4)), "pc_end": hex(b.cpu.s.pc),
          "wdt": {"started": b.m.wdt.started, "fired": b.m.wdt.fired}, **erased_guard(cov, img)}


def uds_collect(tx, F, uds_at, can):
  """Every frame the ECU transmitted with CAN ID 0x738 after the request (tx entries are mailbox images: ID << 2 in
  bytes 0-1, data in bytes 6-13), and the ISO-TP payload reassembled from them."""
  out = []
  for t_, j, mb in tx:
    d = bytes(mb)
    if t_ / F >= uds_at - 0.001 and struct.unpack(">H", d[:2])[0] >> 2 == UDS_RSP:
      out.append((round(t_ / F, 4), j, d[6:14].hex()))
  payload = b""
  for _, _, h in out:
    d = bytes.fromhex(h)
    if d[0] >> 4 == 0:
      payload = d[1:1 + d[0]]
    elif d[0] >> 4 == 1:
      payload = d[2:8]
    elif d[0] >> 4 == 2:
      payload += d[1:8]
  ascii_ = payload[3:].rstrip(b"\0").decode("ascii", "replace") if payload[:3] == bytes.fromhex("62f188") else None
  return {"frames": out[:12], "payload_hex": payload.hex(), "f188_ascii": ascii_}


# ---- loop.py summaries -----------------------------------------------------------------------------------------------
def loopsum(paths):
  """Summarise loop.py results. With two or more files, the first is compared with each other one: the output-stage
  log rows at the monitor entry 0x1D200 and the stock CAN TX frames (mailboxes other than the cave's two)."""
  C, _, A = spec_mods()
  rows, runs = [], []
  for p in paths:
    r = pickle.load(open(p, "rb"))
    runs.append(r)
    F = r["F"]
    calls = r["calls"]
    reasons, slot_w, fade_w = {}, 0, 0
    for c in calls:
      rs = c.get("ref_reason")
      if rs is not None:
        nm = C.REASON_NAMES.get(rs, rs)
        reasons[nm] = reasons.get(nm, 0) + 1
      ws = c.get("writes", [])
      if any(ad <= C.SLOT < ad + n for ad, n in ws):
        slot_w += 1
      if any(ad in (C.FADE_GAIN, C.FADE_INTEG) for ad, n in ws):
        fade_w += 1
    mb = {}
    for t_, j, d in r["tx"]:
      mb.setdefault(j, []).append((t_ / F, bytes(d)))
    cave_tx = {}
    for j, fr in mb.items():
      can_id = struct.unpack(">H", fr[0][1][:2])[0] >> 2          # mailbox image: ID << 2, DLC at +4, data at +6
      data = [d[6:14] for _, d in fr]
      if can_id == C.ADDR_FB_FAST:
        fast = [A.decode_fast(d) for d in data]
        cave_tx[f"0x6B2 (mailbox {j})"] = {
          "frames": len(fr), "reason": {str(C.REASON_NAMES.get(k, k)): sum(1 for x in fast if x["reason"] == k)
                                        for k in sorted({x["reason"] for x in fast})},
          "running": sum(x["running"] for x in fast), "armed": sum(x["armed"] for x in fast),
          "fault": sum(x["fault"] for x in fast), "chk_ok": all(x["chk_ok"] for x in fast)}
      elif can_id == C.ADDR_FB_SLOW:
        slow = [A.decode_slow(d) for d in data]
        ident = sorted({(x.get("build"), x.get("cal_id")) for x in slow if x.get("page") == C.PAGE_IDENT})
        cave_tx[f"0x6B3 (mailbox {j})"] = {"frames": len(fr), "layout": sorted({x["layout"] for x in slow}),
                                           "ident(build, cal_id)": [(b_, hex(c_)) for b_, c_ in ident]}
    rows.append({"file": os.path.basename(p), "img_sha256": r["img_sha256"], "m1": r["m1"], "reason": r["reason"],
                 "main_loop_passes": len(r["passes"]), "first_pass_t": r["passes"][0][0] if r["passes"] else None,
                 "cave_calls": len(calls), "first_cave_t": calls[0]["t"] if calls else None,
                 "slot_writes": slot_w, "fade_writes": fade_w, "spec_reason": reasons,
                 "spec_mismatch": r["mismatch"], "stray": r["stray"][:3], "t6": r["t6"],
                 "tx_per_mailbox": {j: len(v) for j, v in sorted(mb.items())}, "cave_tx": cave_tx,
                 "m1_frames_replaced": (r.get("m1_info") or {}).get("replaced"), "wdt": r["wdt"]})
  if len(runs) > 1:
    r0 = runs[0]
    for r in runs[1:]:
      la, lb = r0["log"], r["log"]
      n = min(len(la), len(lb))
      first = next((i for i in range(n) if la[i][1:] != lb[i][1:]), None)
      ta = [(t_, j, bytes(d)) for t_, j, d in r0["tx"] if j in (49, 50, 51)]
      tb = [(t_, j, bytes(d)) for t_, j, d in r["tx"] if j in (49, 50, 51)]
      dd = [(i, x, y) for i, (x, y) in enumerate(zip(ta, tb)) if x[1:] != y[1:]]
      ftx = dd[0][0] if dd else None
      shift = [abs(y[0] - x[0]) / r0["F"] * 1e6 for x, y in zip(ta, tb)]
      rows.append({"compare": f"{os.path.basename(paths[0])} vs {os.path.basename(r['img'])}",
                   "log_rows": (len(la), len(lb)), "first_differing_log_row": first,
                   "first_differing_log_row_t": la[first][0] if first is not None else None,
                   "stock_tx_frames": (len(ta), len(tb)), "first_differing_stock_tx": ftx,
                   "stock_tx_data_identical": not dd and len(ta) == len(tb),
                   "stock_tx_differing": {"count": len(dd), "by_can_id": {hex(struct.unpack(">H", x[2][:2])[0] >> 2): 0 for _, x, _ in dd},
                                          "first_t": dd[0][1][0] / r0["F"] if dd else None,
                                          "samples": [(round(x[0] / r0["F"], 4), x[2][6:14].hex(), y[2][6:14].hex()) for _, x, y in dd[:4]]},
                   "max_tx_time_shift_us": round(max(shift, default=0), 3),
                   "log_identical_excluding_time": first is None and len(la) == len(lb)})
  print(json.dumps(rows, indent=1, default=str))
  return rows


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sp = ap.add_subparsers(dest="cmd", required=True)
  v = sp.add_parser("variants")
  v.add_argument("test_img")
  v.add_argument("outdir")
  bt = sp.add_parser("boot")
  bt.add_argument("imgs", nargs="+")
  bt.add_argument("--json", required=True)
  bt.add_argument("--ms", type=float, default=6000)
  bt.add_argument("--seg", default=SEG)
  bt.add_argument("--uds-at", type=float, default=None)
  bt.add_argument("--plain", action="store_true", help="boot.Boot alone, no CAN replay (see boot())")
  ls = sp.add_parser("loopsum")
  ls.add_argument("pkls", nargs="+")
  x = ap.parse_args()
  if x.cmd == "variants":
    variants(x.test_img, x.outdir)
  elif x.cmd == "boot":
    res = [boot(p, x.ms, x.seg, x.uds_at, x.plain) for p in x.imgs]
    json.dump(res, open(x.json, "w"), indent=1)
    for r in res:
      print(json.dumps(r))
    bad = [(r["img"], r["erased_pcs"][:4]) for r in res if r["erased_pcs"]]
    if bad:                         # V5.3: an executed PC on erased flash (0xFFFF) fails the run
      raise SystemExit(f"FAIL erased flash executed: {bad}")
  else:
    loopsum(x.pkls)


if __name__ == "__main__":
  main()
