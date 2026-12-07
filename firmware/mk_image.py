"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 TEST image builder (WP1's toolchain/mk_image.py plus a calibration block). Not the release builder (WP7).
Stock image + cave blob at 0x4BB00 + calibration block at consts.CAL_ADDR + hook literal 0x490CC repointed + sum
re-sealed. The software ID byte 0x37ED7 and anything else outside the cave are left stock (WP7's job).

usage: mk_image.py CAVE_BIN OUT_IMAGE --cal NAME|default [--stock IMG] [--no-seal]
  --cal NAME  calibration from $EPS_SPEC_DIR/cal_sources.py (serialise_cal(for_car=False): a test block, not for a car),
              or "default" for consts.cal_values()
  --no-seal   skip the checksum fix (negative control: the start-up sum check must hang the ECU)

Asserts: stock SHA256; original bytes at every changed site (hook instructions, literal, erased cave, the init-data
byte 0x4BAB0 and the erased gap 0x4BAB1-0x4BAFF); boot block 0x0000-0x7FFF untouched; every changed byte is
attributed to the literal, the cave or the sum word. Prints the attributed diff.
"""
import argparse
import hashlib
import os
import struct
import sys

# EPS_SPEC_DIR if set (revision 2.2: eps_angle/spec22), else the sibling "spec"
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR")
                       or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "spec25"))
sys.path.insert(0, SPEC)
import consts as CONSTS  # noqa: E402
import cal_sources as CS  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "gen"))
import entries as ENT  # noqa: E402
ENTRIES = ENT.entries(CONSTS)  # every cave entry: its hook literal is repointed to its fixed address

# checksum seal: the builder's own implementation (builder/build_m1.py seal / verify_seals)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "builder"))
import build_m1 as BM  # noqa: E402
STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
SIZE = 0x60000
HOOK_INSN = 0x49042            # mov.l @(0x490CC,pc),r3 ; jsr @r3 ; mov.b r0,@(8,r12)
HOOK_INSN_BYTES = bytes.fromhex("d322430b")
LIT = 0x490CC
LKAS_OUTPUT = 0x0004A43A
CAVE_ORG, CAVE_END = 0x4BB00, 0x50000
INIT_BYTE, GAP_LO = 0x4BAB0, 0x4BAB1
SUM_AT = 0x5FF80
CRC_AT = (0x1FFE0, 0x1FFE4)


def die(msg):
  print("FAIL:", msg); sys.exit(1)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("cave_bin"); ap.add_argument("out")
  ap.add_argument("--stock", default=os.environ.get("EPS_STOCK_IMAGE"), help="your own stock image (EPS_STOCK_IMAGE)")
  ap.add_argument("--no-seal", action="store_true")
  ap.add_argument("--cal", required=True)
  ap.add_argument("--set", action="append", default=[], help="KEY=INT calibration override (revision 2.5: seed_n=25)")
  x = ap.parse_args()
  print(f"spec {SPEC} consts.py sha256 {hashlib.sha256(open(os.path.join(SPEC, 'consts.py'), 'rb').read()).hexdigest()}")
  vals = CONSTS.cal_values() if x.cal == "default" else CS.load(x.cal)
  for kv in x.set:
    k, v = kv.split("=")
    assert k in vals, k
    vals = dict(vals, **{k: int(v, 0)})
  cal = CONSTS.serialise_cal(vals)
  CAL_AT, CAL_END = CONSTS.CAL_ADDR, CONSTS.CAL_ADDR + len(cal)
  assert len(cal) == CONSTS.CAL_LENGTH and CAVE_ORG < CAL_AT and CAL_END <= CAVE_END

  if not x.stock: die("set EPS_STOCK_IMAGE (or --stock) to your own stock image backup")
  stock = open(x.stock, "rb").read()
  if hashlib.sha256(stock).hexdigest() != STOCK_SHA256: die("stock image SHA256 mismatch")
  if len(stock) != SIZE: die("stock image size")
  blob = open(x.cave_bin, "rb").read()
  if not 0 < len(blob) <= CAL_AT - CAVE_ORG: die(f"cave blob size {len(blob)} reaches the calibration block")

  # original bytes at every site we touch or rely on
  if stock[HOOK_INSN:HOOK_INSN + 4] != HOOK_INSN_BYTES: die("hook instructions at 0x49042 differ from stock")
  assert ENTRIES[0]["hook_literal"] == LIT and ENTRIES[0]["stock_target"] == LKAS_OUTPUT and ENTRIES[0]["org"] == CAVE_ORG
  for e in ENTRIES:
    lit, tgt = e["hook_literal"], e["stock_target"]
    if struct.unpack_from(">I", stock, lit)[0] != tgt: die(f"literal {lit:#x} is not {tgt:#010x} ({e['name']})")
    if stock.count(struct.pack(">I", tgt)) != 1: die(f"{tgt:#010x} occurs more than once in the image ({e['name']})")
  if stock[INIT_BYTE] != 0x00: die("init-data byte 0x4BAB0 is not 0x00")
  if any(b != 0xFF for b in stock[GAP_LO:CAVE_END]): die("cave 0x4BAB1-0x4FFFF is not fully erased")

  img = bytearray(stock)
  img[CAVE_ORG:CAVE_ORG + len(blob)] = blob
  img[CAL_AT:CAL_END] = cal
  for e in ENTRIES:
    struct.pack_into(">I", img, e["hook_literal"], e["org"])

  if not x.no_seal:
    BM.seal(img)
    seals = BM.verify_seals(img)
    for n, st, cm, okk in seals:
      print(f"{n}: stored {st:#x} computed {cm:#x} {'OK' if okk else 'BAD'}")
    if not all(s[3] for s in seals): die("seal verify failed on the sealed image")

  # attribute every changed byte
  if len(img) != SIZE: die("output size")
  if img[:0x8000] != stock[:0x8000]: die("boot block 0x0000-0x7FFF changed")
  for at in CRC_AT:
    if img[at:at + 4] != stock[at:at + 4]: die(f"CRC word {at:#x} changed (cave is outside both CRC ranges)")
  if img[INIT_BYTE] != 0x00 or any(b != 0xFF for b in img[GAP_LO:CAVE_ORG]): die("0x4BAB0-0x4BAFF disturbed")
  if any(b != 0xFF for b in img[CAVE_ORG + len(blob):CAL_AT]) or any(b != 0xFF for b in img[CAL_END:CAVE_END]):
    die("bytes written outside the blob and the calibration block")
  if bytes(img[CAL_AT:CAL_END]) != cal: die("calibration block not as serialised")
  diffs = [i for i in range(SIZE) if img[i] != stock[i]]
  groups = {f"literal 0x{e['hook_literal']:X}": [] for e in ENTRIES}
  groups.update({"cave": [], "cal": [], "sum 0x5FF80": [], "UNATTRIBUTED": []})
  lits = {e["hook_literal"]: f"literal 0x{e['hook_literal']:X}" for e in ENTRIES}
  for i in diffs:
    lit = next((a for a in lits if a <= i < a + 4), None)
    if lit is not None: groups[lits[lit]].append(i)
    elif CAVE_ORG <= i < CAVE_ORG + len(blob): groups["cave"].append(i)
    elif CAL_AT <= i < CAL_END: groups["cal"].append(i)
    elif SUM_AT <= i < SUM_AT + 2: groups["sum 0x5FF80"].append(i)
    else: groups["UNATTRIBUTED"].append(i)
  print(f"changed bytes: {len(diffs)}")
  for name, idx in groups.items():
    if not idx: continue
    lo, hi = idx[0], idx[-1]
    print(f"  {name:16s} {len(idx):4d} bytes in {lo:#07x}..{hi:#07x}: stock {stock[lo:hi + 1].hex()} -> {bytes(img[lo:hi + 1]).hex()}"
          if hi - lo < 24 else f"  {name:16s} {len(idx):4d} bytes in {lo:#07x}..{hi:#07x}")
  if groups["UNATTRIBUTED"]: die("unattributed changes at " + ", ".join(hex(i) for i in groups["UNATTRIBUTED"][:20]))
  if x.no_seal and groups["sum 0x5FF80"]: die("unsealed image has a changed sum word")
  if not x.no_seal and not groups["sum 0x5FF80"] and diffs:
    print("note: sum word unchanged (the change happened to be sum-neutral)")
  # cave bytes written over 0xFF: list the non-0xFF count
  print(f"calibration {x.cal}: {len(cal)} bytes at {CAL_AT:#x}..{CAL_END - 1:#x}, cal_id 0x{CONSTS.cal_id_of(cal):04X}")
  print(f"cave blob {len(blob)} bytes at {CAVE_ORG:#x}..{CAVE_ORG + len(blob) - 1:#x}, all over erased flash; "
        + "; ".join(f"literal 0x{e['hook_literal']:X} now {struct.unpack_from('>I', img, e['hook_literal'])[0]:#010x} ({e['name']})" for e in ENTRIES)
        + f"; sum word {struct.unpack_from('>H', img, SUM_AT)[0]:#06x} "
        f"(stock {struct.unpack_from('>H', stock, SUM_AT)[0]:#06x})")
  open(x.out, "wb").write(img)
  print(f"wrote {x.out} sha256 {hashlib.sha256(img).hexdigest()}")


if __name__ == "__main__":
  main()
