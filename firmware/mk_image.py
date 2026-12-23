"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 TEST image builder (WP1's toolchain/mk_image.py plus a calibration block). Not the release builder (WP7).
Stock image + cave blob at 0x4BB00 + calibration block at consts.CAL_ADDR + hook literal 0x490CC repointed + sum
re-sealed. The software ID byte 0x37ED7 and anything else outside the cave are left stock (WP7's job).
V5.3 (spec 3.3, consts.REV33): + region 2 (cave2.bin) at 0x5B200 and the cal53 block at consts.CAL53_ADDR, both placed
by firmware/cave_regions.py (the one definition every loader uses).
V6 (consts.REV6, V6=1 in the environment): + region 3 (cave3.bin) at consts.R3_ORG and the cal6 block at
consts.CAL6_ADDR, placed by cave_regions.place the same way. A build that declares region 3 (cave3.bin, or an r3 row in
regions.json) under a spec without REV6 is refused, and so is a V6 spec without region 3 (cave_regions.check_regions).

usage: mk_image.py CAVE OUT_IMAGE --cal NAME|default|v6:NAME [--stock IMG] [--no-seal] [--cave2 BIN] [--cave3 BIN] [--rev32]
  CAVE        a firmware build directory (cave.bin, and cave2.bin + regions.json when region 2 exists, cave3.bin when
              region 3 exists), or a region-1 file (cave.bin / cave_v52.bin): then region 2 only with --cave2, region 3
              only with --cave3
  --cal NAME  calibration from $EPS_SPEC_DIR/cal_sources.py (serialise_cal(for_car=False): a test block, not for a car),
              or "default" for consts.cal_values(), or (V6) "v6:NAME" for consts.v6_cal(NAME) (a V6 shipping
              calibration: main + cal53 + cal6, e.g. v6:R-S0); any other calibration under V6 gets the default cal6
              block (consts.serialise_cal6(None))
  --no-seal   skip the checksum fix (negative control: the start-up sum check must hang the ECU)
  --rev32     consts.set_rev33(False) first: the V5.2 layout (no region 2, no cal53)

Asserts: stock SHA256; original bytes at every changed site (hook instructions, literal, erased cave, the init-data
byte 0x4BAB0 and the erased gap 0x4BAB1-0x4BAFF, the erased run 0x5B1CC-0x5BFFF); boot block 0x0000-0x7FFF untouched;
region 1's words naming region 2 are exactly consts.R2_LITERALS and point at loaded code (none without region 2);
region 2 below R2_END; the guard bands 0x5B1CC-0x5B1FF and 0x5BF0C-0x5BFFF stay 0xFF; every changed byte is
attributed to the literal, the cave (the region-2 call literals (consts.R2_LITERALS) are inside it), cave2, the cal, cal53 or the sum
word. Prints the attributed diff.
"""
import argparse
import hashlib
import os
import struct
import sys

# EPS_SPEC_DIR if set (revision 2.2: eps_angle/spec22), else the sibling "spec"
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR")
                       or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "spec30"))
sys.path.insert(0, SPEC)
import consts as CONSTS  # noqa: E402
import cal_sources as CS  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "gen"))
import entries as ENT  # noqa: E402
ENTRIES = ENT.entries(CONSTS)  # every cave entry: its hook literal is repointed to its fixed address

# checksum seal: the builder's own implementation (builder/build_m1.py seal / verify_seals)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "builder"))
import build_m1 as BM  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cave_regions as CR  # noqa: E402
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
  ap.add_argument("cave"); ap.add_argument("out")
  ap.add_argument("--cave2", default=None, help="region-2 file when CAVE is a region-1 file")
  ap.add_argument("--cave3", default=None, help="V6: region-3 file when CAVE is a region-1 file (needs --cave2)")
  ap.add_argument("--rev32", action="store_true", help="consts.set_rev33(False): the V5.2 layout")
  ap.add_argument("--stock", default=os.environ.get("EPS_STOCK_IMAGE"), help="your own stock image (EPS_STOCK_IMAGE)")
  ap.add_argument("--no-seal", action="store_true")
  ap.add_argument("--cal", required=True)
  ap.add_argument("--set", action="append", default=[], help="KEY=INT calibration override (revision 2.5: seed_n=25)")
  x = ap.parse_args()
  if x.rev32 and hasattr(CONSTS, "set_rev33"):
    CONSTS.set_rev33(False)
  elif x.rev32 and getattr(CONSTS, "REV33", False):
    die("--rev32: the spec has REV33 but no set_rev33")
  # V6: the V6 layout prints its own line; was: one line, V5.3 two regions or V5.2 single region
  print(f"layout: {'V6 three regions (REV6)' if CR.rev6(CONSTS) else 'V5.3 two regions (REV33)' if CR.rev33(CONSTS) else 'V5.2 single region'}")
  print(f"spec {SPEC} consts.py sha256 {hashlib.sha256(open(os.path.join(SPEC, 'consts.py'), 'rb').read()).hexdigest()}")
  # V6: a build declaring region 3 under a spec without REV6 is refused here, before any region is read (never
  # placed as two regions); cave_regions.load refuses it too
  if os.path.isdir(x.cave) and not CR.rev6(CONSTS):
    try:
      r3_rows = [e for e in CR.extra_regions(x.cave, CONSTS) if e["name"] == "r3"]
    except CR.CaveRegionError as e:
      die(f"{x.cave}: {e}")
    if r3_rows or os.path.isfile(os.path.join(x.cave, "cave3.bin")):
      die(f"{x.cave} declares region 3 (cave3.bin / regions.json r3) but the spec is not V6 (consts.REV6 false; V6=1 in "
          "the environment): a three-region build is never placed as two")
  if x.cave3 and not CR.rev6(CONSTS):
    die("--cave3 (region 3) but the spec is not V6 (consts.REV6 false; V6=1 in the environment)")
  cal6_vals = None                                       # V6: the cal6 dict (None = consts.serialise_cal6's default)
  if x.cal.startswith("v6:"):                            # V6: a V6 shipping calibration (main + cal6)
    if not CR.rev6(CONSTS):
      die(f"--cal {x.cal}: a V6 calibration needs a V6 spec (consts.REV6; V6=1 in the environment)")
    vals, cal6_vals = CONSTS.v6_cal(x.cal[3:])
  else:
    vals = CONSTS.cal_values() if x.cal == "default" else CS.load(x.cal)
  for kv in x.set:
    k, v = kv.split("=")
    assert k in vals, k
    vals = dict(vals, **{k: int(v, 0)})
  if cal6_vals is None:
    cal6_vals = vals.get("_cal6")                        # V6: serialise_cal's cal_id covers the same cal6 block
  try:
    blocks = CR.cal_blocks(vals, CONSTS, cal6=cal6_vals)   # V6: + cal6 under REV6; was: CR.cal_blocks(vals, CONSTS)
  except (CR.CaveRegionError, ValueError) as e:            # V6: + ValueError (validate_cal's refusal, as a FAIL line)
    die(str(e))
  cal = blocks[0][1]
  cal53 = blocks[1][1] if len(blocks) > 1 else None
  cal6 = blocks[2][1] if len(blocks) > 2 else None       # V6: the cal6 block (REV6)
  if cal6 is not None and not (blocks[2][0] == CR.CAL6_ADDR == CONSTS.CAL6_ADDR and len(cal6) == CONSTS.CAL6_LENGTH
                               == CR.CAL6_LENGTH):
    die("cal6 address / length differ from consts")
  assert blocks[0][0] == CONSTS.CAL_ADDR and cal == CONSTS.serialise_cal(vals)
  CAL_AT, CAL_END = CONSTS.CAL_ADDR, CONSTS.CAL_ADDR + len(cal)
  assert len(cal) == CONSTS.CAL_LENGTH and CAVE_ORG < CAL_AT and CAL_END <= CAVE_END

  if not x.stock: die("set EPS_STOCK_IMAGE (or --stock) to your own stock image backup")
  stock = open(x.stock, "rb").read()
  if hashlib.sha256(stock).hexdigest() != STOCK_SHA256: die("stock image SHA256 mismatch")
  if len(stock) != SIZE: die("stock image size")
  try:
    if os.path.isdir(x.cave):
      if x.cave2: die("--cave2 with a build directory (its cave2.bin is used)")
      if x.cave3: die("--cave3 with a build directory (its cave3.bin is used)")   # V6
      regions = CR.load(x.cave, CONSTS, strict=True)
    elif x.cave3:                                        # V6: region 3 from an explicit file
      regions = CR.load_files(x.cave, x.cave2, CONSTS, strict=True, r3_path=x.cave3)
    else:
      regions = CR.load_files(x.cave, x.cave2, CONSTS, strict=True)
  except CR.CaveRegionError as e:
    die(str(e))
  blob = regions[0][1]
  blob2 = regions[1][1] if len(regions) > 1 else None
  r3_org, blob3 = regions[2] if len(regions) > 2 else (None, None)   # V6: region 3 (cave_regions placed it, r3=True)
  if len(regions) > 4: die(f"{len(regions)} regions loaded, at most three exist")
  if (blob2 is None) != (cal53 is None): die("region 2 and cal53 go together (REV33 with region 2, or neither)")
  if (blob3 is None) != (cal6 is None): die("region 3 and cal6 go together (REV6 with region 3, or neither)")   # V6
  if blob3 is not None and not CR.rev6(CONSTS): die("region 3 loaded but the spec is not V6")                   # V6
  if not 0 < len(blob) <= CAL_AT - CAVE_ORG: die(f"cave blob size {len(blob)} reaches the calibration block")
  R2_LO, R2_HI = CR.R2_WINDOW
  R3_LO, R3_HI = CR.R3_WINDOW                            # V6: the region-3 erased run 0x5749E-0x57BFF
  if blob2 is not None and not 0 < len(blob2) <= CR.R2_END - CR.R2_ORG: die(f"region 2 size {len(blob2)} reaches cal53")
  if blob3 is not None and not (r3_org == CONSTS.R3_ORG and 0 < len(blob3) <= CR.R3_END - r3_org):   # V6
    die(f"region 3 at {r3_org:#x} size {len(blob3)}: not at consts.R3_ORG or reaches cal6")
  if cal53 is not None and not (CR.CAL53_ADDR == CONSTS.CAL53_ADDR and len(cal53) == CONSTS.CAL53_LENGTH == CR.CAL53_LENGTH):
    die("cal53 address / length differ from consts")

  # original bytes at every site we touch or rely on
  if stock[HOOK_INSN:HOOK_INSN + 4] != HOOK_INSN_BYTES: die("hook instructions at 0x49042 differ from stock")
  assert ENTRIES[0]["hook_literal"] == LIT and ENTRIES[0]["stock_target"] == LKAS_OUTPUT and ENTRIES[0]["org"] == CAVE_ORG
  for e in ENTRIES:
    lit, tgt = e["hook_literal"], e["stock_target"]
    if struct.unpack_from(">I", stock, lit)[0] != tgt: die(f"literal {lit:#x} is not {tgt:#010x} ({e['name']})")
    if stock.count(struct.pack(">I", tgt)) != 1: die(f"{tgt:#010x} occurs more than once in the image ({e['name']})")
  if stock[INIT_BYTE] != 0x00: die("init-data byte 0x4BAB0 is not 0x00")
  if any(b != 0xFF for b in stock[GAP_LO:CAVE_END]): die("cave 0x4BAB1-0x4FFFF is not fully erased")
  if any(b != 0xFF for b in stock[R2_LO:R2_HI]): die("region-2 run 0x5B1CC-0x5BFFF is not fully erased")
  if not (BM.SUM[0] <= R2_LO and R2_HI <= BM.SUM[1] and BM.CRC_B[2] + 4 <= R2_LO): die("region 2 not inside SUM-16 only")
  # V6: the region-3 run must be erased in stock and inside SUM-16 only (checked whether or not region 3 is placed)
  if any(b != 0xFF for b in stock[R3_LO:R3_HI]): die("region-3 run 0x5749E-0x57BFF is not fully erased")
  if not (BM.SUM[0] <= R3_LO and R3_HI <= BM.SUM[1] and BM.CRC_B[2] + 4 <= R3_LO): die("region 3 not inside SUM-16 only")

  try:
    img = CR.place(stock, regions, blocks)
  except CR.CaveRegionError as e:
    die(str(e))
  if bytes(img[CAVE_ORG:CAVE_ORG + len(blob)]) != blob or bytes(img[CAL_AT:CAL_END]) != cal: die("placement differs")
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
  # region-2 run: guard bands, the free bytes after cave2.bin and after cal53 stay 0xFF; no region 2 -> all 0xFF
  r2_end = CR.R2_ORG + len(blob2) if blob2 is not None else R2_LO
  c53_end = CR.CAL53_ADDR + len(cal53) if cal53 is not None else R2_LO
  for lo, hi, what in ((R2_LO, CR.R2_ORG, "guard band 0x5B1CC-0x5B1FF"), (r2_end, CR.R2_END, "free bytes after region 2"),
                       (max(c53_end, CR.CAL53_ADDR), R2_HI, "cal53 tail / guard band 0x5BF0C-0x5BFFF")):
    if any(b != 0xFF for b in img[lo:hi]): die(f"{what} {lo:#x}..{hi - 1:#x} not 0xFF")
  if blob2 is None and any(b != 0xFF for b in img[R2_LO:R2_HI]): die("V5.2 layout but 0x5B1CC-0x5BFFF changed")
  if blob2 is not None and (bytes(img[CR.R2_ORG:r2_end]) != blob2 or bytes(img[CR.CAL53_ADDR:c53_end]) != cal53):
    die("region 2 / cal53 not as loaded / serialised")
  # V6: region-3 run, the same: guard bands, the free bytes after cave3.bin and after cal6 stay 0xFF; no region 3 ->
  # the whole run is stock 0xFF
  if blob3 is not None:
    r3_end, c6_end = r3_org + len(blob3), CR.CAL6_ADDR + len(cal6)
    for lo, hi, what in ((R3_LO, r3_org, f"guard band 0x{R3_LO:X}-0x{r3_org - 1:X}"),
                         (r3_end, CR.R3_END, "free bytes after region 3"),
                         (c6_end, R3_HI, "cal6 tail / guard band 0x57B40-0x57BFF")):
      if any(b != 0xFF for b in img[lo:hi]): die(f"{what} {lo:#x}..{hi - 1:#x} not 0xFF")
    if bytes(img[r3_org:r3_end]) != blob3 or bytes(img[CR.CAL6_ADDR:c6_end]) != cal6:
      die("region 3 / cal6 not as loaded / serialised")
  elif any(b != 0xFF for b in img[R3_LO:R3_HI]): die("no region 3 but 0x5749E-0x57BFF changed")
  blob4 = regions[3][1] if len(regions) > 3 else b""        # region 4: guard, bytes, free bytes after it
  r4_end = CR.R4_ORG + len(blob4)
  if any(b != 0xFF for b in img[CR.R4_WINDOW[0]:CR.R4_ORG]) or any(b != 0xFF for b in img[r4_end:CR.R4_END]) or bytes(img[CR.R4_ORG:r4_end]) != blob4: die("region 4 not as loaded, or its guard / free bytes not 0xFF")
  lit_now = {a: struct.unpack_from(">I", img, a)[0] for a in CR.R2_LITERALS_V53}
  lits6 = CR.v6_lits(CONSTS) if blob3 is not None else {}   # V6: region 1's call literals into region 3
  lit6_now = {a: struct.unpack_from(">I", img, a)[0] for a in lits6}
  diffs = [i for i in range(SIZE) if img[i] != stock[i]]
  groups = {f"literal 0x{e['hook_literal']:X}": [] for e in ENTRIES}
  # V6: + cave3, cal6 (empty, so not printed, for a two-region image)
  groups.update({"cave": [], "cal": [], "cave2": [], "cal53": [], "cave3": [], "cave4": [], "cal6": [], "sum 0x5FF80": [],
                 "UNATTRIBUTED": []})
  lits = {e["hook_literal"]: f"literal 0x{e['hook_literal']:X}" for e in ENTRIES}
  for i in diffs:
    lit = next((a for a in lits if a <= i < a + 4), None)
    if lit is not None: groups[lits[lit]].append(i)
    elif CAVE_ORG <= i < CAVE_ORG + len(blob): groups["cave"].append(i)
    elif CAL_AT <= i < CAL_END: groups["cal"].append(i)
    elif blob2 is not None and CR.R2_ORG <= i < r2_end: groups["cave2"].append(i)
    elif cal53 is not None and CR.CAL53_ADDR <= i < c53_end: groups["cal53"].append(i)
    elif blob3 is not None and r3_org <= i < r3_end: groups["cave3"].append(i)           # V6
    elif CR.R4_ORG <= i < r4_end: groups["cave4"].append(i)
    elif cal6 is not None and CR.CAL6_ADDR <= i < c6_end: groups["cal6"].append(i)       # V6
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
  # V6: under V6 the cal_id covers cal6 too; was: cal_id_of(cal, cal53) / cal_id_of(cal)
  cid = (CONSTS.cal_id_of(cal, cal53, cal6) if cal6 is not None else CONSTS.cal_id_of(cal, cal53) if cal53 is not None
         else CONSTS.cal_id_of(cal))
  if cal6 is not None and cid != struct.unpack_from(">i", cal, CONSTS.CAL_OFFSETS["cal_id"][0])[0] & 0xFFFF:
    die(f"stored cal_id is not the CRC over main + cal53 + cal6 ({cid:#06x})")
  print(f"calibration {x.cal}: {len(cal)} bytes at {CAL_AT:#x}..{CAL_END - 1:#x}, cal_id 0x{cid:04X}")
  print(f"cave blob {len(blob)} bytes at {CAVE_ORG:#x}..{CAVE_ORG + len(blob) - 1:#x}, all over erased flash; "
        + "; ".join(f"literal 0x{e['hook_literal']:X} now {struct.unpack_from('>I', img, e['hook_literal'])[0]:#010x} ({e['name']})" for e in ENTRIES)
        + f"; sum word {struct.unpack_from('>H', img, SUM_AT)[0]:#06x} "
        f"(stock {struct.unpack_from('>H', stock, SUM_AT)[0]:#06x})")
  if blob2 is not None:
    print(f"region 2 {len(blob2)} bytes at {CR.R2_ORG:#x}..{r2_end - 1:#x}; cal53 {len(cal53)} bytes at "
          f"{CR.CAL53_ADDR:#x}..{c53_end - 1:#x} ({cal53.hex()}); region-1 call literals "
          + ", ".join(f"{a:#x} = {v:#010x} (V5.2 {CR.R2_LITERALS_V53[a][1]:#x} {CR.R2_LITERALS_V53[a][0]})"
                      for a, v in sorted(lit_now.items())))
  else:
    print("region 2: none (0x5B1CC-0x5BFFF stock 0xFF); region-1 call literals "
          + ", ".join(f"{a:#x} = {v:#010x}" for a, v in sorted(lit_now.items())))
  if blob3 is not None:                                  # V6
    print(f"region 3 {len(blob3)} bytes at {r3_org:#x}..{r3_end - 1:#x}; cal6 {len(cal6)} bytes at "
          f"{CR.CAL6_ADDR:#x}..{c6_end - 1:#x} ({cal6.hex()}); region-1 call literals into region 3 "
          + ", ".join(f"{a:#x} = {v:#010x} (V5.3 {lits6[a][1]:#x} {lits6[a][0]})" for a, v in sorted(lit6_now.items())))
  open(x.out, "wb").write(img)
  print(f"wrote {x.out} sha256 {hashlib.sha256(img).hexdigest()}")


if __name__ == "__main__":
  main()
