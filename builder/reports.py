"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 8: enter the image in the register and write it with five files that describe it:

  NAME.bin             the image
  NAME.bin.sha256      its sha256
  NAME.map.txt         what is where in the flash and in our RAM
  NAME.cal.txt         every calibration value, with its address and where it comes from
  NAME.diff.json       every changed byte, by site; the inputs and tools; every check
  NAME.report.txt      the same, to read

Nothing is written if the image is refused.
"""
import json
import os
import struct

import image_register
import limit_tables as LT
import release_list
import sh2a_scan as S
from check_log import BuildError, sha
from stock_image import CR, SIZE, STOCK_SHA256, TAIL_FUNCTION

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_FILES = ("reference_main_calibration.json",)
DERIVED_FIELDS = {"magic": "header", "version": "header: CAL_VERSION", "length": "header: CAL_LENGTH",
                  "cal_id": "CRC-16 over the three blocks", "sum_fix": "makes the 16-bit sum of the block 0",
                  "seed_n_cmp": "complement of seed_n, checked by the engage routine",
                  "spd_recip_q16": "computed from spd_axis", "ff_knee_recip_q24": "computed from ff_knee_q8"}


def builder_files():
  """{file: sha256} of everything in this folder that decides what the image is."""
  code = [f for f in os.listdir(HERE) if f.endswith(".py") and not f.startswith("test_") and f != "image_fixtures.py"]
  return {f: sha(open(os.path.join(HERE, f), "rb").read()) for f in sorted([*code, *DATA_FILES])}


class Reports:
  def emit(self):
    """A car build passes the car gate first. Returns (file name without its ending, image sha256)."""
    img, a, C = bytes(self.img), self.a, self.C
    self.image_sha = h = sha(img)
    if a.for_car:
      self.car_gate(h)
    kind = "CAR" if a.for_car else "TEST"
    self.stem = stem = ("" if a.for_car else "TEST-ONLY-NOT-FOR-CAR_") + f"ksd5-m1_b{C.BUILD_ID:02x}_{a.cal}_{h[:12]}"
    try:
      image_register.claim(a.image_register, C.BUILD_ID, self.cal_id, h, "MUTANT" if a.mutant else kind, a.cal,
                           a.mutant or "")
    except image_register.RegisterError as e:
      raise BuildError(f"CAL_ID: {e}") from None
    banner = (f"CAR image, tested on the emulator only; {release_list.summary(h)}." if a.for_car else
              "TEST IMAGE. NOT FOR A CAR. Never flash this file to a vehicle.")
    diff = json.dumps(self.diff_json(kind, h), indent=1, sort_keys=True) + "\n"
    files = {".bin": img, ".bin.sha256": f"{h}  {stem}.bin\n".encode(), ".map.txt": self.map_text(banner).encode(),
             ".cal.txt": self.cal_text(banner).encode(), ".diff.json": diff.encode(),
             ".report.txt": self.report_text(kind, h, banner).encode()}
    os.makedirs(a.out, exist_ok=True)
    for ending, data in files.items():
      with open(os.path.join(a.out, stem + ending), "wb") as f:
        f.write(data)
    self.outputs = {stem + ending: sha(data) for ending, data in files.items()}
    return stem, h

  def spec_line(self):
    return (f"spec {self.spec_label}, consts.py sha256 {self.consts_sha}; cave made from {self.cave_spec_dir}, consts.py "
            f"sha256 {self.cave_consts_sha}")

  def refusal_text(self):
    return "; ".join(f"{reason}: {', '.join(fields)}" for reason, fields in self.refusals) or "none"

  # ---- NAME.diff.json --------------------------------------------------------------------------------------------------
  def inputs_block(self):
    a = self.a
    parts = {"cave_bin": {"sha256": self.cave_sha, "bytes": len(self.cave_blob)}, "cave_elf": {"sha256": self.elf_sha}}
    for n, r in ((2, self.r2), (3, self.r3)):
      parts[f"cave{n}_bin"], parts[f"cave{n}_elf"] = {"sha256": r.sha, "bytes": len(r.blob)}, {"sha256": r.elf_sha}
    own = os.path.realpath(a.image_register) == os.path.realpath(image_register.REGISTER)
    return {"stock": {"file": os.path.basename(a.stock), "sha256": STOCK_SHA256}, **parts,
            "cave4_bin": {"sha256": self.r4.sha, "bytes": len(self.r4.blob)}, "spec": self.spec_files,
            "spec_dir": self.spec_label, "consts_sha256": self.consts_sha, "cave_spec_dir": self.cave_spec_dir,
            "cave_consts_sha256": self.cave_consts_sha, "calibration": a.cal, "builder_sha256": builder_files(),
            "image_register": {"file": os.path.basename(a.image_register), "own": own}, "tools": self.tool_versions}

  def changed_runs(self):
    """The changed bytes as runs of one site each."""
    site_of = {k: name for name, at, n, _, _ in self.sites for k in range(at, at + n)}
    runs = []
    for i in range(SIZE):
      if self.img[i] == self.stock[i]:
        continue
      site = site_of.get(i, "UNATTRIBUTED")
      if runs and runs[-1]["end"] == i and runs[-1]["site"] == site:
        runs[-1]["end"] += 1
      else:
        runs.append({"start": i, "end": i + 1, "site": site})
    return [{**r, "bytes": r["end"] - r["start"]} for r in runs]

  def diff_json(self, kind, image_sha):
    C, img, runs = self.C, self.img, self.changed_runs()
    speeds, limits = LT.table(img, LT.APP_AXIS, LT.APP_VALS)
    sites = [{"name": name, "start": at, "end": at + n, "old_sha256": sha(old), "new_sha256": sha(new),
              "old_hex": old.hex() if n <= 8 else None, "new_hex": new.hex() if n <= 8 else None,
              "changed_bytes": sum(x != y for x, y in zip(old, new))} for name, at, n, old, new in self.sites]
    entries = {name: {"address": self.entries[name], "functions": e["functions"], "stack_depth": e["stack_depth"],
                      "resolved_writes": [list(w) for w in e["writes"]],
                      "unresolved_reads": [list(x) for x in e["unresolved_reads"]]}
               for name, e in self.entry_report.items()}
    return {
      "format": "zoompilot-eps-m1-diff/2", "kind": kind, "image_sha256": image_sha, "stock_sha256": STOCK_SHA256,
      "masked_unchanged_sha256": self.masked_sha, "inputs": self.inputs_block(), "sites": sites,
      "changed_runs": runs, "changed_bytes": sum(r["bytes"] for r in runs),
      "unattributed": [r for r in runs if r["site"] == "UNATTRIBUTED"],
      "seals": [{"name": name, "stored": stored, "computed": computed, "ok": ok}
                for name, stored, computed, ok in self.seals],
      "cal": {"name": self.a.cal, "cal_id": self.cal_id, "block_sha256": sha(self.cal_blob), "for_car": self.a.for_car,
              "car_refusals": [[reason, fields] for reason, fields in self.refusals]},
      "f188": {"stock": self.f188[0].hex(), "image": self.f188[1].hex()}, "entries": entries,
      "confirmed_cals": {"name": self.a.cal, "problems": self.confirmed_problems},
      "v6": {"image": self.a.cal, "rom_variant": self.variant, "row_set": C.V6_ROW_SET, "image_no": C.V6_IMAGE_NO,
             "part_letter": self.a.letter, "tail_sha256": sha(self.tail_blob()), "cal53_sha256": sha(self.cal53_blob),
             "cal6_sha256": sha(self.cal6_blob), "cal6_hex": self.cal6_blob.hex(), "rom_axis": speeds,
             "rom_application": limits, "rom_monitor": LT.table(img, LT.MON_AXIS, LT.MON_VALS)[1]},
      "checks": [{"id": cid, "name": name, "result": result, "detail": detail}
                 for cid, name, result, detail in self.checks]}

  # ---- NAME.map.txt ------------------------------------------------------------------------------------------------------
  def map_text(self, banner):
    C, img, letter, ent = self.C, self.img, self.a.letter, self.entries
    rows = [
      (0x00000, 0x08000, "boot block (stock, never written)"), (0x08000, 0x04000, "stock, under no checksum"),
      (0x0C000, 0x04000, "stock, under CRC-32 A"), (0x10000, 0x0FFE0, "stock, under CRC-32 B"),
      (0x1FFE0, 4, "CRC-32 A word"), (0x1FFE4, 4, "CRC-32 B word"), (0x4BAB0, 1, "stock init-data byte 0x00"),
      (C.SWID_PATCH_ADDR, 1, f"software ID byte {C.SWID_STOCK_BYTE:#04x} -> {C.SWID_PATCH_BYTE:#04x} "
       f"(F188 KSD5+3210X+{letter}+00)"),
      (C.SEED_HOOK_LITERAL, 4, f"engage hook literal {C.SEED_HOOK_STOCK:#010x} -> {ent['engage']:#010x}, called at "
       f"{C.SEED_CALL_SITE:#x}"),
      (C.HOOK_LITERAL, 4, f"main hook literal {C.LKAS_OUTPUT:#010x} -> {ent['main']:#010x}"),
      (C.TX_ID_SITE, 2, f"transmit ID table, entry {C.TX_HANDLE_FAST}: {C.ADDR_FB_FAST_31:#x} -> {C.ADDR_FB_FAST:#x}"),
      (0x5FF80, 2, f"16-bit sum {S.u16(self.stock, 0x5FF80):#06x} -> {S.u16(img, 0x5FF80):#06x}"),
      (0x5FFFE, 2, "complement of the validity key (stock)")]
    if letter != LT.LETTER_STOCK:
      rows.append((LT.LETTER_AT, 1, f"part number letter '{LT.LETTER_STOCK}' -> '{letter}'"))
    state = "raised" if self.variant == "R" else "stock"
    for axis_at, vals_at, what in ((LT.APP_AXIS, LT.APP_VALS, "torque limit table"),
                                   (LT.MON_AXIS, LT.MON_VALS, "the monitor's copy of the torque limit table")):
      speeds, limits = LT.table(img, axis_at, vals_at)
      rows.append((axis_at, LT.TABLE_BYTES, f"{what}, {state}: speeds {speeds}, limits {limits}"))
    flash = sorted([(at, at + n, text) for at, n, text in rows] + self.region_rows())
    ram = [(C.STATE_BASE, C.STATE_SIZE, f"state of the main code, {C.STATE_USED:#x} bytes used"),
           (C.SEED_BASE, C.SEED_SIZE, f"state of the engage code, {C.SEED_USED:#x} bytes used"),
           (C.DEB_CTR, 2, "stock's engage counter, the one stock variable the engage code writes")]
    symbols = sorted((v, k) for k, v in self.cave_elf["symbols"].items() if self.text[0] <= v < self.r1_end)
    return "\n".join([
      banner, f"image sha256 {self.image_sha}", self.spec_line(), "", "flash (every byte not named here is stock):",
      *(f"  {lo:#07x}-{hi - 1:#07x}  {text}" for lo, hi, text in flash), "", "RAM:",
      *(f"  {at:#010x}-{at + n - 1:#010x}  {text}" for at, n, text in ram), "", "region 1 symbols:",
      *(f"  {v:#010x} {k}" for v, k in symbols)]) + "\n"

  def region_rows(self):
    """[(lo, hi, text)] of our own areas, and of what is left erased in each run."""
    C, r2, r3, r4 = self.C, self.r2, self.r3, self.r4
    used = [(*self.text,
             f"region 1 code; main entry {self.entries['main']:#x}, engage entry {self.entries['engage']:#x}"),
            (*self.rodata, "region 1 read-only data"), (*self.tail, f"region 1 tail ({TAIL_FUNCTION})"),
            (C.CAL_ADDR, C.CAL_ADDR + C.CAL_LENGTH, f"main calibration {self.a.cal}, CAL_ID {self.cal_id:#06x}"),
            (r2.code[0], r2.code[0] + len(r2.blob), "region 2"),
            (CR.CAL53_ADDR, CR.CAL53_ADDR + CR.CAL53_LENGTH, f"enable block {self.cal53_blob.hex()}"),
            (r3.code[0], r3.code[0] + len(r3.blob), "region 3"),
            (CR.CAL6_ADDR, CR.CAL6_ADDR + CR.CAL6_LENGTH, f"torque block {self.cal6_blob.hex()}"),
            (r4.code[0], r4.code[0] + len(r4.blob), "region 4")]
    rows = [(lo, hi, f"{text} ({hi - lo} bytes)") for lo, hi, text in used]
    for run_lo, run_hi in (CR.R1_WINDOW, CR.R2_WINDOW, CR.R3_WINDOW, CR.R4_WINDOW):
      at = run_lo
      for lo, hi, _ in [*sorted(u for u in used if run_lo <= u[0] < run_hi), (run_hi, run_hi, "")]:
        if lo > at:
          rows.append((at, lo, f"free, erased ({lo - at} bytes)"))
        at = hi
    return rows

  # ---- NAME.cal.txt ------------------------------------------------------------------------------------------------------
  def cal_text(self, banner):
    C, tags = self.C, self.cal.get("_tags", {})
    out = [banner, self.spec_line(), f"calibration {self.a.cal} at {C.CAL_ADDR:#x}, {C.CAL_LENGTH} bytes, CAL_ID "
           f"{self.cal_id:#06x}, CAL_VERSION {C.CAL_VERSION}, sha256 {sha(self.cal_blob)}",
           f"reasons not to use it in a car (consts.car_refusals): {self.refusal_text()}", ""]
    for name, kind, n, offset in C.CAL_LAYOUT:
      head = f"{C.CAL_ADDR + offset:#07x} {name:20s} {kind}x{n:<3d} "
      if name in DERIVED_FIELDS:
        v = struct.unpack_from(f">{n}{'i' if kind == 's32' else 'H'}", self.cal_blob, offset)
        out.append(f"{head}{list(v) if n > 1 else v[0]}   [{DERIVED_FIELDS[name]}]")
      elif name.endswith("_row"):
        v = self.cal[name]
        out.append(f"{head}lowest {min(v)}, highest {max(v)}   {tags.get(name, '[made by consts.py]')}")
        out += [f"           raw speed {k:3d}: " + " ".join(f"{x:5d}" for x in v[k:k + 20]) for k in range(0, n, 20)]
      else:
        out.append(f"{head}{self.cal[name]}   {tags.get(name, '')}".rstrip())
    return "\n".join(out) + "\n"

  # ---- NAME.report.txt ---------------------------------------------------------------------------------------------------
  def report_text(self, kind, image_sha, banner):
    C, text = self.C, lambda b: b.rstrip(b"\0").decode()
    out = [banner, self.spec_line(), "", f"kind: {kind}", f"image sha256: {image_sha}", f"stock sha256: {STOCK_SHA256}",
           f"cave.bin sha256: {self.cave_sha}", f"cave.elf sha256: {self.elf_sha}"]
    for n, r in ((2, self.r2), (3, self.r3)):
      out += [f"cave{n}.bin sha256: {r.sha}", f"cave{n}.elf sha256: {r.elf_sha}"]
    out += [f"cave4.bin sha256: {self.r4.sha}",
            f"calibration: {self.a.cal}, CAL_ID {self.cal_id:#06x}, torque limit table "
            f"{'raised' if self.variant == 'R' else 'stock'}, torque block sha256 {sha(self.cal6_blob)}",
            f"reasons not to use the calibration in a car: {self.refusal_text()}",
            f"BUILD_ID {C.BUILD_ID:#04x}, CAL_VERSION {C.CAL_VERSION}, LAYOUT_VERSION {C.LAYOUT_VERSION}",
            f"spec files: {json.dumps(self.spec_files, sort_keys=True)}",
            f"software ID (F188): {text(self.f188[0])} -> {text(self.f188[1])}",
            f"flash addresses used as numbers in our code: {[hex(v) for v in self.flash_numbers]}",
            "confirmed_cals.py: " + ("every value equal" if not self.confirmed_problems else
                                     "NOT confirmed (a car build refuses): " + "; ".join(self.confirmed_problems[:4]))]
    out += [f"{name} entry {self.entries[name]:#x}: {len(e['functions'])} functions, {e['stack_depth']} bytes of stack, "
            f"{len(e['writes'])} write places, {len(e['unresolved_reads'])} reads at a computed address"
            for name, e in self.entry_report.items()]
    out += ["", "checks:"]
    out += [f"  {result} {cid:5s} {name}" + (f"\n          {detail}" if detail else "")
            for cid, name, result, detail in self.checks]
    out += ["", "changed sites:"]
    out += [f"  {at:#07x}..{at + n - 1:#07x} {name:32s} {n:5d} bytes"
            + (f"  {old.hex()} -> {new.hex()}" if n <= 4 else "")
            for name, at, n, old, new in self.sites]
    return "\n".join(out) + "\n"
