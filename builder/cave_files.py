"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 4, the files of the firmware build. The compiled code sits in four regions of erased flash, one file each
(cave.bin, cave2.bin, cave3.bin, cave4.bin; cave1t.bin is region 1's tail). Each file must match its recorded sha256,
the ELF it came from and the place firmware/cave_regions.py gives it. Region 1 calls the other regions through literal
words that the firmware build patches; every such word must hold the address of the function it is meant for.
"""
import json
import os
import re
import struct

import sh2a_scan as S
from check_log import sha
from seals import SUM
from stock_image import CAVE_FLASH_END, CR, TAIL_FUNCTION, TAIL_SECTION

SHF_ALLOC, SHF_EXECINSTR, SHT_PROGBITS, EM_SH = 2, 4, 1, 42

# Region 1 before its call literals are patched (cave_r1.elf) is pinned. One word of its table of self-check limits, the
# one at 80 km/h, is judged apart: with OLD_BAND put back the whole region must hash to REGION1_SHA256.
REGION1_SHA256 = "d3fe584283a1d9ce6fddef73a88a82345e6070b71caf3b2287ca874afda83a94"
BAND_AT, OLD_BAND, BAND = 0x4EBE8, 320, 400
BAND_TABLE = (3200, 1600, 800, 480, BAND, 240)               # at 0, 20, 40, 60, 80, 120 km/h
# The reference region 1 it is compared with. The two differ in one function's 22 bytes and in the band word.
REFERENCE_SHA256 = "b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96"
REFERENCE_DIFF_SPAN, REFERENCE_DIFF_BYTES = (0x4C034, 0x4C04E), 22


class Region:
  """One region of the firmware build: its file, its own ELF and what is where in it."""

  def __init__(self, blob, code, syms, elf=None, elf_bytes=None, rodata=None):
    self.blob, self.sha = blob, sha(blob)
    self.code, self.rodata, self.syms = code, rodata, syms          # [lo, hi), [lo, hi) or None, {name: address}
    self.elf, self.elf_bytes, self.elf_sha = elf, elf_bytes, elf_bytes and sha(elf_bytes)

  def functions(self):
    """The addresses in the code section that have a function name (all-capital symbols are constants)."""
    return sorted({v for k, v in self.syms.items() if self.code[0] <= v < self.code[1] and not k.isupper()})


def layout_image(elf_bytes, sections, org, length):
  """The flash image of [(address, size, file offset)] sections: their bytes at their places, 0xFF between them."""
  out = bytearray(b"\xff" * length)
  for lo, size, off in sections:
    out[lo - org:lo - org + size] = elf_bytes[off:off + size]
  return bytes(out)


def symbol(syms, name):
  return syms.get("_" + name, syms.get(name))


def region4_section(name, s):
  """Region 4's one section, by name and by place. A section with another place is judged as part of region 2."""
  return (name == CR.R4_SECTION and s[0] == CR.R4_ORG and s[0] + s[1] <= CR.R4_END and s[3] == SHT_PROGBITS
          and s[4] & SHF_EXECINSTR != 0)


class CaveFiles:
  def read_cave_file(self, name, cid):
    path = os.path.join(self.a.cave_dir, name)
    if not os.path.isfile(path):
      self.fail(cid, "the firmware build's files are present", f"missing {path}")
    with open(path, "rb") as f:
      return f.read()

  def read_cave_elf(self, name, cid, data=None):
    data = self.read_cave_file(name, cid) if data is None else data
    try:
      return data, S.read_elf(data)
    except S.ElfError as e:
      self.fail(cid, f"{name} is a readable ELF file", str(e))

  # ---- region 1 ----------------------------------------------------------------------------------------------------
  def cave_region1(self):
    """4.0 to 4.7: cave.bin against cave.elf, which is one link over all regions."""
    C = self.C
    self.cave_blob = blob = self.read_cave_file("cave.bin", "4.0")
    self.cave_elf_bytes = elf_bytes = self.read_cave_file("cave.elf", "4.0")
    self.cave_sha, self.elf_sha = sha(blob), sha(elf_bytes)
    listed = os.path.join(self.a.cave_dir, "cave.sha256")
    self.recorded = {}                          # {file: sha256} as the firmware build wrote it
    if os.path.isfile(listed):
      self.recorded = {ln.split()[1]: ln.split()[0] for ln in open(listed) if len(ln.split()) == 2}
      self.need(self.recorded.get("cave.bin") == self.cave_sha and self.recorded.get("cave.elf") == self.elf_sha, "4.1",
                "cave.bin and cave.elf match cave.sha256", f"{self.recorded} vs {self.cave_sha} {self.elf_sha}",
                f"cave.bin {self.cave_sha}")
    else:
      self.ok("4.1", "no cave.sha256: hashes recorded only", self.cave_sha)
    if self.a.cave_sha256 and self.a.cave_sha256 != self.cave_sha:
      self.fail("4.1b", "cave.bin's sha256 equals --cave-sha256", f"{self.cave_sha} != {self.a.cave_sha256}")
    _, elf = self.read_cave_elf("cave.elf", "4.2", elf_bytes)
    self.cave_elf = elf
    self.need(elf["machine"] == EM_SH, "4.2", "cave.elf is a big-endian SuperH ELF", f"machine {elf['machine']}",
              f"e_flags {elf['flags']:#x}")

    alloc = {n: s for n, s in elf["sections"].items() if s[4] & SHF_ALLOC and s[1] > 0}
    inside = lambda lo, hi: {n: s for n, s in alloc.items() if lo <= s[0] and s[0] + s[1] <= hi}
    self.cave_r2_secs, self.cave_r3_secs = inside(CR.R2_ORG, CR.R2_END), inside(self.r3_org, CR.R3_END)
    r4 = {n for n, s in alloc.items() if region4_section(n, s)}
    tail = alloc.get(TAIL_SECTION)
    tail_ok = (tail is not None and tail[0] == CR.R1T_ORG and tail[0] + tail[1] <= CR.R1T_END and tail[3] == SHT_PROGBITS
               and tail[4] & SHF_EXECINSTR != 0)
    self.need(set(alloc) - set(self.cave_r2_secs) - set(self.cave_r3_secs) - r4 == {".text", ".rodata", TAIL_SECTION}
              and tail_ok,
              "4.3", "cave.elf allocates only code and read-only data, each section inside its region",
              lambda: f"{sorted(alloc)}; {TAIL_SECTION} {tail and (hex(tail[0]), hex(tail[0] + tail[1]))}",
              ", ".join(sorted(alloc)))
    text, rodata = elf["sections"][".text"], elf["sections"][".rodata"]
    entry = elf["symbols"].get("cave_entry")
    self.need(entry == C.CAVE_START == text[0] == CR.R1_ORG, "4.4",
              "the main entry is the first byte of region 1, 0x4BB00",
              lambda: f"cave_entry {entry}, .text {text[0]:#x}", lambda: f"{text[0]:#x}")
    org, code_end, end = text[0], rodata[0] + rodata[1], tail[0] + tail[1]
    self.need(org + text[1] <= rodata[0] and len(blob) == end - org and code_end - org == CR.R1_CODE_LEN
              and code_end <= tail[0],
              "4.5", f"cave.bin is region 1's {CR.R1_CODE_LEN} bytes, erased bytes, then the tail",
              lambda: f"cave.bin {len(blob)} bytes, sections "
              + ", ".join(f"{s[0]:#x}+{s[1]:#x}" for s in (text, rodata, tail)))
    self.need(layout_image(elf_bytes, [s[:3] for s in (text, rodata, tail)], org, len(blob)) == blob, "4.6",
              "cave.bin equals cave.elf's sections, byte for byte", "cave.bin differs from its ELF", f"{len(blob)} bytes")
    cal_end = C.CAL_ADDR + C.CAL_LENGTH
    self.need(org < C.CAL_ADDR and C.CAL_ADDR % 4 == 0 and cal_end <= CAVE_FLASH_END and end <= C.CAL_ADDR, "4.7",
              "region 1 ends before the calibration block, which ends before 0x50000",
              f"region 1 ends at {end:#x}, calibration {C.CAL_ADDR:#x}..{cal_end:#x}",
              f"region 1 {org:#x}..{end - 1:#x} ({len(blob)} bytes), "
              f"{C.CAL_ADDR - end} bytes free before {C.CAL_ADDR:#x}")
    self.text, self.rodata = (org, org + text[1]), (rodata[0], code_end)
    self.tail, self.r1_end = (tail[0], end), end                 # region 1's tail [lo, hi), and the end of cave.bin

  def region1_functions(self):
    return sorted(v for v in self.cave_elf["symbols"].values() if self.text[0] <= v < self.text[1])

  def tail_functions(self):
    return sorted({v for v in self.cave_elf["symbols"].values() if self.tail[0] <= v < self.tail[1]})

  def tail_blob(self):
    return self.cave_blob[self.tail[0] - self.text[0]:]

  # ---- the call literals -------------------------------------------------------------------------------------------
  def call_literals(self, literals, listed, find):
    """(rows, problems) for call literals {address: (old name, old target, new name)}: region 1's own ELF holds the old
    target, cave.bin the address the new function has in its region's ELF and in cave.elf, and regions.json says the
    same. find(address) gives the two symbol tables to look the new function up in."""
    rows, bad = [], []
    for at, (old_name, old, new_name) in sorted(literals.items()):
      o = at - self.text[0]
      inside = 0 <= o and o + 4 <= len(self.region1_image)
      before, after = (S.u32(self.region1_image, o), S.u32(self.cave_blob, o)) if inside else (None, None)
      own, whole = (symbol(t, new_name) for t in find(at))
      was = symbol(self.region1_syms, old_name)
      row = listed.get(f"0x{at:x}", {})
      row_old, row_new = (int(row[k], 16) if isinstance(row.get(k), str) else row.get(k) for k in ("old", "new"))
      rows.append(f"{at:#x}: {old_name} {old:#x} -> {new_name} {after if after is None else hex(after)}")
      if not (before == old == was and after == own == whole and own is not None and row_old == old and row_new == after):
        bad.append(f"{at:#x}: cave_r1.elf {before}, {old_name} {was}, cave.bin {after}, "
                   f"{new_name} {own} (cave.elf {whole}), "
                   f"regions.json {row}")
    return rows, bad

  # ---- region 2, and region 1's own link ---------------------------------------------------------------------------
  def cave_region2(self):
    """4.30 to 4.35: cave2.bin and cave2.elf, and cave_r1.elf: region 1 before its call literals are patched."""
    blob, elf_bytes = self.read_cave_file("cave2.bin", "4.30"), self.read_cave_file("cave2.elf", "4.30")
    r1_elf_bytes = self.read_cave_file("cave_r1.elf", "4.30")
    self.regions_json = json.loads(self.read_cave_file("regions.json", "4.30"))
    hashes = {"cave2.bin": sha(blob), "cave2.elf": sha(elf_bytes), "cave_r1.elf": sha(r1_elf_bytes)}
    differ = {k: v for k, v in hashes.items() if self.recorded.get(k, v) != v}
    files = [(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, blob), (self.r3_org, self.read_cave_file("cave3.bin", "4.40")),
             (CR.R4_ORG, self.read_cave_file("cave4.bin", "4.45"))]
    try:
      CR._check_regions_json(self.regions_json, files, "cave.bin", "cave2.bin", "cave3.bin")
      why = None
    except CR.CaveRegionError as e:
      why = str(e)
    if self.a.cave2_sha256 and self.a.cave2_sha256 != hashes["cave2.bin"]:
      self.fail("4.30b", "cave2.bin's sha256 equals --cave2-sha256", f"{hashes['cave2.bin']} != {self.a.cave2_sha256}")
    self.need(why is None and not differ, "4.30",
              "regions.json names every region file at its address by sha256; region 2's "
              "files match cave.sha256", f"{why} {differ}",
              f"cave2.bin {hashes['cave2.bin']}, cave2.elf {hashes['cave2.elf']}")
    _, elf = self.read_cave_elf("cave2.elf", "4.31", elf_bytes)
    secs = [(n, s) for n, s in elf["sections"].items() if not region4_section(n, s)]
    self.r2 = self.region_from_elf(2, blob, elf, elf_bytes, secs, self.cave_r2_secs, CR.R2_ORG, CR.R2_END, "4.31", "4.32")
    self.region1_before_patching(r1_elf_bytes)

    listed = {k.lower(): v for k, v in self.regions_json.get("literals", {}).items()}
    all_literals = CR.r2_lits(self.C)
    own = {k: v for k, v in all_literals.items() if k not in CR.v6_lits(self.C)}
    rows, bad = self.call_literals(own, listed, lambda at: (self.r2.syms, self.cave_elf["symbols"]))
    code = self.cave_blob[:len(self.region1_image)]
    changed = sorted({(CR.R1_ORG + i) & ~3 for i in range(len(code)) if code[i] != self.region1_image[i]})
    if not set(changed) <= set(all_literals) | set(CR.v6_lits(self.C)):
      bad.append(f"cave.bin differs from cave_r1.elf outside the call literals: {[hex(a) for a in changed]}")
    self.need(not bad, "4.33",
              f"{len(own)} call literals name their functions in region 2; region 1 is patched nowhere else",
              lambda: "; ".join(bad), "; ".join(rows))
    self.check_region1_pins()

  def region_from_elf(self, n, blob, elf, elf_bytes, sections, combined, org, end, cid_layout, cid_bytes):
    """Region n's file against its own ELF and against cave.elf, whose sections for it are `combined`."""
    name = f"cave{n}"
    alloc = sorted((s[0], s[0] + s[1], sec, s) for sec, s in sections if s[4] & SHF_ALLOC and s[1] > 0)
    shown = lambda: ", ".join(f"{sec} {lo:#x}..{hi - 1:#x}" for lo, hi, sec, _ in alloc)
    self.need(elf["machine"] == EM_SH and alloc and alloc[0][0] == org and alloc[-1][1] <= end
              and all(a[1] <= b[0] for a, b in zip(alloc, alloc[1:])) and all(s[3] == SHT_PROGBITS for *_, s in alloc),
              cid_layout, f"{name}.elf holds only code and read-only data, from {org:#x} to below {end:#x}",
              lambda: f"machine {elf['machine']}, sections {shown()}", shown)
    own = layout_image(elf_bytes, [s[:3] for *_, s in alloc], org, alloc[-1][1] - org)
    whole = layout_image(self.cave_elf_bytes, [s[:3] for s in combined.values()], org, len(blob))
    self.need(own == blob and whole == blob and combined, cid_bytes,
              f"{name}.bin equals {name}.elf and cave.elf, byte for byte",
              f"{len(blob)} bytes: {name}.elf {own == blob}, cave.elf {whole == blob}", f"{len(blob)} bytes")
    code = [(lo, hi) for lo, hi, _, s in alloc if s[4] & SHF_EXECINSTR]
    rodata = [(lo, hi) for lo, hi, _, s in alloc if not s[4] & SHF_EXECINSTR]
    if len(code) != 1 or len(rodata) > 1 or code[0][0] != org or (rodata and rodata[0][0] < code[0][1]):
      self.fail(cid_layout, f"{name}.elf: one code section at {org:#x}, then at most one read-only data section",
                f"code {code}, read-only data {rodata}")
    syms = {k: v for k, v in elf["symbols"].items() if org <= v < end}
    return Region(blob, code[0], syms, elf, elf_bytes, rodata[0] if rodata else None)

  def region1_before_patching(self, elf_bytes):
    _, elf = self.read_cave_elf("cave_r1.elf", "4.34", elf_bytes)
    secs = elf["sections"]
    alloc = {n for n, s in secs.items() if s[4] & SHF_ALLOC and s[1] > 0}
    if alloc != {".text", ".rodata"} or (secs[".text"][0], secs[".rodata"][0] + secs[".rodata"][1]) != (self.text[0],
                                                                                                        self.rodata[1]):
      self.fail("4.34", "cave_r1.elf spans region 1's code and read-only data", f"{sorted(alloc)}")
    self.region1_image = layout_image(elf_bytes, [secs[k][:3] for k in (".text", ".rodata")], self.text[0],
                                      self.rodata[1] - self.text[0])
    self.region1_syms = elf["symbols"]

  def check_region1_pins(self):
    """4.34 to 4.35: region 1 before its call literals are patched is the pinned one."""
    r1, o = self.region1_image, BAND_AT - CR.R1_ORG
    band = struct.unpack_from(">6i", r1, o - 16)
    self.need(band == BAND_TABLE, "4.34c", f"the self-check's limits at {BAND_AT - 16:#x} are {BAND_TABLE}", f"{band}",
              str(band))
    back = r1[:o] + struct.pack(">i", OLD_BAND) + r1[o + 4:]
    self.need(sha(back) == REGION1_SHA256, "4.34",
              f"region 1 before its call literals are patched has the pinned sha256 (with {OLD_BAND} at {BAND_AT:#x})",
              sha(back), REGION1_SHA256)
    path = os.path.join(self.a.cave_dir, "cave_v52ref.bin")
    ref = open(path, "rb").read() if os.path.isfile(path) else b""
    differ = [CR.R1_ORG + i for i in range(min(len(ref), len(r1))) if ref[i] != r1[i]]
    band_bytes = [a for a in differ if BAND_AT <= a < BAND_AT + 4]
    rest = [a for a in differ if a not in band_bytes]
    lo, hi = REFERENCE_DIFF_SPAN
    self.need(sha(ref) == REFERENCE_SHA256 and len(ref) == len(r1) and len(rest) == REFERENCE_DIFF_BYTES
              and all(lo <= a < hi for a in rest) and band_bytes == [BAND_AT + 3], "4.34b",
              f"the reference region 1 it is compared with differs in {REFERENCE_DIFF_BYTES} bytes of one function "
              f"at {lo:#x} "
              f"and in the limit at {BAND_AT:#x}",
              lambda: f"reference {sha(ref)[:16]}, {len(rest)} bytes {[hex(a) for a in rest[:8]]}, "
                      f"limit {[hex(a) for a in band_bytes]}",
              f"{len(rest)} + {len(band_bytes)} bytes; reference {REFERENCE_SHA256}")
    path = os.path.join(self.a.cave_dir, "cave_v52.bin")
    if os.path.isfile(path):
      self.need(open(path, "rb").read() == r1, "4.35", "cave_v52.bin is region 1 before its call literals are patched",
                "differs from cave_r1.elf", sha(r1))

  # ---- region 3 ----------------------------------------------------------------------------------------------------
  def cave_region3(self):
    """4.40 to 4.44: cave3.bin and cave3.elf, and the call literals that are not region 2's own."""
    C, org = self.C, self.r3_org
    blob, elf_bytes = self.read_cave_file("cave3.bin", "4.40"), self.read_cave_file("cave3.elf", "4.40")
    hashes = {"cave3.bin": sha(blob), "cave3.elf": sha(elf_bytes)}
    differ = {k: (self.recorded.get(k), v) for k, v in hashes.items() if self.recorded.get(k) != v}
    if self.a.cave3_sha256 and self.a.cave3_sha256 != hashes["cave3.bin"]:
      self.fail("4.40b", "cave3.bin's sha256 equals --cave3-sha256", f"{hashes['cave3.bin']} != {self.a.cave3_sha256}")
    self.need(not differ, "4.40", "cave3.bin and cave3.elf match cave.sha256", f"{differ}",
              f"cave3.bin {hashes['cave3.bin']}, cave3.elf {hashes['cave3.elf']}")
    _, elf = self.read_cave_elf("cave3.elf", "4.41", elf_bytes)
    # Region 1's tail is linked with region 3. It is left out by name and place; 4.36 compares its bytes.
    is_tail = lambda n, s: n == TAIL_SECTION and s[:2] == (self.tail[0], self.tail[1] - self.tail[0])
    secs = [(n, s) for n, s in elf["sections"].items() if not is_tail(n, s)]
    self.r3 = self.region_from_elf(3, blob, elf, elf_bytes, secs, self.cave_r3_secs, org, CR.R3_END, "4.41", "4.42")

    in_tail = lambda syms: {k: v for k, v in syms.items() if self.tail[0] <= v < self.tail[1]}
    whole = self.cave_elf["symbols"]
    r2_and_r4 = {k: v for k, v in self.r2.elf["symbols"].items() if CR.R2_ORG <= v < CR.R2_END
                 or CR.R4_ORG <= v < CR.R4_END}

    def find(at):                               # each function in the region cave_regions puts it in, and nowhere else
      if at in CR.V6_IN_R1T:
        return in_tail(elf["symbols"]), in_tail(whole)
      return (r2_and_r4 if at in CR.V6_IN_R2 or at in CR.V6_IN_R4 else self.r3.syms), whole
    listed, listed_tail = ({k.lower(): v for k, v in self.regions_json.get(q, {}).items()}
                           for q in ("literals", "tail_literals"))
    literals = CR.v6_lits(C)
    rows, bad = self.call_literals(literals, {**listed, **listed_tail}, find)
    want = set(CR.r2_lits(C)) | set(literals)
    if {int(k, 16) for k in (*listed, *listed_tail)} != want or len(listed) + len(listed_tail) != len(want):
      bad.append(f"regions.json lists {len(listed) + len(listed_tail)} literals, the build declares {len(want)}")
    if {int(k, 16) for k in listed_tail} != set(literals) & set(CR.V6_IN_R1T):
      bad.append(f"regions.json tail_literals {sorted(listed_tail)}, "
                 f"want {sorted(hex(a) for a in set(literals) & set(CR.V6_IN_R1T))}")
    try:
      CR.check_regions([(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, self.r2.blob), (org, blob),
                        (CR.R4_ORG, self.read_cave_file("cave4.bin", "4.45"))], C,
                       syms2={**r2_and_r4, **self.r3.syms}, strict=True, r3=True)
    except CR.CaveRegionError as e:
      bad.append(str(e))
    self.need(not bad, "4.43",
              f"{len(literals)} more call literals name their functions in regions 2, 3, 4 and the tail; no "
              f"other word of region 1 names a region ({len(want)} literals in all)", lambda: "; ".join(bad),
              "; ".join(rows))
    room = CR.R3_END - org
    self.need(0 < len(blob) <= room, "4.44", f"region 3 ends before the torque block at {CR.CAL6_ADDR:#x}",
              f"{len(blob)} bytes",
              f"{len(blob)} of {room} bytes, {room - len(blob)} free")

  # ---- region 4 and region 1's tail --------------------------------------------------------------------------------
  def cave_region4(self):
    """4.45: region 4 is compiled and linked with region 2 but placed apart. It has only code. Which words of region 1
    name it is part of 4.43."""
    blob = self.read_cave_file("cave4.bin", "4.45")
    bad = []
    elfs = (("cave2.elf", self.r2.elf, self.r2.elf_bytes), ("cave.elf", self.cave_elf, self.cave_elf_bytes))
    for name, elf, elf_bytes in elfs:
      if [(s[0], elf_bytes[s[2]:s[2] + s[1]]) for n, s in elf["sections"].items()
          if region4_section(n, s)][:1] != [(CR.R4_ORG, blob)]:
        bad.append(f"{name} holds another region 4 than cave4.bin")
    lo, hi = CR.R4_WINDOW
    syms, whole = ({k: v for k, v in elf["symbols"].items() if lo <= v < hi and not k.isupper()} for _, elf, _ in elfs)
    if syms != whole or not syms or min(syms.values()) != CR.R4_ORG:
      bad.append(f"functions in region 4: cave2.elf {syms}, cave.elf {whole}")
    st = self.stock
    if any(x != 0xFF for x in st[lo:hi]) or st[lo - 1] == 0xFF or not (SUM[0] <= lo and hi <= SUM[1]):
      bad.append(f"stock's run {lo:#x}-{hi - 1:#x} is not erased, or not inside the 16-bit sum")
    if not 0 < len(blob) <= CR.R4_END - CR.R4_ORG:
      bad.append(f"{len(blob)} bytes")
    self.need(not bad, "4.45",
              f"region 4 at {CR.R4_ORG:#x}: cave4.bin equals cave2.elf and cave.elf, and the flash is erased in stock",
              lambda: "; ".join(bad), f"{len(blob)} bytes, {CR.R4_END - CR.R4_ORG - len(blob)} free; {sha(blob)}")
    self.r4 = Region(blob, (CR.R4_ORG, CR.R4_ORG + len(blob)), syms)

  def cave_tail(self):
    """4.36: region 1's tail holds one function. Its four copies (cave1t.bin, cave.bin, cave.elf, cave3.elf) are the same,
    regions.json names it and the code before it by sha256, and the bytes between are erased."""
    blob, (lo, hi) = self.read_cave_file("cave1t.bin", "4.36"), self.tail
    n = self.rodata[1] - self.text[0]
    section = lambda elf, b: next(((s[0], b[s[2]:s[2] + s[1]]) for k, s in elf["sections"].items()
                                   if k == TAIL_SECTION), None)
    bad = []
    if not blob or lo != CR.R1T_ORG or lo + len(blob) > CR.R1T_END:
      bad.append(f"cave1t.bin: {len(blob)} bytes at {lo:#x} leave {CR.R1T_ORG:#x}..<{CR.R1T_END:#x}")
    for what, got in (("cave.bin", (lo, self.tail_blob())), ("cave.elf", section(self.cave_elf, self.cave_elf_bytes)),
                      ("cave3.elf", section(self.r3.elf, self.r3.elf_bytes))):
      if got != (lo, blob):
        bad.append(f"{what} holds another tail than cave1t.bin")
    want = {"function": TAIL_FUNCTION, "org": lo, "length": len(blob), "sha256": sha(blob), "end_limit": CR.R1T_END}
    if self.regions_json.get("tail") != want:
      bad.append(f"regions.json tail {self.regions_json.get('tail')}, want {want}")
    r1 = next((r for r in self.regions_json.get("regions", []) if r.get("name") == "r1"), {})
    want = {"code_length": n, "code_sha256": sha(self.cave_blob[:n])}
    if {k: r1.get(k) for k in want} != want or n != CR.R1_CODE_LEN:
      bad.append(f"regions.json r1 {({k: r1.get(k) for k in want})}, want {want}")
    if any(x != 0xFF for x in self.cave_blob[n:lo - self.text[0]]):
      bad.append("the bytes between region 1's code and its tail are not erased")
    for what, elf in (("cave.elf", self.cave_elf), ("cave3.elf", self.r3.elf)):
      got = {k: v for k, v in elf["symbols"].items() if lo <= v < hi}
      if got != {"_" + TAIL_FUNCTION: lo}:
        bad.append(f"{what} functions in the tail {got}, want _{TAIL_FUNCTION} at {lo:#x} alone")
    try:
      CR.check_tail(self.cave_blob, strict=True)
    except CR.CaveRegionError as e:
      bad.append(str(e))
    self.need(not bad, "4.36", f"region 1's tail at {CR.R1T_ORG:#x} is {TAIL_FUNCTION} alone, the same in all four files",
              lambda: "; ".join(bad),
              f"{len(blob)} bytes, {CR.R1T_END - hi} free below {CR.R1T_END:#x}; cave1t.bin {sha(blob)}")

  # ---- which spec the firmware was generated from ------------------------------------------------------------------
  def cave_provenance(self):
    """4.20, 4.21: the firmware build writes the sha256 of the consts.py it used, and the constants it took from it, into
    src/gen_consts.h. Both must be those of the spec this build loads."""
    C = self.C
    places = [os.path.join(self.a.cave_dir, *p, "gen_consts.h") for p in (("src",), ())]
    path = next((p for p in places if os.path.isfile(p)), None)
    if path is None:
      self.fail("4.20", "the firmware build records its spec (src/gen_consts.h)", f"none of {places}")
    header = open(path).read()
    m = re.search(r"consts\.py sha256 ([0-9a-f]{64})", header)
    folder = re.search(r"spec dir (\S+)", header)
    self.cave_consts_sha = m.group(1) if m else None
    self.cave_spec_dir = os.path.basename(folder.group(1)) if folder else None
    self.need(self.cave_consts_sha == self.consts_sha, "4.20",
              "the firmware was built from the spec loaded here (sha256 of consts.py)",
              lambda: f"firmware {self.cave_spec_dir} {self.cave_consts_sha}, "
                      f"builder {self.spec_label} {self.consts_sha}",
              self.consts_sha)
    got = {k: int(v, 0) for k, v in re.findall(r"#define (\w+)\s+(0x[0-9A-Fa-f]+|\d+)\b", header)}
    magic = C.CAL_MAGIC
    want = {"CAL_ADDR": C.CAL_ADDR, "CAL_VERSION": C.CAL_VERSION, "CAL_LENGTH": C.CAL_LENGTH,
            "CAL_MAGIC": int.from_bytes(magic, "big") if isinstance(magic, bytes) else magic,
            # region 1 writes an older build id into the identification page; region 2 overwrites it with the real one
            "BUILD_ID": C.BUILD_ID_R1, "BUILD_ID_V53": getattr(C, "BUILD_ID_53", None), "BUILD_ID_V6": C.BUILD_ID,
            "R1T_ORG": CR.R1T_ORG, "R1T_END": CR.R1T_END, "R1_CODE_END": CR.R1_ORG + CR.R1_CODE_LEN,
            "CLAMP_WORD": min(CR.V6_IN_R1T),
            "R2_ORG": CR.R2_ORG, "CAL53_ADDR": CR.CAL53_ADDR, "R3_ORG": self.r3_org, "R3_END": CR.R3_END,
            "CAL6_ADDR": CR.CAL6_ADDR, "CAL6_LENGTH": CR.CAL6_LENGTH,
            "LAYOUT_VERSION": C.LAYOUT_VERSION, "STATE_BASE": C.STATE_BASE, "STATE_SIZE": C.STATE_SIZE,
            "CAVE_START": C.CAVE_START,
            "SLOT": C.SLOT, "HOOK_LITERAL": C.HOOK_LITERAL, "SEED_HOOK_LITERAL": C.SEED_HOOK_LITERAL,
            "SEED_HOOK_STOCK": C.SEED_HOOK_STOCK, "SEED_CALL_SITE": C.SEED_CALL_SITE, "DEB_CTR": C.DEB_CTR,
            "DEB_LIMIT": C.DEB_LIMIT, "SEED_BASE": C.SEED_BASE, "SEED_SIZE": C.SEED_SIZE, "SEED_MAGIC": C.SEED_MAGIC,
            "F211_0": C.F211[0], "F211_1": C.F211[1], "F211_2": C.F211[2]}
    bad = {k: (got.get(k), v) for k, v in want.items() if got.get(k) != v}
    self.need(not bad, "4.21", f"the firmware's generated constants equal the spec's ({len(want)} compared)",
              "; ".join(f"{k}: firmware {g if g is None else hex(g)}, spec {v if v is None else hex(v)}"
                        for k, (g, v) in bad.items()),
              f"calibration {C.CAL_ADDR:#x} version {C.CAL_VERSION}, build id {C.BUILD_ID:#04x}, "
              f"layout {C.LAYOUT_VERSION}")
