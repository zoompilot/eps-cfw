"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 7: checks on the finished image. Every changed byte belongs to a declared site, everything else is stock, the
checksums are right, nothing in the stock code points into our areas but the two hook words, and the values the EPS will
use are read from the image again and compared with limits written down here a second time (limit_tables.py).
"""
import os
import struct
import subprocess
import sys
import tempfile

import change_sites as AT
import image_values as IV
import limit_tables as LT
import region_checks as RC
import rom_cap_check
import sh2a_scan as S
from cave_tools import TMP_ROOT
from check_log import sha
from references import scan_refs
from seals import verify_seals
from stock_image import BOOT_END, CAVE_FLASH_END, CAVE_GAP_LO, CR, SIZE, f188_string

TEST_ONLY_SUFFIX = "-NC"                                  # calibrations made to show what one counter alone changes


class OutputChecks:
  def step7_post(self):
    self.log("step 7: the finished image")
    self.out = bytes(self.img)
    self.check_attribution()
    self.check_read_back()
    self.check_seals()
    self.check_output_refs()
    self.check_software_id()
    self.check_changed_list()
    self.take(RC.post_checks(self.stock, self.out, self.C, self.sites, self.r2.blob, cave3=self.r3.blob,
                             cave4=self.r4.blob,
                             r1_tail=self.tail_blob(), extra_changed=self.extra_changed(), with_717=False))
    self.check_torque_values()

  def check_attribution(self):
    """7.1 to 7.7."""
    st, img = self.stock, self.out
    self.need(len(img) == SIZE, "7.1", "output size", f"{len(img)}")
    self.need(img[:BOOT_END] == st[:BOOT_END], "7.2", "the boot block 0x0000-0x7FFF is unchanged", "changed")
    owner = {}
    for name, at, n, _, _ in self.sites:
      for i in range(at, at + n):
        if i in owner:
          self.fail("7.3", "the sites do not overlap", f"{i:#x} in {owner[i]} and {name}")
        owner[i] = name
    self.changed_bytes = [i for i in range(SIZE) if img[i] != st[i]]
    stray, count = [i for i in self.changed_bytes if i not in owner], {}
    for i in self.changed_bytes:
      if i in owner:
        count[owner[i]] = count.get(owner[i], 0) + 1
    self.need(not stray, "7.3", "every changed byte belongs to one site",
              f"{len(stray)} from {stray[0]:#x}" if stray else "",
              f"{len(self.changed_bytes)} changed: " + ", ".join(f"{k} {v}" for k, v in count.items()))
    allowed = AT.ALWAYS | (AT.RAISED_TABLE if self.variant == "R"
                           else set()) | ({AT.LETTER} if self.a.letter != LT.LETTER_STOCK else set())
    names = {name for name, *_ in self.sites}
    self.need(names <= allowed, "7.4", "only the declared sites exist", f"{sorted(names - allowed)}")
    masked_stock, masked_out = bytearray(st), bytearray(img)
    for _, at, n, _, _ in self.sites:
      masked_stock[at:at + n] = masked_out[at:at + n] = b"\0" * n
    self.masked_sha = sha(masked_out)
    self.need(sha(masked_stock) == self.masked_sha, "7.5", "outside the sites the image has stock's sha256", "differs",
              self.masked_sha)
    bad = [what for lo, hi, what in self.protected if img[lo:hi] != st[lo:hi]]
    self.need(not bad, "7.6", "protected ranges (monitor, clamps, slew limits, keys, guards) are unchanged", f"{bad}",
              f"{len(self.protected)} ranges")
    used = [i for i in range(CAVE_GAP_LO, CAVE_FLASH_END) if i not in owner and img[i] != 0xFF]
    self.need(not used, "7.7", "region 1's flash outside the sites is still erased", f"{len(used)} bytes")

  def check_read_back(self):
    """7.8."""
    C, img = self.C, self.out
    self.need(img[self.text[0]:self.r1_end] == self.cave_blob
              and img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH] == self.cal_blob
              and S.u32(img, C.HOOK_LITERAL) == self.entries["main"] == self.text[0]
              and S.u32(img, C.SEED_HOOK_LITERAL) == self.entries["engage"]
              and img[C.SWID_PATCH_ADDR] == C.SWID_PATCH_BYTE
              and img[C.TX_ID_SITE:C.TX_ID_SITE + 2] == C.TX_ID_PATCH, "7.8",
              "region 1, main calibration, both hooks, software ID and transmit ID read back as intended",
              "read-back differs",
              f"{C.HOOK_LITERAL:#x} = {self.entries['main']:#010x}, "
              f"{C.SEED_HOOK_LITERAL:#x} = {self.entries['engage']:#010x}")

  def check_seals(self):
    """7.9 to 7.11."""
    self.seals = verify_seals(self.out)
    self.need(all(ok for *_, ok in self.seals), "7.9", "the three checksums and the validity key are right",
              f"{[(n, hex(a), hex(b)) for n, a, b, ok in self.seals if not ok]}",
              "; ".join(f"{n} {a:#x}" for n, a, _, _ in self.seals))
    self.take(LT.check_flash_block_b(self.stock, self.out, self.variant))
    if self.variant == "R":
      try:
        rom_cap_check.check_or_stop(self.out)
        why = ""
      except ValueError as e:
        why = str(e)
      self.need(not why, "7.10b", "the raised table is at most 1213 at 55 km/h and 1180 at 60 km/h, in both copies", why)
    tool, name = self.a.fix_checksums, "an independent checksum tool accepts the image"
    if not tool:
      self.skip("7.11", name, "no EPS_FIX_CHECKSUMS")
    elif not os.path.isfile(tool):
      self.fail("7.11", name, f"missing {tool}")
    else:
      os.makedirs(TMP_ROOT, exist_ok=True)
      with tempfile.TemporaryDirectory(dir=TMP_ROOT) as td:
        path = os.path.join(td, "img.bin")
        with open(path, "wb") as f:
          f.write(self.out)
        r = subprocess.run([sys.executable, "-I", "-B", tool, path], capture_output=True, text=True)
      self.need(r.returncode == 0, "7.11", name, r.stdout[-300:],
                " | ".join(ln.split(" stored")[0].strip() + " OK" for ln in r.stdout.splitlines()))

  def check_output_refs(self):
    """7.12 to 7.14b: the same scan as step 3. Outside our regions it must find what it found in stock, plus the two hooks."""
    C, img = self.C, self.out
    found, windows = scan_refs(img, self.ranges, aligns=(4, 2, 1)), RC.scan_windows(C)
    outside = lambda rows: sorted(x for x in rows if not any(lo <= x[0] < hi for lo, hi in windows))
    want = sorted(self.stock_scan["word4"]
                  + [(C.HOOK_LITERAL, self.entries["main"]), (C.SEED_HOOK_LITERAL, self.entries["engage"])])
    differ = [k for k in ("word2", "word1", "movi20", "branch") if outside(found[k]) != outside(self.stock_scan[k])]
    self.need(outside(found["word4"]) == want and not differ, "7.12",
              "stock code names our areas only through the two hook literals",
              f"words {outside(found['word4'])} vs {want}; differing kinds {differ}")
    for ent, lit, cid in (("main", C.HOOK_LITERAL, "7.13"), ("engage", C.SEED_HOOK_LITERAL, "7.13b")):
      at = [o for o in S.find_all(img, struct.pack(">I", self.entries[ent])) if not self.text[0] <= o < self.r1_end]
      self.need(at == [lit], cid, f"outside region 1 the address of the {ent} entry stands only at {lit:#x}",
                f"{[hex(o) for o in at]}")
    for v, ent, cid in ((C.LKAS_OUTPUT, "main", "7.14"), (C.SEED_HOOK_STOCK, "engage", "7.14b")):
      at = S.find_all(img, struct.pack(">I", v))
      self.need(len(at) == 1 and self.text[0] <= at[0] < self.r1_end, cid,
                f"{v:#010x} now stands once, in the {ent} entry's own literal",
                f"{[hex(o) for o in at]}", f"{at[0]:#x}" if at else "")

  def check_software_id(self):
    """7.15, 7.16: run the handler of identifier F188 in both images."""
    C, letter, pos = self.C, self.a.letter, LT.LETTER_POS
    stock, ours = f188_string(self.stock), f188_string(self.out)
    text = lambda s: s.rstrip(b"\0")
    with_letter = lambda s: s[:pos] + letter.encode() + s[pos + 1:]
    self.need(text(stock) == b"KSD5-3210X-C-00" and ours == with_letter(stock.replace(b"-", b"+")) and len(ours) == 24
              and text(ours) == with_letter(C.SWID_F188) and C.SWID_F188 == b"KSD5+3210X+C+00", "7.15",
              f"the software ID reads KSD5+3210X+{letter}+00", f"stock {stock!r}, image {ours!r}",
              f"{text(stock).decode()} -> {text(ours).decode()}")
    differ, want = [i for i in range(24)
                    if stock[i] != ours[i]], [4, 10, 12] if letter == LT.LETTER_STOCK else [4, 10, pos, 12]
    self.need(differ == want, "7.16",
              "only its three separators" + ("" if letter == LT.LETTER_STOCK else " and its letter") + " change",
              f"{differ}", ", ".join(map(str, differ)))
    self.f188 = (stock, ours)

  def check_changed_list(self):
    """7.17, 7.18: what changes in stock code and data is the spec's list, plus the pinned list of the table variant."""
    C, windows = self.C, RC.cave_windows(self.C)
    ours = lambda a: any(lo <= a < hi for lo, hi in windows)
    extra = self.extra_changed()
    listed = [a for a, _, _ in C.STOCK_BYTES_CHANGED]
    sites = sorted(a for _, a, _, old, new in self.sites if not ours(a) and old != new)
    want = sorted(set(listed) | RC.declared_site_starts(self.sites, extra))
    changed = [i for i in self.changed_bytes if not ours(i)]
    covered = all(any(a <= i < a + 4 for a in listed) or any(a <= i < a + n for a, n in extra) for i in changed)
    self.need(sites == want and covered, "7.17", "in stock code and data only the listed sites change",
              f"builder sites {[hex(a) for a in sites]}, listed {[hex(a) for a in want]}, "
              f"changed bytes {[hex(i) for i in changed]}",
              ", ".join(f"{i:#x}" for i in changed))
    self.take(LT.check_pinned_changes(self.stock, self.out, self.variant, windows, C, self.sites, self.a.letter))
    bad = [(hex(a), self.out[a:a + len(v)].hex()) for a, v in C.PINNED_STOCK_WORDS if self.out[a:a + len(v)] != v]
    self.need(not bad, "7.18", "stock words the spec relies on are unchanged", f"{bad}",
              "; ".join(f"{a:#x} = {v.hex()}" for a, v in C.PINNED_STOCK_WORDS))

  def extra_changed(self):
    """[(address, length)] of the stock bytes this image changes beyond consts.STOCK_BYTES_CHANGED: the raised table, its
    CRC word and the part number letter."""
    return LT.changed_runs(self.variant, self.a.letter)

  def check_torque_values(self):
    """7.8c and 7.20 to 7.20p: the values as they stand in the finished image."""
    C, img, st, name, field = self.C, self.out, self.stock, self.a.cal, self.C.CAL_OFFSETS
    at = lambda a, n: img[a:a + n]
    off, kind, _ = field["d_max"]
    d_max = struct.unpack_from(">i" if kind == "s32" else ">H", img, C.CAL_ADDR + off)[0]
    torque = at(CR.CAL6_ADDR, CR.CAL6_LENGTH)
    self.need(torque == self.cal6_blob and at(CR.CAL53_ADDR, CR.CAL53_LENGTH) == self.cal53_blob
              and at(self.r3.code[0], len(self.r3.blob)) == self.r3.blob and d_max == self.cal["d_max"], "7.8c",
              "region 3, torque block, enable block and the largest torque step read back as intended",
              f"d_max: image {d_max}, calibration {self.cal['d_max']}", f"d_max {d_max}")
    self.take(IV.check_angle_floor(img, C.CAL_ADDR, field["clamp_row"], field["cap_a"], C))
    self.take(IV.check_angle_row(img, C.CAL_ADDR, field["clamp_row"]))
    self.take(IV.check_main_words(img, name, C.CAL_ADDR, field))
    self.take(IV.check_motor_speed_clamp(st, img))
    self.take(IV.check_fb_term_limit(st, img))
    why = f"{name} is such a calibration" if self.a.for_car and name.endswith(TEST_ONLY_SUFFIX) else ""
    self.need(not why, "7.20m", "a calibration made only for tests is never built for a car", why, "not such a build")
    self.take(IV.check_divisor(img, C.CAL_ADDR, field["h_lo"], field["hands_t_on"]))
    self.take(IV.check_pinned_values(img, name, C.CAL_ADDR, field["rl_release_d"], CR.CAL53_ADDR, CR.CAL6_ADDR,
                                     C.V6_IMAGE_NO))
    self.take(IV.check_torque_limits(st, img, self.variant, name, torque, d_max, C))
