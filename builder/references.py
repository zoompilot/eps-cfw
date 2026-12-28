"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 3: each hook word has one reader, and nothing in the stock image refers to the flash and RAM the patch takes.
The scan decodes every halfword of the image as if it were code, so it does not depend on a disassembly. A listing, when
one is given (EPS_LISTING), is a second opinion.
"""
import re
import struct

import region_checks as RC
import sh2a_scan as S
from check_log import sha
from scan_cache import cached
from stock_image import (BOOT_END, CAVE_FLASH_END, CAVE_GAP_LO, F188_DID_REC, F188_HANDLER, HOOK_INSN, HOOK_LIT,
                         LKAS_OUTPUT, PINNED_NONREFS, PINNED_WORDS, RAM_BLOCK, SIZE)

F188_END = 0x37F6C
ANNOTATION = re.compile(r"(READ|WRITE|DATA|PARAM|COMPUTED_CALL|COMPUTED_JUMP|CONDITIONAL_JUMP|UNCONDITIONAL_JUMP|"
                        r"UNCONDITIONAL_CALL|READ_WRITE):([0-9a-f]{8})")


def scan_refs(img, ranges, aligns=(4, 2)):
  """sh2a_scan.scan_refs, kept by the image's sha256."""
  return cached(("scan_refs", sha(img), tuple(ranges), aligns), lambda: S.scan_refs(img, list(ranges), aligns=aligns))


class Listing:
  """The addresses at which the listing has an instruction, and the lines that name one of our ranges or a hook target."""

  def __init__(self, text, ranges, targets):
    self.starts, self.annotations, self.callers = set(), [], {}
    for line in text.splitlines():
      first = line.split("\t", 1)[0]
      try:
        self.starts.add(int(first, 16))
      except ValueError:
        pass
      if ":" not in line:
        continue
      for m in ANNOTATION.finditer(line):
        if any(lo <= int(m.group(2), 16) < hi for lo, hi in ranges):
          self.annotations.append(line.strip())
      for v in targets:
        if f"CALL:{v:08x}" in line:
          self.callers.setdefault(v, []).append(first)


class References:
  def step3_refs(self):
    self.log("step 3: each hook word has one reader, nothing refers to our flash and RAM")
    C, st = self.C, self.stock
    self.ranges = ((CAVE_GAP_LO, CAVE_FLASH_END), RAM_BLOCK)
    self.listing = None
    if self.a.listing:
      text = open(self.a.listing).read()
      targets = (C.LKAS_OUTPUT, C.SEED_HOOK_STOCK)
      self.listing = cached(("listing", sha(text.encode()), self.ranges, targets),
                            lambda: Listing(text, self.ranges, targets))
    self.check_hook_words()
    self.stock_scan = scan_refs(st, self.ranges, aligns=(4, 2, 1))
    self.check_no_reference()
    self.check_f188_handler()
    self.check_calibration_refs()
    self.take(RC.stock_checks(st, C, self.a.listing, self.a.datarefs))

  def check_hook_words(self):
    """3.1, 3.1b, 3.9, 3.9b, 3.10."""
    st, C, listed = self.stock, self.C, self.listing and self.listing.starts
    hooks = (("main", HOOK_LIT, LKAS_OUTPUT, HOOK_INSN, "3.1", "3.9"),
             ("engage", C.SEED_HOOK_LITERAL, C.SEED_HOOK_STOCK, C.SEED_CALL_SITE - 2, "3.1b", "3.9b"))
    for name, lit, target, _, cid, _ in hooks:
      found = S.find_all(st, struct.pack(">I", target))
      self.need(found == [lit], cid, f"{target:#010x} occurs once in the image, at the {name} hook literal {lit:#x}",
                f"at {[hex(o) for o in found]}")
    if listed is None:
      self.skip("3.9L", "the hook readers are listed instructions", "no EPS_LISTING; the readers are still counted")
    for name, lit, _, reader, _, cid in hooks:
      found = [a for a in range(BOOT_END, SIZE - 1, 2) if st[a] >> 4 == 0xD and (a & ~3) + 4 + 4 * st[a + 1] == lit]
      self.need(found == [reader] and (listed is None or reader in listed), cid,
                f"one instruction in the image loads the {name} hook literal {lit:#x}",
                f"readers {[hex(a) for a in found]}",
                f"{reader:#x}")
    if self.listing is None:
      self.skip("3.10", "callers of the two hooked functions in the listing (information)", "no EPS_LISTING")
    else:
      self.ok("3.10", "callers of the two hooked functions in the listing (information: other callers stay stock)",
              "; ".join(f"{v:#x} called from {self.listing.callers.get(v, [])}"
                        for v in (C.LKAS_OUTPUT, C.SEED_HOOK_STOCK)))

  def check_no_reference(self):
    """3.2 to 3.6: the only hits of the scan are the pinned ones, and none of those is a reference."""
    r = self.stock_scan
    got = dict(r["word4"])
    self.need(got == {a: v for a, (v, _) in PINNED_WORDS.items()}, "3.2",
              "aligned words whose value falls in our flash or RAM: only the three known ones",
              lambda: f"got {{{', '.join(f'{a:#x}: {v:#x}' for a, v in sorted(got.items()))}}}",
              lambda: "; ".join(f"{a:#x}={v:#x} ({PINNED_WORDS[a][1]})" for a, v in sorted(got.items())))
    other = {(k, a): v for k in ("word2", "movi20") for a, v in r[k]}
    other.update({("branch", a): t for a, _, t in r["branch"]})
    self.need(other == {k: v for k, (v, _) in PINNED_NONREFS.items()}, "3.3",
              "movi20, branches and half-aligned words that would reach our flash or RAM: only the known data words",
              f"got {sorted((k, hex(a), hex(v)) for (k, a), v in other.items())}",
              f"{len(other)} known, none an instruction")
    if self.listing is None:
      self.skip("3.4", "no listed instruction starts at one of those data words", "no EPS_LISTING")
      self.skip("3.5", "no line of the listing names our flash or RAM", "no EPS_LISTING")
    else:
      bad = [hex(a) for (k, a) in PINNED_NONREFS if k != "word2" and a in self.listing.starts]
      self.need(not bad, "3.4", "no listed instruction starts at one of those data words", f"{bad}")
      ann = self.listing.annotations
      self.need(not ann, "3.5", "no line of the listing names our flash or RAM", f"{ann[:10]}",
                f"{len(self.listing.starts)} listed instructions")
    self.ok("3.6", "odd-aligned values in our ranges (information: the CPU cannot load them)",
            f"{len(r['word1'])} windows, none 2-aligned")

  def check_f188_handler(self):
    """3.7: the software ID handler is reached only through its table record, so changing its bytes changes nothing else."""
    st, listed = self.stock, self.listing and self.listing.starts
    hits = scan_refs(st, ((F188_HANDLER + 1, F188_END),), aligns=(4,))
    decoded = [x for k in ("movi20", "branch") for x in hits[k]]
    if listed is None:
      self.skip("3.7L", "decode hits on the F188 handler are not listed instructions", "no EPS_LISTING")
    real = [x for x in decoded if listed is not None and x[0] in listed]
    data = [x for x in decoded if x not in real]
    rec = st[F188_DID_REC:F188_DID_REC + 16]
    named = S.find_all(st, struct.pack(">I", F188_HANDLER))
    self.need(not hits["word4"] and not real and rec[:4] == bytes.fromhex("f1880018") and S.u32(rec, 12) == F188_HANDLER
              and named == [F188_DID_REC + 12], "3.7",
              "the F188 handler 0x37ED0 is reached only through its record at 0x43334", f"{hits} {rec.hex()} {named}",
              f"{len(data)} decode hit(s) in data at {[hex(x[0]) for x in data]}")

  def check_calibration_refs(self):
    """3.8: the hits of 3.2 and 3.3 that fall inside the calibration block are known data words as well."""
    C, r = self.C, self.stock_scan
    lo, hi = C.CAL_ADDR, C.CAL_ADDR + C.CAL_LENGTH
    known = {**{("word4", a): row for a, row in PINNED_WORDS.items()}, **PINNED_NONREFS}
    hits = {(k, a): v for k in ("word4", "word2", "movi20") for a, v in r[k] if lo <= v < hi}
    hits.update({("branch", a): t for a, _, t in r["branch"] if lo <= t < hi})
    self.need(hits == {k: v for k, (v, _) in known.items() if lo <= v < hi}, "3.8",
              f"values that name the calibration block {lo:#x}-{hi - 1:#x} are known data words",
              lambda: f"{sorted((k, hex(a), hex(v)) for (k, a), v in hits.items())}",
              lambda: "; ".join(f"{a:#x}={v:#x} (offset {v - lo:#x} in the block; {known[(k, a)][1]})"
                                for (k, a), v in sorted(hits.items())) or "none")
