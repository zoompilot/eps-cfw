"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 read-width check, independent half: the width and signedness the STOCK code gives each snapshot input, taken
from the stock listing alone (writers and readers of the address), not from the spec's SNAPSHOT kinds or the cave.

- size: the store width of the stock writers (mov.b / bset.b / bclr.b = 1, mov.w = 2, mov.l = 4). Several widths,
  or none, is reported as such.
- unsigned: True if any stock reader zero-extends the loaded register (movu.b/movu.w, or extu.b/extu.w on the
  load's destination register within the next 3 instructions); False otherwise (SH-2A mov.b / mov.w sign-extend).

usage: python3 stock_widths.py      prints the table, the spec kind and a verdict per address
"""
import collections
import re

import os

# Your own disassembly of the stock image (not in this repository): a listing ("ADDR<TAB>insn ...") and a data
# reference table ("INSN_ADDR<TAB>DATA_ADDR<TAB>kind"). loop.py skips the width check when they are not set.
LISTING = os.environ.get("EPS_LISTING", "")
DATAREFS = os.environ.get("EPS_DATAREFS", "")


def _load():
  lst = {}
  for line in open(LISTING):
    p = line.rstrip("\n").split("\t")
    if len(p) >= 2:
      try:
        lst[int(p[0], 16)] = p[1]
      except ValueError:
        pass
  refs = collections.defaultdict(list)
  for line in open(DATAREFS):
    p = line.rstrip("\n").split("\t")
    try:
      refs[int(p[0], 16)].append((int(p[1], 16), p[2]))
    except (ValueError, IndexError):
      pass
  return lst, refs


def _op(ins):
  return ins.lstrip("_").split(" ")[0]


def stock_widths(addrs):
  """addrs: iterable of RAM addresses. Returns {addr: {"sizes", "unsigned", "writers", "readers"}}."""
  lst, refs = _load()
  order = sorted(lst)
  idx = {a: i for i, a in enumerate(order)}
  out = {}
  for addr in addrs:
    sizes, writers, readers, zext = set(), [], [], False
    for pc, kind in refs.get(addr, []):
      ins = lst.get(pc, "")
      op = _op(ins)
      if kind in ("WRITE", "READ_WRITE"):
        sz = {"b": 1, "w": 2, "l": 4}.get(op.rsplit(".", 1)[-1]) if "." in op else None
        if sz:
          sizes.add(sz)
        writers.append((hex(pc), ins))
      if kind in ("READ", "READ_WRITE") and op.startswith(("mov", "movu")) and "@" in ins.split(",")[0]:
        dst = ins.split(",")[-1].strip()
        z = op.startswith("movu")
        i = idx.get(pc)
        if i is not None and not z:
          for j in range(i + 1, min(i + 4, len(order))):
            nx = lst[order[j]]
            m = re.match(r"_?extu\.[bw] (r\d+),", nx)
            if m and m.group(1) == dst:
              z = True
        zext |= z
        readers.append((hex(pc), ins, "zero-extends" if z else "sign-extends"))
    out[addr] = {"sizes": sorted(sizes), "unsigned": zext, "writers": writers, "readers": readers}
  return out


def main():
  import os
  import sys
  sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
  from cavemu import A
  tab = stock_widths([a for a, k in A.SNAPSHOT])
  bad = 0
  for addr, kind in A.SNAPSHOT:
    w = tab[addr]
    spec_size, spec_unsigned = A.SIZE[kind], kind.startswith("u")
    size_ok = w["sizes"] == [spec_size]
    sign_note = "" if w["unsigned"] == spec_unsigned else " SIGN DIFFERS (see reader list)"
    bad += not size_ok
    print(f"{addr:#x} spec {kind:4s} stock writer sizes {w['sizes']} stock readers "
          f"{'unsigned' if w['unsigned'] else 'signed'} {'OK' if size_ok else 'WIDTH MISMATCH'}{sign_note}  "
          f"writers {len(w['writers'])} readers {len(w['readers'])}")
  print(f"width mismatches: {bad}")


if __name__ == "__main__":
  main()
