"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Two disassemblers have to agree on every instruction of the firmware. The other checks read objdump's listing, so a wrong
line in it could hide something. Here Capstone decodes the same bytes, and every instruction is compared. The numbers
between the functions are listed, not decoded.

It also checks the entries: each is at its address, and the seed entry, which returns into stock's code, restores exactly
the registers that it saved.

usage: PYTHON -I disasm_check.py OUTDIR     needs SH_TC; writes OUTDIR/disasm_check.txt
PYTHON is one that has the capstone package with SuperH support (5.0.7 works).
"""
import os
import re
import subprocess
import sys
from types import SimpleNamespace

import capstone

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE), os.path.join(os.path.dirname(HERE), "gen")]
import cave_regions as CR  # noqa: E402
import entries as ENT  # noqa: E402
from build_output import Build, Elf  # noqa: E402

LINE = re.compile(r"\s*([0-9a-f]+):\t((?:[0-9a-f]{2} )+)\s*\t(\S+)\s*(.*)$")
SPELLING = {"bt.s": "bt/s", "bf.s": "bf/s"}      # the same instruction, written differently by the two


def listing(text):
  """{address: (bytes, instruction, operands)} of objdump's output."""
  rows = (LINE.match(line) for line in text.splitlines())
  return {int(m.group(1), 16): (bytes.fromhex(m.group(2)), m.group(3), m.group(4)) for m in rows if m}


def constants(code):
  """{address: size} of the numbers that the code loads from between the functions. A load that lies inside such a number
  is not an instruction, so what it seems to load does not count; repeated until nothing changes."""
  loads = []
  for at, (_, name, ops) in code.items():
    m = re.match(r"([0-9a-f]+)\s*(?:<[^>]*>)?,", ops)
    if name in ("mov.l", "mov.w") and m:
      loads.append((at, int(m.group(1), 16), 4 if name == "mov.l" else 2))
  found = {to: size for _, to, size in loads}
  while True:
    inside = {a + i for a, size in found.items() for i in range(size)}
    again = {to: size for at, to, size in loads if at not in inside}
    if again == found:
      return found
    found = again


def same(name, ops, other_name, other_ops):
  """Do objdump's and Capstone's texts mean the same instruction?"""
  def plain(n, o):
    o = re.sub(r"\s", "", re.sub(r"<[^>]*>", "", o.split("!")[0])).lower()
    # objdump writes addresses without 0x
    o = re.sub(r"(?<![^,])([0-9a-f]+)(?=,|$)", lambda m: m[1] if m[1].isdigit() and len(m[1]) <= 3 else "0x" + m[1], o)
    return SPELLING.get(n.lower(), n.lower()), o
  (a, x), (b, y) = plain(name, ops), plain(other_name, other_ops)
  if a != b:
    return False
  numbers = lambda s: [int(t, 0) for t in re.findall(r"-?0x[0-9a-f]+|-?\d+", s)]   # noqa: E731
  if a == "movi20":                              # Capstone does not extend the sign of the 20-bit number
    x, y = (re.sub(r"#(-?\w+)", lambda m: f"#{int(m.group(1), 0) % (1 << 20)}", s) for s in (x, y))
  registers = r"r\d+|pr|gbr|mach|macl|sr|vbr|tbr|@|\(|\)|\+|-(?=r)"
  return x == y or numbers(x) == numbers(y) and re.findall(registers, x) == re.findall(registers, y)


def compare(blob, org, code, elf_path, decoder):
  """One region. Returns (lines of the report, number of mismatches, addresses of its constants)."""
  numbers, elf = constants(code), Elf(elf_path)
  tables = [(a, a + n) for name, (a, _, n) in elf.sections.items()
            if name.startswith(".rodata") and org <= a < org + len(blob)]
  objdump = os.path.join(os.environ["SH_TC"], "bin", "sh-elf-objdump")
  rows, bad, at, end = [], 0, org, org + len(blob)

  def mismatch(text):
    nonlocal bad
    bad += 1
    rows.append(f"{at:#07x} MISMATCH {text}")
  while at < end:
    rest = blob[at - org:]
    table = next((hi for lo, hi in tables if lo <= at < hi), None)
    if table:
      rows.append(f"{at:#07x} read-only data, {table - at} bytes")
      at = table
      continue
    if at in numbers:
      rows.append(f"{at:#07x} number {rest[:numbers[at]].hex()}")
      at += numbers[at]
      continue
    if rest[:2] == b"\xff\xff":
      rows.append(f"{at:#07x} erased")
      at += 2
      continue
    if at not in code:        # objdump lost its place after a constant that it read as a 4-byte instruction: ask again
      out = subprocess.run([objdump, "-d", "-z", f"--start-address={at:#x}", f"--stop-address={at + 4:#x}", elf_path],
                           capture_output=True, text=True).stdout
      code = {**listing(out), **code}
    if at not in code:
      mismatch("objdump has no line for this address")
      at += 2
      continue
    raw, name, ops = code[at]
    other = next(decoder.disasm(rest[:4], at, 1), None)
    theirs = f"{other.mnemonic} {other.op_str}" if other else "nothing"
    if rest[:len(raw)] != raw:
      mismatch(f"the listing has {raw.hex()}, the file {rest[:len(raw)].hex()}")
    elif other is None or other.size != len(raw) or not same(name, ops, other.mnemonic, other.op_str):
      mismatch(f"objdump: {name} {ops}, Capstone: {theirs}")
    else:
      rows.append(f"{at:#07x} {raw.hex():8s} {theirs}")
    at += len(raw)
  return rows, bad, numbers


def check_entries(b, code, numbers):
  """The entries are at their addresses. One that returns into stock's code pops what it pushed, in reverse order, leaves
  the stack pointer alone otherwise, and returns."""
  constant = {m.group(1): int(m.group(2), 0) for m in re.finditer(r"#define\s+(\w+)\s+(0x[0-9A-Fa-f]+|\d+)\b", b.header)}
  spec = SimpleNamespace(**constant, ALLOWED_STOCK_WRITES={}, ALLOWED_SEED_STOCK_WRITES={})
  symbols, rows, bad = b.symbols("cave.nm"), [], 0
  for e in ENT.entries(spec):
    at = symbols.get(e["symbol"])
    if at != e["org"]:
      rows.append(f"MISMATCH entry {e['name']} is at {at and hex(at)}, want {e['org']:#x}")
      bad += 1
      continue
    if e["kind"] != "call_return":
      continue
    end = min(a for a in symbols.values() if a > at)
    pushed, popped, other, returns = [], [], [], False
    for a in sorted(a for a in code if at <= a < end and a not in numbers):
      _, name, ops = code[a]
      ops = re.sub(r"\s", "", ops)
      push = re.match(r"(pr|mach|macl|r\d+),@-r15$", ops) if name in ("sts.l", "mov.l") else None
      pop = re.match(r"@r15\+,(pr|mach|macl|r\d+)$", ops) if name in ("lds.l", "mov.l") else None
      if push:
        pushed.append(push.group(1))
      elif pop:
        popped.append(pop.group(1))
      elif re.search(r",r15$", ops):
        other.append(f"{a:#x} {name} {ops}")
      returns = returns or name in ("rts", "rts/n")
    ok = popped == pushed[::-1] and not other and returns
    rows.append(f"{'' if ok else 'MISMATCH '}entry {e['name']} saves {pushed}, restores {popped}, "
                f"other changes of r15: {other}, returns: {returns}")
    bad += not ok
  return rows, bad


def main():
  b = Build(sys.argv[1])
  decoder = capstone.Cs(capstone.CS_ARCH_SH, capstone.CS_MODE_SH2A | capstone.CS_MODE_BIG_ENDIAN)
  regions = CR.extra_regions(b.folder)
  if [r["name"] for r in regions] != ["r2", "r3", "r4"]:
    sys.exit(f"{b.folder}: regions.json is missing or does not name all regions")
  files = [(CR.R1_ORG, b.read("cave.bin")), *((r["org"], b.read(r["file"])) for r in regions)]
  CR._check_regions_json(b.json("regions.json"), files, "cave.bin", "cave2.bin", "cave3.bin")
  report, bad, sizes = [f"objdump and Capstone {capstone.__version__}"], 0, []
  for name, org in (("cave", CR.R1_ORG), *((r["file"][:-4], r["org"]) for r in regions)):
    linked_as = name if os.path.isfile(b.path(f"{name}.dis")) else "cave2"       # region 4 is linked with region 2
    code, blob = listing(b.text(f"{linked_as}.dis")), b.read(f"{name}.bin")
    rows, n, numbers = compare(blob, org, code, b.path(f"{linked_as}.elf"), decoder)
    report += [f"{name}.bin, {len(blob)} bytes at {org:#x}", *rows]
    bad += n
    sizes.append(str(len(blob)))
    if name == "cave":
      rows, n = check_entries(b, code, numbers)
      report += rows
      bad += n
  path = b.path("disasm_check.txt")
  report.append(f"RESULT: {' + '.join(sizes)} bytes in four regions, {bad} mismatches")
  with open(path, "w") as f:
    f.write("\n".join(report) + "\n")
  print("\n".join([row for row in report if "MISMATCH" in row] + [f"{report[-1]} -> {path}"]))
  sys.exit(1 if bad else 0)


if __name__ == "__main__":
  main()
