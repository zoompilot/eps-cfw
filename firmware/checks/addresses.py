"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Which addresses outside our own code can the firmware touch? Works out every one from the finished machine code, not from
the source, and refuses the build if one is not on the lists below. The image builder runs it on every image.

usage: python3 addresses.py OUTDIR      prints the list, writes it to OUTDIR/addresses.txt, exit code 1 if refused

How. The disassembly of each function is read from top to bottom, keeping track of which register holds a known address:
one loaded from a word behind the function (mov.l, mov.w), one written out (movi20), sums and copies of these, and r13,
which holds the state block in all code but the seed entry's (src/cave.h). A register is forgotten at a branch target,
at another write, and r0 to r7 at a call. Each memory access, call and jump through a known address then goes on the list.

What is allowed.
  main entry   reads: the inputs of a tick (reference_model.SNAPSHOT), stock's motor control cells (consts.V53_READS), the
               word that says whether can_transmit has sent our frame, our own flash and RAM
               writes: the state block, the slot, stock's fade words, the CAN buffers
               calls: can_transmit; ends in lkas_output
  seed entry   reads: engage_seed.SEED_SNAPSHOT, its own block, flash
               writes: its own block and the engage counter 0xFFF85C6E, which nothing else writes
               calls: the stock function 0x4B734
  a few functions ending in _v6 may use the cells of cave_regions.V6_STOCK_READS and V6_STOCK_WRITES, each its own
  no code      writes to a cell of NEVER_WRITE, or uses GBR, which belongs to stock

What it does not see.
  Numbers below 0x30000, and those from 0x50000 to 0x7FFFFFFF outside our regions, are taken for constants, so a read of
  stock's flash there does not show unless cave_regions.V6_STOCK_READS lists the address. From 0x30000 to 0x4FFFF and
  above 0xFFFF0000 a number is a constant if nothing uses it as an address.
  An access through r0 to r7 in the delay slot of a call, and the steps of a pointer that moves (@rn+), are not followed.
  The image builder has a second scan that works differently (builder/sh2a_scan.py).
"""
import collections
import json
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
sys.path[:0] = [FW, os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(os.path.dirname(FW), "spec"))]
import cave_regions as CR  # noqa: E402
import consts as C  # noqa: E402
import engage_seed as ES  # noqa: E402
import reference_model as AR  # noqa: E402


def cells(rows):
  """The addresses of all bytes of [(address, bytes)]."""
  return {a + i for a, n in rows for i in range(n)}


SIZE = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4}
WIDTH = {"b": 1, "w": 2, "l": 4}
STATE = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
SEED_BLOCK = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)
CAN_BUFFERS = range(0xFFF8AB20, 0xFFF8AB30)
CAN_PENDING = cells([(C.TX_PEND[C.TX_HANDLE_FAST], 2)])
TICK_INPUTS = {a for a, _ in AR.SNAPSHOT}
SEED_READS = cells((a, SIZE[k]) for a, k in ES.SEED_SNAPSHOT)
SEED_WRITES = cells(C.ALLOWED_SEED_STOCK_WRITES.items())
MAIN_WRITES = set(STATE) | cells([(C.SLOT, 2), (C.FADE_GAIN, 2), (C.FADE_INTEG, 4)]) | set(CAN_BUFFERS)
assert (STATE.start, len(STATE)) == (0xFFF85D00, 0x200) and SEED_WRITES == {0xFFF85C6E, 0xFFF85C6F}
assert cells(C.ALLOWED_STOCK_WRITES.items()) == MAIN_WRITES - set(STATE) - set(CAN_BUFFERS), "consts.ALLOWED_STOCK_WRITES"
# stock's motor control cells: {address: bytes}. The last is the timer that shows whether all of it has run.
MOTOR_CONTROL = {**{a: SIZE[k] for a, k in C.V53_READS}, C.M_OFFSET: 2,
                 **{a: SIZE[k] for a, k in C.V53_READS_TELE if a == C.TCNT_1}}
# stock RAM that nothing of ours may write, whatever the lists above say
NEVER_WRITE = {0xFFF848BE, 0xFFF848BF, 0xFFF8A4A0, 0xFFF8A4F8, 0xFFF8A51C, 0xFFF8A504, 0xFFF8A50C, 0xFFF8A524, 0xFFF84DAC,
               0xFFF81070, 0xFFF8A878, 0xFFF8A87C, 0xFFF8A887, 0xFFF8A4FC, 0xFFF8A4FD, 0xFFF8A45A, 0xFFF8AAC1, 0xFFF80010,
               0xFFF8029D, 0xFFF8432E, 0xFFF8431B,
               *range(0xFFF813E0, 0xFFF813E6), *range(0xFFF8A47C, 0xFFF8A494), *range(0xFFF842D2, 0xFFF842D6)}

# One use of an address. kind: R, W, INDEXED (@(r0,rn)), CALL, JUMP, or LOADED (the number is loaded, not used).
Use = collections.namedtuple("Use", "function kind at instruction")
LINE = re.compile(r"^\s*([0-9a-f]+):\s+(?:[0-9a-f]{2} )+\s*\t(\S+)\s*(.*)$")
FUNCTION = re.compile(r"^([0-9a-f]+) <([^>]+)>:")
KEPT_BY_CALLS = {f"r{k}" for k in range(8, 15)}
RETURNS = ("rts", "rts/n", "rtv/n")


class NotChecked(Exception):
  """The build is incomplete, so the answer would not cover all of it."""


def entry_of(function):
  """seed for engage_seed.c and entry_engage.S, main for the rest."""
  return "seed" if function == "seed_entry" or function.startswith("_seed_") else "main"


def width(use):
  m = re.search(r"\.([bwl])$", use.instruction)
  return WIDTH[m.group(1)] if m else 4


# ---- reading the disassembly --------------------------------------------------------------------------------------------
def functions(outdir):
  """{function: [(address, instruction, operands)]} of all four regions."""
  regions = CR.extra_regions(outdir)
  if [r["name"] for r in regions] != ["r2", "r3", "r4"]:
    raise NotChecked(f"{outdir}: regions.json is missing or does not name all regions")
  windows = [("cave.dis", CR.R1_ORG, CR.R1_WINDOW[1])]
  for r in regions:
    own = f"{r['file'][:-4]}.dis"                       # region 4 is linked with region 2 and may be listed there
    if r["name"] == "r4" and not os.path.isfile(os.path.join(outdir, own)):
      own = "cave2.dis"
    windows.append((own, r["org"], r["end"]))
  out = {}
  for name, lo, hi in windows:
    path = os.path.join(outdir, name)
    if not os.path.isfile(path):
      raise NotChecked(f"{path} is missing: the region at {lo:#x} would go unchecked")
    before, current = len(out), None
    for line in open(path):
      if m := FUNCTION.match(line):
        current = m.group(2) if lo <= int(m.group(1), 16) < hi else None
        if current in out:
          raise NotChecked(f"function {current} is listed twice")
        if current:
          out[current] = []
      elif current and (m := LINE.match(line)):
        out[current].append((int(m.group(1), 16), m.group(2), m.group(3)))
    if len(out) == before:
      raise NotChecked(f"{path} lists no function in {lo:#x}..{hi:#x}")
  # objdump also decodes the constants behind a function as instructions. A constant is what the function itself loads; a
  # load that points into another function is such a constant read as an instruction.
  constants = set()
  for code in out.values():
    lo, hi = min(a for a, _, _ in code), max(a for a, _, _ in code) + 4
    for _, name, operands in code:
      m = re.match(r"mov\.([lw])\s+([0-9a-f]+)\s*(?:<[^>]*>)?,", f"{name} {operands}")
      if m and lo <= int(m.group(2), 16) < hi:
        constants |= cells([(int(m.group(2), 16), WIDTH[m.group(1)])])
  return {f: [i for i in code if i[0] not in constants] for f, code in out.items()}


def call_literals(outdir):
  """{address: value in cave.bin} of the words of region 1 that the build has changed."""
  r1 = CR.load(outdir, C, strict=True)[0][1]
  doc = json.load(open(os.path.join(outdir, "regions.json")))
  listed = {int(a, 16) for a in {**doc["literals"], **doc["tail_literals"]}}
  if listed != set(CR.CALL_LITERALS):
    raise NotChecked(f"regions.json lists other call literals: {sorted(map(hex, listed ^ set(CR.CALL_LITERALS)))}")
  return {a: struct.unpack_from(">I", r1, a - CR.R1_ORG)[0] for a in CR.CALL_LITERALS}


def uses_of(code, literals):
  """({address: {Use}}, instructions that name GBR). literals: the changed words, whose value in the listing is checked."""
  uses, gbr, seen = collections.defaultdict(set), [], set()
  for function, instructions in code.items():
    targets = {int(m.group(1), 16) for _, name, ops in instructions
               if name.startswith("b") and (m := re.match(r"([0-9a-f]+)", ops))}
    start = {"r13": C.STATE_BASE} if entry_of(function) == "main" and function != "cave_entry" else {}
    reg = dict(start)                                      # register: address it holds
    for at, name, operands in instructions:
      if at in targets:
        reg = dict(start)
      if "gbr" in (name + operands).lower():
        gbr.append(f"{function} at {at:#x}: {name} {operands}")
      ops = re.sub(r"\s", "", operands.split("!")[0])

      def use(address, kind):
        uses[address & 0xFFFFFFFF].add(Use(function, kind, at, name))
      value = re.search(r"!\s*(?:0x)?([0-9a-f]+)", operands)
      load = re.match(r"([0-9a-f]+)(?:<[^>]*>)?,(r\d+)$", ops) if name in ("mov.l", "mov.w") else None
      number = re.match(r"#(-?\d+),(r\d+)$", ops)
      copy = re.match(r"(r\d+),(r\d+)$", ops)
      if load and value:                                   # a word from behind the function
        v, word = int(value.group(1), 16), int(load.group(1), 16)
        if name == "mov.w" and v & 0x8000:
          v = (v - 0x10000) & 0xFFFFFFFF
        if word in literals:
          if v != literals[word]:
            raise NotChecked(f"cave.dis shows {v:#x} at {word:#x}, cave.bin has {literals[word]:#x}")
          seen.add(word)
        reg[load.group(2)] = v
        use(v, "LOADED")
        continue
      if name == "movi20" and number:
        reg[number.group(2)] = int(number.group(1)) & 0xFFFFFFFF
        use(reg[number.group(2)], "LOADED")
        continue
      if name == "add" and number and number.group(2) in reg:
        reg[number.group(2)] = (reg[number.group(2)] + int(number.group(1))) & 0xFFFFFFFF
        continue
      if name == "mov" and copy:
        if copy.group(1) in reg:
          reg[copy.group(2)] = reg[copy.group(1)]
        else:
          reg.pop(copy.group(2), None)
        continue
      for m in re.finditer(r"@\((-?\d+|0x[0-9a-f]+),(r\d+)\)|@\(r0,(r\d+)\)|@(r\d+)\+?", ops):
        offset, base, indexed, plain = m.groups()
        if base in reg:
          use(reg[base] + int(offset, 0), "W" if ",@" in ops and ops.index("@") > ops.index(",") else "R")
        elif indexed in reg:
          use(reg[indexed], "INDEXED")
        elif plain in reg:
          stores = ops.startswith(("r", "pr", "mach", "macl")) and ",@" in ops
          use(reg[plain], {"jsr": "CALL", "jsr/n": "CALL", "jmp": "JUMP"}.get(name, "W" if stores else "R"))
      written = re.search(r"(?:^|,)(r\d+)$", ops)          # the last operand
      if written and (name.startswith("mov") or not ops.startswith("@") and not re.match(r"cmp|tst", name)):
        reg.pop(written.group(1), None)
      if name in RETURNS:
        reg = dict(start)
      elif name in ("jsr", "jsr/n", "jmp", "bsr"):
        reg = {k: v for k, v in reg.items() if k in KEPT_BY_CALLS}
  if seen != set(literals):
    raise NotChecked(f"cave.dis does not load the changed words {[hex(a) for a in sorted(set(literals) - seen)]}")
  return uses, gbr


# ---- the rules ----------------------------------------------------------------------------------------------------------
def own_flash(a):
  """What part of our own flash an address is in, or None."""
  if CR.R1_ORG <= a < C.CAL_ADDR:
    return "our code (region 1)"
  if C.CAL_ADDR <= a < C.CAL_ADDR + C.CAL_LENGTH:
    return "main calibration"
  for k, lo, hi in ((2, CR.R2_ORG, CR.R2_END), (3, CR.R3_ORG, CR.R3_END), (4, CR.R4_ORG, CR.R4_END)):
    if lo <= a < hi:
      return f"our code (region {k})"
  for name, lo, n in (("enable block", CR.CAL53_ADDR, CR.CAL53_LENGTH),
                      ("raised-torque block", CR.CAL6_ADDR, CR.CAL6_LENGTH)):
    if lo <= a < lo + n:
      return name
  return None


def meaning(a):
  """What an address is, or None if it is on no list."""
  for name, addresses in (("state block", STATE), ("motor control input", MOTOR_CONTROL), ("seed block", SEED_BLOCK),
                          ("engage counter", SEED_WRITES), ("tick input", TICK_INPUTS), ("seed input", SEED_READS),
                          ("slot", (C.SLOT,)), ("fade words", (C.FADE_GAIN, C.FADE_INTEG)), ("CAN buffer", CAN_BUFFERS),
                          ("CAN frame still waiting", CAN_PENDING), ("can_transmit", (C.CAN_TRANSMIT,)),
                          ("lkas_output", (C.LKAS_OUTPUT,)), ("stock's debounce function", (C.SEED_HOOK_STOCK,))):
    if a in addresses:
      return name
  return own_flash(a)


def own_cell(a, use):
  """May this function use this stock cell (cave_regions.V6_STOCK_READS, V6_STOCK_WRITES)?"""
  size, who = {"R": CR.V6_STOCK_READS, "W": CR.V6_STOCK_WRITES}.get(use.kind, {}).get(a, (0, ()))
  return width(use) <= size and (who is None or use.function.lstrip("_") in who) and entry_of(use.function) == "main"


def violations(a, use):
  """Why this use of an address is not allowed: a list of messages."""
  touched, name = [a + i for i in range(width(use))], meaning(a)
  who, bad = entry_of(use.function), []
  if use.kind == "W":
    if set(touched) & NEVER_WRITE:
      bad.append("nothing may write there")
    if who == "main" and not set(touched) <= MAIN_WRITES and not own_cell(a, use):
      bad.append("the main entry may not write there")
    if who == "seed" and a not in SEED_BLOCK and a not in SEED_WRITES:
      bad.append("the seed entry may not write there")
  elif use.kind in ("R", "INDEXED"):
    if who == "seed" and not (a in SEED_BLOCK or a in SEED_READS or CR.R1_ORG <= a < C.CAL_ADDR + C.CAL_LENGTH):
      bad.append("the seed entry may not read there")
  elif who == "seed" and a != C.SEED_HOOK_STOCK and not CR.R1_ORG <= a < C.CAL_ADDR:
    bad.append("the seed entry may not call that")
  elif who == "main" and a == C.SEED_HOOK_STOCK:
    bad.append("the main entry may not call that")
  if name == "motor control input" and not (use.kind == "R" and width(use) <= MOTOR_CONTROL[a]):
    bad.append(f"only reads of {MOTOR_CONTROL[a]} bytes are allowed there")
  if name is None and not own_cell(a, use):
    bad.append("the address is on no list")
  return bad


def is_number(a, uses):
  """Is this no address at all? Small numbers never are. Others are not if nothing uses them as one."""
  in_our_run = any(lo <= a < hi for lo, hi in (CR.R2_WINDOW, CR.R3_WINDOW, CR.R4_WINDOW))
  if a < 0x30000 or 0x50000 <= a < 0x80000000 and not in_our_run and a not in CR.V6_STOCK_READS:
    return True
  only_loaded = all(u.kind == "LOADED" for u in uses)
  return only_loaded and meaning(a) is None and (a >= 0xFFFF0000 or 0x30000 <= a < 0x50000)


def ranges(addresses):
  """0x10-0x13 0x20 for the bytes 0x10 to 0x13 and 0x20."""
  out = []
  for a in sorted(addresses):
    if out and a == out[-1][1] + 1:
      out[-1][1] = a
    else:
      out.append([a, a])
  return " ".join(f"{lo:#010x}-{hi:#010x}" if hi > lo else f"{lo:#010x}" for lo, hi in out) or "none"


def report(outdir):
  """(lines of the report, whether the build is refused)."""
  code = functions(outdir)
  uses, gbr = uses_of(code, call_literals(outdir))
  rows, refused, written = [], [], {"main": set(), "seed": set()}
  for a in sorted(uses):
    if is_number(a, uses[a]):
      continue
    bad = [f"{u.function} {u.kind} {a:#x} at {u.at:#x}: {why}"
           for u in sorted(uses[a]) if u.kind != "LOADED" for why in violations(a, u)]
    if meaning(a) is None and all(u.kind == "LOADED" for u in uses[a]):
      bad.append(f"{a:#x} is loaded by {', '.join(sorted({u.function for u in uses[a]}))} and is on no list")
    refused += bad
    who = "; ".join(f"{u.function.lstrip('_')} {u.kind} {u.at:#x}" for u in sorted(uses[a]))
    rows.append(f"{a:#010x}  {'REFUSED' if bad else meaning(a) or 'stock cell of a _v6 function':28s} {who}")
    for u in uses[a]:
      if u.kind == "W":
        written[entry_of(u.function)] |= {a + i for i in range(width(u))} - set(STATE)
  return [f"{sum(map(len, code.values()))} instructions in {len(code)} functions", *rows, "",
          f"stock RAM written by the main entry: {ranges(written['main'])}",
          f"stock RAM written by the seed entry: {ranges(written['seed'] - set(SEED_BLOCK))}",
          f"GBR uses: {gbr or 'none'}",
          f"addresses and uses that are not allowed: {refused or 'none'}"], bool(gbr or refused)


def main():
  outdir = sys.argv[1]
  try:
    lines, refused = report(outdir)
  except (NotChecked, CR.CaveRegionError) as e:
    sys.exit(f"REFUSED: {e}")
  with open(os.path.join(outdir, "addresses.txt"), "w") as f:
    f.write("\n".join(lines) + "\n")
  print("\n".join(lines))
  sys.exit(1 if refused else 0)


if __name__ == "__main__":
  main()
