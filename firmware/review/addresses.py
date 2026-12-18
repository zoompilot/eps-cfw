"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 review aid: every stock address the cave can touch, extracted from the BUILT binary (not from the source), and
checked against the allowed list.

usage: python3 addresses.py OUTDIR      (writes OUTDIR/addresses.txt; exit 1 on any address outside the lists)

Method (static, over objdump's listing of cave.elf):
  1. every 32-bit literal-pool word and every 16-bit literal word loaded by mov.l/mov.w @(disp,PC);
  2. per function, a linear walk that tracks which register holds which literal (cleared at every label, branch
     target and any other write to the register), and turns each memory access @(d,Rn), @Rn, @(R0,Rn) into an
     effective address (base + d; base + [0..] for an R0 index, shown as a range);
  3. GBR: any instruction that names GBR (ldc/stc/@(d,GBR)) is listed; the cave must have none.
  4. Calls and jumps through literals (jsr/jmp @Rn).
Each address is classified: state block, calibration flash, allowed stock read (struct tick_in), allowed stock write
(slot, fade pair, TX buffers), code target (can_transmit, lkas_output, cave functions), or OTHER (fails).

Revision 2.5, two entries (gen/entries.py): every use is attributed to the entry of its function (seed_entry and the
seed_* functions of seed.c = "seed", everything else = "main"; the arith helpers touch no memory) and checked against
that entry's own lists:
  seed  reads: engage_seed.SEED_SNAPSHOT (stock words, the main block's magic and permit pair), its own block, flash;
        writes: its own block (SEED_BASE, 0x40) and 0xFFF85C6E only (consts.ALLOWED_SEED_STOCK_WRITES);
        calls: 0x4B734 (the stock callee) only
  main  reads: struct tick_in (including the seed block's magic and count pair, telemetry), its state block, flash,
        and (revision 2.5.4) can_transmit's pending halfword for handle 2, 0xFFF8A966, after a refused 0x6B2;
        writes: its state block, slot, fade pair, TX buffers; never the seed block, never 0xFFF85C6E, never the
        pending halfword (can_transmit's own);
        calls/jumps: can_transmit, lkas_output
A value in flash range (0x30000-0x4FFFF) that is only loaded, never dereferenced as an address by the tracked
register, is listed as a constant (for example 0x40000 = 2 x TGT_ACC_BOUND in state_ok's unsigned range compare). RAM
addresses get no such exemption.
"""
import collections
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "emu"))
import cavemu as E  # noqa: E402
from cavemu import C  # noqa: E402
import engage_seed as ES  # noqa: E402

SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)
SEED_READS = {a for a, k in ES.SEED_SNAPSHOT for a in range(a, a + E.A.SIZE[k])}
SEED_WRITES = {a + i for a, n in C.ALLOWED_SEED_STOCK_WRITES.items() for i in range(n)}
MAIN_WRITES = ({a + i for a, n in C.ALLOWED_STOCK_WRITES.items() for i in range(n)} | set(range(0xFFF8AB20, 0xFFF8AB30)))
TX_PEND_RO = set(range(C.TX_PEND[C.TX_HANDLE_FAST], C.TX_PEND[C.TX_HANDLE_FAST] + 2))   # revision 2.5.4: main reads only


def entry_of(fn):
  """The cave entry a function belongs to (revision 2.5): seed.c and tramp_seed.S = seed, the rest = main."""
  return "seed" if fn == "seed_entry" or fn.startswith("_seed_") else "main"


def entry_check(addr, uses):
  """Per-entry rules (module docstring). Returns a list of violations."""
  bad = []
  for u in uses:
    fn, kind = u.split()[0], u.split()[1]
    if kind in ("movi20", "literal"):
      continue
    e = entry_of(fn)
    if e == "seed":
      if kind == "W" and addr not in SEEDB and addr not in SEED_WRITES:
        bad.append(f"seed entry writes {addr:#x} ({u})")
      elif kind in ("R", "indexed(R0)") and not (addr in SEEDB or addr in SEED_READS
                                                  or C.CAL_ADDR <= addr < C.CAL_ADDR + C.CAL_LENGTH
                                                  or 0x4BB00 <= addr < C.CAL_ADDR):
        bad.append(f"seed entry reads {addr:#x} ({u})")
      elif kind in ("CALL", "JUMP") and addr not in (C.SEED_HOOK_STOCK,) and not 0x4BB00 <= addr < C.CAL_ADDR:
        bad.append(f"seed entry calls {addr:#x} ({u})")
    else:
      if kind == "W" and (addr in SEEDB or addr in SEED_WRITES or addr in TX_PEND_RO):
        bad.append(f"main entry writes {addr:#x} ({u})")
      if kind in ("CALL", "JUMP") and addr == C.SEED_HOOK_STOCK:
        bad.append(f"main entry calls {addr:#x} ({u})")
  return bad

LINE = re.compile(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{2} )+)\s*\t(\S+)\s*(.*)$")
FUNC = re.compile(r"^([0-9a-f]+) <([^>]+)>:")


def load(outdir):
  funcs, cur = collections.OrderedDict(), None
  for line in open(os.path.join(outdir, "cave.dis")):
    mf = FUNC.match(line)
    if mf:
      cur = mf.group(2)
      funcs[cur] = []
      continue
    ml = LINE.match(line)
    if ml and cur:
      funcs[cur].append((int(ml.group(1), 16), ml.group(3), ml.group(4)))
  return funcs


def classify(addr, n=1):
  if C.STATE_BASE <= addr < C.STATE_BASE + C.STATE_SIZE:
    return "state block"

  if C.CAL_ADDR <= addr < C.CAL_ADDR + C.CAL_LENGTH:
    return "calibration (flash)"
  if 0x4BB00 <= addr < C.CAL_ADDR:
    return "cave code/rodata"
  ins = {a: (k, n_) for k, (o, kind, a) in E.TICK_IN.items() if a is not None for n_ in [E.A.SIZE[kind]]}
  if addr in SEEDB:                                    # revision 2.5
    return "seed block (seed entry's own; main reads magic/count)"
  if addr in SEED_WRITES:
    return "engage counter 0xFFF85C6E (seed: read, the one write)"
  if addr in ins:
    return f"stock input {ins[addr][0]} (read{'; also a seed input' if addr in SEED_READS else ''})"
  if addr in SEED_READS:
    return "seed input (read by the seed entry only)"
  if addr == C.SEED_HOOK_STOCK:
    return "0x4B734 (called by the seed entry, as stock)"
  if addr == C.SLOT:
    return "slot 0xFFF85094 (read once, written)"
  if addr in (C.FADE_GAIN, C.FADE_INTEG):
    return "fade pair (written, fade state 1 while steering)"
  if 0xFFF8AB20 <= addr < 0xFFF8AB30:
    return "TX buffer handle 1/2 (written before can_transmit)"
  if addr in TX_PEND_RO:
    return "can_transmit pending halfword, handle 2 (main reads it after a refusal; rev 2.5.4)"
  if addr == 0x38AA4:
    return "can_transmit (called)"
  if addr == C.LKAS_OUTPUT:
    return "lkas_output (tail jump)"
  return "OTHER"


def main():
  outdir = sys.argv[1]
  funcs = load(outdir)
  rows, other, gbr, entry_bad = [], [], [], []
  allx = collections.defaultdict(set)
  pool = set()
  for fn, ins in funcs.items():
    lo_f, hi_f = min(a for a, _, _ in ins), max(a for a, _, _ in ins) + 4
    for a, mn, ops in ins:
      mm = re.match(r"mov\.([lw])\s+([0-9a-f]+)\s*(?:<[^>]*>)?,", f"{mn} {ops}")
      if mm:
        base = int(mm.group(2), 16)
        # a pc-relative load targets its own function's literal pool (GCC); one pointing into another function is
        # pool data objdump decoded as an instruction (2.5.1 build: "mov.l 4dec8" at 0x4dbd6 would drop two real
        # instructions of _seed_snapshot and mis-track r1)
        if lo_f <= base < hi_f:
          pool |= set(range(base, base + (4 if mm.group(1) == "l" else 2)))
  for fn in funcs:
    funcs[fn] = [(a, mn, ops) for a, mn, ops in funcs[fn] if a not in pool]
  for fn, ins in funcs.items():
    targets = {int(m.group(1), 16) for _, mn, ops in ins for m in [re.match(r"([0-9a-f]+)", ops)] if mn.startswith("b") and m}
    # revision 3.2: r13 holds STATE_BASE in every main function (cave.h st_base; tramp.S sets it, nothing else writes
    # it); not in the seed functions or the entry stubs (stock's r13 there)
    fixed = {"r13": C.STATE_BASE} if entry_of(fn) == "main" and fn not in ("cave_entry", "seed_entry") else {}
    reg = dict(fixed)
    for a, mn, ops in ins:
      if a in targets:
        reg = dict(fixed)
      if "gbr" in ops.lower() or "gbr" in mn.lower():
        gbr.append((fn, a, mn, ops))
      lit = re.search(r"!\s*(0x)?([0-9a-f]+)", ops)
      m_ld = re.match(r"mov\.([lw])\s+[0-9a-f]+(?: <[^>]*>)?,(r\d+)", f"{mn} {ops}")
      if m_ld and lit:
        v = int(lit.group(2), 16)
        if m_ld.group(1) == "w" and v & 0x8000:
          v -= 0x10000
        v &= 0xFFFFFFFF
        reg[m_ld.group(2)] = v
        if v >= 0x30000:
          allx[v].add(f"{fn} literal @{a:#x}")
        continue
      ops_c = ops.split("!")[0].replace(" ", "")
      m_mi = re.match(r"#(-?\d+),(r\d+)$", ops_c)
      if mn == "movi20" and m_mi:
        v = int(m_mi.group(1)) & 0xFFFFFFFF
        reg[m_mi.group(2)] = v
        if v >= 0x30000:
          allx[v].add(f"{fn} movi20 @{a:#x}")
        continue
      if mn == "add" and m_mi and m_mi.group(2) in reg:
        reg[m_mi.group(2)] = (reg[m_mi.group(2)] + int(m_mi.group(1))) & 0xFFFFFFFF
        continue
      m_mv = re.match(r"(r\d+),(r\d+)$", ops_c)
      if mn == "mov" and m_mv:
        if m_mv.group(1) in reg:
          reg[m_mv.group(2)] = reg[m_mv.group(1)]
        else:
          reg.pop(m_mv.group(2), None)
        continue
      for m in re.finditer(r"@\((-?\d+|0x[0-9a-f]+),(r\d+)\)|@\(r0,(r\d+)\)|@(r\d+)\+?", ops_c):
        if m.group(2) and m.group(2) in reg:
          ea = (reg[m.group(2)] + int(m.group(1), 0)) & 0xFFFFFFFF
          kind = "W" if re.search(r",@", ops_c) and ops_c.index("@") > ops_c.index(",") else "R"
          allx[ea].add(f"{fn} {kind} @{a:#x} {mn}")
        elif m.group(3) and m.group(3) in reg:
          allx[reg[m.group(3)]].add(f"{fn} indexed(R0) @{a:#x} {mn}")
        elif m.group(4) and m.group(4) in reg and m.group(4) != "r15":
          kind = "W" if ops_c.startswith(("r", "pr", "mach", "macl")) and ",@" in ops_c else "R"
          if mn in ("jsr", "jmp"):
            kind = "CALL" if mn == "jsr" else "JUMP"
          allx[reg[m.group(4)]].add(f"{fn} {kind} @{a:#x} {mn}")
      # any other write to a tracked register drops it
      dst = re.search(r",(r\d+)$", ops_c)
      if dst and not ops_c.startswith("@") and dst.group(1) in reg and not re.match(r"(mov\.[bwl]|cmp|tst)", mn):
        reg.pop(dst.group(1), None)
      elif dst and mn.startswith("mov") and dst.group(1) in reg:
        reg.pop(dst.group(1), None)
      if mn in ("jsr", "jmp", "rts", "rts/n", "rtv/n", "bsr", "jsr/n"):
        reg = {k: v for k, v in reg.items() if k in ("r8", "r9", "r10", "r11", "r12", "r13", "r14")}
        if mn in ("rts", "rts/n", "rtv/n"):
          reg = dict(fixed)
  for addr in sorted(allx):
    cl = classify(addr)
    if addr < 0x30000 or (0x50000 <= addr < 0xFFF80000 and addr < 0x80000000):
      continue                      # small constants (masks, offsets), not addresses
    deref = any(not (u.split()[1] in ("movi20", "literal")) for u in allx[addr])
    if cl == "OTHER" and not deref and addr >= 0xFFFF0000:
      cl = f"constant {addr - (1 << 32)} (never dereferenced)"
    if cl == "OTHER" and not deref and 0x30000 <= addr < 0x50000:      # revision 2.5 (module docstring)
      cl = f"constant {addr:#x} (flash range, never dereferenced)"
    if cl == "OTHER":
      other.append(addr)
    viol = entry_check(addr, allx[addr])
    if viol:
      entry_bad.extend(viol)
      cl = "ENTRY RULE: " + cl
    rows.append(f"{addr:#010x}  {cl:52s} {'; '.join(sorted(allx[addr]))[:220]}")
  per = collections.Counter(entry_of(fn) for fn in funcs)
  txt = [f"cave build {outdir}: {sum(len(v) for v in funcs.values())} instructions in {len(funcs)} functions "
         f"(main {per['main']}, seed {per['seed']})",
         f"GBR uses: {gbr if gbr else 'none'}", ""] + rows + ["", f"addresses outside the allowed lists: "
                                                            f"{[hex(a) for a in other] if other else 'none'}",
                                                            f"per-entry rule violations: {entry_bad if entry_bad else 'none'}"]
  open(os.path.join(outdir, "addresses.txt"), "w").write("\n".join(txt) + "\n")
  print("\n".join(txt))
  sys.exit(1 if other or gbr or entry_bad else 0)


if __name__ == "__main__":
  main()
