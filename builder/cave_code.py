"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 4, the compiled code itself. All regions are decoded together and every path from the two entries is followed
(sh2a_paths.SymExec). The rules, taken from the spec, say which bytes each entry may read and write, what it may call and
how it may leave. An access the walk cannot resolve refuses the build when it is a write.
"""
import os
import struct

import sh2a_paths
import sh2a_scan as S
from scan_cache import cached
from stock_image import CR

SIZE_OF = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4}
IS_JMP, IS_JSR, IS_RTS = (0x402B,), (0x400B, 0x404B), (0x000B, 0x006B)     # opcodes, with the register field masked out


def span(start, length):
  return set(range(start, start + length))


def spans(rows):
  """The bytes of (address, length) rows."""
  out = set()
  for at, n in rows:
    out |= span(at, n)
  return out


def snapshot_bytes(rows):
  """The bytes of (address, type) rows."""
  return spans((at, SIZE_OF[kind]) for at, kind in rows)


class AddressRules:
  """The bytes each entry may touch, from the spec and firmware/cave_regions.py only."""

  def __init__(self, b):
    C, A, ES = b.C, b.A, b.ES
    self.state, self.engage_block = span(C.STATE_BASE, C.STATE_SIZE), span(C.SEED_BASE, C.SEED_SIZE)
    self.cal = span(C.CAL_ADDR, C.CAL_LENGTH)
    self.enable_block = span(CR.CAL53_ADDR, CR.CAL53_LENGTH)
    self.torque_block = span(CR.CAL6_ADDR, CR.CAL6_LENGTH)
    self.code = (set(range(b.text[0], b.rodata[1])) | set(range(*b.tail)) | span(CR.R2_ORG, len(b.r2.blob))
                 | span(b.r3.code[0], len(b.r3.blob)) | set(range(*b.r4.code)))
    self.tx = spans((at, 8) for at in C.TX_BUF.values())
    # Stock cells that the functions of regions 2 to 4 read and write themselves. Each write belongs to named functions.
    self.stock_reads = spans((at, n) for at, (n, _) in CR.V6_STOCK_READS.items())
    self.stock_writes = spans((at, n) for at, (n, _) in CR.V6_STOCK_WRITES.items())
    syms = {**b.r2.syms, **b.r3.syms}
    self.only_writers = {at + i: {syms.get("_" + f) for f in fs} for at, (n, fs) in CR.V6_STOCK_WRITES.items()
                         for i in range(n)}
    # After can_transmit refuses the fast frame, the code reads can_transmit's pending word for that handle.
    pending = span(C.TX_PEND[C.TX_HANDLE_FAST], 2)
    self.main_reads = (snapshot_bytes(A.SNAPSHOT) | pending | self.stock_reads
                       | snapshot_bytes((*C.V53_READS, *C.V53_READS_LATCH, *getattr(C, "V53_READS_TELE", ()))))
    self.main_writes = self.state | spans(C.ALLOWED_STOCK_WRITES.items()) | self.stock_writes | self.tx
    engage_cal = [C.CAL_OFFSETS[f] for f in ES.SEED_FLASH]
    self.engage_reads = snapshot_bytes(ES.SEED_SNAPSHOT) | spans((C.CAL_ADDR + o, n * SIZE_OF[k])
                                                                 for o, k, n in engage_cal)
    self.engage_writes = self.engage_block | spans(C.ALLOWED_SEED_STOCK_WRITES.items())

  def name_writes(self, addresses):
    """Written addresses grouped by what they are, for the report."""
    out = {}
    for at in addresses:
      where = ("main state block" if at in self.state else "engage block" if at in self.engage_block else
               "transmit buffers" if at in self.tx else f"{at:#x}")
      out.setdefault(where, set()).add(at)
    return "; ".join(f"{k} ({len(v)} addresses, {min(v):#x}-{max(v):#x})" if len(v) > 1 else k
                     for k, v in sorted(out.items()))


class CaveCode:
  def cave_static_checks(self):
    self.starts = sorted({*self.region1_functions(), *self.r2.functions(), *self.r3.functions(), *self.r4.syms.values(),
                          *self.tail_functions()})
    self.decode = self.decode_all_regions()
    self.rules = AddressRules(self)
    self.check_decode()
    self.entry_checks()
    self.check_linear_accesses()
    self.check_constants()
    self.check_calibration_reads()
    self.check_trampolines()
    self.check_build_id()

  # ---- decode ------------------------------------------------------------------------------------------------------
  def region_code(self):
    """[(file bytes, code start, code end)] of region 1 and of everything after it."""
    return [(self.cave_blob, *self.text), (self.r2.blob, *self.r2.code), (self.tail_blob(), *self.tail),
            (self.r3.blob, *self.r3.code), (self.r4.blob, *self.r4.code)]

  def code_key(self):
    """Everything the decode and the walk depend on."""
    return (self.cave_sha, self.r2.sha, self.r3.sha, self.r4.sha, self.text, self.rodata, self.tail, self.r2.code,
            self.r3.code, self.r4.code, tuple(self.starts), self.C.STATE_BASE)

  def decode_all_regions(self):
    # r13 holds STATE_BASE everywhere in our code: the main entry sets it
    return cached(("decode", *self.code_key()),
                  lambda: S.decode_regions(self.region_code(), self.starts, fixed={13: self.C.STATE_BASE}))

  def check_decode(self):
    """4.8, 4.9b, 4.9."""
    r = self.decode
    self.need(not r["problems"], "4.8",
              "every code byte is an instruction, a literal or a switch table, and every branch "
              "lands on an instruction", f"{r['problems'][:5]}",
              f"{len(r['insns'])} instructions, {len(r['pools'])} literals, {len(r['tables'])} switch table(s)")
    # One function may change the status register: it turns interrupts off around one read and write of stock's fault word.
    name, times = CR.V6_SR
    lo = self.r3.syms.get("_" + name)
    hi = min([v for v in self.starts if v > (lo or 0)], default=0)
    at = [a for a, what in r["forbidden"] if what == "ldc to SR" and lo is not None and lo <= a < hi]
    ok = len(at) == times == 2 and self.interrupts_off_pattern(at)
    self.need(ok, "4.9b",
              f"{name} alone turns interrupts off, for at most 8 instructions in a straight line, and restores them",
              f"{[hex(a) for a in at]}", f"{[hex(a) for a in at]}")
    bad = [(hex(a), what) for a, what in r["forbidden"] if a not in at]
    self.need(not bad, "4.9",
              "no other instruction the code must not use (GBR, TBR, SR, VBR, division, FPU, trapa, sleep, "
              "rte, register banks)", f"{bad}")

  def interrupts_off_pattern(self, at):
    """The two writes of SR are: stc sr,Rn; or #0xF0 into R0; ldc R0,sr; ... ldc Rn,sr. Between them there is no branch,
    call or return, nothing jumps into the sequence, and Rn is not written."""
    insns = self.decode["insns"]
    order = sorted(insns)
    i0, i1 = order.index(at[0]), order.index(at[1])
    op = lambda i: insns[order[i]][0]
    dest = lambda x: (x >> 8) & 15
    keep = dest(op(i1))                                  # the register the saved SR comes back from
    before = [op(i) for i in range(max(0, i0 - 4), i0)]
    saved = any((x & 0xF0FF) == 0x0002 and dest(x) == keep for x in before)
    masked = op(i0) == 0x400E and any(x & 0xFF0F == 0x200B and ((x >> 4) & 15) == keep for x in before)
    imm = [v for a, _, v in self.decode["consts"] if order[max(0, i0 - 4)] <= a < at[0]]
    leaves = lambda x: (x >> 12 in (0xA, 0xB) or x >> 8 in (0x89, 0x8B, 0x8D, 0x8F)
                        or x & 0xF0FF in (0x402B, 0x400B, 0x404B, 0x006B) or x == 0x000B)
    straight = 0 < i1 - i0 <= 8 and not any(leaves(op(i)) for i in range(i0 + 1, i1))
    entered = {t for _, t in self.decode["branches"]} & {order[i] for i in range(i0 - 4, i1 + 1)}
    lost = any(dest(op(i)) == keep and op(i) >> 12 in (0x5, 0x6, 0x7, 0xE, 0xD, 0x9, 0x0, 0x3)
               and op(i) & 0xF0FF != 0x0002
               for i in range(i0 - 1, i1))
    return saved and masked and 0xF0 in imm and straight and not entered and not lost

  # ---- every path from the two entries -----------------------------------------------------------------------------
  def entry_checks(self):
    """4.4b, 4.10a to 4.10d, 4.10f."""
    C, syms = self.C, self.cave_elf["symbols"]
    ents = {"main": syms.get("cave_entry"), "engage": syms.get("seed_entry")}
    rows, path = {}, os.path.join(self.a.cave_dir, "src", "gen_entries.txt")
    if os.path.isfile(path):
      for p in (ln.split() for ln in open(path)):
        if len(p) == 5:
          rows[p[0]] = (p[1], int(p[2], 16), int(p[3], 16), int(p[4], 16))
    want = {"main": ("cave_entry", ents["main"], C.HOOK_LITERAL, C.LKAS_OUTPUT),
            "seed": ("seed_entry", ents["engage"], C.SEED_HOOK_LITERAL, C.SEED_HOOK_STOCK)}
    self.need(None not in ents.values() and all(self.text[0] <= v < self.text[1] and v % 2 == 0 for v in ents.values())
              and rows == want, "4.4b", "the firmware build names the same two entries, hook literals and stock targets",
              f"symbols {ents}, gen_entries.txt {rows}, want {want}",
              f"main {ents['main']:#x} via {C.HOOK_LITERAL:#x} (stock {C.LKAS_OUTPUT:#x}); engage {ents['engage']:#x} "
              f"via {C.SEED_HOOK_LITERAL:#x} (stock {C.SEED_HOOK_STOCK:#x})")
    self.entries = ents
    self.walk, self.paths = self.walk_entries(ents)
    self.names = {v: k for k, v in syms.items() if self.text[0] <= v < self.text[1] and not k.isupper()}
    for part, starts in ((self.r2.syms, self.r2.functions()), (self.r3.syms, self.r3.functions()),
                         (syms, self.tail_functions()),
                         (self.r4.syms, self.r4.syms.values())):
      self.names.update({v: k for k, v in part.items() if v in set(starts)})
    self.entry_report = {}
    self.check_entry_paths("main", "4.10a")
    self.check_entry_paths("engage", "4.10b")
    self.check_register_contract()
    self.check_engage_call()
    main, engage = self.paths["main"].funcs, self.paths["engage"].funcs
    self.ok("4.10f", "functions reached from the entries (information)",
            f"main {len(main)}, engage {len(engage)}, shared "
            f"{sorted(map(self.name_of, main & engage))}, reached from neither "
            f"{sorted(self.names[f] for f in self.starts if f not in main | engage and f in self.names)}")

  def walk_entries(self, ents):
    C = self.C
    windows = ((CR.R1_ORG, C.CAL_ADDR), (CR.R2_ORG, CR.R2_END), (self.r3_org, CR.R3_END), (CR.R4_ORG, CR.R4_END))
    declared = tuple(map(tuple, C.CAVE_REGIONS))
    # region 4's place is cave_regions' own; the spec may leave it out
    if declared not in (windows[:3], windows):
      self.fail("4.10a", "the spec's CAVE_REGIONS equals firmware/cave_regions.py", f"{declared} vs {windows}")
    r2, r3 = self.r2, self.r3
    more = ((r2.blob, *r2.code, (CR.R2_ORG, CR.R2_ORG + len(r2.blob))),
            (r3.blob, *r3.code, (r3.code[0], r3.code[0] + len(r3.blob))),
            (self.r4.blob, *self.r4.code, self.r4.code), (self.tail_blob(), *self.tail, self.tail))
    external = {C.CAN_TRANSMIT: "can_transmit", C.LKAS_OUTPUT: "lkas_output", C.SEED_HOOK_STOCK: "0x4B734"}

    def make():
      X = sh2a_paths.SymExec(self.cave_blob, *self.text, self.decode, self.starts, external,
                             (self.text[0], self.rodata[1]), more=more,
                    windows=windows)
      X.pass_const = (13,)                                # r13 = STATE_BASE is known in every callee
      return X, {k: X.entry(v) for k, v in ents.items()}
    return cached(("walk", *self.code_key(), windows, tuple(external.items()), tuple(ents.items())), make)

  def name_of(self, f):
    return self.names.get(f, hex(f or 0))

  def name_at(self, pc):
    return self.name_of(self.walk.func_of(pc))

  def check_entry_paths(self, ent, cid):
    """Every access, call and exit on every path from one entry, against that entry's rules."""
    C, X, rules, s = self.C, self.walk, self.rules, self.paths[ent]
    if ent == "main":
      reads = rules.main_reads | rules.state | rules.cal | rules.enable_block | rules.torque_block | rules.code
      writes, callees = rules.main_writes, {C.CAN_TRANSMIT}
      # target: the only function that may jump there
      exits = {C.LKAS_OUTPUT: self.entries["main"], C.CAN_TRANSMIT: None}
    else:
      reads, writes, callees = rules.engage_reads | rules.engage_block | rules.code, rules.engage_writes, {C.SEED_HOOK_STOCK}
      exits = {}
    bad, written = [], set()
    for pc, kind, ea, size in sorted(s.acc, key=lambda x: (x[0], str(x))):
      if ea is None or ea[0] == "s":                      # unresolved (judged below) or on the stack
        continue
      if ea[0] != "c":
        bad.append((hex(pc), self.name_at(pc), kind, str(ea)))
        continue
      touched = span(ea[1], size)
      if kind in ("W", "RW"):
        written.add((ea[1], size))
        if not touched <= writes or any(at in rules.only_writers and X.func_of(pc) not in rules.only_writers[at]
                                        for at in touched):
          bad.append((hex(pc), self.name_at(pc), kind, hex(ea[1]), size))
      if kind in ("R", "RW") and not touched <= reads:
        bad.append((hex(pc), self.name_at(pc), kind, hex(ea[1]), size))
    for pc, v in sorted(s.calls, key=str):
      if v is None or (v not in X.fset and v not in callees):
        bad.append((hex(pc), self.name_at(pc), "CALL", v if v is None else hex(v)))
      if ent == "engage" and v == C.SEED_HOOK_STOCK and X.func_of(pc) != self.entries["engage"]:
        bad.append((hex(pc), self.name_at(pc), "CALL 0x4B734 outside the entry function"))
    for pc, v in sorted(s.outs):
      if v not in exits or (exits[v] is not None and X.func_of(pc) != exits[v]):
        bad.append((hex(pc), self.name_at(pc), "JUMP out", hex(v)))
    above = sorted({o for o, z in s.stack_offs if o + z > 0})
    if above:
      bad.append(("stack write at or above the caller's stack pointer", above))
    open_reads = sorted((hex(u[0]), self.name_at(u[0]), u[3]) for u in s.unresolved if u[1] == "R")
    bad += sorted((hex(u[0]), self.name_at(u[0]), u[1], u[3]) for u in s.unresolved if u[1] != "R")
    if ent == "engage":                                   # the engage entry must resolve its reads as well
      bad += open_reads
    if s.incomplete:
      bad.append(("incomplete", sorted(s.incomplete)))
    written = sorted(written)
    self.need(not bad, cid, f"every path from the {ent} entry reads, writes, calls and leaves only as the spec allows",
              lambda: f"{bad[:12]}",
              lambda: f"{len(s.funcs)} functions, {len(s.acc)} accesses; writes: "
                      f"{rules.name_writes(at for at, _ in written)}; "
              f"stack depth {-s.min_sp} bytes; unresolved reads {len(open_reads)}"
              + (f" (indexed tables, in {', '.join(sorted({x[1] for x in open_reads}))})" if open_reads else ""))
    self.entry_report[ent] = {"functions": sorted(map(self.name_of, s.funcs)), "writes": written,
                              "unresolved_reads": open_reads,
                              "stack_depth": -s.min_sp, "accesses": len(s.acc)}

  def check_register_contract(self):
    """4.10c. GBR is covered by 4.9."""
    bad = [(self.name_of(f), hex(pc), reg, val) for ent in ("main", "engage")
           for f, pc, reg, val in self.paths[ent].contract]
    self.need(not bad, "4.10c", "every function returns with r8 to r15 and the return address as it got them",
              f"{bad[:10]}",
              "both entries leave these registers as stock left them")

  def check_engage_call(self):
    """4.10d: 0x4B734 gets every register as stock passed it, but for r15 (lower: the registers we saved). r11 holds the
    address of 0x4B734 itself, as the stock mov.l left it."""
    stock = self.C.SEED_HOOK_STOCK
    calls = []
    for pc, target, regs, _ in self.paths["engage"].ext:
      if target == stock:
        through = self.cave_blob[pc - self.text[0]] & 0xF
        changed = [k for k in range(15) if k != through and regs[k] != ("e", k)]
        calls.append((hex(pc), changed, regs[through], regs[15]))
    good = len(calls) == 1 and not calls[0][1] and calls[0][2] == ("c",
                                                                   stock) and calls[0][3][0] == "s" and calls[0][3][1] < 0
    self.need(good, "4.10d", f"the engage entry calls {stock:#x} once, with r0 to r14 as stock passed them", f"{calls}",
              lambda: f"call at {calls[0][0]}, r15 = caller's stack pointer {calls[0][3][1]}")

  # ---- the whole code, reachable or not ----------------------------------------------------------------------------
  def check_linear_accesses(self):
    """4.10e: the accesses the plain decode resolves, in every function, against both entries' rules together."""
    C, rules, access = self.C, self.rules, self.decode["access"]
    self.targets = set(self.starts) | {C.CAN_TRANSMIT, C.LKAS_OUTPUT, C.SEED_HOOK_STOCK}
    self.readable = (rules.main_reads | rules.engage_reads | rules.state | rules.engage_block | rules.cal | rules.enable_block
                     | rules.torque_block)
    self.writable = rules.main_writes | rules.engage_writes
    bad = []
    for a, kind, ea, size in access:
      if ea is None:
        continue
      touched = range(ea, ea + max(size, 1))
      if kind == "R":
        ok = all(x in self.readable or x in rules.code for x in touched)
      elif kind in ("W", "RW"):
        ok = all(x in self.writable for x in touched)
      else:
        ok = ea in self.targets
      if not ok:
        bad.append((hex(a), kind, hex(ea), size))
    unresolved = sum(1 for _, _, ea, _ in access if ea is None)
    self.need(not bad, "4.10e", "no function, reached or not, reads, writes or calls anything else", f"{bad[:10]}",
              f"{len(access) - unresolved} resolved; the {unresolved} others are followed by 4.10a and 4.10b")

  def check_constants(self):
    """4.11, 4.12: every constant that looks like an address is an allowed one, or is never used as an address."""
    C, rules, func_of = self.C, self.rules, self.walk.func_of
    ram_ok = self.readable | self.writable
    flash_ok = rules.code | rules.cal | rules.enable_block | rules.torque_block | self.targets | {C.CAL_ADDR
                                                                                                  + C.CAL_LENGTH}
    ram, flash = [], set()
    for a, _, v in self.decode["consts"]:
      if 0xFF000000 <= v < 0xFFFF8000:                    # RAM and peripherals
        if not (0xFFF80000 <= v < 0xFFF90000 and v in ram_ok):
          ram.append((a, v))
      elif 0x8000 <= v < 0x60000 and v not in flash_ok:
        flash.add(v)
    used = {ea for _, _, ea, _ in self.decode["access"] if ea is not None}
    for s in self.paths.values():
      used |= {ea[1] for _, _, ea, _ in s.acc if ea is not None and ea[0] == "c"}
    # A RAM-range constant that is no allowed address passes only as a number: no access uses it, and the function that
    # holds it has no access the walk left unresolved, so it cannot reach an address through arithmetic we did not follow.
    open_functions = {func_of(u[0]) for s in self.paths.values() for u in s.unresolved}
    walked = set().union(*(s.funcs for s in self.paths.values()))
    numbers = [(a, v) for a, v in ram if v not in used and func_of(a) not in open_functions and func_of(a) in walked]
    show = lambda rows: [(hex(a), hex(v)) for a, v in rows]
    bad = [x for x in ram if x not in numbers]
    self.need(not bad, "4.11", "every RAM or peripheral address in the code is an allowed one", f"{show(bad)[:10]}",
              f"used as numbers only: {show(numbers)}" if numbers else "")
    # stock_reads: one word of the stock limit table is read on purpose; 4.18 holds it to its function
    bad = sorted(v for v in flash if v in used and v not in rules.stock_reads)
    self.need(not bad, "4.12", "no other stock flash address in the code is ever read or called",
              f"{[hex(v) for v in bad]}",
              f"numbers in that range: {[hex(v) for v in sorted(flash)]}")
    self.flash_numbers = sorted(flash)

  def check_calibration_reads(self):
    """4.13: no read splits a field of the calibration block. A 32-bit read may cover two 16-bit fields (the block sum)."""
    C, cal = self.C, self.rules.cal
    reads = {(a, ea, n) for a, _, ea, n in self.decode["access"] if ea is not None and ea in cal}
    for s in self.paths.values():
      reads |= {(pc, ea[1], n) for pc, _, ea, n in s.acc if ea is not None and ea[0] == "c" and ea[1] in cal}
    bounds = {C.CAL_LENGTH}
    for off, kind, n in C.CAL_OFFSETS.values():
      bounds |= {off + i * SIZE_OF[kind] for i in range(n)}
    bad, pairs = [], 0
    for a, ea, n in sorted(reads):
      off = ea - C.CAL_ADDR
      if not (off in bounds and off + max(n, 1) in bounds):
        bad.append((hex(a), hex(ea), n))
      elif any(off < b < off + n for b in bounds):
        pairs += 1
    self.need(not bad, "4.13", "every calibration read covers whole fields of the block", f"{bad[:10]}",
              f"{len(reads)} resolved reads, {pairs} of them spanning two fields")

  def check_trampolines(self):
    """4.14, 4.15, 4.22: the two entry functions, written in assembly."""
    C, syms, insns, blob, base = self.C, self.cave_elf["symbols"], self.decode["insns"], self.cave_blob, self.text[0]
    region1 = self.region1_functions()

    def function(name):
      lo = syms[name]
      hi = min(v for v in region1 if v > lo)
      return sorted(a for a in insns if lo <= a < hi)

    def of(body, opcodes):
      return [a for a in body if insns[a][0] & 0xF0FF in opcodes]

    def targets(at):
      return [ea for a in at for a2, _, ea, _ in self.decode["access"] if a2 == a]

    def once(value):                                       # the offset of a value that occurs once, 4-aligned
      found = S.find_all(blob, struct.pack(">I", value))
      return base + found[0] if len(found) == 1 and (base + found[0]) % 4 == 0 else None
    show = lambda xs: [hex(x) if x is not None else None for x in xs]

    main, lit = function("cave_entry"), once(C.LKAS_OUTPUT)
    jumps, calls, tick = of(main, IS_JMP), of(main, IS_JSR), syms.get("_angle_tick")
    self.need(len(jumps) == 1 and targets(jumps) == [C.LKAS_OUTPUT] and lit, "4.14",
              "the main entry leaves through one jump, to the stock function it was called for",
              lambda: f"jmp {show(jumps)} -> {show(targets(jumps))}, literal {lit}",
              lambda: f"jmp @{jumps[0]:#x}, literal @{lit:#x}")
    self.need(len(calls) == 1 and tick is not None and targets(calls) == [tick], "4.15",
              "the main entry makes one call, to angle_tick",
              lambda: f"{show(targets(calls))}, _angle_tick {tick}", lambda: f"_angle_tick {tick:#x}")

    engage, lit = function("seed_entry"), once(C.SEED_HOOK_STOCK)
    calls, tick = of(engage, IS_JSR), syms.get("_seed_tick")
    returns = [a for a in engage if insns[a][0] in IS_RTS]
    self.need(not of(engage, IS_JMP) and tick is not None and targets(calls) == [C.SEED_HOOK_STOCK, tick] and lit
              and len(returns) == 1,
              "4.22", f"the engage entry calls {C.SEED_HOOK_STOCK:#x}, then seed_tick, and returns once",
              lambda: f"calls {show(targets(calls))}, jmp {show(of(engage, IS_JMP))}, returns {show(returns)}, "
                      f"literal {lit}",
              lambda: f"jsr @{calls[0]:#x} -> {C.SEED_HOOK_STOCK:#x}, jsr @{calls[1]:#x} -> _seed_tick {tick:#x}, "
                      f"literal @{lit:#x}")

  def check_build_id(self):
    """4.16: the build id in the code, from the only constant byte stored to byte 4 of the identification page. Region 1's
    frame_slow writes an older id; region 2's frame_slow_v53 runs after it and writes the real one."""
    C, r2 = self.C, self.r2
    at = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4

    def stored(name, blob, base, decode, syms, starts, end):
      f = syms.get(name)
      return S.const_byte_stores(blob, base, decode, f, min((v for v in starts if v > f), default=end), at) if f else None
    one = stored("_frame_slow", self.cave_blob, self.text[0], self.decode, self.cave_elf["symbols"],
                 self.region1_functions(), self.text[1])
    lo, hi = r2.code
    starts = sorted(v for v in r2.syms.values() if lo <= v < hi)
    dec = cached(("decode2", r2.sha, r2.code, tuple(starts), C.STATE_BASE),
                 lambda: S.decode_cave(r2.blob, lo, hi, starts, fixed={13: C.STATE_BASE}))
    two = stored("_frame_slow_v53", r2.blob, lo, dec, r2.syms, starts, hi)
    self.need(one == [C.BUILD_ID_R1] and two == [C.BUILD_ID] and not dec["problems"], "4.16",
              "the build id in the code equals the spec's",
              f"region 1 {one} (want {C.BUILD_ID_R1:#04x}), region 2 {two} (want {C.BUILD_ID:#04x}), "
              f"problems {dec['problems'][:3]}",
              f"{C.BUILD_ID:#04x} (region 1 writes {C.BUILD_ID_R1:#04x} first)")
