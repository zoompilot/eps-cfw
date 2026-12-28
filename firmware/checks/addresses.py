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
seed_* functions of engage_seed.c = "seed", everything else = "main"; the arith helpers touch no memory) and checked against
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

V5.3 (spec 3.3, two code regions, firmware/cave_regions.py): when OUTDIR has cave2.bin, region 2's listing (cave2.dis,
objdump of cave2.elf) is scanned with region 1's, and the region-1 call literals consts.R2_LITERALS take the values of
cave.bin (the bytes that run; a region-1-only cave.dis shows the V5.2 targets, which are checked). Region-2 addresses
(0x5B1CC-0x5BFFF) are addresses, never "small constants". Added rules (every build, V5.2 included):
  (a) main-entry write rule: every store of a main function lies, all of its bytes, inside the state block
      0xFFF85D00-0xFFF85EFF, the slot, the fade pair (FADE_GAIN 2 B, FADE_INTEG 4 B) or the TX buffers
      0xFFF8AB20-0xFFF8AB2F; 0xFFF85C6E is written only by the seed entry;
  (b) NEVER_WRITE: no store from any entry touches a byte of the list below;
  (c) consts.V53_READS and consts.M_OFFSET are allowed main-entry reads (a read must fit inside one of them); the seed
      entry may not read them;
  (d) the set of bytes stored outside the state block (per entry, as ranges) is printed and written to
      OUTDIR/store_targets.txt, so a V5.2 build and a V5.3 build can be diffed: they must be identical.

V6 (three code regions): the regions after region 1 are the ones the build's regions.json declares
(cave_regions.extra_regions: r2, and r3 only under a V6 spec, else refused). Each declared region's listing (cave2.dis,
cave3.dis) is scanned; a declared region without its .bin or .dis, or a cave3.bin the build does not declare, is
refused. The call literals are the build's literal set: the 17 of V5.3, plus under V6 the V6 literals into region 3
(cave_regions.v6_lits = consts.R2_LITERALS less the 17), and regions.json's "literals" must name exactly that set.
Region-3 code / rodata and the cal6 block classify as cave addresses only when region 3 is declared; the region-3 run
0x5749E-0x57BFF is an address range (never a "small constant") in every build, like region 2's.
"""
import collections
import json
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "emulator"))
import cavemu as E  # noqa: E402
from cavemu import C  # noqa: E402
import engage_seed as ES  # noqa: E402
sys.path.insert(0, os.path.dirname(HERE))
import cave_regions as CR  # noqa: E402

SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)
SEED_READS = {a for a, k in ES.SEED_SNAPSHOT for a in range(a, a + E.A.SIZE[k])}
SEED_WRITES = {a + i for a, n in C.ALLOWED_SEED_STOCK_WRITES.items() for i in range(n)}
MAIN_WRITES = ({a + i for a, n in C.ALLOWED_STOCK_WRITES.items() for i in range(n)} | set(range(0xFFF8AB20, 0xFFF8AB30)))
TX_PEND_RO = set(range(C.TX_PEND[C.TX_HANDLE_FAST], C.TX_PEND[C.TX_HANDLE_FAST] + 2))   # revision 2.5.4: main reads only
# (a) V5.3 main-entry write rule, spelled out (not derived from ALLOWED_STOCK_WRITES, which is asserted equal below)
STATE_BLOCK = range(0xFFF85D00, 0xFFF85F00)
TX_BUFS = range(0xFFF8AB20, 0xFFF8AB30)
MAIN_WRITE_OK = (set(STATE_BLOCK) | set(range(C.SLOT, C.SLOT + 2)) | set(range(C.FADE_GAIN, C.FADE_GAIN + 2))
                 | set(range(C.FADE_INTEG, C.FADE_INTEG + 4)) | set(TX_BUFS))
assert (C.STATE_BASE, C.STATE_SIZE) == (STATE_BLOCK.start, len(STATE_BLOCK)), "state block moved"
assert MAIN_WRITES | set(STATE_BLOCK) == MAIN_WRITE_OK, "ALLOWED_STOCK_WRITES differs from slot + fade pair"
ENGAGE_CTR = 0xFFF85C6E                                   # written by the seed entry only
assert ENGAGE_CTR in SEED_WRITES
# (b) stock cells no store may touch (V5.3 review list; the V5.3 direct reads among them)
NEVER_WRITE = {0xFFF848BE, 0xFFF848BF, 0xFFF8A4A0, 0xFFF8A4F8, 0xFFF8A51C, 0xFFF8A504, 0xFFF8A50C, 0xFFF8A524, 0xFFF84DAC,
               0xFFF81070, 0xFFF8A878, 0xFFF8A87C, 0xFFF8A887, 0xFFF8A4FC, 0xFFF8A4FD, 0xFFF8A45A, 0xFFF8AAC1, 0xFFF80010,
               0xFFF8029D, 0xFFF8432E, 0xFFF8431B} | set(range(0xFFF813E0, 0xFFF813E6)) \
  | set(range(0xFFF8A47C, 0xFFF8A494)) | set(range(0xFFF842D2, 0xFFF842D6))
# (c) the V5.3 direct reads: (address, bytes); a spec without them (V5.2) has none
V53_READ_SPANS = [(a, E.A.SIZE[k]) for a, k in getattr(C, "V53_READS", ())] \
  + ([(C.M_OFFSET, 2)] if hasattr(C, "M_OFFSET") else []) \
  + [(a, E.A.SIZE[k]) for a, k in getattr(C, "V53_READS_TELE", ()) if a == getattr(C, "TCNT_1", None)]   # rc4 pass timer
V53_READ_START = {a: n for a, n in V53_READ_SPANS}
# V6: stock's cells V6's own functions read, and the one they write, each by its named function alone (cave_regions.V6_STOCK_READS / _WRITES)
V6_R = dict(CR.V6_STOCK_READS) if getattr(C, "REV6", False) else {}
V6_W = dict(CR.V6_STOCK_WRITES) if getattr(C, "REV6", False) else {}


def v6_use_ok(addr, u, kind, n):
  row = (V6_W if kind == "W" else V6_R).get(addr)
  return row is not None and n <= row[0] and (row[1] is None or u.split()[0].lstrip("_") in row[1])
WIDTH = {"b": 1, "w": 2, "l": 4}


R2_ON = False                                             # set by main(): OUTDIR has a region 2
R3_ON = False                                             # V6: set by main(): OUTDIR declares (and has) a region 3
EXTRA = []                                                # V6: cave_regions.extra_regions rows of OUTDIR
# V6: every erased run a cave region may use; an address in one is never a "small constant" (was: R2_WINDOW only)
CAVE_RUNS = (CR.R2_WINDOW, CR.R3_WINDOW, CR.R4_WINDOW)


def store_width(mn):
  """Access width from the mnemonic's size suffix (mov.b, bset.b, movu.w, mov.l ...); 4 when it has none."""
  m = re.search(r"\.([bwl])$", mn)
  return WIDTH[m.group(1)] if m else 4


def v53_read_ok(addr, n):
  return any(a <= addr and addr + n <= a + k for a, k in V53_READ_SPANS)


def entry_of(fn):
  """The cave entry a function belongs to (revision 2.5): engage_seed.c and entry_engage.S = seed, the rest = main."""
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
      if kind == "W":                                    # (a) every byte of the store inside the main write set
        n = store_width(u.split()[3]) if len(u.split()) > 3 else 4
        if not all(addr + i in MAIN_WRITE_OK for i in range(n)) and not v6_use_ok(addr, u, "W", n):
          bad.append(f"main entry store {addr:#x}+{n} outside state block/slot/fade pair/TX buffers ({u})")
      if kind in ("CALL", "JUMP") and addr == C.SEED_HOOK_STOCK:
        bad.append(f"main entry calls {addr:#x} ({u})")
    if kind == "W":                                      # (b) any entry
      n = store_width(u.split()[3]) if len(u.split()) > 3 else 4
      hit = sorted(addr + i for i in range(n) if addr + i in NEVER_WRITE)
      if hit:
        bad.append(f"store to NEVER_WRITE {[hex(h) for h in hit]} ({u})")
    if kind in ("R", "indexed(R0)") and addr in V53_READ_START and e == "seed":   # (c)
      bad.append(f"seed entry reads the V5.3 direct read {addr:#x} ({u})")
  return bad

LINE = re.compile(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{2} )+)\s*\t(\S+)\s*(.*)$")
FUNC = re.compile(r"^([0-9a-f]+) <([^>]+)>:")


def _parse(path, funcs, lo, hi):
  cur = None
  for line in open(path):
    mf = FUNC.match(line)
    if mf:
      cur = mf.group(2) if lo <= int(mf.group(1), 16) < hi else None
      if cur is not None:
        if cur in funcs:
          sys.exit(f"FAIL: function {cur} in both regions")
        funcs[cur] = []
      continue
    ml = LINE.match(line)
    if ml and cur:
      funcs[cur].append((int(ml.group(1), 16), ml.group(3), ml.group(4)))


def extra_of(outdir):
  """V6: the regions after region 1 that OUTDIR declares (regions.json, cave_regions.extra_regions), each with its
  .bin and .dis present; [] without regions.json. A cave3.bin the build does not declare, a declared region whose file
  or listing is missing, or region 3 under a spec without REV6 is refused (CaveRegionError)."""
  if not os.path.isfile(os.path.join(outdir, "regions.json")):
    if os.path.isfile(os.path.join(outdir, "cave3.bin")):
      raise CR.CaveRegionError(f"{outdir} has cave3.bin but no regions.json")
    return []
  rows = CR.extra_regions(outdir, C)
  names = [e["name"] for e in rows]
  if os.path.isfile(os.path.join(outdir, "cave3.bin")) and "r3" not in names:
    raise CR.CaveRegionError(f"{outdir} has cave3.bin but regions.json declares {['r1'] + names}")
  for e in rows:
    for f in (e["file"], e["file"][:-4] + ".dis"):
      if not e["file"] or not e["file"].endswith(".bin") or not os.path.isfile(os.path.join(outdir, f)):
        raise CR.CaveRegionError(f"{outdir}: regions.json declares {e['name']} ({e['file']}) but {f} is missing "
                                 f"(region {e['name'][1:]} would go unchecked)")
  return rows


def load(outdir):
  """Region 1 from cave.dis; region 2 from cave2.dis when cave2.bin exists (a listing that lacks it is refused).
  V6: then every further declared region (region 3 from cave3.dis) in its own code window."""
  funcs = collections.OrderedDict()
  _parse(os.path.join(outdir, "cave.dis"), funcs, 0x4BB00, 0x50000)
  if os.path.isfile(os.path.join(outdir, "cave2.bin")):
    p2 = os.path.join(outdir, "cave2.dis")
    if not os.path.isfile(p2):
      sys.exit(f"FAIL: {outdir} has cave2.bin but no cave2.dis (region 2 would go unchecked)")
    n1 = len(funcs)
    _parse(p2, funcs, CR.R2_ORG, CR.R2_END)
    if len(funcs) == n1:
      sys.exit(f"FAIL: {p2} lists no function in region 2")
  for e in EXTRA:                                         # V6: region 3 (region 2 is parsed above, as before)
    if e["name"] == "r2":
      if (e["org"], e["end"]) != (CR.R2_ORG, CR.R2_END):
        sys.exit(f"FAIL: regions.json r2 window {e['org']:#x}..{e['end']:#x} is not 0x{CR.R2_ORG:X}..0x{CR.R2_END:X}")
      continue
    p3 = os.path.join(outdir, e["file"][:-4] + ".dis")
    n1 = len(funcs)
    _parse(p3, funcs, e["org"], e["end"])
    if len(funcs) == n1:
      sys.exit(f"FAIL: {p3} lists no function in region {e['name'][1:]} ({e['org']:#x}..{e['end']:#x})")
  return funcs


def literal_overrides(outdir):
  """Region 2 present: the call literals consts.R2_LITERALS hold, in cave.bin (the bytes that run), the region-2 entry
  points; cave.dis shows them (the combined link) or the V5.2 targets (a region-1-only link). -> {literal address:
  (V5.2 value, value in cave.bin)}.
  cave_regions.load(strict) has checked them against cave2.bin."""
  if not os.path.isfile(os.path.join(outdir, "cave2.bin")):
    return {}
  regs = CR.load(outdir, C, strict=True)
  r1 = regs[0][1]
  # V6: the build's literal set, the 17 plus (V6) the region-3 ones; consts.R2_LITERALS must be exactly that set
  # (cave_regions.layout), and so must regions.json's "literals". was: CR.R2_LITERALS_V53 alone
  lits = {**CR.r2_lits(C), **CR.v6_lits(C)}             # image 5 dropped two of V5.3's (cave_regions.V6_DROPPED)
  CR.layout(C)
  if len(regs) != 1 + len(EXTRA):
    raise CR.CaveRegionError(f"cave_regions loaded {len(regs)} regions, regions.json declares {1 + len(EXTRA)}")
  rj = json.load(open(os.path.join(outdir, "regions.json"))).get("literals")
  if rj is not None and sorted(int(k, 16) for k in rj) != sorted(lits):
    raise CR.CaveRegionError(f"regions.json literals {sorted(rj)} are not the build's set "
                             f"{[hex(a) for a in sorted(lits)]}")
  return {a: (old, struct.unpack_from(">I", r1, a - CR.R1_ORG)[0]) for a, (_, old, _) in lits.items()}


def classify(addr, n=1):
  if C.STATE_BASE <= addr < C.STATE_BASE + C.STATE_SIZE:
    return "state block"

  if C.CAL_ADDR <= addr < C.CAL_ADDR + C.CAL_LENGTH:
    return "calibration (flash)"
  if 0x4BB00 <= addr < C.CAL_ADDR:
    return "cave code/rodata"
  if CR.R2_ORG <= addr < CR.R2_END and R2_ON:
    return "cave code/rodata (region 2)"
  if CR.CAL53_ADDR <= addr < CR.CAL53_ADDR + CR.CAL53_LENGTH and R2_ON:
    return "cal53 block (flash)"
  for e in EXTRA:                                         # V6: region 3 and cal6, only when the build declares it
    if e["name"] != "r2" and R3_ON and e["org"] <= addr < e["end"]:
      return f"cave code/rodata (region {e['name'][1:]})"
    if e["name"] != "r2" and R3_ON and e["cal"] is not None and e["cal"][1] <= addr < e["cal"][1] + e["cal"][2]:
      return f"{e['cal'][0]} block (flash)"
  if addr in V53_READ_START:
    return f"V5.3 direct read ({V53_READ_START[addr]} B, main entry only)"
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
  global R2_ON, R3_ON, EXTRA
  try:
    EXTRA = extra_of(outdir)                              # V6: the build's declared regions after region 1
  except CR.CaveRegionError as e:
    sys.exit(f"FAIL: {e}")
  funcs = load(outdir)
  try:
    lit_ovr = literal_overrides(outdir)
  except CR.CaveRegionError as e:
    sys.exit(f"FAIL: {e}")
  R2_ON = bool(lit_ovr)
  R3_ON = R2_ON and any(e["name"] == "r3" for e in EXTRA)   # V6: loaded and checked by cave_regions.load(strict)
  lit_seen = {}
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
    # revision 3.2: r13 holds STATE_BASE in every main function (cave.h st_base; entry_main.S sets it, nothing else writes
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
        la = int(re.match(r"\s*([0-9a-f]+)", ops).group(1), 16)
        if la in lit_ovr:                                 # V5.3: the value cave.bin holds there
          if v not in lit_ovr[la]:   # a region-1-only listing shows the V5.2 value; the combined link, cave.bin's
            sys.exit(f"FAIL: cave.dis literal {la:#x} = {v:#x}, neither the V5.2 value {lit_ovr[la][0]:#x} nor "
                     f"cave.bin's {lit_ovr[la][1]:#x}")
          v = lit_ovr[la][1]
          lit_seen[la] = lit_seen.get(la, 0) + 1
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
  if lit_ovr and sorted(lit_seen) != sorted(lit_ovr):
    sys.exit(f"FAIL: R2 call literals loaded in cave.dis: {sorted(hex(a) for a in lit_seen)}, want {sorted(hex(a) for a in lit_ovr)}")
  for addr in sorted(allx):
    cl = classify(addr)
    # V6: any cave run (region 2's or region 3's) is addresses; was: in_r2 = CR.R2_WINDOW[0] <= addr < CR.R2_WINDOW[1]
    in_r2 = any(lo <= addr < hi for lo, hi in CAVE_RUNS)
    if addr < 0x30000 or (0x50000 <= addr < 0xFFF80000 and addr < 0x80000000 and not in_r2 and addr not in V6_R):
      continue                      # small constants (masks, offsets), not addresses (V5.3: never region 2)
    deref = any(not (u.split()[1] in ("movi20", "literal")) for u in allx[addr])
    if cl == "OTHER" and not deref and addr >= 0xFFFF0000:
      cl = f"constant {addr - (1 << 32)} (never dereferenced)"
    if cl == "OTHER" and not deref and 0x30000 <= addr < 0x50000:      # revision 2.5 (module docstring)
      cl = f"constant {addr:#x} (flash range, never dereferenced)"
    if cl.startswith("V5.3 direct read") and any(u.split()[1] not in ("R", "movi20", "literal") for u in allx[addr]):
      cl = "OTHER"                  # (c) only reads are allowed at a V5.3 direct-read address
    if cl.startswith("V5.3 direct read"):
      for u in allx[addr]:
        if u.split()[1] == "R" and not v53_read_ok(addr, store_width(u.split()[3])):
          entry_bad.append(f"V5.3 read {addr:#x} wider than its cell ({u})")
    if cl == "OTHER" and addr in V6_R or addr in V6_W:
      us = [u for u in allx[addr] if u.split()[1] not in ("movi20", "literal")]
      if us and all(entry_of(u.split()[0]) == "main" and u.split()[1] in ("R", "W") and (u.split()[1] == "R" and cl != "OTHER" or v6_use_ok(addr, u, u.split()[1], store_width(u.split()[3]))) for u in us):
        cl = "V6's own stock cell (cave_regions.V6_STOCK_*)" if cl == "OTHER" else cl
    if cl == "OTHER":
      other.append(addr)
    viol = entry_check(addr, allx[addr])
    if viol:
      entry_bad.extend(viol)
      cl = "ENTRY RULE: " + cl
    rows.append(f"{addr:#010x}  {cl:52s} {'; '.join(sorted(allx[addr]))[:220]}")
  # (d) bytes stored outside the state block, per entry, as merged ranges (diffable between builds)
  stored = collections.defaultdict(set)
  for addr, uses in allx.items():
    for u in uses:
      if u.split()[1] == "W":
        n = store_width(u.split()[3]) if len(u.split()) > 3 else 4
        stored[entry_of(u.split()[0])] |= {addr + i for i in range(n) if addr + i not in STATE_BLOCK}

  def ranges(bs):
    out, bs = [], sorted(bs)
    for b in bs:
      if out and b == out[-1][1] + 1:
        out[-1][1] = b
      else:
        out.append([b, b])
    return [f"{lo:#010x}-{hi:#010x}" if hi > lo else f"{lo:#010x}" for lo, hi in out]
  st_lines = [f"stores outside the state block, {e}: {' '.join(ranges(stored[e])) or 'none'}" for e in ("main", "seed")]
  open(os.path.join(outdir, "store_targets.txt"), "w").write("\n".join(st_lines) + "\n")
  per = collections.Counter(entry_of(fn) for fn in funcs)
  n2 = sum(1 for fn, ins in funcs.items() if ins and CR.R2_ORG <= ins[0][0] < CR.R2_END)
  # V6: the function count of every further declared region (none for a V5.3 build, so its line is unchanged)
  n3 = "".join(f"; region {e['name'][1:]}: {sum(1 for fn, ins in funcs.items() if ins and e['org'] <= ins[0][0] < e['end'])}"
               " functions" for e in EXTRA if e["name"] != "r2")
  txt = [f"cave build {outdir}: {sum(len(v) for v in funcs.values())} instructions in {len(funcs)} functions "
         f"(main {per['main']}, seed {per['seed']}; region 2: {n2} functions{n3}"
         + (", call literals " + ", ".join(f"{a:#x} {o:#x} -> {v:#x}" for a, (o, v) in sorted(lit_ovr.items())) if lit_ovr else "")
         + ")",
         f"GBR uses: {gbr if gbr else 'none'}", ""] + rows + [""] + st_lines + [
           f"NEVER_WRITE: {len(NEVER_WRITE)} bytes, V5.3 direct reads allowed: {len(V53_READ_SPANS)}",
           f"addresses outside the allowed lists: {[hex(a) for a in other] if other else 'none'}",
           f"per-entry rule violations: {entry_bad if entry_bad else 'none'}"]
  open(os.path.join(outdir, "addresses.txt"), "w").write("\n".join(txt) + "\n")
  print("\n".join(txt))
  sys.exit(1 if other or gbr or entry_bad else 0)


if __name__ == "__main__":
  main()
