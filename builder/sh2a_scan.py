"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP7: stdlib-only SH-2A (big-endian) helpers for the release builder.

- A minimal ELF32 big-endian reader (sections, symbols).
- A reference scan of a whole flash image: which bytes could name an address range (aligned 32-bit words, i.e.
  literal-pool words; movi20/movi20s immediates and PC-relative branch/mova targets decoded at every halfword).
  It is brute force on purpose: code and data are not separated, so every hit is reported and the caller pins the
  expected set.
- A linear decoder for the cave's own .text that separates literal pools and the compiler's byte switch tables from
  code, tracks which registers hold a constant, and reports every constant, every resolved memory access, every
  call/jump and every forbidden instruction class.

This is an independent second opinion next to WP6's objdump/Capstone checks, not a replacement for them.

Revision 3.3 (V5.3, two cave code regions 0x4BB00.. and 0x5B1CC..0x5BFFF): decode_regions() decodes each region
with decode_cave() and merges the results by absolute address, and SymExec(..., more=, windows=) walks call chains
that cross regions (jsr through a literal from one region into the other and back), so the stack depth and the
constant-r13 analysis include every region's frames. A call whose constant target lies in a declared cave window but
is not an analysed function start is an error (unresolved and incomplete), never a silent zero-depth callee.
With more=() and windows=() every result is exactly the single-region one.
"""
import struct

M32 = 0xFFFFFFFF


def sx(v, bits):
  return v - (1 << bits) if v & (1 << (bits - 1)) else v


def u32(b, a):
  return struct.unpack_from(">I", b, a)[0]


def u16(b, a):
  return struct.unpack_from(">H", b, a)[0]


# ----------------------------------------------------------------------------------------------------------------------
# ELF32 big-endian
class ElfError(ValueError):
  pass


def read_elf(blob):
  """-> {"machine", "flags", "entry", "sections": {name: (addr, size, offset, type, flags)}, "symbols": {name: value}}"""
  if blob[:4] != b"\x7fELF":
    raise ElfError("not an ELF file")
  if blob[4] != 1 or blob[5] != 2:
    raise ElfError("not ELF32 big-endian")
  (e_type, e_machine, e_version, e_entry, e_phoff, e_shoff, e_flags, e_ehsize, e_phentsize, e_phnum, e_shentsize,
   e_shnum, e_shstrndx) = struct.unpack_from(">HHIIIIIHHHHHH", blob, 16)
  if e_shentsize != 40 or e_shnum == 0:
    raise ElfError("no section headers")
  secs = []
  for i in range(e_shnum):
    secs.append(struct.unpack_from(">IIIIIIIIII", blob, e_shoff + i * 40))
  shstr = secs[e_shstrndx]

  def name(off, strsec):
    s = blob[strsec[4] + off:]
    return s[:s.index(b"\0")].decode()
  sections = {}
  for s in secs:
    nm = name(s[0], shstr)
    sections[nm] = (s[3], s[5], s[4], s[1], s[2])   # addr, size, offset, type, flags
  symbols = {}
  for s in secs:
    if s[1] == 2:                                   # SHT_SYMTAB
      strsec = secs[s[6]]
      for k in range(s[5] // 16):
        st_name, st_value, st_size, st_info, st_other, st_shndx = struct.unpack_from(">IIIBBH", blob, s[4] + 16 * k)
        if st_name:
          symbols[name(st_name, strsec)] = st_value
  return {"machine": e_machine, "flags": e_flags, "entry": e_entry, "sections": sections, "symbols": symbols,
          "type": e_type}


# ----------------------------------------------------------------------------------------------------------------------
# Brute-force reference scan of a flash image
def scan_refs(img, ranges, lo=0, hi=None, aligns=(4, 2)):
  """Every place in img[lo:hi] that could name an address inside one of `ranges` ([(a, b)), half-open):
     - 32-bit big-endian words at each alignment in `aligns` (4 = what mov.l @(disp,PC) can load);
     - movi20 / movi20s immediates decoded at every halfword;
     - bra/bsr/bt/bf/bt.s/bf.s targets and mova targets decoded at every halfword.
  -> {"word4": [(addr, value)], "word2": [...], "word1": [...], "movi20": [(addr, value)], "branch": [(addr, op, target)]}
  """
  hi = len(img) if hi is None else hi

  def inr(v):
    return any(a <= v < b for a, b in ranges)
  out = {"word4": [], "word2": [], "word1": [], "movi20": [], "branch": []}
  for al in aligns:
    key = f"word{al}"
    start = lo + (-lo) % al
    for i in range(start, hi - 3, al):
      if al != 4 and i % 4 == 0 and 4 in aligns:
        continue                       # reported under word4 already
      if al == 1 and i % 2 == 0 and 2 in aligns:
        continue
      v = u32(img, i)
      if inr(v):
        out[key].append((i, v))
  for i in range(lo + (lo & 1), hi - 1, 2):
    h = u16(img, i)
    if h >> 12 == 0 and (h & 0xF) in (0, 1) and i + 3 < hi:
      v = sx(((h >> 4) & 0xF) << 16 | u16(img, i + 2), 20)
      if h & 0xF == 1:
        v <<= 8
      v &= M32
      if inr(v):
        out["movi20"].append((i, v))
    t = None
    if h >> 12 in (0xA, 0xB):
      t = i + 4 + 2 * sx(h & 0xFFF, 12)
    elif h >> 8 in (0x89, 0x8B, 0x8D, 0x8F):
      t = i + 4 + 2 * sx(h & 0xFF, 8)
    elif h >> 8 == 0xC7:
      t = (i & ~3) + 4 + 4 * (h & 0xFF)
    if t is not None and inr(t & M32):
      out["branch"].append((i, h, t & M32))
  return out


def find_all(img, needle):
  out, i = [], -1
  while True:
    i = img.find(needle, i + 1)
    if i < 0:
      return out
    out.append(i)


# ----------------------------------------------------------------------------------------------------------------------
# Linear decoder for compiled cave code
def insn_len(h):
  if h >> 12 == 0 and (h & 0xF) in (0, 1):
    return 4                         # movi20 / movi20s
  if h >> 12 == 3 and (h & 0xF) == 1:
    return 4                         # SH-2A 32-bit @(disp12,Rn) family
  if h >> 12 == 3 and (h & 0xF) == 9 and not h & 0x80:
    return 4                         # SH-2A 32-bit bit operations on memory: band.b/bclr.b/bset.b/bst.b ... @(disp12,Rn)
  return 2


def forbidden_class(h, h2=None):
  """A reason string if the instruction is outside what the cave may contain, else None."""
  n4, lo8, lo4 = h >> 12, h & 0xFF, h & 0xF
  if h in (0x002B,):
    return "rte"
  if h == 0x001B:
    return "sleep"
  if h == 0x005B:
    return "resbank"
  if h >> 8 == 0xC3:
    return "trapa"
  if h >> 8 == 0x83:
    return "jsr/n @@(disp8,TBR)"
  if n4 == 4 and lo8 in (0x0E, 0x07):
    return "ldc to SR"
  if n4 == 4 and lo8 in (0x2E, 0x27):
    return "ldc to VBR"
  if n4 == 4 and lo8 in (0x1E, 0x17):
    return "ldc to GBR"
  if n4 == 0 and lo8 == 0x12:
    return "stc GBR"
  if n4 == 4 and lo8 == 0x13:
    return "stc.l GBR"
  if n4 == 4 and lo8 == 0x4A:
    return "ldc to TBR"
  if n4 == 0 and lo8 == 0x4A:
    return "stc TBR"
  if h >> 8 in (0xC0, 0xC1, 0xC2, 0xC4, 0xC5, 0xC6, 0xCC, 0xCD, 0xCE, 0xCF):
    return "@(disp,GBR) access"
  if n4 == 3 and lo4 == 0x4:
    return "div1"
  if n4 == 2 and lo4 == 0x7:
    return "div0s"
  if h == 0x0019:
    return "div0u"
  if n4 == 4 and lo8 in (0x94, 0x84):
    return "divs/divu"
  if n4 == 0xF:
    return "FPU"
  if n4 == 4 and lo8 in (0x6A, 0x66, 0x5A, 0x56, 0x6E, 0x6A):
    return "FPU system register"
  if n4 == 0 and lo8 in (0x5A, 0x6A):
    return "FPU system register"
  if n4 == 4 and lo8 in (0xE1, 0xE5):
    return "bank register access"
  if n4 == 4 and lo8 in (0xF1, 0xF0):
    return "movmu/movml"
  return None


def decode_cave(blob, base, text_end, func_starts, fixed=None):
  """Decode the cave's .text [base, text_end) linearly per function, separating literal pools and byte switch tables.

  func_starts: sorted code addresses where decoding restarts (function symbols).
  fixed: {register: value} a register holds at every function start and branch target (revision 3.2: r13 =
    STATE_BASE, cave.h st_base); a write to it drops it until the next restart, as for any register.
  -> dict with
    insns:   {addr: (h, h2_or_None, length)}
    pools:   {addr: (size, value)}            literal words loaded PC-relative
    tables:  {addr: (length, braf_pc, targets)}
    consts:  [(insn_addr, kind, value)]       every materialised 32-bit constant (literal, movi20/s, mov #imm)
    access:  [(insn_addr, "R"/"W"/"CALL"/"JUMP", ea_or_None, size)]   memory accesses and indirect transfers
    branches:[(insn_addr, target)]
    forbidden: [(insn_addr, reason)]
    problems: [str]                           anything that makes the decode itself untrustworthy
  """
  rd16 = lambda a: u16(blob, a - base)  # noqa: E731
  pools, tables, problems = {}, {}, []
  starts = sorted(set(func_starts) | {base})
  # pass 1..n: decode; literal pool targets found in pass k are skipped in pass k+1; stop when stable
  for _ in range(8):
    insns, new_pools = {}, dict(pools)
    branch_targets = set()
    for si, s in enumerate(starts):
      e = starts[si + 1] if si + 1 < len(starts) else text_end
      a = s
      while a < e:
        if a in new_pools:
          a += new_pools[a][0]
          continue
        if a in tables:
          a += tables[a][0]
          continue
        if a + 2 > e:
          problems.append(f"odd tail at {a:#x}")
          break
        h = rd16(a)
        n = insn_len(h)
        if a + n > e:
          # a 32-bit pattern straddling the end: data (e.g. pool padding) rather than code
          problems.append(f"32-bit pattern straddles the function end at {a:#x}")
          break
        h2 = rd16(a + 2) if n == 4 else None
        insns[a] = (h, h2, n)
        if h >> 12 == 0xD:                                   # mov.l @(disp,PC),Rn
          la = (a & ~3) + 4 + 4 * (h & 0xFF)
          new_pools.setdefault(la, (4, u32(blob, la - base)))
        elif h >> 12 == 0x9:                                 # mov.w @(disp,PC),Rn
          la = a + 4 + 2 * (h & 0xFF)
          new_pools.setdefault(la, (2, u16(blob, la - base)))
        a += n
    if new_pools == pools:
      break
    pools = new_pools
    # switch tables: mova T,R0 ... mov.b @(R0,Rm),Rk ... braf Rk   (compiler byte-offset tables)
    for a, (h, h2, n) in sorted(insns.items()):
      if h >> 8 == 0xC7:
        t = (a & ~3) + 4 + 4 * (h & 0xFF)
        braf = [b for b in sorted(insns) if a < b < a + 16 and insns[b][0] & 0xF0FF == 0x0023]
        if not braf:
          continue
        bpc = braf[0]
        # entry width from the table load between the mova and the braf: mov.b @(R0,Rm),Rn (0nmC) = byte entries,
        # mov.w @(R0,Rm),Rn (0nmD) = signed halfword entries (gcc uses these once a case is > 255 bytes away)
        loads = [insns[b][0] & 0xF00F for b in sorted(insns) if a < b < bpc and insns[b][0] & 0xF00F in (0x000C, 0x000D)]
        if len(loads) != 1:
          problems.append(f"switch at {a:#x}: no single mov.b/mov.w @(R0,Rm) table load before braf {bpc:#x}")
          continue
        w = 1 if loads[0] == 0x000C else 2
        targets, i = [], 0
        while t + i < min(targets, default=text_end):
          e = blob[t + i - base] if w == 1 else sx((blob[t + i - base] << 8) | blob[t + i + 1 - base], 16)
          targets.append(bpc + 4 + e)
          i += w
        tables[t] = (i, bpc, targets)
        for x in targets:
          if x not in starts:
            starts = sorted(set(starts) | {x})
  else:
    problems.append("literal pool search did not converge")
  # code addresses overlapping pools / tables: a desync
  data = set()
  for la, (sz, _) in pools.items():
    data |= set(range(la, la + sz))
  for t, (ln, _, _) in tables.items():
    data |= set(range(t, t + ln))
  for a, (h, h2, n) in insns.items():
    if any(x in data for x in range(a, a + n)):
      problems.append(f"instruction at {a:#x} overlaps a literal pool or table")
  consts, access, branches, forbidden = [], [], [], []
  # register tracking per function, reset at every branch target
  for a, (h, h2, n) in insns.items():
    if h >> 12 in (0xA, 0xB):
      branches.append((a, a + 4 + 2 * sx(h & 0xFFF, 12)))
    elif h >> 8 in (0x89, 0x8B, 0x8D, 0x8F):
      branches.append((a, a + 4 + 2 * sx(h & 0xFF, 8)))
  for t, (ln, bpc, targets) in tables.items():
    for x in targets:
      branches.append((bpc, x))
  labels = {t for _, t in branches} | set(starts)
  for t in labels:
    if base <= t < text_end and t not in insns:
      problems.append(f"branch target {t:#x} is not a decoded instruction start")
  reg = dict(fixed or {})
  prev = None
  for a in sorted(insns):
    h, h2, n = insns[a]
    if a in labels or (prev is not None and prev + insns[prev][2] != a):
      reg = dict(fixed or {})
    prev = a
    why = forbidden_class(h, h2)
    if why:
      forbidden.append((a, why))
    N, M, lo4, lo8 = (h >> 8) & 0xF, (h >> 4) & 0xF, h & 0xF, h & 0xFF
    top = h >> 12
    dropped = False

    def setr(r, v):
      reg[r] = v & M32 if v is not None else None
      if v is None:
        reg.pop(r, None)

    def ea_of(r, d=0):
      return (reg[r] + d) & M32 if r in reg else None
    if top == 0xD:
      la = (a & ~3) + 4 + 4 * (h & 0xFF)
      v = pools[la][1]
      consts.append((a, "literal", v))
      setr(N, v)
      continue
    if top == 0x9:
      la = a + 4 + 2 * (h & 0xFF)
      v = sx(pools[la][1], 16) & M32
      consts.append((a, "literal16", v))
      setr(N, v)
      continue
    if n == 4 and top == 0:
      v = sx(((h >> 4) & 0xF) << 16 | h2, 20)
      if lo4 == 1:
        v <<= 8
      consts.append((a, "movi20s" if lo4 == 1 else "movi20", v & M32))
      setr(N, v)
      continue
    if top == 0xE:
      setr(N, sx(lo8, 8))
      continue
    if h >> 8 == 0xC7:
      setr(0, (a & ~3) + 4 + 4 * (h & 0xFF))
      continue
    if top == 6 and lo4 == 3:                                # mov Rm,Rn
      setr(N, reg.get(M))
      continue
    if top == 7:                                             # add #imm,Rn
      setr(N, reg[N] + sx(lo8, 8) if N in reg else None)
      continue
    if top == 3 and lo4 == 0xC:                              # add Rm,Rn
      setr(N, reg[N] + reg[M] if N in reg and M in reg else None)
      continue
    # memory accesses with a tracked base
    if top == 2 and lo4 in (0, 1, 2):                        # mov.x Rm,@Rn
      access.append((a, "W", ea_of(N), 1 << lo4))
      continue
    if top == 2 and lo4 in (4, 5, 6):                        # mov.x Rm,@-Rn
      access.append((a, "W", None if N == 15 else ea_of(N, -(1 << (lo4 - 4))), 1 << (lo4 - 4)))
      setr(N, reg[N] - (1 << (lo4 - 4)) if N in reg else None)
      continue
    if top == 6 and lo4 in (0, 1, 2):                        # mov.x @Rm,Rn
      access.append((a, "R", ea_of(M), 1 << lo4))
      setr(N, None)
      continue
    if top == 6 and lo4 in (4, 5, 6):                        # mov.x @Rm+,Rn
      access.append((a, "R", None if M == 15 else ea_of(M), 1 << (lo4 - 4)))
      setr(N, None)
      if M != N:
        setr(M, reg[M] + (1 << (lo4 - 4)) if M in reg else None)
      continue
    if top == 1:                                             # mov.l Rm,@(disp,Rn)
      access.append((a, "W", None if N == 15 else ea_of(N, 4 * lo4), 4))
      continue
    if top == 5:                                             # mov.l @(disp,Rm),Rn
      access.append((a, "R", None if M == 15 else ea_of(M, 4 * lo4), 4))
      setr(N, None)
      continue
    if h >> 8 in (0x80, 0x81):                               # mov.b/w R0,@(disp,Rn)
      sz = 1 if h >> 8 == 0x80 else 2
      access.append((a, "W", None if M == 15 else ea_of(M, sz * lo4), sz))
      continue
    if h >> 8 in (0x84, 0x85):                               # mov.b/w @(disp,Rm),R0
      sz = 1 if h >> 8 == 0x84 else 2
      access.append((a, "R", None if M == 15 else ea_of(M, sz * lo4), sz))
      setr(0, None)
      continue
    if top == 0 and lo4 in (4, 5, 6):                        # mov.x Rm,@(R0,Rn)
      access.append((a, "W", (reg[0] + reg[N]) & M32 if 0 in reg and N in reg else None, 1 << (lo4 - 4)))
      continue
    if top == 0 and lo4 in (0xC, 0xD, 0xE):                  # mov.x @(R0,Rm),Rn
      access.append((a, "R", (reg[0] + reg[M]) & M32 if 0 in reg and M in reg else None, 1 << (lo4 - 0xC)))
      setr(N, None)
      continue
    if n == 4 and top == 3 and lo4 == 9:                     # bit op on memory @(disp12,Rn): bclr.b/bset.b/bst.b write
      sub = h2 >> 12
      access.append((a, "W" if sub in (0, 1, 2) else "R", None if N == 15 else ea_of(N, h2 & 0xFFF), 1))
      continue
    if n == 4 and top == 3:                                  # 32-bit @(disp12,Rn) family
      sub = h2 >> 12
      d12 = h2 & 0xFFF
      if sub in (0, 1, 2):                                   # mov.b/w/l Rm,@(disp12,Rn)
        sz = 1 << sub
        access.append((a, "W", None if N == 15 else ea_of(N, d12 * sz), sz))
      elif sub in (4, 5, 6):                                 # mov.b/w/l @(disp12,Rm),Rn
        sz = 1 << (sub - 4)
        access.append((a, "R", None if M == 15 else ea_of(M, d12 * sz), sz))
        setr(N, None)
      elif sub in (8, 9):                                    # movu.b/w @(disp12,Rm),Rn (0011nnnnmmmm0001 100s dddd)
        sz = 1 if sub == 8 else 2
        access.append((a, "R", None if M == 15 else ea_of(M, d12 * sz), sz))
        setr(N, None)
      else:                                                  # sub-opcode not decoded here: unknown access
        access.append((a, "RW", None, 1))
        reg.clear()
      continue
    if top == 4 and lo8 in (0x0B, 0x2B, 0x4B):               # jsr @Rm / jmp @Rm / jsr/n @Rm
      kind = "JUMP" if lo8 == 0x2B else "CALL"
      access.append((a, kind, reg.get(N), 0))
      if kind == "CALL":
        for r in range(8):
          reg.pop(r, None)
      continue
    if top == 0 and lo8 in (0x23, 0x03):                     # braf / bsrf
      access.append((a, "JUMP" if lo8 == 0x23 else "CALL", None, 0))
      continue
    if h in (0x000B, 0x006B, 0x0009, 0x0008, 0x0018, 0x0028, 0x0048, 0x0058) or (top == 0 and lo8 == 0x7B):
      if h in (0x000B, 0x006B) or lo8 == 0x7B:
        reg = dict(fixed or {})
      continue
    if top == 0xB:                                           # bsr
      for r in range(8):
        reg.pop(r, None)
      continue
    if top in (0xA,) or h >> 8 in (0x89, 0x8B, 0x8D, 0x8F, 0x88, 0xC8):   # bra, bt/bf, cmp/eq #, tst #
      continue
    if top == 3 and lo4 in (0, 2, 3, 6, 7):                  # cmp/xx Rm,Rn
      continue
    if top == 2 and lo4 in (8, 0xC):                         # tst / cmp/str
      continue
    if top == 4 and lo8 in (0x11, 0x15):                     # cmp/pz, cmp/pl
      continue
    if top == 4 and lo8 in (0xF0, 0xF1):                     # movml/movmu: forbidden above; drop all
      reg.clear()
      continue
    if top == 4 and lo8 in (0x8B, 0x9B, 0xAB):               # SH-2A mov.b/w/l R0,@Rn+
      sz = {0x8B: 1, 0x9B: 2, 0xAB: 4}[lo8]
      access.append((a, "W", None if N == 15 else ea_of(N), sz))
      setr(N, reg[N] + sz if N in reg else None)
      continue
    if top == 4 and lo8 in (0xCB, 0xDB, 0xEB):               # SH-2A mov.b/w/l @-Rm,R0
      sz = {0xCB: 1, 0xDB: 2, 0xEB: 4}[lo8]
      access.append((a, "R", None if N == 15 else ea_of(N, -sz), sz))
      setr(N, reg[N] - sz if N in reg else None)
      setr(0, None)
      continue
    if top == 4 and lo4 in (2, 3):                           # sts.l/stc.l x,@-Rn (r15: a stack push, ea None)
      access.append((a, "W", None if N == 15 else ea_of(N, -4), 4))
      setr(N, reg[N] - 4 if N in reg else None)
      continue
    if top == 4 and lo4 in (6, 7):                           # lds.l/ldc.l @Rm+,x
      access.append((a, "R", None if N == 15 else ea_of(N), 4))
      setr(N, reg[N] + 4 if N in reg else None)
      continue
    if top == 4 and lo8 == 0x1B:                             # tas.b @Rn
      access.append((a, "RW", ea_of(N), 1))
      continue
    # anything else: conservatively forget Rn, Rm and R0
    dropped = True
    for r in (N, M, 0):
      reg.pop(r, None)
  return {"fixed": dict(fixed or {}), "insns": insns, "pools": pools, "tables": tables, "consts": consts, "access": access, "branches": branches,
          "forbidden": forbidden, "problems": problems, "starts": starts}


def decode_regions(parts, func_starts, fixed=None):
  """Revision 3.3: decode several cave code regions. parts: [(blob, base, text_end)], each region's bytes from its own
  base. Each region is decoded by decode_cave() with the function starts that lie inside it; the results are merged by
  absolute address (instructions, pools and switch tables of different regions cannot overlap). Problems are prefixed
  with their region. A function start outside every region is a problem. -> decode_cave's dict plus "regions":
  [(base, text_end)]."""
  out = {"fixed": dict(fixed or {}), "insns": {}, "pools": {}, "tables": {}, "consts": [], "access": [], "branches": [],
         "forbidden": [], "problems": [], "starts": [], "regions": []}
  spans = []
  for blob, base, text_end in parts:
    if not (base < text_end and text_end - base <= len(blob)):
      out["problems"].append(f"region {base:#x}-{text_end:#x}: {len(blob)} bytes do not cover it")
      continue
    if any(base < e and b < text_end for b, e in spans):
      out["problems"].append(f"region {base:#x}-{text_end:#x} overlaps another region")
      continue
    spans.append((base, text_end))
    r = decode_cave(blob, base, text_end, [s for s in func_starts if base <= s < text_end], fixed)
    for k in ("insns", "pools", "tables"):
      out[k].update(r[k])
    for k in ("consts", "access", "branches", "forbidden"):
      out[k] += r[k]
    out["problems"] += [f"region {base:#x}: {p_}" for p_ in r["problems"]]
    out["starts"] += r["starts"]
    out["regions"].append((base, text_end))
  for s in func_starts:
    if not any(b <= s < e for b, e in spans):
      out["problems"].append(f"function start {s:#x} lies in no decoded region")
  out["starts"] = sorted(set(out["starts"]))
  return out


def const_byte_stores(blob, base, dec, lo, hi, ea_want):
  """Within [lo, hi): every byte store of a register holding a constant (mov #imm / movi20) to the address ea_want.
  Register state runs along straight-line code, is reset at every branch target, and is carried from a braf to each
  of its switch-table targets (the compiler's switch: the table sits between the braf and the first case).
  -> sorted list of stored byte values."""
  insns, tables = dec["insns"], dec["tables"]
  labels = {t for _, t in dec["branches"]}
  carry = {}                                   # table target -> register state at its braf
  braf_of = {}
  for t, (ln, bpc, targets) in tables.items():
    for x in targets:
      braf_of[x] = bpc
  fixed = dec.get("fixed") or {}
  reg, vals, prev = dict(fixed), set(), None
  for a in sorted(x for x in insns if lo <= x < hi):
    h, h2, n = insns[a]
    if a in braf_of:
      reg = dict(carry.get(braf_of[a], {}))
    elif a in labels or (prev is not None and prev + insns[prev][2] != a):
      reg = dict(fixed)
    prev = a
    N, M, lo4 = (h >> 8) & 0xF, (h >> 4) & 0xF, h & 0xF
    if h & 0xF0FF == 0x0023:                                 # braf Rn: remember the state for its targets
      st = dict(reg)
      st.pop(N, None)
      st.pop(0, None)
      carry[a] = st
      continue
    if h >> 12 == 0xE:
      reg[N] = sx(h & 0xFF, 8) & M32
    elif n == 4 and h >> 12 == 0 and lo4 in (0, 1):
      v = sx(((h >> 4) & 0xF) << 16 | h2, 20)
      reg[N] = (v << 8 if lo4 == 1 else v) & M32
    elif h >> 12 == 7 and N in reg:
      reg[N] = (reg[N] + sx(h & 0xFF, 8)) & M32
    elif h >> 12 == 2 and lo4 == 0:                          # mov.b Rm,@Rn
      if reg.get(N) == ea_want and M in reg:
        vals.add(reg[M] & 0xFF)
    elif h >> 8 == 0x80:                                     # mov.b R0,@(disp,Rn)  (Rn in bits 4-7)
      if 0 in reg and M in reg and (reg[M] + lo4) & M32 == ea_want:
        vals.add(reg[0] & 0xFF)
    elif n == 4 and h >> 12 == 3 and h2 >> 12 == 0:          # mov.b Rm,@(disp12,Rn)
      if reg.get(N) is not None and (reg[N] + (h2 & 0xFFF)) & M32 == ea_want and M in reg:
        vals.add(reg[M] & 0xFF)
    elif h >> 12 == 6 and lo4 == 3:
      if M in reg:
        reg[N] = reg[M]
      else:
        reg.pop(N, None)
    elif h >> 12 == 2 and lo4 in (1, 2) or h >> 8 in (0x81,) or h >> 12 == 1:   # other stores: no register write
      pass
    elif h >> 12 in (0xA, 0x8) or h == 0x0009 or (h >> 12 == 3 and lo4 in (0, 2, 3, 6, 7)) or (h >> 12 == 2 and lo4 == 8):
      pass                                                   # bra, bt/bf, cmp/eq #, nop, cmp, tst
    else:
      reg.pop(N, None)
      reg.pop(M, None) if h >> 12 == 6 and lo4 in (4, 5, 6) else None
      if h >> 12 == 4 and (h & 0xFF) in (0x0B, 0x4B) or h >> 12 == 0xB:
        for r in range(8):
          reg.pop(r, None)
      if h >> 8 in (0x84, 0x85, 0xC7, 0xC9, 0xCA, 0xCB) or h >> 12 == 0 and lo4 in (0xC, 0xD, 0xE):
        reg.pop(0, None)
  return sorted(vals)


# ----------------------------------------------------------------------------------------------------------------------
# Revision 2.5: per-entry symbolic execution of the cave
#
# The cave has two entries (main hook and engage-seed hook) with different allowed RAM writes, so "which code can run
# from which entry, and what does it touch" has to come from the code itself. This walks every path from an entry,
# context-sensitively (each call analysed with its caller's argument values), and records every memory access with its
# effective address.
#
# Values: ("c", v) a constant; ("s", off) the hook caller's stack pointer + off (one frame of reference for the whole
# call tree, so a stack address is "below the hook's caller" exactly when off < 0); ("e", r) the value register r
# (8..14, or "pr") held on entry to the function being analysed (used for the register contract). None = unknown.
# Branches whose condition (T) is known from constants are followed one way only (this unrolls loops with a constant
# count, e.g. the 16-word block init); otherwise both ways. Up to K distinct states are kept per instruction, after
# that they are joined (a register keeps its value only where every state agrees), which always terminates.
# Anything not modelled makes its destination registers and T unknown, so an unknown can never become a wrong
# constant: an address the walk cannot compute is reported as unresolved, never guessed.

def _c(v):
  return ("c", v & M32)


def _add(a, b):
  if a is None or b is None:
    return None
  if a[0] == "c" and b[0] == "c":
    return _c(a[1] + b[1])
  if a[0] == "s" and b[0] == "c":
    return ("s", a[1] + sx(b[1], 32))
  if a[0] == "c" and b[0] == "s":
    return ("s", b[1] + sx(a[1], 32))
  return None


def _cv(v):
  return v[1] if v is not None and v[0] == "c" else None


class _Sum:
  """What one function invocation (and everything it calls) does."""
  __slots__ = ("acc", "calls", "outs", "stack_offs", "unknown_store", "unresolved", "contract", "funcs", "min_sp",
               "incomplete", "ext")

  def __init__(self):
    self.acc, self.calls, self.outs, self.stack_offs, self.ext = set(), set(), set(), set(), set()
    self.unknown_store = False
    self.unresolved, self.contract, self.incomplete = set(), set(), set()
    self.funcs, self.min_sp = set(), 0

  def merge(self, o):
    self.acc |= o.acc
    self.calls |= o.calls
    self.outs |= o.outs
    self.stack_offs |= o.stack_offs
    self.unknown_store |= o.unknown_store
    self.unresolved |= o.unresolved
    self.contract |= o.contract
    self.incomplete |= o.incomplete
    self.funcs |= o.funcs
    self.ext |= o.ext
    self.min_sp = min(self.min_sp, o.min_sp)


class SymExec:
  K = 160
  CALLEE_SAVED = tuple(range(8, 15))

  def __init__(self, blob, base, text_end, dec, func_starts, extern, flash_ro=None, more=(), windows=()):
    """extern: {address: name} of stock functions the cave may call or tail-jump to. flash_ro: [lo, hi) of cave flash
    whose bytes are constant (code and rodata, NOT the calibration block): loads from there return the actual bytes.
    Revision 3.3: more = ((blob, base, text_end, flash_ro_or_None), ...) further code regions (dec from
    decode_regions over all of them, func_starts of all of them); a function ends at the next start or at its own
    region's text_end. windows = ((lo, hi), ...) every declared cave code window: a constant call or jump target inside
    one that is not an analysed function start is reported as an unanalysed cross-region transfer (unresolved and
    incomplete). more=() and windows=() give exactly the single-region walk."""
    self.blob, self.base, self.text_end, self.dec = blob, base, text_end, dec
    self.parts = [(base, blob, text_end, flash_ro or (base, text_end))]
    for b2, base2, te2, ro2 in more:
      self.parts.append((base2, b2, te2, ro2 or (base2, te2)))
    self.windows = tuple(windows)
    self.insns, self.pools = dec["insns"], dec["pools"]
    self.fstarts = sorted(set(func_starts))
    self.fset = set(self.fstarts)
    self.extern = dict(extern)
    self.flash_ro = flash_ro or (base, text_end)
    self.tables = {}
    for t, (ln, bpc, targets) in dec["tables"].items():
      self.tables[bpc] = list(targets)
    self.memo, self.active = {}, []
    # revision 3.2 (cave.h st_base): callee-saved registers that may carry a constant into callees. A callee entered
    # with one of them holding a constant ("c", v) sees that constant (so its r13-relative state accesses resolve), and
    # must return with it unchanged (the contract compares with the value on entry); any other value is the caller's
    # ("e", k) marker as before.
    self.pass_const = ()
    self._want = {}

  # ---- helpers -------------------------------------------------------------------------------------------------------
  def func_of(self, a):
    import bisect
    i = bisect.bisect_right(self.fstarts, a) - 1
    return self.fstarts[i] if i >= 0 else None

  def func_end(self, f):
    import bisect
    i = bisect.bisect_right(self.fstarts, f)
    e = self.fstarts[i] if i < len(self.fstarts) else None
    for b, _, te, _ in self.parts:                         # revision 3.3: never past the end of f's own region
      if b <= f < te:
        return te if e is None else min(e, te)
    return self.text_end if e is None else e

  def _rom(self, ea, size, signed):
    if ea is None or ea[0] != "c":
      return None
    for b, blob, _, ro in self.parts:
      if ro[0] <= ea[1] and ea[1] + size <= ro[1]:
        o = ea[1] - b
        v = int.from_bytes(blob[o:o + size], "big")
        return _c(sx(v, 8 * size) if signed else v)
    return None

  def _cross(self, S, pc, v, what):
    """Revision 3.3: a constant transfer target inside a declared cave window that is not an analysed function start."""
    for lo, hi in self.windows:
      if v is not None and lo <= v < hi and v not in self.fset:
        S.unresolved.add((pc, what, 0, f"{what.lower()} into cave window {lo:#x}-{hi - 1:#x} at {v:#x}: not an analysed "
                                       "function start (cross-region transfer not followed)"))
        S.incomplete.add((v, "unanalysed cross-region transfer"))
        return True
    return False

  # ---- one state -----------------------------------------------------------------------------------------------------
  @staticmethod
  def freeze(st):
    return (tuple(st["r"]), st["pr"], st["t"], tuple(sorted(st["stk"].items())))

  @staticmethod
  def thaw(k):
    return {"r": list(k[0]), "pr": k[1], "t": k[2], "stk": dict(k[3])}

  @staticmethod
  def join(a, b):
    r = tuple(x if x == y else None for x, y in zip(a[0], b[0]))
    sa, sb = dict(a[3]), dict(b[3])
    stk = tuple(sorted((k, v) for k, v in sa.items() if sb.get(k) == v and v is not None))
    return (r, a[1] if a[1] == b[1] else None, a[2] if a[2] == b[2] else None, stk)

  def _mem(self, S, pc, kind, ea, size, st, val=None, signed=True):
    """Record an access; model the stack. Returns the loaded value for reads."""
    S.acc.add((pc, kind, ea, size))
    if ea is None:
      if kind in ("W", "RW"):
        S.unknown_store = True
        S.unresolved.add((pc, kind, size, "address not computable"))
        st["stk"].clear()
      else:
        S.unresolved.add((pc, kind, size, "address not computable"))
      return None
    if ea[0] == "s":
      off = ea[1]
      if kind in ("W", "RW"):
        S.stack_offs.add((off, size))
        for k in [k for k in st["stk"] if k < off + size and k + 4 > off]:
          del st["stk"][k]
        if size == 4 and kind == "W" and val is not None:
          st["stk"][off] = val
        return None
      return st["stk"].get(off) if size == 4 else None
    if ea[0] == "c":
      return self._rom(ea, size, signed) if kind == "R" else None
    S.unresolved.add((pc, kind, size, f"address {ea}"))
    if kind in ("W", "RW"):
      S.unknown_store = True
      st["stk"].clear()
    return None

  def _cmp(self, st, a, b, op):
    x, y = _cv(a), _cv(b)
    if x is None or y is None:
      st["t"] = None
      return
    if op == "eq":
      st["t"] = x == y
    elif op == "hs":
      st["t"] = x >= y
    elif op == "hi":
      st["t"] = x > y
    elif op == "ge":
      st["t"] = sx(x, 32) >= sx(y, 32)
    elif op == "gt":
      st["t"] = sx(x, 32) > sx(y, 32)

  def exec1(self, S, pc, st):
    """Effects of the (non-branch part of the) instruction at pc on st, in place."""
    h, h2, n = self.insns[pc]
    r = st["r"]
    top, N, M, lo4, lo8 = h >> 12, (h >> 8) & 0xF, (h >> 4) & 0xF, h & 0xF, h & 0xFF

    def put(i, v):
      r[i] = v

    def drop(*regs):
      for i in regs:
        r[i] = None
      st["t"] = None
    if top == 0xE:
      return put(N, _c(sx(lo8, 8)))
    if top == 0xD:
      return put(N, _c(self.pools[(pc & ~3) + 4 + 4 * lo8][1]))
    if top == 0x9:
      return put(N, _c(sx(self.pools[pc + 4 + 2 * lo8][1], 16)))
    if n == 4 and top == 0:
      v = sx(((h >> 4) & 0xF) << 16 | h2, 20)
      return put(N, _c(v << 8 if lo4 == 1 else v))
    if h >> 8 == 0xC7:
      return put(0, _c((pc & ~3) + 4 + 4 * lo8))
    if top == 6 and lo4 == 3:
      return put(N, r[M])
    if top == 7:
      return put(N, _add(r[N], _c(sx(lo8, 8))))
    if top == 3 and lo4 == 0xC:
      return put(N, _add(r[N], r[M]))
    if top == 3 and lo4 == 8:                                   # sub Rm,Rn
      m = _cv(r[M])
      return put(N, _add(r[N], _c(-m)) if m is not None else None)
    if top == 6 and lo4 in (0xB, 7, 0xC, 0xD, 0xE, 0xF):          # neg, not, extu.b/w, exts.b/w
      v = _cv(r[M])
      if v is None:
        return put(N, None)
      f = {0xB: lambda x: -x, 7: lambda x: ~x, 0xC: lambda x: x & 0xFF, 0xD: lambda x: x & 0xFFFF,
           0xE: lambda x: sx(x & 0xFF, 8), 0xF: lambda x: sx(x & 0xFFFF, 16)}[lo4]
      return put(N, _c(f(v)))
    if top == 2 and lo4 in (9, 0xA, 0xB):                         # and/xor/or Rm,Rn
      x, y = _cv(r[N]), _cv(r[M])
      return put(N, None if x is None or y is None else _c({9: x & y, 0xA: x ^ y, 0xB: x | y}[lo4]))
    if h >> 8 in (0xC9, 0xCA, 0xCB):                              # and/xor/or #imm,R0
      x = _cv(r[0])
      return put(0, None if x is None else _c({0xC9: x & lo8, 0xCA: x ^ lo8, 0xCB: x | lo8}[h >> 8]))
    if top == 4 and lo8 in (0x08, 0x18, 0x28, 0x09, 0x19, 0x29):  # shll2/8/16, shlr2/8/16 (T unchanged)
      x = _cv(r[N])
      sh = {0x08: 2, 0x18: 8, 0x28: 16, 0x09: -2, 0x19: -8, 0x29: -16}[lo8]
      return put(N, None if x is None else _c(x << sh if sh > 0 else x >> -sh))
    # ---- T ----
    if top == 3 and lo4 in (0, 2, 3, 6, 7):
      return self._cmp(st, r[N], r[M], {0: "eq", 2: "hs", 3: "ge", 6: "hi", 7: "gt"}[lo4])
    if h >> 8 == 0x88:
      return self._cmp(st, r[0], _c(sx(lo8, 8)), "eq")
    if top == 2 and lo4 == 8:
      x, y = _cv(r[N]), _cv(r[M])
      st["t"] = None if x is None or y is None else (x & y) == 0
      return
    if h >> 8 == 0xC8:
      x = _cv(r[0])
      st["t"] = None if x is None else (x & lo8) == 0
      return
    if top == 4 and lo8 in (0x11, 0x15):
      x = _cv(r[N])
      st["t"] = None if x is None else (sx(x, 32) >= 0 if lo8 == 0x11 else sx(x, 32) > 0)
      return
    if top == 4 and lo8 == 0x10:                                  # dt
      x = _cv(r[N])
      put(N, None if x is None else _c(x - 1))
      st["t"] = None if x is None else (x - 1) & M32 == 0
      return
    if h in (0x0008, 0x0018):
      st["t"] = h == 0x0018
      return
    if top == 0 and lo8 in (0x29, 0x39):                          # movt / movrt
      t = st["t"]
      return put(N, None if t is None else _c(int(t) if lo8 == 0x29 else int(not t)))
    if top == 0 and lo8 == 0x2A:                                  # sts pr,Rn
      return put(N, st["pr"])
    if top == 4 and lo8 == 0x2A:                                  # lds Rm,pr
      st["pr"] = r[N]
      return
    if h == 0x0009:
      return
    # ---- memory ----
    if top == 0 and lo4 in (4, 5, 6):
      sz = 1 << (lo4 - 4)
      self._mem(S, pc, "W", _add(r[0], r[N]), sz, st, r[M])
      return
    if top == 0 and lo4 in (0xC, 0xD, 0xE):
      sz = 1 << (lo4 - 0xC)
      return put(N, self._mem(S, pc, "R", _add(r[0], r[M]), sz, st))
    if top == 1:
      self._mem(S, pc, "W", _add(r[N], _c(4 * lo4)), 4, st, r[M])
      return
    if top == 2 and lo4 in (0, 1, 2):
      self._mem(S, pc, "W", r[N], 1 << lo4, st, r[M])
      return
    if top == 2 and lo4 in (4, 5, 6):
      sz = 1 << (lo4 - 4)
      v = r[M]
      put(N, _add(r[N], _c(-sz)))
      self._mem(S, pc, "W", r[N], sz, st, v)
      return
    if top == 4 and lo4 in (2, 3):                                # sts.l / stc.l x,@-Rn
      put(N, _add(r[N], _c(-4)))
      self._mem(S, pc, "W", r[N], 4, st, st["pr"] if lo8 == 0x22 else None)
      return
    if top == 4 and lo4 in (6, 7):                                # lds.l / ldc.l @Rm+,x
      v = self._mem(S, pc, "R", r[N], 4, st)
      put(N, _add(r[N], _c(4)))
      if lo8 == 0x26:
        st["pr"] = v
      elif lo8 not in (0x06, 0x16):
        st["t"] = None                                            # ldc.l to SR etc. (forbidden elsewhere)
      return
    if top == 4 and lo8 in (0x8B, 0x9B, 0xAB):
      sz = {0x8B: 1, 0x9B: 2, 0xAB: 4}[lo8]
      self._mem(S, pc, "W", r[N], sz, st, r[0])
      put(N, _add(r[N], _c(sz)))
      return
    if top == 4 and lo8 in (0xCB, 0xDB, 0xEB):
      sz = {0xCB: 1, 0xDB: 2, 0xEB: 4}[lo8]
      put(N, _add(r[N], _c(-sz)))
      put(0, self._mem(S, pc, "R", r[N], sz, st))
      return
    if top == 4 and lo8 == 0x1B:
      self._mem(S, pc, "RW", r[N], 1, st)
      st["t"] = None
      return
    if top == 5:
      return put(N, self._mem(S, pc, "R", _add(r[M], _c(4 * lo4)), 4, st))
    if top == 6 and lo4 in (0, 1, 2):
      return put(N, self._mem(S, pc, "R", r[M], 1 << lo4, st))
    if top == 6 and lo4 in (4, 5, 6):
      sz = 1 << (lo4 - 4)
      v = self._mem(S, pc, "R", r[M], sz, st)
      if M != N:
        put(M, _add(r[M], _c(sz)))
      return put(N, v)
    if h >> 8 in (0x80, 0x81):
      sz = 1 if h >> 8 == 0x80 else 2
      self._mem(S, pc, "W", _add(r[M], _c(sz * lo4)), sz, st, r[0])
      return
    if h >> 8 in (0x84, 0x85):
      sz = 1 if h >> 8 == 0x84 else 2
      return put(0, self._mem(S, pc, "R", _add(r[M], _c(sz * lo4)), sz, st))
    if n == 4 and top == 3 and lo4 == 9:                          # bit op on memory
      sub = h2 >> 12
      self._mem(S, pc, "RW" if sub in (0, 1, 2) else "R", _add(r[N], _c(h2 & 0xFFF)), 1, st)
      st["t"] = None
      return
    if n == 4 and top == 3:
      sub, d12 = h2 >> 12, h2 & 0xFFF
      if sub in (0, 1, 2):
        self._mem(S, pc, "W", _add(r[N], _c(d12 << sub)), 1 << sub, st, r[M])
        return
      if sub in (4, 5, 6):
        return put(N, self._mem(S, pc, "R", _add(r[M], _c(d12 << (sub - 4))), 1 << (sub - 4), st))
      if sub in (8, 9):
        return put(N, self._mem(S, pc, "R", _add(r[M], _c(d12 << (sub - 8))), 1 << (sub - 8), st, signed=False))
      S.unresolved.add((pc, "RW", 1, f"32-bit sub-opcode {sub:#x} not modelled"))
      S.unknown_store = True
      st["stk"].clear()
      return drop(N, M, 0)
    if (top == 0 and lo4 == 0xF) or (top == 4 and lo4 == 0xF):    # mac.l / mac.w @Rm+,@Rn+
      sz = 4 if top == 0 else 2
      self._mem(S, pc, "R", r[M], sz, st)
      self._mem(S, pc, "R", r[N], sz, st)
      put(M, _add(r[M], _c(sz)))
      put(N, _add(r[N], _c(sz)))
      return
    if h >> 8 in (0xC0, 0xC1, 0xC2, 0xC4, 0xC5, 0xC6, 0xCC, 0xCD, 0xCE, 0xCF):
      S.unresolved.add((pc, "RW", 1, "GBR-relative access"))
      S.unknown_store = True
      st["stk"].clear()
      return drop(0)
    if (top == 2 and lo4 in (0xE, 0xF)) or (top == 0 and lo4 == 7) or (top == 3 and lo4 in (5, 0xD)):
      return                                                      # mulu.w/muls.w, mul.l, dmulu.l/dmuls.l: MAC only
    # anything else: the destination register and T become unknown (sound: unknown never becomes a wrong value). The
    # destination is Rn (bits 8-11) in every remaining two-operand and one-operand format, except group 8 (bclr/bset/
    # bst #imm3,Rn: register in bits 4-7) and group C (R0 implicit); Rm is only ever a source here (post-increment,
    # pre-decrement and mac forms are handled above, movml/movmu are refused by 4.9 and drop everything).
    if top == 8:
      return drop(M, 0)
    if top == 0xC:
      return drop(0)
    if top == 4 and lo8 in (0xF0, 0xF1):
      return drop(*range(16))
    return drop(N)

  # ---- control -------------------------------------------------------------------------------------------------------
  def ctrl(self, pc):
    """-> (kind, delayed, target_spec) for a control instruction, else None."""
    h, h2, n = self.insns[pc]
    top, N, lo8 = h >> 12, (h >> 8) & 0xF, h & 0xFF
    if top == 0xA:
      return ("bra", True, pc + 4 + 2 * sx(h & 0xFFF, 12))
    if top == 0xB:
      return ("call", True, ("c", pc + 4 + 2 * sx(h & 0xFFF, 12)))
    if h >> 8 in (0x89, 0x8B, 0x8D, 0x8F):
      return ("bt" if h >> 8 in (0x89, 0x8D) else "bf", h >> 8 in (0x8D, 0x8F), pc + 4 + 2 * sx(lo8, 8))
    if top == 0 and lo8 == 0x23:
      return ("braf", True, N)
    if top == 0 and lo8 == 0x03:
      return ("bsrf", True, N)
    if top == 4 and lo8 == 0x0B:
      return ("call", True, N)
    if top == 4 and lo8 == 0x4B:
      return ("call", False, N)
    if top == 4 and lo8 == 0x2B:
      return ("jmp", True, N)
    if h == 0x000B:
      return ("ret", True, None)
    if h == 0x006B:
      return ("ret", False, None)
    if top == 0 and lo8 == 0x7B:
      return ("rtv", False, N)
    if h == 0x002B:
      return ("rte", True, None)
    return None

  def _contract(self, S, f, pc, st, entry_sp):
    for k in self.CALLEE_SAVED:
      if st["r"][k] != self._want.get(f, {}).get(k, ("e", k)):
        S.contract.add((f, pc, f"r{k}", str(st["r"][k])))
    if st["r"][15] != entry_sp:
      S.contract.add((f, pc, "r15", str(st["r"][15])))
    if st["pr"] != ("e", "pr"):
      S.contract.add((f, pc, "pr", str(st["pr"])))

  def _call(self, S, pc, tgt, st, ret):
    """Apply a call to tgt (a value) at pc with state st (args set); returns the state after the callee returned."""
    v = _cv(tgt)
    sp = st["r"][15]
    if v is not None and v in self.fset:
      sub = self.invoke(v, st)
      S.merge(sub)
      S.calls.add((pc, v))
      if sub.unknown_store:
        st["stk"].clear()
      else:
        for k in [k for k in st["stk"] if any(k < o + z and o < k + 4 for o, z in sub.stack_offs)]:
          del st["stk"][k]
    elif v is not None and v in self.extern:
      S.calls.add((pc, v))
      S.ext.add((pc, v, tuple(st["r"]), st["pr"]))                # the registers the stock function receives
      if sp is not None and sp[0] == "s":
        for k in [k for k in st["stk"] if k < sp[1]]:
          del st["stk"][k]
      else:
        st["stk"].clear()
    else:
      if not self._cross(S, pc, v, "CALL"):
        S.unresolved.add((pc, "CALL", 0, f"call target {tgt}"))
      S.calls.add((pc, v))
      S.unknown_store = True
      st["stk"].clear()
    for k in range(8):
      st["r"][k] = None
    st["t"] = None
    st["pr"] = ret
    return st

  def invoke(self, f, caller_st):
    """Analyse function f called with the caller's register state (r4-r7 arguments, r15, the stack slots at r15+0..15
    for stack arguments). Memoised on that context."""
    def clean(v):
      return None if v is not None and v[0] == "e" else v
    sp = caller_st["r"][15]
    sargs = ()
    if sp is not None and sp[0] == "s":
      sargs = tuple((o - sp[1], clean(caller_st["stk"].get(o))) for o in range(sp[1], sp[1] + 16, 4))
    pc_ = tuple((k, caller_st["r"][k]) for k in self.pass_const
                if caller_st["r"][k] is not None and caller_st["r"][k][0] == "c")
    ctx = (f, tuple(clean(caller_st["r"][k]) for k in (4, 5, 6, 7)), clean(sp), sargs, pc_)
    if ctx in self.memo:
      return self.memo[ctx]
    if f in self.active:
      S = _Sum()
      S.incomplete.add((f, "recursion"))
      S.unknown_store = True
      return S
    self.active.append(f)
    r = [None] * 16
    for k, v in zip((4, 5, 6, 7), ctx[1]):
      r[k] = v
    for k in self.CALLEE_SAVED:
      r[k] = ("e", k)
    for k, v in pc_:
      r[k] = v
    want_prev = self._want.get(f)
    self._want[f] = {k: r[k] for k in self.CALLEE_SAVED}
    r[15] = ctx[2]
    stk = {}
    if ctx[2] is not None and ctx[2][0] == "s":
      for d, v in sargs:
        if v is not None:
          stk[ctx[2][1] + d] = v
    S = self.run(f, {"r": r, "pr": ("e", "pr"), "t": None, "stk": stk}, ctx[2])
    if want_prev is None:
      self._want.pop(f, None)
    else:
      self._want[f] = want_prev
    self.active.pop()
    self.memo[ctx] = S
    return S

  def run(self, f, init, entry_sp):
    S = _Sum()
    S.funcs.add(f)
    end = self.func_end(f)
    work = [(f, self.freeze(init))]
    seen, joined = {}, {}
    steps = 0
    while work:
      pc, k = work.pop()
      if pc in joined:
        j = self.join(joined[pc], k)
        if j == joined[pc]:
          continue                     # nothing new: joined[pc] was processed when it was set
        joined[pc] = k = j
      else:
        s = seen.setdefault(pc, set())
        if k in s:
          continue
        s.add(k)
        if len(s) > self.K:
          j = None
          for x in s:
            j = x if j is None else self.join(j, x)
          joined[pc] = k = j
      steps += 1
      if steps > 400000:
        S.incomplete.add((f, "step budget"))
        break
      st = self.thaw(k)
      if st["r"][15] is not None and st["r"][15][0] == "s":
        S.min_sp = min(S.min_sp, st["r"][15][1])
      if pc not in self.insns:
        S.unresolved.add((pc, "FLOW", 0, "control reaches a non-instruction"))
        continue
      if not (f <= pc < end):
        # a branch into another function: a tail transfer
        self._contract(S, f, pc, st, entry_sp)
        if pc in self.fset:
          S.merge(self.invoke(pc, st))
        else:
          S.unresolved.add((pc, "FLOW", 0, "branch into the middle of another function"))
        continue
      c = self.ctrl(pc)
      h, h2, n = self.insns[pc]
      if c is None:
        self.exec1(S, pc, st)
        nxt = pc + n
        if nxt >= end:
          S.unresolved.add((pc, "FLOW", 0, "falls off the end of the function"))
          continue
        work.append((nxt, self.freeze(st)))
        continue
      kind, delayed, spec = c
      t_before = st["t"]
      tgt = None                       # call/jump target, read before the delay slot executes
      if kind == "call":
        tgt = spec if isinstance(spec, tuple) else st["r"][spec]
      elif kind == "jmp":
        tgt = st["r"][spec]
      elif kind == "bsrf":
        tgt = _add(_c(pc + 4), st["r"][spec])
      after = pc + n
      if delayed:
        slot = after
        if slot not in self.insns or self.ctrl(slot) is not None:
          S.unresolved.add((pc, "FLOW", 0, "delay slot missing or a branch"))
          continue
        if kind in ("call", "bsrf"):
          st["pr"] = _c(slot + self.insns[slot][2])
        self.exec1(S, slot, st)
        after = slot + self.insns[slot][2]
      elif kind == "call":
        st["pr"] = _c(after)
      if kind in ("bt", "bf"):
        want = kind == "bt"
        if t_before is None or t_before == want:
          work.append((spec, self.freeze(st)))
        if t_before is None or t_before != want:
          if after < end:
            work.append((after, self.freeze(st)))
          else:
            S.unresolved.add((pc, "FLOW", 0, "falls off the end of the function"))
        continue
      if kind == "bra":
        work.append((spec, self.freeze(st)))
        continue
      if kind == "braf":
        ts = self.tables.get(pc)
        if not ts:
          S.unresolved.add((pc, "FLOW", 0, "braf without a decoded switch table"))
          continue
        for t in ts:
          work.append((t, self.freeze(st)))
        continue
      if kind in ("call", "bsrf"):
        st = self._call(S, pc, tgt, st, st["pr"])
        if after >= end:
          S.unresolved.add((pc, "FLOW", 0, "call at the end of the function"))
          continue
        work.append((after, self.freeze(st)))
        continue
      if kind == "jmp":
        self._contract(S, f, pc, st, entry_sp)
        v = _cv(tgt)
        if v is not None and v in self.fset:
          S.calls.add((pc, v))
          S.merge(self.invoke(v, st))
        elif v is not None and v in self.extern:
          S.outs.add((pc, v))
        elif not self._cross(S, pc, v, "JUMP"):
          S.unresolved.add((pc, "JUMP", 0, f"jump target {tgt}"))
        continue
      if kind in ("ret", "rtv"):
        self._contract(S, f, pc, st, entry_sp)
        continue
      S.unresolved.add((pc, "FLOW", 0, f"{kind} not allowed"))
    return S

  def entry(self, addr):
    """Analyse an entry routine called by stock code: r0-r14 and PR are the stock caller's values ("e", k), r15 =
    ("s", 0). Callees never see the ("e", k) markers of another frame (invoke() passes them as unknown)."""
    r = [None] * 16
    for k in range(15):
      r[k] = ("e", k)
    r[15] = ("s", 0)
    self.memo, self.active = {}, [addr]
    S = self.run(addr, {"r": r, "pr": ("e", "pr"), "t": None, "stk": {}}, ("s", 0))
    self.active = []
    return S
