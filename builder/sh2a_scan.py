"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Reads SH-2A machine code (big-endian) with the Python standard library only.

  read_elf()         sections and symbols of a 32-bit big-endian ELF file
  scan_refs()        every place in a flash image that could name an address in a given range: 32-bit words, movi20
                     immediates, and branch and mova targets decoded at every halfword. It does not tell code from data, so
                     it finds too much, never too little, and the caller compares the result with a known list
  decode_cave()      one region of our code: separates instructions from literal pools and the compiler's switch tables, and
                     lists every constant, memory access, call, jump and instruction the code must not use
  decode_regions()   the same for several regions, merged by address

sh2a_paths.py follows the decoded code along every path. The build also compares the result with objdump and Capstone.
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
# Decoder for our compiled code
def insn_len(h):
  if h >> 12 == 0 and (h & 0xF) in (0, 1):
    return 4                         # movi20 / movi20s
  if h >> 12 == 3 and (h & 0xF) == 1:
    return 4                         # SH-2A 32-bit @(disp12,Rn) family
  if h >> 12 == 3 and (h & 0xF) == 9 and not h & 0x80:
    return 4                         # SH-2A 32-bit bit operations on memory: band.b/bclr.b/bset.b/bst.b ... @(disp12,Rn)
  return 2


def forbidden_class(h, h2=None):
  """What the instruction is, if our code must not contain it, else None."""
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
  if n4 == 4 and lo8 in (0x6A, 0x66, 0x5A, 0x56, 0x6E):
    return "FPU system register"
  if n4 == 0 and lo8 in (0x5A, 0x6A):
    return "FPU system register"
  if n4 == 4 and lo8 in (0xE1, 0xE5):
    return "bank register access"
  if n4 == 4 and lo8 in (0xF1, 0xF0):
    return "movmu/movml"
  return None


def decode_cave(blob, base, text_end, func_starts, fixed=None):
  """Decode the code [base, text_end) function by function, separating literal pools and switch tables.

  func_starts: sorted code addresses where decoding restarts (function symbols).
  fixed: {register: value} a register holds at every function start and branch target (r13 holds the address of our
    state block). A write to it drops it until the next restart, as for any register.
  -> dict with
    insns:   {addr: (h, h2_or_None, length)}
    pools:   {addr: (size, value)}            literal words loaded PC-relative
    tables:  {addr: (length, braf_pc, targets)}
    consts:  [(insn_addr, kind, value)]       every materialised 32-bit constant (literal, movi20/s, mov #imm)
    access:  [(insn_addr, "R"/"W"/"CALL"/"JUMP", ea_or_None, size)]   memory accesses and indirect transfers
    branches:[(insn_addr, target)]
    forbidden: [(insn_addr, reason)]
    problems: [str]                           anything that makes the decoding itself doubtful
  """
  rd16 = lambda a: u16(blob, a - base)
  pools, tables, problems = {}, {}, []
  starts = sorted(set(func_starts) | {base})
  # pass 1..n: decode; literal pool targets found in pass k are skipped in pass k+1; stop when stable
  for _ in range(8):
    insns, new_pools = {}, dict(pools)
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
    for r in (N, M, 0):
      reg.pop(r, None)
  return {"fixed": dict(fixed or {}), "insns": insns, "pools": pools, "tables": tables, "consts": consts,
          "access": access, "branches": branches,
          "forbidden": forbidden, "problems": problems, "starts": starts}


def decode_regions(parts, func_starts, fixed=None):
  """Decode several regions. parts: [(blob, base, text_end)], each region's bytes from its own base. Each is decoded by
  decode_cave() with the function starts inside it, and the results are merged by address. Problems name their region. A
  function start outside every region is a problem. -> decode_cave's dict plus "regions": [(base, text_end)]."""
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
