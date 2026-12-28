"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Follows our code along every path from an entry and records every memory access with its address.

Our code has two entries, one for each hook, and each may write other RAM. What can run from an entry and what it touches is
taken from the code itself. A called function is walked again for each set of argument values it is called with.

A value is ("c", v), a constant; ("s", offset), the stack pointer of the stock code that called us plus offset, so our own
stack is exactly where offset < 0; ("e", r), what register r (8 to 14, or "pr") held when the function was entered; or None,
unknown. A branch whose condition follows from constants is taken one way only, which unrolls loops with a constant count. Any
other branch is taken both ways. After K different states at one instruction they are joined: a register keeps its value only
where all states agree. That always comes to an end.

An instruction this module does not know makes its destination registers and the T bit unknown. An unknown value never turns
into a wrong constant: an address that cannot be computed is reported as unresolved, not guessed.
"""
import bisect

from sh2a_scan import M32, sx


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


def _shown(v):
  return hex(v[1]) if _cv(v) is not None else "unknown" if v is None else str(v)


class _Sum:
  """What one call of a function does, with everything it calls."""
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
    """extern: {address: name} of the stock functions our code may call or jump to. flash_ro: [lo, hi) of our flash whose
    bytes are constant (code and read-only data, not the calibration): loads from there return the actual bytes.
    more = ((blob, base, text_end, flash_ro_or_None), ...): further code regions, with dec from decode_regions and
    func_starts of all of them. A function ends at the next start or at the end of its region.
    windows = ((lo, hi), ...): every window that may hold our code. A constant call or jump target inside one that is not a
    known function start is reported (unresolved and incomplete), never taken for a function without stack or accesses."""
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
    # The callee-saved registers that may carry a constant into a called function (r13 holds the address of our state
    # block). The called function sees the constant, so its accesses through r13 resolve, and it must return with it
    # unchanged. With any other value it sees the marker ("e", k).
    self.pass_const = ()
    self._want = {}

  # ---- helpers -------------------------------------------------------------------------------------------------------
  def func_of(self, a):
    i = bisect.bisect_right(self.fstarts, a) - 1
    return self.fstarts[i] if i >= 0 else None

  def func_end(self, f):
    i = bisect.bisect_right(self.fstarts, f)
    e = self.fstarts[i] if i < len(self.fstarts) else None
    for b, _, te, _ in self.parts:                         # never past the end of f's own region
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
    """True if the constant target v is in one of our windows but is not a known function start."""
    for lo, hi in self.windows:
      if v is not None and lo <= v < hi and v not in self.fset:
        S.unresolved.add((pc, what, 0,
                          f"{what.lower()} to {v:#x} in our window {lo:#x}-{hi - 1:#x}, which is not a known "
                                       "function start"))
        S.incomplete.add((v, "not a known function start"))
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
    S.unresolved.add((pc, kind, size, f"address {_shown(ea)}"))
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
        st["t"] = None                                            # ldc.l to SR etc. (check 4.9 refuses it)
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
    # Anything else: the destination register and T become unknown. The destination is Rn (bits 8-11) in every remaining
    # format, except group 8 (bclr/bset/bst #imm3,Rn: register in bits 4-7) and group C (R0). Rm is only a source here:
    # post-increment, pre-decrement and mac forms are handled above. Check 4.9 refuses movml/movmu; they drop everything.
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
        S.unresolved.add((pc, "CALL", 0, f"call target {_shown(tgt)}"))
      S.calls.add((pc, v))
      S.unknown_store = True
      st["stk"].clear()
    for k in range(8):
      st["r"][k] = None
    st["t"] = None
    st["pr"] = ret
    return st

  def invoke(self, f, caller_st):
    """Walk function f as called with this state: r4 to r7, r15 and the stack slots at r15+0..15 carry arguments. The result
    is kept for the next call with the same values."""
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
          S.unresolved.add((pc, "JUMP", 0, f"jump target {_shown(tgt)}"))
        continue
      if kind in ("ret", "rtv"):
        self._contract(S, f, pc, st, entry_sp)
        continue
      S.unresolved.add((pc, "FLOW", 0, f"{kind} not allowed"))
    return S

  def entry(self, addr):
    """Walk an entry that stock code calls: r0 to r14 and PR hold the caller's values ("e", k), r15 is ("s", 0). A called
    function never sees the markers of another one: invoke() passes them as unknown."""
    r = [None] * 16
    for k in range(15):
      r[k] = ("e", k)
    r[15] = ("s", 0)
    self.memo, self.active = {}, [addr]
    S = self.run(addr, {"r": r, "pr": ("e", "pr"), "t": None, "stk": {}}, ("s", 0))
    self.active = []
    return S
