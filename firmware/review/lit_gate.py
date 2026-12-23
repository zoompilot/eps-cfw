"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rc4 build_i literal gate (ruling A.1 (iii), and A.2's 13 literals): every repointed region-1 call literal is
used only as a call target. For each PC-relative load of a literal word (mov.l @(disp,PC),Rn in the objdump of region
1), every path forward from the load (both arms of each branch, delay slots included) must reach a jsr / jsr/n / jmp
@Rn before Rn is written again or the function returns, and no instruction on the way may read Rn for anything else.
No mova may point at a literal word. Prints the load sites per literal; exits 1 on any violation.
  python3 -I lit_gate.py CAVE.DIS LIT [LIT ...]  [--sites LIT=A,B,C]   (addresses hex)
"""
import re
import sys

LINE = re.compile(r"^\s+([0-9a-f]+):\t((?:[0-9a-f]{2} )+)\s*\t(\S+)\s*([^\t!]*)")
WRITE_ONLY = {"mov", "mov.l", "mov.w", "mov.b", "movi20", "movi20s", "mova", "sts", "sts.l", "stc", "stc.l", "movt",
              "movrt", "extu.b", "extu.w", "exts.b", "exts.w", "neg", "negc", "not", "swap.b", "swap.w", "clips.b",
              "clips.w", "clipu.b", "clipu.w", "movu.b", "movu.w"}
BR1 = {"bt", "bf"}               # no delay slot
BRS = {"bt.s", "bf.s"}           # delay slot, conditional
CALLS = {"jsr", "jsr/n", "jmp"}


SYM = re.compile(r"^([0-9a-f]{8}) <_?([^>]+)>:")


def reachable(ins, nxt, entries):
  """PCs reachable from the function entries (objdump also decodes literal pools as code: those are not)."""
  seen, todo = set(), list(entries)
  while todo:
    pc = todo.pop()
    if pc in seen or pc not in ins:
      continue
    seen.add(pc)
    _, mn, ops = ins[pc]
    if mn in ("rts/n", "rtv/n"):
      continue
    if mn in ("rts", "jmp"):
      seen.add(nxt.get(pc))
      continue
    if mn in BR1:
      todo += [target(ops), nxt.get(pc)]
    elif mn in BRS:
      seen.add(nxt.get(pc)); todo += [target(ops), nxt.get(nxt.get(pc))]
    elif mn == "bra":
      seen.add(nxt.get(pc)); todo.append(target(ops))
    elif mn in ("jsr", "bsr"):
      seen.add(nxt.get(pc)); todo.append(nxt.get(nxt.get(pc)))
    else:
      todo.append(nxt.get(pc))
  return seen


def parse(path):
  ins = {}
  order = []
  entries = []
  for ln in open(path):
    ms = SYM.match(ln)
    if ms:
      entries.append(int(ms.group(1), 16))
    m = LINE.match(ln)
    if not m:
      continue
    pc = int(m.group(1), 16)
    ins[pc] = (len(m.group(2).split()), m.group(3), m.group(4).strip())
    order.append(pc)
  nxt = {a: b for a, b in zip(order, order[1:])}
  live = reachable(ins, nxt, [e for e in entries if e in ins])
  return {pc: v for pc, v in ins.items() if pc in live}, nxt


def regs_rw(mn, ops):
  """(read regs, written regs) of one instruction, by operand text."""
  parts = [p.strip() for p in re.split(r",(?![^()]*\))", ops)] if ops else []
  rd, wr = set(), set()
  for k, p in enumerate(parts):
    rs = re.findall(r"\br(\d+)\b", p)
    last = k == len(parts) - 1 and len(parts) > 1
    if p.startswith("@") or "(" in p:
      rd.update(rs)                          # address registers are read (@-rn / @rn+ also written)
      if "@-" in p or p.endswith("+"):
        wr.update(rs)
    elif last:
      wr.update(rs)
      if mn not in WRITE_ONLY:
        rd.update(rs)
    else:
      rd.update(rs)
      if len(parts) == 1 and mn not in CALLS and not mn.startswith("b"):
        wr.update(rs)                        # dt rn, shll2 rn, ...: read-modify-write
  return rd, wr


def target(ops):
  m = re.match(r"([0-9a-f]+)\b", ops)
  return int(m.group(1), 16) if m else None


def walk(ins, nxt, start, rn):
  """Failures along any path from the instruction after the load at start; [] when every path calls through rn."""
  fails, seen, todo = [], set(), [(nxt[start], 0)]
  while todo:
    pc, depth = todo.pop()
    if pc in seen:
      continue
    seen.add(pc)
    if pc not in ins or depth > 200:
      fails.append(f"path leaves the listing at {pc:#x}")
      continue
    _, mn, ops = ins[pc]
    if mn in CALLS and ops == f"@r{rn}":
      continue                               # the call through the literal: this path is fine
    if (mn in CALLS or mn in ("bsr", "bsrf")) and rn <= 7:
      fails.append(f"another call at {pc:#x} with r{rn} live (an argument, or clobbered)")
      continue                               # r8-r14 are callee-saved: the walk goes on past the call
    rd, wr = regs_rw(mn, ops)
    if str(rn) in rd:
      fails.append(f"r{rn} read at {pc:#x} ({mn} {ops})")
      continue
    if str(rn) in wr:
      fails.append(f"r{rn} written at {pc:#x} before any call through it")
      continue
    if mn in ("rts", "rts/n", "rte"):
      fails.append(f"return at {pc:#x} before any call through r{rn}")
      continue
    if mn in BR1:
      todo += [(target(ops), depth + 1), (nxt[pc], depth + 1)]
    elif mn in BRS:
      ds = nxt[pc]
      _, dmn, dops = ins[ds]
      drd, dwr = regs_rw(dmn, dops)
      if str(rn) in drd | dwr:
        fails.append(f"r{rn} used in the delay slot at {ds:#x}")
        continue
      todo += [(target(ops), depth + 1), (nxt[ds], depth + 1)]
    elif mn in ("bra", "braf", "bsrf", "bsr", "jsr", "jmp"):   # delay-slot transfers (jsr/n has none)
      ds = nxt[pc]
      _, dmn, dops = ins[ds]
      drd, dwr = regs_rw(dmn, dops)
      if str(rn) in drd | dwr:
        fails.append(f"r{rn} used in the delay slot at {ds:#x}")
        continue
      if mn == "bra":
        todo.append((target(ops), depth + 1))
      elif mn in ("bsr", "jsr"):
        todo.append((nxt[ds], depth + 1))  # a call through another register, rn callee-saved: on after it
      else:
        fails.append(f"{mn} at {pc:#x} leaves with r{rn} never called")
    else:
      todo.append((nxt[pc], depth + 1))
  return fails


def main():
  args = [a for a in sys.argv[1:] if not a.startswith("--")]
  sites = {}
  if "--sites" in sys.argv:
    k, v = sys.argv[sys.argv.index("--sites") + 1].split("=")
    sites[int(k, 16)] = [int(x, 16) for x in v.split(",")]
    args.remove(sys.argv[sys.argv.index("--sites") + 1])
  ins, nxt = parse(args[0])
  lits = [int(a, 16) for a in args[1:]]
  bad = 0
  for lit in lits:
    loads = []
    for pc, (n, mn, ops) in ins.items():
      if mn == "mov.l" and ops.startswith(f"{lit:x} <") and re.search(r",r(\d+)$", ops):
        loads.append((pc, int(re.search(r",r(\d+)$", ops).group(1))))
      if mn == "mova" and target(ops) is not None and lit - 3 <= target(ops) <= lit + 3:
        print(f"FAIL literal {lit:#x}: mova at {pc:#x} points at it"); bad += 1
    if not loads:
      print(f"FAIL literal {lit:#x}: never loaded"); bad += 1
    lb = bad
    for pc, rn in sorted(loads):
      f = walk(ins, nxt, pc, rn)
      if f:
        print(f"FAIL literal {lit:#x} loaded at {pc:#x} into r{rn}: {f[:3]}"); bad += 1
    if lit in sites and sorted(p for p, _ in loads) != sites[lit]:
      print(f"FAIL literal {lit:#x}: loaded at {[hex(p) for p, _ in sorted(loads)]}, want {[hex(p) for p in sites[lit]]}")
      bad += 1
    if bad == lb:
      print(f"literal {lit:#x}: loads at {' '.join(hex(p) for p, _ in sorted(loads))}, each reaches a call through its register")
  print(f"lit_gate: {len(lits)} literals, {bad} violations  {'PASS' if not bad else 'FAIL'}")
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main())
