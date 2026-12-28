"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Is a word of region 1 used only to call the function it names? The build changes 24 such words (src/cave.h), which is safe
only if the compiler uses none of them for anything else.

Works on the disassembly. For each instruction that loads the word into a register, every path from there has to reach a
call through that register (jsr, jsr/n or jmp) before the register is read, written, or the function returns. No mova may
compute the word's address.
"""
import re

LINE = re.compile(r"^\s+([0-9a-f]+):\t(?:[0-9a-f]{2} )+\s*\t(\S+)\s*([^\t!]*)")
SYMBOL = re.compile(r"^([0-9a-f]{8}) <_?([^>]+)>:")
# instructions that write their last operand without reading it
WRITE_ONLY = {"mov", "mov.l", "mov.w", "mov.b", "movi20", "movi20s", "mova", "sts", "sts.l", "stc", "stc.l", "movt",
              "movrt", "extu.b", "extu.w", "exts.b", "exts.w", "neg", "negc", "not", "swap.b", "swap.w", "clips.b",
              "clips.w", "clipu.b", "clipu.w", "movu.b", "movu.w"}
CALLS = {"jsr", "jsr/n", "jmp"}
BRANCH = {"bt", "bf"}                     # conditional, without a delay slot
BRANCH_SLOT = {"bt.s", "bf.s"}            # conditional; the next instruction always runs
JUMP_SLOT = {"bra", "braf", "bsr", "bsrf", "jsr", "jmp"}


def target(operands):
  """The address that a branch or a load names, or None."""
  m = re.match(r"([0-9a-f]+)\b", operands)
  return int(m.group(1), 16) if m else None


def registers(name, operands):
  """(registers read, registers written) by one instruction."""
  parts = [p.strip() for p in re.split(r",(?![^()]*\))", operands)] if operands else []
  read, written = set(), set()
  for k, p in enumerate(parts):
    regs = re.findall(r"\br(\d+)\b", p)
    if p.startswith("@") or "(" in p:              # an address: read, and also changed by @-rn and @rn+
      read.update(regs)
      if "@-" in p or p.endswith("+"):
        written.update(regs)
    elif len(parts) > 1 and k == len(parts) - 1:
      written.update(regs)
      if name not in WRITE_ONLY:
        read.update(regs)
    else:
      read.update(regs)
      if len(parts) == 1 and name not in CALLS and not name.startswith("b"):
        written.update(regs)                       # one operand, such as dt rn: read and written
  return read, written


class Listing:
  """The instructions of an objdump listing that can run. objdump also decodes the constants between the functions as
  instructions; those are left out by following the code from the start of every function."""

  def __init__(self, path):
    everything, starts = {}, []
    for line in open(path):
      if m := SYMBOL.match(line):
        starts.append(int(m.group(1), 16))
      if m := LINE.match(line):
        everything[int(m.group(1), 16)] = (m.group(2), m.group(3).strip())
    order = list(everything)
    self.next = dict(zip(order, order[1:]))
    live = self._reachable(everything, starts)
    self.code = {pc: insn for pc, insn in everything.items() if pc in live}

  def _reachable(self, everything, starts):
    seen, todo = set(), list(starts)
    while todo:
      pc = todo.pop()
      if pc in seen or pc not in everything:
        continue
      seen.add(pc)
      name, operands = everything[pc]
      after = self.next.get(pc)
      if name in ("rts/n", "rtv/n"):
        continue
      if name in ("rts", "jmp"):
        seen.add(after)
      elif name in BRANCH:
        todo += [target(operands), after]
      elif name in BRANCH_SLOT:
        seen.add(after)
        todo += [target(operands), self.next.get(after)]
      elif name == "bra":
        seen.add(after)
        todo.append(target(operands))
      elif name in ("jsr", "bsr"):
        seen.add(after)
        todo.append(self.next.get(after))
      else:
        todo.append(after)
    return seen

  def loads(self, word):
    """[(address of the instruction, register)] of the loads of a word."""
    out = []
    for pc, (name, operands) in self.code.items():
      m = re.search(r",r(\d+)$", operands)
      if name == "mov.l" and m and operands.startswith(f"{word:x} <"):
        out.append((pc, m.group(1)))
    return sorted(out)

  def other_uses(self, load, reg):
    """What happens to reg after the load on any path, other than a call through it: a list of messages."""
    bad, seen, todo = [], set(), [self.next[load]]

    def uses(pc):
      read, written = registers(*self.code[pc])
      return "read" if reg in read else "written" if reg in written else None

    while todo:
      pc = todo.pop()
      if pc in seen:
        continue
      seen.add(pc)
      if pc not in self.code:
        bad.append(f"the path leaves the code at {pc:#x}")
        continue
      name, operands = self.code[pc]
      if name in CALLS and operands == f"@r{reg}":
        continue                                   # the call: this path is fine
      if name in CALLS | {"bsr", "bsrf"} and int(reg) <= 7:
        bad.append(f"r{reg} is still loaded at another call at {pc:#x} (r0 to r7 are arguments or lost there)")
        continue
      if what := uses(pc):
        bad.append(f"r{reg} is {what} at {pc:#x} ({name} {operands})")
        continue
      if name in ("rts", "rts/n", "rte"):
        bad.append(f"the function returns at {pc:#x} without the call")
        continue
      after = self.next[pc]
      if name in BRANCH_SLOT | JUMP_SLOT:
        if uses(after):
          bad.append(f"r{reg} is used in the delay slot at {after:#x}")
          continue
        after = self.next[after]
      if name in BRANCH | BRANCH_SLOT:
        todo += [target(operands), after]
      elif name == "bra":
        todo.append(target(operands))
      elif name in ("braf", "bsrf", "jmp"):
        bad.append(f"{name} at {pc:#x} leaves the function without the call")
      else:
        todo.append(after)
    return bad


def violations(listing, word):
  """Why the word is not used only for calls: a list of messages, empty if it is."""
  loads = listing.loads(word)
  bad = [] if loads else [f"{word:#x} is never loaded"]
  for pc, (name, operands) in listing.code.items():
    at = target(operands)
    if name == "mova" and at is not None and abs(at - word) <= 3:
      bad.append(f"{word:#x}: mova at {pc:#x} computes its address")
  for pc, reg in loads:
    bad += [f"{word:#x}, loaded at {pc:#x}: {what}" for what in listing.other_uses(pc, reg)]
  return bad
