"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Finds code that GCC 15.2 compiles wrongly for SH-2A: a minimum or maximum that disappears.

The compiler splits the instruction "D = min(A, B)" into "D = A; if (D > B) D = B" and does not check whether D and B
are the same register. If they are, the first step overwrites the bound, the comparison becomes D > D, and later passes
remove the test. smin_hazard.c is an example. The split runs before registers are assigned, so two of the compiler's own
dumps show every case (gcc -fdump-rtl-outof_cfglayout -fdump-rtl-split1):

  before the split   a min or max whose result register is also its second operand
  after the split    a comparison of a register with itself
"""
import glob
import re

INSN = re.compile(r'\((?:insn|jump_insn) \d+ .*?(?=^\((?:insn|jump_insn|call_insn|note|code_label|barrier|debug_insn) |\Z)',
                  re.S | re.M)
REG = r'\(reg(?:/[a-z]+)*:SI (\d+)'
MIN_MAX = re.compile(rf'\(set {REG}[^\n]*\n\s*\((?:smin|smax):SI {REG}[^\n]*\n\s*(?:{REG}|\(const_int -?\d+)')
COMPARE = re.compile(rf'\((?:gt|ge|lt|le|gtu|geu|ltu|leu|eq|ne):SI {REG}[^\n]*\n\s*{REG}')


def functions(dump):
  """(name, text) of each function in a dump."""
  parts = re.split(r'^;; Function (\S+)', open(dump).read(), flags=re.M)
  return zip(parts[1::2], parts[2::2])


def scan(folder, source):
  """(names of the functions in source that have the fault, number of min and max instructions seen)."""
  dumps = [glob.glob(f"{folder}/{source}.*.{kind}") for kind in ("outof_cfglayout", "split1")]
  if [len(d) for d in dumps] != [1, 1]:
    raise FileNotFoundError(f"{folder}: want one outof_cfglayout and one split1 dump of {source}, have {dumps}")
  bad, seen = set(), 0
  for name, text in functions(dumps[0][0]):
    for insn in INSN.finditer(text):
      for result, _, bound in MIN_MAX.findall(insn.group(0)):
        seen += 1
        if result == bound:
          bad.add(name)
  for name, text in functions(dumps[1][0]):
    bad.update(name for a, b in COMPARE.findall(text) if a == b)
  return sorted(bad), seen
