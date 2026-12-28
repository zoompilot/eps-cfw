"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The checks that every firmware build has to pass. build.sh runs them last; CHECKS at the end of this file is the list,
and the docstring of each says what has to be true. All of them run, so one build shows every problem. If one refuses,
regions.json is deleted: without it neither the image builder nor the emulator takes the build.

The image builder runs two more on the finished image, addresses.py and disasm_check.py.

usage: EPS_SPEC_DIR=... python3 -I build_checks.py OUTDIR
"""
import hashlib
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(HERE, "..", "..", "spec"))
sys.path[:0] = [HERE, os.path.dirname(HERE), SPEC]
import cave_regions as CR  # noqa: E402
import consts as C  # noqa: E402
import hook_gate  # noqa: E402
import lit_gate  # noqa: E402
import smin_gate  # noqa: E402
from build_output import Build, Elf, Refused, need  # noqa: E402
from region1_pin import region1_is_pinned  # noqa: E402

LINKS = ("cave_r1", "cave2", "cave3")          # region 1, regions 2 and 4, region 3 and the tail
C_FILES = ("arith.c", "controller.c", "engage_seed.c", "safety_checks.c", "raised_torque.c")


# ---- what the compiler and the linker made ------------------------------------------------------------------------
def symbols_defined(b):
  """Every function and table that the code uses exists."""
  for link in LINKS:
    missing = [line.split()[-1] for line in b.text(f"{link}.nm").splitlines() if re.search(r"^\s+[Uwv] ", line)]
    need(not missing, f"{link}.elf uses {missing}, which nothing defines")


def no_compiler_helpers(b):
  """No function of the compiler's own library, such as the one it calls to divide: the EPS has none of them, and their
  running time is not ours to know. Their names start with two underscores."""
  for link in LINKS:
    helpers = [line.split()[-1] for line in b.text(f"{link}.nm").splitlines() if re.search(r" _?__\w+$", line)]
    need(not helpers, f"{link}.elf has or needs the compiler's helpers {helpers}")


def _instructions(b, pattern):
  for link in LINKS:
    for line in b.text(f"{link}.dis").splitlines():
      if re.search(rf"\t({pattern})", line):
        yield f"{link}.dis: {line.strip()}"


def no_division(b):
  """No division instruction. arith.c divides by shift and subtract where it has to."""
  found = list(_instructions(b, r"(div0s|div0u|div1|divs|divu)\s"))
  need(not found, f"division instructions: {found[:3]}")


def no_floating_point(b):
  """No floating point instruction: stock's code may be using those registers when we interrupt it."""
  found = list(_instructions(b, r"fmov|fadd|fmul|fsub|fdiv|flds|fsts|float|ftrc|fcmp|fneg|fabs|fsqrt|fschg"
                                r"|(lds|sts)[^\t]*\t[^\t]*fpscr"))
  need(not found, f"floating point instructions: {found[:3]}")


def overflow_wraps(b):
  """The C is compiled with -fwrapv. raised_torque.c multiplies calibration words that may be damaged; the model takes the
  wrapped product, and without the flag the compiler may assume that nothing overflows."""
  need("-fwrapv" in b.text("cflags.txt").split(), "the C was compiled without -fwrapv")


def min_max_compiled_right(b):
  """No minimum or maximum that GCC 15.2 lost (smin_gate.py), and the example with that fault is found."""
  count = 0
  for file in C_FILES:
    bad, seen = smin_gate.scan(b.path("rtl"), file)
    need(not bad,
         f"{file}: the compiler drops a minimum or maximum in {bad}; write it another way (checks/smin_gate.py)")
    count += seen
  bad, _ = smin_gate.scan(b.path("rtl"), "smin_hazard.c")
  need(bad == ["tk_count"],
       f"the gate finds {bad} in smin_hazard.c, want tk_count: it would miss the fault in the firmware too")
  return f"{count} looked at"


# ---- where things are ---------------------------------------------------------------------------------------------
def entries_in_place(b):
  """The two entries are at the addresses that the image builder writes into stock's hook words."""
  syms = b.symbols("cave_r1.nm")
  for line in b.text("src/gen_entries.txt").splitlines():
    name, symbol, org = line.split()[:3]
    at = syms.get(symbol)
    need(at == int(org, 16), f"entry {name} ({symbol}) is at {at and hex(at)}, want {int(org, 16):#x}")


def generated_from_this_spec(b):
  """gen_consts.h was made from the spec that is on disk now, and has the layout of cave_regions.py."""
  sha = hashlib.sha256(open(os.path.join(SPEC, "consts.py"), "rb").read()).hexdigest()
  need(f"consts.py sha256 {sha}\n" in b.header, "gen_consts.h was made from another spec/consts.py")
  CR.layout(C)
  CR.layout6(C)
  for name in ("R1T_ORG", "R1T_END", "R2_ORG", "R2_END", "CAL53_ADDR", "R3_ORG", "R3_END", "CAL6_ADDR", "CAL6_LENGTH",
               "R4_ORG", "R4_END"):
    need(b.define(name) == getattr(CR, name),
         f"{name} is {b.define(name):#x} in gen_consts.h, {getattr(CR, name):#x} in cave_regions.py")
  need(b.define("R1_CODE_END") == CR.R1_ORG + CR.R1_CODE_LEN,
       "R1_CODE_END is not the end of region 1's code (cave_regions.R1_CODE_LEN)")


def functions_in_their_regions(b):
  """Regions 2, 3 and 4 start with code, the tail holds stage_clamp_v6 alone, and no function is in two regions."""
  r2, r3 = b.symbols("cave2.nm"), b.symbols("cave3.nm")
  inside = lambda syms, lo, hi: {k: v for k, v in syms.items() if lo <= v < hi}   # noqa: E731
  tail = inside(r3, CR.R1T_ORG, CR.R1T_END)
  need(tail == {"_stage_clamp_v6": CR.R1T_ORG}, f"region 1's tail holds {tail}, want stage_clamp_v6 alone")
  regions = {2: inside(r2, CR.R2_ORG, CR.R2_END), 3: inside(r3, CR.R3_ORG, CR.R3_END), 4: inside(r2, CR.R4_ORG, CR.R4_END)}
  for k, org in ((2, CR.R2_ORG), (3, CR.R3_ORG), (4, CR.R4_ORG)):
    end = org + len(b.read(f"cave{k}.bin"))
    at = sorted(regions[k].values())
    need(at and at[0] == org and at[-1] < end,
         f"region {k} is {org:#x}..{end - 1:#x}, its functions are at {[hex(a) for a in at[:1] + at[-1:]]}")
  need(len(r2) + len(r3) == sum(map(len, regions.values())) + len(tail),
       "a function of safety_checks.c or raised_torque.c is in no region")
  twice = set(r2) & set(r3)
  need(not twice, f"{sorted(twice)} is defined in safety_checks.c and in raised_torque.c")
  need("_scrub6" in regions[2], "scrub6 is not in region 2")


def call_literals(b):
  """Region 1 differs from its own link in the 24 call literals of cave_regions.CALL_LITERALS and in nothing else, and each
  names its function in region 2, 3 or 4 or in the tail. No other word of region 1 names one of these."""
  rows = {}
  for line in b.text("src/gen_call_literals.txt").splitlines():
    at, old_name, old, new_name, _ = line.split()
    rows[int(at, 16)] = (old_name, int(old, 16), new_name)
  bad = sorted(hex(a) for a in set(rows) | set(CR.CALL_LITERALS) if rows.get(a) != CR.CALL_LITERALS.get(a))
  need(not bad, f"the call literals of the spec and of cave_regions.py differ at {bad}")
  doc, new = b.json("regions.json"), {**b.symbols("cave2.nm"), **b.symbols("cave3.nm")}
  listed = {**doc["literals"], **doc["tail_literals"]}
  need(set(listed) == {hex(a) for a in rows}, "regions.json does not list exactly the call literals")
  before, after = b.read("cave_v52.bin"), b.read("cave.bin")
  want = bytearray(before)
  for at, (old_name, old, new_name) in rows.items():
    o, to, row = at - CR.R1_ORG, new["_" + new_name], listed[hex(at)]
    need(before[o:o + 4] == struct.pack(">I", old), f"the word at {at:#x} did not name {old_name} ({old:#x})")
    need(row == {"old": hex(old), "old_symbol": old_name, "new": hex(to), "new_symbol": new_name},
         f"regions.json: {hex(at)} is {row}")
    struct.pack_into(">I", want, o, to)
  need(after[:len(before)] == want, "cave.bin differs from region 1's own link in more or less than the call literals")
  regions = CR.load(b.folder, C, strict=True)
  CR.check_regions(regions, C, syms2=new, strict=True)
  return f"{len(rows)} words"


def literals_only_call(b):
  """The compiler uses the words that were changed for calls alone (lit_gate.py)."""
  listing = lit_gate.Listing(b.path("cave_r1.dis"))
  bad = [what for at in sorted(CR.CALL_LITERALS) for what in lit_gate.violations(listing, at)]
  need(not bad, "; ".join(bad[:4]))


def combined_file(b):
  """cave.elf, which the image builder and the emulator read, has the same bytes as cave.bin and cave2 to cave4.bin, and
  regions 2 and 3 are in segments that get loaded."""
  elf = Elf(b.path("cave.elf"))
  for file, sections in (("cave.bin", (".text", ".rodata", ".text1t")), ("cave2.bin", (".text2", ".rodata2")),
                         ("cave3.bin", (".text3", ".rodata3")), ("cave4.bin", (".text4",))):
    need(elf.image(*sections) == b.read(file), f"cave.elf and {file} differ")
  for org in (CR.R2_ORG, CR.R3_ORG):
    need(any(lo <= org < hi for lo, hi in elf.loaded), f"cave.elf does not load the region at {org:#x}")


# ---- values that the code relies on ------------------------------------------------------------------------------
def region1_table_in_place(b):
  """scrub_v6 reads the range table cal_rows, which is in region 1, by its fixed address."""
  at = b.symbols("cave_r1.nm").get("_cal_rows")
  need(at == b.define("R1_CAL_ROWS") == 0x4ECA0, f"cal_rows is at {at and hex(at)}, want 0x4ECA0")


# stage_loop from 0x4D9B4: iabs(e, 0x7FFFFFFF) > 320 (I_FAST_E_A), the step times 4 (I_FAST), and the limit at zero
FAST_UNWIND = bytes.fromhex("8d0f6403d019d51a404b0100014030178f0761b34a0831ac31bd010a411189006abb3bac04000138480b55f4")


def fast_unwind(b):
  """The instructions by which stage_loop unwinds the integrator are the known ones, and iabs gets 0x7FFFFFFF."""
  r1 = b.read("cave.bin")
  need(r1[0x4D9B4 - CR.R1_ORG:][:len(FAST_UNWIND)] == FAST_UNWIND, "stage_loop's instructions at 0x4D9B4 have changed")
  need(r1[0x4DA24 - CR.R1_ORG:][:4] == b"\x7f\xff\xff\xff", "the limit that iabs gets there is not 0x7FFFFFFF")


def tables_as_generated(b):
  """The tables of regions 2 and 3 have the numbers of gen_consts.h. ENV_K4 is stored in bytes, each number / 16."""
  env = b.table("ENV_K_T_INIT")
  need(all(k % 16 == 0 and 0 < k < 4096 for k in env),
       "a number of ENV_K_T does not fit ENV_K4: want multiples of 16 below 4096")
  for name, kind, want, file, nm, org in (
      ("_ENV_K4", "B", [k >> 4 for k in env], "cave3.bin", "cave3.nm", CR.R3_ORG),
      ("_STK6", "i", b.table("STK6_INIT"), "cave2.bin", "cave2.nm", CR.R2_ORG),
      ("_AXIS6", "B", b.table("AXIS6_INIT"), "cave2.bin", "cave2.nm", CR.R2_ORG),
      ("_RECIP6", "H", b.table("RECIP6_INIT"), "cave2.bin", "cave2.nm", CR.R2_ORG)):
    at = b.symbols(nm).get(name)
    need(at is not None, f"{nm} has no table {name[1:]}")
    got = list(struct.unpack_from(f">{len(want)}{kind}", b.read(file), at - org))
    need(got == want, f"{name[1:]} is {got}, gen_consts.h says {want}")


def release_in_time(b):
  """The slot falls to 0 within 216 ticks from any size (g_ok_v6): 8 u a tick up to REL_T0, a faster step above it. And
  cross_ok in region 1, which works with stock's largest limit, gets the same number of ticks as for REL_T0."""
  step, fast, threshold = b.define("REL_STEP_D"), b.define("REL_FAST_D"), b.define("REL_T0")
  stock, ticks = b.define("STOCK_TABLE_MAX"), lambda u, step: -(-u // step)
  need(step == 8 and 9 <= fast <= 11, f"release steps {step} and {fast}, want 8 and 9 to 11")
  need(threshold <= step * 216, f"at {step} u a tick {threshold} u takes more than 216 ticks")
  need(all(ticks(threshold, s) == ticks(stock, s) for s in (7, 8)),
       "cross_ok's ramp from STOCK_TABLE_MAX is not as long as the one from REL_T0")
  need(ticks(stock, 6) > b.define("RELEASE_BOUND_TICKS"), "cross_ok would accept a release step of 6")


# the lines of scrub6 that test the ceiling (words 4 to 9) and the two halves of word 17
SCRUB6_LINES = ("  } else if (ix - CAL6_W_CEIL < N_SPD) {",
                "    if (w - 1u > (uint32_t)D_LIMIT_V6_MAX - 1u) goto bad;",
                "    if (hh - 32u > 0x7FFFu - 32u || lh - 70u > 600u - 70u) goto bad;")


def torque_block_rules(b):
  """scrub6 tests the raised-torque block by the same rules as the spec (CAL6_RULES_INIT), and safety_checks.c reads no
  word of the block that nothing checks."""
  rules, source = b.block_rules(), b.text("src/safety_checks.c")
  need(len(rules) == b.define("CAL6_WORDS") == b.define("CAL6_W_TCWA") + 1 == 18,
       f"the block has {len(rules)} rules, want 18")
  need(rules[:3] == [(b.define("CAL6_MAGIC"), 0), (0, 0xFFFFFFFF), (0, 0xFFFFFFFF)],
       "the rules of words 0 to 2 are not what scrub6 does: the magic, then two words that any value passes")
  ceiling = b.define("CAL6_W_CEIL")
  need(rules[ceiling:ceiling + 6] == [(1, b.define("D_LIMIT_V6_MAX") - 1)] * 6,
       "the rule of the ceiling is not 1..D_LIMIT_V6_MAX")
  for line in SCRUB6_LINES:
    need(source.count(line) == 1, f"scrub6 no longer has the line: {line.strip()}")
  for name in ("CAL6_W_FLOOR", "CAL6_W_RL", "CAL6_W_PACE"):
    need(name not in source, f"safety_checks.c reads {name}, which scrub6 does not check")
  need(len(re.findall(r"C6W\(CAL6_W_LIM\)", source)) == 2,
       "safety_checks.c reads word 16 (CAL6_W_LIM) at other places than d_limit_v6 and fw_tick_body_v53")


CHECKS = (
  symbols_defined, no_compiler_helpers, no_division, no_floating_point, overflow_wraps, min_max_compiled_right,
  entries_in_place, generated_from_this_spec, functions_in_their_regions, call_literals, literals_only_call, combined_file,
  region1_is_pinned, region1_table_in_place, fast_unwind, tables_as_generated, release_in_time, torque_block_rules,
  hook_gate.bounds, hook_gate.checked_ranges, hook_gate.limits_in_source, hook_gate.one_way_in,
)


def main():
  b, refused = Build(os.path.abspath(sys.argv[1])), 0
  for check in CHECKS:
    try:
      note = check(b)
      print(f"  ok       {check.__name__}" + (f": {note}" if note else ""))
    except (Refused, CR.CaveRegionError) as e:
      refused += 1
      print(f"  REFUSED  {check.__name__}: {e}")
    except Exception as e:                       # a check that cannot finish has not passed
      refused += 1
      print(f"  REFUSED  {check.__name__}: the check itself failed, {type(e).__name__}: {e}")
  if refused:
    if os.path.exists(b.path("regions.json")):
      os.remove(b.path("regions.json"))
    sys.exit(f"{refused} of {len(CHECKS)} checks refuse this build")
  print(f"all {len(CHECKS)} checks passed")


if __name__ == "__main__":
  main()
