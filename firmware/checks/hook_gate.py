"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

mul_shr14_env (raised_torque.c) turns the demand x, in units u, into a slot value: x x ginv >> 14, less where the angle
envelope cuts it by the factor f. It works with 32 bits, so |x| x ginv and the cut product m x f have to stay below 2^32.
It does not check this itself. These four checks refuse a build in which something that guarantees it is gone:

  bounds            the largest |x| and the largest ginv that the calibration's ranges allow fit
  checked_ranges    the two calibration words behind those limits (g_min, d_max) are checked on every tick
  limits_in_source  ginv is written only by g_ok, which checks it, and the limit dlim only by the functions known here;
                    stage_output limits x to dlim right before the call
  one_way_in        mul_shr14_env is reached only through stage_output, that only through steer, and steer only when
                    stage_gate has accepted the tick, for which g_ok has to pass

The source is compared as text. If you reword one of these statements in C, change it here too, after making sure that it
still says the same.
"""
import re
import struct

from build_output import need

SOURCES = ("controller.c", "safety_checks.c", "raised_torque.c")
CALL_WORD = 0x4DE68                    # stage_output's word that names mul_shr14_env


def _ranges(b):
  """{word: (row number, lowest value)} from CAL_ROWS_INIT."""
  rows = re.finditer(r"^  \{(-?\d+), \d+u, 0x[0-9A-F]+, \d+, \d+\},\s+/\* (\w+):", b.header, re.M)
  return {m.group(2): (i, int(m.group(1))) for i, m in enumerate(rows)}


def _body(source, name):
  """The text of a function's definition."""
  m = re.search(rf"\b{name}\([^(){{}};]*\) \{{", source)
  need(m, f"no definition of {name} found")
  depth, end = 1, m.end()
  while depth:
    depth += {"{": 1, "}": -1}.get(source[end], 0)
    end += 1
  return source[m.start():end]


def _writers(sources, field):
  """[(file, function, value)] of every assignment to a field of a struct."""
  assign = rf"->\s*{field}\s*(?:=(?!=)|\+=|-=|\*=|\|=|&=|\^=|<<=|>>=|\+\+|--)\s*([^;]*);"
  out = []
  for file, text in sources.items():
    for m in re.finditer(assign, text):
      functions = [n for n in re.findall(r"\b([a-z_][a-z_0-9]*)\([^(){};]*\) \{", text[:m.start()])
                   if n not in ("if", "for", "while", "switch")]
      out.append((file, functions[-1], m.group(1).strip()))
  return out


def _has(function, text, statement):
  need(statement in text, f"{function} no longer contains: {statement}")


def bounds(b):
  """The largest |x| x ginv and m x f stay below 2^32."""
  rows = _ranges(b)
  g_min, x_max = rows["g_min"][1], b.define("D_LIMIT_V6_MAX")
  need(g_min > 0, "g_min may be 0: ginv = 2^24 / G has no limit")
  ginv_max = (1 << b.define("GINV_SHIFT")) // g_min
  need(b.define("SLOT_SHIFT") == 14, "SLOT_SHIFT is not 14, the shift of mul_shr14_env")
  need(1 <= b.define("L_FALLBACK") <= x_max, "L_FALLBACK is outside 1..D_LIMIT_V6_MAX")
  need(rows["d_max"][1] >= 1, "d_max may be below 1")
  need(x_max * ginv_max < 1 << 32, f"|x| x ginv can reach {x_max} x {ginv_max}, over 2^32")
  need(((x_max * ginv_max) >> 14) * 65535 < 1 << 32, "m x f can exceed 2^32")
  return f"|x| <= {x_max}, ginv <= {ginv_max}"


def checked_ranges(b):
  """g_min and d_max are among the words that stage_scrub checks on every tick, before stage_gate."""
  rows, every_tick = _ranges(b), b.table("IO_ROWS_INIT")
  for name in ("g_min", "d_max"):
    need(rows[name][0] in every_tick, f"{name} is not checked on every tick (consts.IO_WORDS)")


def limits_in_source(b):
  """ginv and dlim are written only where they are checked, and stage_output limits x before the call."""
  src = {f: b.source(f) for f in SOURCES}
  got = _writers(src, "ginv")
  need(got == [("controller.c", "g_ok", "ginv")], f"ginv is written by {got}, want g_ok alone")
  text = _body(src["controller.c"], "g_ok")
  _has("g_ok", text, "if (!(CAL_S32(CAL_g_min) <= g && g <= CAL_S32(CAL_g_max))) return 0;")
  _has("g_ok", text, "int64_t p = (int64_t)ginv * (int64_t)g; if (g != ST->g_cached || !(0 <= p && p <= "
       "((int64_t)1 << GINV_SHIFT) && ((int64_t)1 << GINV_SHIFT) < p + g)) { ginv = recip24(g);")

  got = _writers(src, "dlim")
  need(got == [("controller.c", "snapshot", "0"), ("controller.c", "d_limit", "imin(d_max, lim)"),
               ("safety_checks.c", "d_limit_v6", "dl")],
       f"dlim is written by {got}, want snapshot, d_limit and d_limit_v6")
  text = _body(src["safety_checks.c"], "d_limit_v6")
  _has("d_limit_v6", text, "int32_t own = 1 <= L && L <= (int32_t)(lw & 0xFFFFu);")
  _has("d_limit_v6", text, "if (!own) L = D_LIMIT_V6_MAX;")
  _has("d_limit_v6", text, "if (raised && own && ST->rl_hi >= 0 && v < (int32_t)(lw >> 16))")
  _has("d_limit_v6", text, "int32_t m = imin(CAL_S32(CAL_d_max), imax(row6(row, v), STK_FLOOR));")
  _has("d_limit_v6", text, "int32_t dl = imin(m, L);")
  need(len(re.findall(r"\bdl = ", text)) == 1, "d_limit_v6 sets dl more than once")

  _has("stage_output", _body(src["controller.c"], "stage_output"),
       "x = ssat(x, in->dlim); int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);")


def one_way_in(b):
  """mul_shr14_env runs only from stage_output, that from steer, and steer only on a tick that stage_gate accepted."""
  src = {f: b.source(f) for f in SOURCES}
  main = src["controller.c"]
  calls = [len(re.findall(r"\bstage_output\(", src[f])) for f in SOURCES]
  need(calls == [2, 0, 0],
       f"stage_output is named {calls} times in {', '.join(SOURCES)}, want its definition and one call in controller.c")
  steer = _body(main, "steer")
  _has("steer", steer, "stage_output(in, d, gain, taper_k, theta_a)")
  need(0 < steer.find("d_limit(in);") < steer.find("stage_output("), "steer calls stage_output before d_limit")

  gate = _body(main, "stage_gate")
  _has("stage_gate", gate, "if (ST->cal_state != 1 || !g_ok(in)) return R_CAL_INVALID;")
  need(gate.count("return R_STEERING;") == 1 and gate.find("!g_ok(in)") < gate.find("return R_STEERING;"),
       "stage_gate can return R_STEERING without g_ok")
  for file, name in (("safety_checks.c", "fw_tick_body_v53"), ("controller.c", "fw_tick_body")):
    text = _body(src[file], name)
    need(len(re.findall(r"\bsteer\(in, theta_a\)", text)) == 1 and
         re.search(r"if \(reason != R_STEERING\) \{[^{}]*\} else \{[^}]*steer\(in, theta_a\);", text),
         f"{name} runs steer other than for R_STEERING")
  named = sum(len(re.findall(r"\bsteer\(", t)) for t in src.values())
  declared = len(re.findall(r"\bvoid steer\([^)]*\);", main))
  need(named == 3 + declared, "steer has another caller than fw_tick_body and fw_tick_body_v53")

  # the same in the finished code: which words name these two functions?
  regions = [(r["org"], b.read(r["file"])) for r in b.json("regions.json")["regions"]]
  functions = {**b.symbols("cave_r1.nm", "tT"), **b.symbols("cave3.nm", "tT")}

  def words_naming(name):
    want = struct.pack(">I", functions[name])
    return [org + i for org, code in regions for i in range(0, len(code) - 3, 4) if code[i:i + 4] == want]
  got = words_naming("_mul_shr14_env")
  need(got == [CALL_WORD], f"mul_shr14_env is named at {[hex(a) for a in got]}, want {CALL_WORD:#x} alone")
  got, lo = words_naming("_stage_output"), functions["_steer"]
  hi = min(a for a in functions.values() if a > lo)
  need(len(got) == 1 and lo <= got[0] < hi, f"stage_output is named at {[hex(a) for a in got]}, want once, in steer")
