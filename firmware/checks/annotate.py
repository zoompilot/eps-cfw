"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 review aid: for every function of the built cave, in address order, the spec text it implements
(reference_model.py), the C source, and the disassembly of the built binary with state-block field names, stock
input names and calibration entry names resolved in the comments.

usage: python3 annotate.py OUTDIR      (writes OUTDIR/annotated.txt and review/annotated.txt)
Revision 2.5: the seed entry (engage_seed.c, entry_engage.S) against engage_seed.py (class EngageSeed); seed block fields,
0xFFF85C6E, the 0x211 bytes and 0x4B734 are named.
"""
import inspect
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(os.path.dirname(FW), "emulator"))
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import engage_seed as ES  # noqa: E402

SPEC_OF = {"mul_shr0": "mul_shr", "mul_shr8": "mul_shr", "mul_shr14": "mul_shr", "mul_shr16": "mul_shr",
           "imin": None, "imax": None, "snapshot": "load_inputs", "angle_tick": None, "tx_send": None, "cave_entry": None,
           "cal_ok": "Cal.ok",
           # revision 2.5: the seed entry
           "seed_entry": None, "seed_tick": "EngageSeed.tick", "seed_snapshot": "EngageSeed.snapshot",
           "seed_block_ok": "EngageSeed.block_ok", "seed_init_block": "EngageSeed.init_block",
           "seed_body": "EngageSeed._tick", "seed_decide": "EngageSeed.decide", "seed_put": "EngageSeed.put",
           "fw_tick_body": "_fw_tick", "write_permit": "write_permit", "scrub_sum": "_scrub_sum",
           "row_ok": "Cal.words_ok", "word_ok": "Cal.word_ok", "ranges_ok": "Cal.ranges_ok"}
NOTE = {
  "imin": "spec: Python min()", "imax": "spec: Python max()",
  "snapshot": "not a spec method: reads every stock input once at entry (the spec reads Mem, which does not change "
              "during a tick); compare with INPUT_ADDR and the 0x243 struct addresses",
  "angle_tick": "not a spec method: snapshot, fw_tick, tx_send",
  "tx_send": "not a spec method: the transmit of tx_pending (spec stops at tx_pending/tx_fast/tx_slow)",
  "cave_entry": "trampoline, WP1 full shape (toolchain/cave/tramp_full.S)",
  "seed_entry": "revision 2.5 seed trampoline (entry_engage.S): saves PR MACH MACL r11, calls 0x4B734 as stock did, "
                "then seed_tick(r14), restores, rts to 0x48B3C",
  "seed_snapshot": "struct seed_in: engage_seed.SEED_SNAPSHOT, read once at entry",
}


def names():
  m = {}
  for k, (off, kind) in C.STATE_FIELDS.items():
    m[C.STATE_BASE + off] = f"ST.{k}"
  for k, (o, kind, a) in E.TICK_IN.items():
    if a is not None:
      m[a] = f"stock {k}"
  for k, (off, *_rest) in C.CAL_OFFSETS.items():
    m[C.CAL_ADDR + off] = f"cal.{k}"
  for k, (off, kind) in C.SEED_FIELDS.items():          # revision 2.5
    m[C.SEED_BASE + off] = f"SEED.{k}"
    if kind != "u32":
      m[C.SEED_BASE + off + 2] = f"SEED.{k} complement"
  for i, a in enumerate(C.F211):
    m[a] = f"0x211 byte {i}"
  m.update({C.DEB_CTR: "DEB_CTR 0xFFF85C6E (engage counter)", C.SEED_HOOK_STOCK: "0x4B734 (stock su)",
            C.SEED_BASE: "SEED_BASE / SEED.magic"})
  m.update({C.SLOT: "SLOT 0xFFF85094", C.FADE_GAIN: "fade gain", C.FADE_INTEG: "fade integ",
            0x38AA4: "can_transmit", C.LKAS_OUTPUT: "lkas_output", 0xFFF8AB20: "TX buf 0x6B3 (h1)",
            0xFFF8AB28: "TX buf 0x6B2 (h2)", C.STATE_BASE: "STATE_BASE / ST.magic"})
  return m


def c_functions(path):
  src = open(path).read()
  out = {}
  for mm in re.finditer(r"^(?:NOINLINE |static )*[a-z0-9_ ]+\*?\s*\b([a-z_0-9]+)\(([^)]*)\)\s*\{", src, re.M):
    start = mm.start()
    depth, i = 0, mm.end() - 1
    while i < len(src):
      if src[i] == "{":
        depth += 1
      elif src[i] == "}":
        depth -= 1
        if depth == 0:
          break
      i += 1
    out[mm.group(1)] = src[start:i + 1]
  return out


def spec_text(name):
  s = SPEC_OF.get(name, name)
  if s is None:
    return None
  if s.startswith("Cal."):
    return inspect.getsource(getattr(A.Cal, s[4:]))
  if s.startswith("EngageSeed."):                        # revision 2.5
    return inspect.getsource(getattr(ES.EngageSeed, s[11:]))
  if hasattr(A.AngleRef, s):
    return inspect.getsource(getattr(A.AngleRef, s))
  if hasattr(A, s):
    return inspect.getsource(getattr(A, s))
  return None


def main():
  outdir = sys.argv[1]
  nm = names()
  csrc = {}
  for f in ("arith.c", "controller.c", "engage_seed.c"):
    csrc.update(c_functions(os.path.join(outdir, "src", f)))
  dis = open(os.path.join(outdir, "cave.dis")).read().split("\n\n")
  out = [f"WP6 annotated disassembly of {outdir}/cave.elf against spec/reference_model.py", ""]
  for block in dis:
    mf = re.search(r"^([0-9a-f]+) <_?([^>]+)>:", block, re.M)
    if not mf:
      continue
    fn = mf.group(2)
    out.append("=" * 118)
    out.append(f"{fn} @ 0x{int(mf.group(1), 16):05X}   spec: {SPEC_OF.get(fn, fn) or '-'}   {NOTE.get(fn, '')}")
    out.append("=" * 118)
    sp = spec_text(fn)
    if sp:
      out.append("-- spec " + "-" * 110)
      out.extend(sp.rstrip().split("\n"))
    if fn in csrc:
      out.append("-- C " + "-" * 113)
      out.extend(csrc[fn].split("\n"))
    out.append("-- binary " + "-" * 108)
    reg = {}

    def label(v):
      if v in nm:
        return nm[v]
      if C.STATE_BASE <= v < C.STATE_BASE + C.STATE_SIZE:
        return f"ST+{v - C.STATE_BASE:#x}"
      if C.SEED_BASE <= v < C.SEED_BASE + C.SEED_SIZE:
        return f"SEED+{v - C.SEED_BASE:#x}"
      if C.CAL_ADDR <= v < C.CAL_ADDR + C.CAL_LENGTH:
        return f"cal+{v - C.CAL_ADDR:#x}"
      return None
    for line in block.split("\n"):
      if not re.match(r"^\s+[0-9a-f]+:", line):
        continue
      if re.match(r"^\s+[0-9a-f]+:\s+(?:[0-9a-f]{2} )+\s*\tb", line) or re.search(r"\t(jsr|jmp|rts)", line):
        pass
      ann = ""
      mi = re.search(r"movi20\s+#(-?\d+),(r\d+)", line) or re.search(r"mov\.l\s+\S+.*,(r\d+)\s+!\s*([0-9a-f]+)", line)
      md = re.search(r"@\((\d+),(r\d+)\)", line) or re.search(r"@(r\d+)\b(?!\+)", line)
      if md:
        if md.lastindex == 2 and md.group(2) in reg:
          lb = label((reg[md.group(2)] + int(md.group(1))) & 0xFFFFFFFF)
          if lb:
            ann = f"   ; {lb}"
        elif md.lastindex == 1 and md.group(1) in reg:
          lb = label(reg[md.group(1)])
          if lb:
            ann = f"   ; {lb}"
      dst = re.search(r",(r\d+)\s*(?:!|$)", line.split("\t")[-1] if "\t" in line else line)
      if dst and dst.group(1) in reg and not mi:
        reg.pop(dst.group(1), None)
      if mi:
        if mi.re.pattern.startswith("movi20"):
          reg[mi.group(2)] = int(mi.group(1)) & 0xFFFFFFFF
        else:
          reg[mi.group(1)] = int(mi.group(2), 16)
      for mm in re.finditer(r"movi20\s+#(-?\d+)|!\s*([0-9a-f]{5,8})\b", line):
        v = (int(mm.group(1)) if mm.group(1) else int(mm.group(2), 16)) & 0xFFFFFFFF
        if v in nm:
          ann = f"   ; {nm[v]}"
        elif C.STATE_BASE <= v < C.STATE_BASE + C.STATE_SIZE:
          ann = f"   ; ST+{v - C.STATE_BASE:#x}"
        elif C.CAL_ADDR <= v < C.CAL_ADDR + C.CAL_LENGTH:
          ann = f"   ; cal+{v - C.CAL_ADDR:#x}"
      out.append(line.rstrip() + ann)
    out.append("")
  txt = "\n".join(out) + "\n"
  for p in (os.path.join(outdir, "annotated.txt"), os.path.join(HERE, "annotated.txt")):
    open(p, "w").write(txt)
  print(f"{len(dis)} blocks -> {outdir}/annotated.txt, {txt.count(chr(10))} lines")


if __name__ == "__main__":
  main()
