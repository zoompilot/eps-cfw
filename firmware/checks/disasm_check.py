"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

(Copied unchanged in logic from toolchain/disasm_check.py for WP6.) Independent disassembly check of a cave build: every byte of cave.bin is decoded by Capstone (SH-2A, big endian,
no FPU) and compared instruction by instruction with sh-elf-objdump's listing of cave.elf.

usage: <capstone venv>/bin/python -I disasm_check.py OUTDIR
Needs capstone 6 (CS_ARCH_SH). Literal-pool words (targets of mov.l/mov.w @(disp,pc) in objdump's listing) are
compared as data values, not as instructions. Known Capstone gap, handled explicitly: movi20 prints its 20-bit
immediate without sign extension (stock 0x4A5AA 04f08001 is movi20 #-32767; Capstone prints #1015809).

Revision 2.5 (two entries, gen/entries.py): also checks that every entry symbol sits at its fixed address, and that
each call_return entry (the seed entry, entry_engage.S) restores exactly what it saved: its stack pops, read from the
decoded instructions, are its pushes in reverse order (PR, MACH, MACL, r11 ...), with no other change to r15 between
the first push and the rts, and the rts comes last.
"""
import os
import re
import subprocess
import sys

import capstone as cs

BASE = 0x4BB00


def nums(s):
  return [int(t, 0) for t in re.findall(r"-?0x[0-9a-f]+|-?\d+", s)]


def regs(s):
  return re.findall(r"r\d+|pr|gbr|mach|macl|sr|vbr|tbr|@|\(|\)|\+|-(?=r)", s)


def norm(m, ops):
  ops = re.sub(r"<[^>]*>", "", ops.split("!")[0]).strip().replace(" ", "").lower()
  # objdump prints pc-relative targets as bare hex ("4bb08,r3", "bra 4bb50"); make them 0x-prefixed like capstone
  ops = re.sub(r"(?:(?<=^)|(?<=,))([0-9a-f]+)(?=,|$)", lambda mm: "0x" + mm.group(1) if not mm.group(1).isdigit() or len(mm.group(1)) > 3 else mm.group(1), ops)
  m = m.strip().lower()
  m = {"bt.s": "bt/s", "bf.s": "bf/s"}.get(m, m)   # binutils and Renesas/Capstone spellings of the same opcode
  return m, ops


def parse_objdump(path):
  return parse_objdump_text(open(path).read())


def parse_objdump_text(txt):
  ins = []
  for line in txt.splitlines():
    mm = re.match(r"\s*([0-9a-f]+):\t((?:[0-9a-f]{2} )+)\s*\t(\S+)\s*(.*)$", line.rstrip("\n"))
    if not mm: continue
    a = int(mm.group(1), 16); raw = bytes.fromhex(mm.group(2).replace(" ", ""))
    ins.append((a, raw, mm.group(3), mm.group(4)))
  return ins


def imm_eq(m, oa, ca):
  """movi20: compare the immediate modulo 2**20 (Capstone does not sign-extend)."""
  if m != "movi20": return False
  x = re.match(r"#(-?\w+),(r\d+)", oa); y = re.match(r"#(-?\w+),(r\d+)", ca)
  return bool(x and y) and x.group(2) == y.group(2) and (int(x.group(1), 0) - int(y.group(1), 0)) % (1 << 20) == 0


def compare(blob, base, od, elf, ro, md):
  """Every byte of blob (loaded at base) decoded by Capstone and compared with objdump's listing od of elf; ro = the
  .rodata span ({"lo", "n"} or {}), compared as data. Returns (rows, bad, covered, byaddr, pool)."""
  # literal pool addresses from objdump's pc-relative loads ("mov.l 4bb08 <sym+0x8>,r3")
  # Revision 2.6.0: a load objdump decoded from inside a literal pool word is data, not code (the 2.6.0 cave's literal
  # 0x0004d390 at 0x4db94 decodes at 0x4db96 as "mov.l 0x4ddd8,r3", which made the real code at 0x4ddd8 a "pool").
  # Its target is not a pool entry: the pool is taken to its fixpoint over loads that do not sit inside a pool word.
  # Stricter, not looser: such a target is then compared as instructions; every real pool word stays one.
  loads = []
  for a, raw, m, ops in od:
    mm = re.match(r"(mov\.[lw])\s+([0-9a-f]+)\s*(?:<[^>]*>)?,", m + " " + ops)
    if mm: loads.append((a, int(mm.group(2), 16), 4 if mm.group(1) == "mov.l" else 2))
  pool = {t: n for a, t, n in loads}
  while True:
    inside = {p + i for p, n in pool.items() for i in range(n)}
    nxt = {}
    for a, t, n in loads:
      if a not in inside:
        nxt[t] = n
    if nxt == pool:
      break
    pool = nxt
  byaddr = {a: (raw, m, ops) for a, raw, m, ops in od}
  # WP6 rev 2.2: GCC switch tables ("mova T,r0 ... mov.w @(r0,rX),rX ; braf rX"): T holds N+1 .word offsets, N from the
  # bound test "mov #N,r1 ; cmp/hi r1,rX" just before. Compared as data; each entry must land on an objdump insn.
  jtab = {}
  for i, (a, raw, m, ops) in enumerate(od):
    if m == "mova" and any(od[j][2] == "braf" for j in range(i + 1, min(i + 6, len(od)))):
      t = int(re.match(r"([0-9a-f]+)", ops).group(1), 16)
      bound = None
      for j in range(i - 1, max(i - 6, 0), -1):
        if od[j][2] == "cmp/hi":
          rb = od[j][3].split(",")[0]
          for k in range(j - 1, max(j - 4, 0), -1):
            mm = re.match(r"#(\d+)," + rb + "$", od[k][3])
            if od[k][2] == "mov" and mm:
              bound = int(mm.group(1)); break
          break
      braf_at = next(od[j][0] for j in range(i + 1, min(i + 6, len(od))) if od[j][2] == "braf")
      if bound is not None:
        for e in range(bound + 1):
          jtab[t + 2 * e] = braf_at + 4
  objdump = os.path.join(os.environ.get("SH_TC") or sys.exit("set SH_TC"),
                         "bin", "sh-elf-objdump")
  covered = bytearray(len(blob))
  rows, bad = [], 0
  a = base
  while a < base + len(blob):
    off = a - base
    if ro and ro["lo"] <= a < ro["lo"] + ro["n"]:
      n = ro["lo"] + ro["n"] - a
      rows.append(f"{a:#07x} {blob[off:off + n].hex()} DATA .rodata ({n} bytes)")
      covered[off:off + n] = b"\1" * n; a += n; continue
    if a in jtab:
      off16 = int.from_bytes(blob[off:off + 2], "big", signed=True)
      tgt = jtab[a] + off16
      ok = tgt in byaddr and base <= tgt < base + len(blob)
      rows.append(f"{a:#07x} {blob[off:off + 2].hex():10s} DATA .word {off16:+d} (switch table, target {tgt:#x} "
                  f"{'is an instruction' if ok else 'NOT AN INSTRUCTION'})")
      bad += not ok
      covered[off:off + 2] = b"\1\1"; a += 2; continue
    if a in pool:
      n = pool[a]; val = int.from_bytes(blob[off:off + n], "big")
      rows.append(f"{a:#07x} {blob[off:off + n].hex():10s} DATA .{'long' if n == 4 else 'word'} {val:#x} (literal pool)")
      covered[off:off + n] = b"\1" * n; a += n; continue
    if blob[off:off + 2] == b"\xff\xff":
      rows.append(f"{a:#07x} ffff       PAD (erased, not executed)"); covered[off:off + 2] = b"\1\1"; a += 2; continue
    if a not in byaddr:
      # objdump fell out of step after data it decoded as a 32-bit insn: ask it again from this address
      txt = subprocess.run([objdump, "-d", "-z", f"--start-address={a:#x}", f"--stop-address={a + 4:#x}", elf],
                           capture_output=True, text=True).stdout
      for b_, raw_, m_, ops_ in parse_objdump_text(txt): byaddr.setdefault(b_, (raw_, m_, ops_))
    if a not in byaddr:
      rows.append(f"{a:#07x} NO OBJDUMP LINE"); bad += 1; a += 2; continue
    raw, m, ops = byaddr[a]
    if blob[off:off + len(raw)] != raw:
      rows.append(f"{a:#07x} BYTES MISMATCH objdump {raw.hex()} blob {blob[off:off + len(raw)].hex()}"); bad += 1; a += 2; continue
    ci = next(md.disasm(blob[off:off + 4], a, 1), None)
    if ci is None:
      rows.append(f"{a:#07x} {raw.hex():10s} MISMATCH objdump '{m} {ops}' capstone: none"); bad += 1; a += len(raw); continue
    if ci.size != len(raw):
      rows.append(f"{a:#07x} SIZE MISMATCH objdump {len(raw)} capstone {ci.size}"); bad += 1; a += 2; continue
    om, oo = norm(m, ops); cm, co = norm(ci.mnemonic, ci.op_str)
    same = (om, oo) == (cm, co) or (om == cm and imm_eq(om, oo, co))
    if not same:
      same = om == cm and nums(oo) == nums(co) and regs(oo) == regs(co)
    rows.append(f"{a:#07x} {raw.hex():10s} {'ok ' if same else 'MISMATCH'} objdump '{om} {oo}'  capstone '{cm} {co}'")
    if not same: bad += 1
    covered[off:off + len(raw)] = b"\1" * len(raw); a += len(raw)
  return rows, bad, covered, byaddr, pool


def rodata_of(sections_lines, name=r"\.rodata"):
  """WP6: .rodata (constant tables, e.g. page_seq) is data, compared as bytes against the ELF section, not decoded."""
  ro = {}
  for line in sections_lines:
    mm = re.search(name + r"\s+PROGBITS\s+([0-9a-f]+)\s+[0-9a-f]+\s+([0-9a-f]+)", line)
    if mm: ro = {"lo": int(mm.group(1), 16), "n": int(mm.group(2), 16)}
  return ro


def main():
  out = sys.argv[1]
  blob = open(os.path.join(out, "cave.bin"), "rb").read()
  od = parse_objdump(os.path.join(out, "cave.dis"))
  md = cs.Cs(cs.CS_ARCH_SH, cs.CS_MODE_SH2A | cs.CS_MODE_BIG_ENDIAN)
  ro = rodata_of(open(os.path.join(out, "cave.sections")))
  rows, bad, covered, byaddr, pool = compare(blob, BASE, od, os.path.join(out, "cave.elf"), ro, md)
  # V5.3: region 2 (cave2.bin at regions.json's r2 org, listed in cave2.dis from cave2.elf) gets the same comparison
  # V6: so does every further region regions.json declares (region 3: cave3.bin / cave3.dis / cave3.elf at the r3
  # org); a cave3.bin the build does not declare, or a declared region 3 under a spec without REV6, is refused.
  # was: region 2 only (exactly one r2 row, nothing for r3)
  r2 = os.path.join(out, "cave2.bin")
  n2 = 0
  ext = []                        # V6: (n, org, name) of each region after region 2 that was compared
  if os.path.exists(os.path.join(out, "cave3.bin")) and not os.path.exists(r2):
    sys.exit(f"{out} has cave3.bin without cave2.bin")
  if os.path.exists(r2):
    import hashlib
    import json
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import cave_regions as CR     # the layout constants only (no consts import; V6: consts for region 3 only)
    doc = json.load(open(os.path.join(out, "regions.json")))
    rj = [g for g in doc["regions"] if g["name"] == "r2"]
    blob2 = open(r2, "rb").read()
    if len(rj) != 1 or rj[0]["org"] != CR.R2_ORG or rj[0]["sha256"] != hashlib.sha256(blob2).hexdigest():
      sys.exit(f"regions.json r2 {rj} does not name cave2.bin at {CR.R2_ORG:#x}")
    org2 = rj[0]["org"]
    n2 = len(blob2)
    tc = os.environ.get("SH_TC") or sys.exit("set SH_TC")
    sec2 = subprocess.run([os.path.join(tc, "bin", "sh-elf-readelf"), "-S", "-W", os.path.join(out, "cave2.elf")],
                          capture_output=True, text=True, check=True).stdout.splitlines()
    rows2, bad2, cov2, _, _ = compare(blob2, org2, parse_objdump(os.path.join(out, "cave2.dis")),
                                      os.path.join(out, "cave2.elf"), rodata_of(sec2, r"\.rodata\w*"), md)
    rows += [f"region 2 ({n2} bytes at {org2:#x}, cave2.dis):"] + rows2
    bad += bad2
    unc2 = [org2 + i for i, c in enumerate(cov2) if not c and blob2[i] != 0xFF]
    if unc2:
      rows.append(f"region 2 bytes not covered by any compared instruction/data: {[hex(u) for u in unc2[:20]]}"); bad += 1
    # V6: the regions after region 2. A region-3 row needs the spec (cave_regions.extra_regions refuses it without
    # REV6); an r2-only regions.json needs none, as before
    names = [g.get("name") for g in doc["regions"]]
    if os.path.exists(os.path.join(out, "cave3.bin")) and "r3" not in names:
      sys.exit(f"{out} has cave3.bin but regions.json declares {names}: region 3 would go unchecked")
    if names[2:]:
      if os.environ.get("EPS_SPEC_DIR"):
        sys.path.insert(0, os.environ["EPS_SPEC_DIR"])
      try:
        rows_x = CR.extra_regions(doc, None)
      except (CR.CaveRegionError, ImportError) as e:
        sys.exit(f"regions.json {names}: {e}")
      for e in rows_x[1:]:
        g = next(g for g in doc["regions"] if g["name"] == e["name"])
        p = os.path.join(out, e["file"] or "")
        stem = (e["file"] or "")[:-4]
        if not (e["file"] or "").endswith(".bin") or not all(os.path.isfile(os.path.join(out, stem + x))
                                                             for x in (".bin", ".dis", ".elf")):
          sys.exit(f"regions.json {e['name']} ({e['file']}): its .bin / .dis / .elf is missing")
        blob_x = open(p, "rb").read()
        if g.get("sha256") != hashlib.sha256(blob_x).hexdigest() or len(blob_x) != e["length"]:
          sys.exit(f"regions.json {e['name']} does not name {e['file']} ({len(blob_x)} bytes) at {e['org']:#x}")
        sec_x = subprocess.run([os.path.join(tc, "bin", "sh-elf-readelf"), "-S", "-W", os.path.join(out, stem + ".elf")],
                               capture_output=True, text=True, check=True).stdout.splitlines()
        rows_r, bad_r, cov_r, _, _ = compare(blob_x, e["org"], parse_objdump(os.path.join(out, stem + ".dis")),
                                             os.path.join(out, stem + ".elf"), rodata_of(sec_x, r"\.rodata\w*"), md)
        k = e["name"][1:]
        rows += [f"region {k} ({len(blob_x)} bytes at {e['org']:#x}, {stem}.dis):"] + rows_r
        bad += bad_r
        unc_r = [e["org"] + i for i, c in enumerate(cov_r) if not c and blob_x[i] != 0xFF]
        if unc_r:
          rows.append(f"region {k} bytes not covered by any compared instruction/data: {[hex(u) for u in unc_r[:20]]}")
          bad += 1
        ext.append((len(blob_x), e["org"], k))
  # revision 2.5: entries at their addresses; call_return entries restore what they saved
  sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "gen"))
  import entries as ENT
  nm = {}
  for line in open(os.path.join(out, "cave.nm")):
    p_ = line.split()
    if len(p_) == 3:
      nm[p_[2]] = int(p_[0], 16)
  syms = sorted((v, k) for k, v in nm.items() if BASE <= v < BASE + len(blob))

  class _C:                       # entries() needs only these constants; read them from gen_consts.h of the build
    pass
  cc = _C()
  for line in open(os.path.join(out, "src", "gen_consts.h")):
    mm = re.match(r"#define\s+(\w+)\s+(0x[0-9A-Fa-f]+|\d+)\b", line)
    if mm:
      setattr(cc, mm.group(1), int(mm.group(2), 0))
  cc.LKAS_OUTPUT = 0x4A43A
  cc.ALLOWED_STOCK_WRITES, cc.ALLOWED_SEED_STOCK_WRITES = {}, {}
  for e in ENT.entries(cc):
    at = nm.get(e["symbol"])
    ok = at == e["org"]
    rows.append(f"entry {e['name']}: {e['symbol']} at {at if at is None else hex(at)}, want {e['org']:#x} "
                f"{'ok' if ok else 'MISMATCH'}")
    bad += not ok
    if e["kind"] != "call_return" or not ok:
      continue
    end = next((v for v, k in syms if v > at), BASE + len(blob))
    ins = [(a_, byaddr[a_][1], byaddr[a_][2]) for a_ in sorted(byaddr) if at <= a_ < end and a_ not in pool]
    push, pop, other_sp, last = [], [], [], None
    for a_, m_, o_ in ins:
      o_ = o_.replace(" ", "")
      mp = re.match(r"(?:sts\.l(pr|mach|macl),@-r15|(r\d+),@-r15)$", (m_ if m_ == "sts.l" else "") + o_) if m_ in ("sts.l", "mov.l") else None
      mq = re.match(r"@r15\+,(pr|mach|macl|r\d+)$", o_) if m_ in ("lds.l", "mov.l") else None
      if mp:
        push.append(mp.group(1) or mp.group(2))
      elif mq:
        pop.append(mq.group(1))
      elif re.search(r",r15$", o_) or (m_ == "add" and o_.endswith("r15")):
        other_sp.append(f"{a_:#x} {m_} {o_}")
      if m_ in ("rts", "rts/n"):
        last = a_
    ok2 = pop == push[::-1] and not other_sp and last is not None
    rows.append(f"entry {e['name']}: saves {push}, restores {pop}, other r15 changes {other_sp}, rts at "
                f"{last if last is None else hex(last)} {'ok' if ok2 else 'MISMATCH (not a balanced save/restore)'}")
    bad += not ok2
  unc = [BASE + i for i, c in enumerate(covered) if not c and blob[i] != 0xFF]
  if unc:
    rows.append(f"bytes not covered by any compared instruction/data: {[hex(u) for u in unc[:20]]}"); bad += 1
  report = os.path.join(out, "disasm_check.txt")
  more = "".join(f" + {n} bytes in region {k}" for n, _, k in ext)   # V6: region 3 ("" for a V5.3 build)
  with open(report, "w") as f:
    f.write(f"capstone {cs.__version__} CS_ARCH_SH CS_MODE_SH2A|CS_MODE_BIG_ENDIAN (no SHFPU) vs {os.path.basename(out)}/cave.dis\n")
    f.write("\n".join(rows) + "\n")
    f.write(f"RESULT: {len(blob)} bytes{f' + {n2} bytes in region 2' if n2 else ''}{more}, {bad} mismatches\n")
  print("\n".join(rows))
  print(f"RESULT: {len(blob)} bytes{f' + {n2} bytes in region 2' if n2 else ''}{more}, {bad} mismatches -> {report}")
  sys.exit(1 if bad else 0)


if __name__ == "__main__":
  main()
