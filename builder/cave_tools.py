"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 4, second opinions on the compiled code from programs that share nothing with the builder's own decoder: the
SuperH binutils (objcopy, objdump), firmware/checks/addresses.py, and firmware/checks/disasm_check.py, which compares
the Capstone disassembler with objdump.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

from check_log import sha
from scan_cache import cached
from stock_image import CR, TAIL_SECTION

HERE = os.path.dirname(os.path.abspath(__file__))
CHECKS_DIR = os.path.join(os.path.dirname(HERE), "firmware", "checks")
TMP_ROOT = os.path.join(HERE, "out", "tmp")              # work folders, removed after use
TOOLS = ("objdump", "objcopy", "readelf", "nm")
SHF_ALLOC, SHF_EXECINSTR = 2, 4


def file_sha(path):
  with open(path, "rb") as f:
    return sha(f.read())


def pick(names):
  """objcopy / objdump options that select these sections."""
  return [x for n in sorted(names) for x in ("-j", n)]


class ToolRun:
  """What the external programs said about one set of files."""

  def __init__(self, files, src_dir, toolchain, capstone, spec_dir, sections):
    os.makedirs(TMP_ROOT, exist_ok=True)
    self.work, self.prefix = tempfile.mkdtemp(prefix="cave_", dir=TMP_ROOT), os.path.join(toolchain, "bin", "sh-elf-")
    try:
      for name, data in files.items():
        with open(os.path.join(self.work, name), "wb") as f:
          f.write(data)
      if os.path.isdir(src_dir):
        shutil.copytree(src_dir, os.path.join(self.work, "src"))
      self.region1 = self.objcopy("cave.elf", pick([".text", ".rodata", TAIL_SECTION]))
      self.region2 = self.objcopy("cave2.elf", ["-R", CR.R4_SECTION]), self.objcopy("cave.elf", pick(sections["whole2"]))
      self.region3 = self.objcopy("cave3.elf", pick(sections["own3"])), self.objcopy("cave.elf", pick(sections["whole3"]))
      self.region4 = tuple(self.objcopy(f, pick([CR.R4_SECTION])) for f in ("cave2.elf", "cave.elf"))
      self.tail = self.objcopy("cave3.elf", pick([TAIL_SECTION]))
      # The check scripts find each region's files by one naming scheme. Region 4 is linked in cave2.elf.
      shutil.copyfile(os.path.join(self.work, "cave2.elf"), os.path.join(self.work, "cave4.elf"))
      self.listing = self.tool("cave.dis", "objdump", "-d", "-z", "cave.elf")
      self.tool("cave2.dis", "objdump", "-d", "-z", *pick(sections["code2"]), "cave2.elf")
      self.tool("cave3.dis", "objdump", "-d", "-z", *pick(sections["code3"]), "cave3.elf")
      self.tool("cave4.dis", "objdump", "-d", "-z", *pick([CR.R4_SECTION]), "cave4.elf")
      self.tool("cave.sections", "readelf", "-S", "-W", "cave.elf")
      self.tool("cave.nm", "nm", "-n", "cave.elf")
      env = dict(os.environ, SH_TC=toolchain, PYTHONDONTWRITEBYTECODE="1", EPS_SPEC_DIR=spec_dir)
      self.addresses = self.script(sys.executable, "addresses.py", env)
      path = os.path.join(self.work, "addresses.txt")
      self.addresses_txt = open(path).read() if os.path.isfile(path) else ""
      self.capstone = self.script(capstone, "disasm_check.py", env) if capstone else None
      self.versions = {"objdump": self.tool(None, "objdump", "--version").splitlines()[0],
                       **{f: file_sha(os.path.join(CHECKS_DIR, f)) for f in ("addresses.py", "disasm_check.py")}}
    finally:
      shutil.rmtree(self.work, ignore_errors=True)

  def objcopy(self, elf, options):
    out = os.path.join(self.work, "regenerated.bin")
    subprocess.run([self.prefix + "objcopy", "-O", "binary", *options, "--gap-fill", "0xff", elf, out], check=True,
                   cwd=self.work)
    with open(out, "rb") as f:
      return f.read()

  def tool(self, save_as, name, *args):
    text = subprocess.run([self.prefix + name, *args], check=True, cwd=self.work, capture_output=True, text=True).stdout
    if save_as:
      with open(os.path.join(self.work, save_as), "w") as f:
        f.write(text)
    return text

  def script(self, python, name, env):
    """(exit code, last line printed, end of the error output) of a script of firmware/checks."""
    r = subprocess.run([python, "-I", os.path.join(CHECKS_DIR, name), self.work], capture_output=True, text=True, env=env)
    return r.returncode, (r.stdout.strip().splitlines() or ["(no output)"])[-1], r.stderr[-400:]


class CaveTools:
  def cave_tool_checks(self):
    a, d = self.a, self.a.cave_dir
    for tool in TOOLS:
      path = os.path.join(a.toolchain, "bin", "sh-elf-" + tool)
      if not os.path.isfile(path):
        self.fail("4.17", "the SuperH binutils are installed (SH_TC)", f"missing {path}")
    if a.capstone_python and not os.path.isfile(a.capstone_python):
      self.fail("4.19", "the Python with Capstone is installed (EPS_CAPSTONE_PY)", a.capstone_python)
    # addresses.py wants every call literal under "literals"; the firmware build lists the tail's one apart
    regions = dict(self.regions_json, literals={**self.regions_json["literals"], **self.regions_json["tail_literals"]})
    files = {"cave.bin": self.cave_blob, "cave.elf": self.cave_elf_bytes, "cave2.bin": self.r2.blob,
             "cave2.elf": self.r2.elf_bytes,
             "cave3.bin": self.r3.blob, "cave3.elf": self.r3.elf_bytes, "cave4.bin": self.r4.blob,
             "regions.json": json.dumps(regions).encode()}
    having = lambda r, flag, other: tuple(n for n, s in r.elf["sections"].items() if s[4] & flag and s[1] and n != other)
    sections = {"whole2": tuple(self.cave_r2_secs), "whole3": tuple(self.cave_r3_secs),
                "own3": having(self.r3, SHF_ALLOC, TAIL_SECTION),
                "code2": having(self.r2, SHF_EXECINSTR, CR.R4_SECTION),
                "code3": having(self.r3, SHF_EXECINSTR, TAIL_SECTION)}
    src = os.path.join(d, "src")
    read = [os.path.join(p, f) for p, _, fs in os.walk(src) for f in sorted(fs)]
    read += [os.path.join(CHECKS_DIR, f) for f in ("addresses.py", "disasm_check.py")] + [CR.__file__]
    key = ("tools", a.toolchain, a.capstone_python, self.spec_dir, tuple(self.spec_files.items()),
           tuple(sections.items()),
           tuple((n, sha(b)) for n, b in files.items()), tuple((f, file_sha(f)) for f in read))
    run = cached(key, lambda: ToolRun(files, src, a.toolchain, a.capstone_python, self.spec_dir, sections))
    self.tool_versions, self.addresses_txt = run.versions, run.addresses_txt

    def same(cid, name, *pairs):
      self.need(all(got == want for got, want in pairs), cid, name,
                "; ".join(f"{len(g)} bytes, sha256 {sha(g)}" for g, _ in pairs),
                "; ".join(sha(w) for _, w in pairs[:2]))
    same("4.17d", "objcopy of cave2.elf and cave.elf gives cave4.bin", *((g, self.r4.blob) for g in run.region4))
    same("4.17", "objcopy of cave.elf gives cave.bin; of cave2.elf and cave.elf, cave2.bin",
         (run.region1, self.cave_blob),
         *((g, self.r2.blob) for g in run.region2))
    same("4.17t", "objcopy of cave3.elf gives region 1's tail", (run.tail, self.tail_blob()))
    same("4.17c", "objcopy of cave3.elf and cave.elf gives cave3.bin", *((g, self.r3.blob) for g in run.region3))
    self.objdump_cross_check(run.listing)
    code, last, err = run.addresses
    self.need(code == 0 and last.endswith("none") and "GBR uses: none" in run.addresses_txt, "4.18",
              "addresses.py finds no address outside its lists and no use of GBR", f"exit {code}: {last} {err}", "none")
    if run.capstone is None:
      self.skip("4.19", "disasm_check.py: Capstone and objdump agree", "no EPS_CAPSTONE_PY")
    else:
      code, last, err = run.capstone
      self.need(code == 0 and " 0 mismatches" in last, "4.19", "disasm_check.py: Capstone and objdump agree",
                f"exit {code}: {last} {err}", last.split(" -> ")[0])

  def objdump_cross_check(self, listing):
    """4.23: every instruction our decoder found is an objdump line of the same length at the same address. objdump also
    disassembles data: each line we did not take as an instruction must lie in a literal pool or a switch table."""
    r, lines = self.decode, {}
    for m in re.finditer(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{2} )+)", listing, re.M):
      lines[int(m.group(1), 16)] = len(m.group(2).split())
    data = set()
    for at, (size, _) in r["pools"].items():
      data |= set(range(at, at + size))
    for at, (size, _, _) in r["tables"].items():
      data |= set(range(at, at + size))
    bad = [hex(a) for a, (_, _, n) in r["insns"].items() if lines.get(a) != n]
    extra = [hex(a) for a in lines if (self.text[0] <= a < self.text[1] or self.tail[0] <= a < self.tail[1])
             and a not in r["insns"] and a not in data]
    self.need(not bad and not extra, "4.23", "our decoder and objdump find the same instructions",
              f"start or length differs at {bad[:8]}; unexplained objdump lines {extra[:8]}",
              f"{len(r['insns'])} instructions agree")
