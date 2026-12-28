"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Reads the files of one firmware build for the checks: generated constants, symbols, code bytes, sources, ELF sections.
"""
import json
import os
import re
import struct


class Refused(Exception):
  """A check found something that must not go into an EPS. The text says what."""


def need(ok, message):
  if not ok:
    raise Refused(message)


class Elf:
  """The sections and loaded segments of a 32-bit big-endian ELF file."""

  def __init__(self, path):
    self.data = b = open(path, "rb").read()
    phoff, shoff = struct.unpack_from(">II", b, 0x1C)
    phsize, phnum, shsize, shnum, names_at = struct.unpack_from(">5H", b, 0x2A)
    rows = [struct.unpack_from(">6I", b, shoff + k * shsize) for k in range(shnum)]
    name = lambda at: b[rows[names_at][4] + at:].split(b"\0", 1)[0].decode()   # noqa: E731
    self.sections = {name(r[0]): (r[3], r[4], r[5]) for r in rows}             # name: (address, offset in the file, size)
    segments = [struct.unpack_from(">6I", b, phoff + k * phsize) for k in range(phnum)]
    self.loaded = [(p[2], p[2] + p[5]) for p in segments if p[0] == 1]         # PT_LOAD: (from, to)

  def image(self, *names):
    """The bytes of these sections from the lowest address to the highest, 0xFF between them. Absent ones are skipped."""
    parts = [self.sections[n] for n in names if n in self.sections and self.sections[n][2]]
    lo = min(addr for addr, _, _ in parts)
    out = bytearray(b"\xff" * (max(addr + size for addr, _, size in parts) - lo))
    for addr, at, size in parts:
      out[addr - lo:addr - lo + size] = self.data[at:at + size]
    return bytes(out)


class Build:
  """One build folder (build.sh's OUTDIR)."""

  def __init__(self, folder):
    self.folder = folder
    self.header = self.text("src/gen_consts.h")

  def path(self, name):
    return os.path.join(self.folder, name)

  def read(self, name):
    return open(self.path(name), "rb").read()

  def text(self, name):
    return open(self.path(name)).read()

  def json(self, name):
    return json.loads(self.text(name))

  # ---- gen_consts.h ----
  def define(self, name):
    """The value of a #define."""
    m = re.search(rf"^#define {name}\s+(\S+)", self.header, re.M)
    need(m, f"gen_consts.h has no {name}")
    return int(m.group(1), 0)

  def table(self, name):
    """The numbers of a #define that is a list in braces."""
    m = re.search(rf"^#define {name}\s+\{{([^}}]*)\}}", self.header, re.M)
    need(m, f"gen_consts.h has no table {name}")
    return [int(x, 0) for x in m.group(1).split(",")]

  def block_rules(self):
    """CAL6_RULES_INIT, the allowed range of each word of the raised-torque block: [(first, span)]."""
    text = re.search(r"#define CAL6_RULES_INIT \{(.*?)\n\}", self.header, re.S).group(1)
    return [(int(a, 0), int(b, 0)) for a, b in re.findall(r"\{(0x[0-9A-F]+)u, (0x[0-9A-F]+)u\}", text)]

  # ---- symbols and sources ----
  def symbols(self, nm_file, kinds="tTrR"):
    """{name: address} from a symbol list (nm). kinds: tT functions, rR constants, A addresses taken from another link."""
    rows = (line.split() for line in self.text(nm_file).splitlines())
    return {r[2]: int(r[0], 16) for r in rows if len(r) == 3 and r[1] in kinds}

  def source(self, name):
    """A C file as it was compiled, on one line, without comments."""
    t = re.sub(r"/\*.*?\*/", " ", self.text(f"src/{name}"), flags=re.S)
    return re.sub(r"\s+", " ", re.sub(r"//[^\n]*", " ", t))
