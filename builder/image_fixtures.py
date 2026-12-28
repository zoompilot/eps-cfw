"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Shared by the tests in this folder. Not part of the builder.

Almost every test plants one fault and names the check that must refuse it. There are four ways to plant one:

  refuse(cid, ...)          a whole build, with changed options or a patched spec
  refuse_stock(cid, plant)  a whole build from a changed stock image
  refuse_cave(cid, cave)    step 4 on a CaveCopy, a copy of the firmware build whose files can be changed
  refuse_image(cid, plant)  steps 5 to 8, with a change of the image right after step 6 wrote it

Each one asserts that the refusal starts with the id of the check and that no file was written. The last two start from one
build of the untouched inputs, which is made once in each test process.
"""
import contextlib
import copy
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_image as B  # noqa: E402
import cave_files  # noqa: E402
import inputs_and_sites  # noqa: E402
import release_list  # noqa: E402
from check_log import sha  # noqa: E402
from seals import seal  # noqa: E402

CR, S = B.CR, B.S
CAVE = os.path.join(B.ROOT, "firmware", "out", "cave")
SPEC = os.path.join(B.ROOT, "spec")
OPTIONAL = {"--listing": "EPS_LISTING", "--datarefs": "EPS_DATAREFS", "--fix-checksums": "EPS_FIX_CHECKSUMS",
            "--capstone-python": "EPS_CAPSTONE_PY"}


def optional_input(variable):
  """The path the variable names, "" if it is not set or the file is missing."""
  path = os.environ.get(variable, "")
  return path if os.path.isfile(path) else ""


def missing_input():
  """Why no image can be built here, or None."""
  if not os.path.isfile(B.DEF_STOCK):
    return "EPS_STOCK_IMAGE is not set to a stock image"
  if not os.path.isfile(os.path.join(os.environ.get("SH_TC", ""), "bin", "sh-elf-objcopy")):
    return "SH_TC is not set to the sh-elf binutils"
  if not os.path.isfile(os.path.join(CAVE, "cave4.bin")):
    return "no compiled code in firmware/out/cave (run firmware/build.sh)"
  return None


MISSING = missing_input()
ABSENT = [v for v in OPTIONAL.values() if not optional_input(v)]
needs_all_inputs = unittest.skipIf(ABSENT, f"a car build runs every check, and {', '.join(ABSENT)} is not set")
needs_listings = unittest.skipUnless(optional_input("EPS_LISTING") and optional_input("EPS_DATAREFS"),
                                     "EPS_LISTING or EPS_DATAREFS is not set")


def quiet(*_):
  pass


def be(v):
  return struct.pack(">I", v)


def read(*path):
  with open(os.path.join(*path), "rb") as f:
    return f.read()


def write(data, *path):
  with open(os.path.join(*path), "wb") as f:
    f.write(bytes(data))


def files_in(folder):
  return sorted(os.listdir(folder)) if os.path.isdir(folder) else []


def arguments(out, register, *extra):
  """Options of a build that touches neither builder/out nor the real register. Later options win."""
  optional = [x for option, variable in OPTIONAL.items() for x in (option, optional_input(variable))]
  return ["--cave-dir", CAVE, "--spec", SPEC, *optional, "--out", out, "--image-register", register, *extra]


_SHARED = {}


def shared_build():
  """Steps 1 to 4 on the untouched inputs. It is made again if another test has loaded another copy of the spec."""
  if "build" not in _SHARED or sys.modules.get("consts") is not _SHARED["build"].C:
    b = B.Build(B.parse_args(arguments(os.devnull, os.devnull)), quiet)
    for step in (b.load_spec, b.step1_stock, b.step2_sites, b.step3_refs, b.step4_cave):
      step()
    _SHARED["build"] = b
  return _SHARED["build"]


@contextlib.contextmanager
def other_spec():
  """Inside, a build may load a spec from another folder."""
  with mock.patch.dict(sys.modules), mock.patch.object(sys, "path", list(sys.path)), mock.patch.dict(os.environ):
    yield


class CaveCopy:
  """A copy of the firmware build whose files can be changed. seal() then makes its own lists of hashes agree again, so that
  the check under test is the one that refuses."""

  def __init__(self, folder):
    shutil.copytree(CAVE, folder, ignore=shutil.ignore_patterns("v52ref", "smin_gate*", "*.o", "*.dis", "*.map"))
    self.folder = folder

  def path(self, name):
    return os.path.join(self.folder, name)

  def read(self, name):
    return bytearray(read(self.path(name)))

  def write(self, name, data):
    write(data, self.path(name))

  def patch(self, at, new):
    """The same bytes in every file that holds this flash address: the regions' files and all ELF files."""
    r3 = shared_build().r3_org
    files = {"cave.bin": CR.R1_ORG, "cave_v52.bin": CR.R1_ORG, "cave_v52ref.bin": CR.R1_ORG, "cave1t.bin": CR.R1T_ORG,
             "cave2.bin": CR.R2_ORG, "cave3.bin": r3, "cave4.bin": CR.R4_ORG}
    changed = [name for name, org in files.items() if self.patch_file(name, org, at, new)]
    changed += [name for name in ("cave.elf", "cave_r1.elf", "cave2.elf", "cave3.elf") if self.patch_elf(name, at, new)]
    assert changed, hex(at)
    return self

  def patch_file(self, name, org, at, new):
    data = self.read(name)
    if not org <= at <= at + len(new) <= org + len(data):
      return False
    data[at - org:at - org + len(new)] = new
    self.write(name, data)
    return True

  def patch_elf(self, name, at, new):
    data = self.read(name)
    places = [s[2] + at - s[0] for s in S.read_elf(bytes(data))["sections"].values()
              if s[4] & cave_files.SHF_ALLOC and s[0] <= at and at + len(new) <= s[0] + s[1]]
    for o in places:
      data[o:o + len(new)] = new
    self.write(name, data)
    return bool(places)

  def section(self, file, section, **fields):
    """Change the header of a section: name (of the same length), addr, size, flags or type."""
    e = self.read(file)
    headers, size, count = struct.unpack_from(">I", e, 0x20)[0], *struct.unpack_from(">HH", e, 0x2E)
    strings = struct.unpack_from(">I", e, headers + size * struct.unpack_from(">H", e, 0x32)[0] + 0x10)[0]
    for h in range(headers, headers + size * count, size):
      at = strings + struct.unpack_from(">I", e, h)[0]
      if e[at:e.index(b"\0", at)] == section.encode():
        for field, offset in (("type", 4), ("flags", 8), ("addr", 12), ("size", 20)):
          if field in fields:
            struct.pack_into(">I", e, h + offset, fields[field])
        if "name" in fields:
          assert len(fields["name"]) == len(section)
          e[at:at + len(section)] = fields["name"].encode()
        return self.write(file, e)
    raise AssertionError(f"{file} has no section {section}")

  def regions(self, change):
    """Change regions.json, the firmware build's list of its regions."""
    data = json.loads(self.read("regions.json"))
    change(data)
    self.write("regions.json", json.dumps(data).encode())
    return self

  def seal(self, tail=True):
    """regions.json (with tail=False all but the tail's row) and cave.sha256 from the files as they are now."""
    code, n = bytes(self.read("cave.bin")), CR.R1_CODE_LEN

    def change(data):
      for r in data["regions"]:
        blob = bytes(self.read(r["file"]))
        r.update(sha256=sha(blob), length=len(blob))
      data["regions"][0].update(code_length=n, code_sha256=sha(code[:n]))
      if tail:
        blob = bytes(self.read("cave1t.bin"))
        data["tail"].update(length=len(blob), sha256=sha(blob))
    self.regions(change)
    names = [line.split()[1] for line in self.read("cave.sha256").decode().splitlines()]
    self.write("cave.sha256", "".join(f"{sha(bytes(self.read(f)))}  {f}\n" for f in names).encode())
    return self

  def pins(self):
    """Region 1 before its call literals are patched is pinned in cave_files.py. Inside this context the pins are those of
    this copy, so that a change of region 1 reaches the check after them."""
    old, o = self.read("cave_v52.bin"), cave_files.BAND_AT - CR.R1_ORG
    old[o:o + 4] = be(cave_files.OLD_BAND)
    return mock.patch.multiple(cave_files, REGION1_SHA256=sha(bytes(old)),
                               REFERENCE_SHA256=sha(bytes(self.read("cave_v52ref.bin"))))


class ImageTest(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if MISSING:
      raise unittest.SkipTest(MISSING)
    cls.stock = shared_build().stock

  def setUp(self):
    folder = tempfile.TemporaryDirectory(prefix="builder_test_")
    self.addCleanup(folder.cleanup)
    self.folder, self.out = folder.name, os.path.join(folder.name, "out")
    self.register = os.path.join(folder.name, "register.jsonl")
    write(b"", self.register)

  @property
  def C(self):
    return shared_build().C

  def refused(self, error, cid, contains=None):
    """The error's text, after checking that it is a refusal by cid and that no file was written."""
    text = str(error.exception)
    self.assertRegex(text, "^" + re.escape(cid) + r"[ :]")
    if contains:
      self.assertIn(contains, text)
    self.assertEqual(files_in(self.out), [], "a file was written although the build was refused")
    return text

  # ---- whole builds ------------------------------------------------------------------------------------------------
  def args(self, *extra):
    return arguments(self.out, self.register, *extra)

  def run_build(self, *extra):
    return B.run(self.args(*extra), quiet)

  def refuse(self, cid, *extra, contains=None):
    with self.assertRaises(B.BuildError) as error:
      self.run_build(*extra)
    return self.refused(error, cid, contains)

  def refuse_stock(self, cid, plant, contains=None, sealed=True):
    """plant(image) changes the stock image. The builder takes the result for the stock image. Its checksums are made right
    again, unless sealed is False."""
    img = bytearray(self.stock)
    plant(img)
    if sealed:
      seal(img)
    path = os.path.join(self.folder, "stock.bin")
    write(img, path)
    with mock.patch.object(inputs_and_sites, "STOCK_SHA256", sha(img)):
      return self.refuse(cid, "--stock", path, contains=contains)

  def command(self, *extra, **environment):
    """The builder as a program of its own."""
    return subprocess.run([sys.executable, "-I", os.path.join(HERE, "build_image.py"), *self.args(*extra)],
                          capture_output=True,
                          text=True, env={**os.environ, **environment})

  # ---- step 4 ------------------------------------------------------------------------------------------------------
  def cave(self):
    return CaveCopy(tempfile.mkdtemp(dir=self.folder) + "/cave")

  def check_cave(self, cave):
    b = self.build()
    b.checks, b.a.cave_dir = [], cave.folder
    b.step4_cave()
    return b

  def refuse_cave(self, cid, cave, contains=None, pinned=True):
    with cave.pins() if pinned else contextlib.nullcontext(), self.assertRaises(B.BuildError) as error:
      self.check_cave(cave)
    return self.refused(error, cid, contains)

  # ---- steps 5 to 8 ------------------------------------------------------------------------------------------------
  def build(self, cal="R-S1", letter="D"):
    """The shared build, ready for step 5."""
    shared = shared_build()
    b = copy.copy(shared)
    b.a, b.checks = copy.copy(shared.a), list(shared.checks)
    b.a.cal, b.a.letter, b.a.out, b.a.image_register = cal, letter, self.out, self.register
    return b

  def finish(self, b, plant=None, sealed=True):
    """plant(b) changes the image after step 6 wrote it. Its checksums are then made right again, unless sealed is False."""
    b.step5_cal()
    b.step6_write()
    if plant:
      plant(b)
      if sealed:
        seal(b.img)
    b.step7_post()
    b.emit()
    return b

  def refuse_image(self, cid, plant=None, contains=None, cal="R-S1", letter="D", sealed=True):
    with self.assertRaises(B.BuildError) as error:
      self.finish(self.build(cal, letter), plant, sealed)
    return self.refused(error, cid, contains)

  def refuse_alone(self, cid, plant=None, contains=None, cal="R-S1", letter="D"):
    """The build is refused, and cid refuses it by itself when every other check only records its failure."""
    with self.assertRaises(B.BuildError):
      self.finish(self.build(cal, letter), plant)
    self.assertEqual(files_in(self.out), [])
    b = self.build(cal, letter)
    self.listen_to(b, cid)
    with self.assertRaises(B.BuildError) as error:
      self.finish(b, plant)
    return self.refused(error, cid, contains)

  @staticmethod
  def listen_to(b, cid):
    real = b.fail

    def fail(c, name, detail):
      if c == cid:
        real(c, name, detail)
      b.checks.append((c, name, "FAIL", detail))
    b.fail = fail


def flip(at, bits=0x01):
  """A plant that changes one byte of the image."""
  def plant(b):
    b.img[at] ^= bits
  return plant


# ---- a made-up proof list ------------------------------------------------------------------------------------------------
class Records:
  """A folder of test records and the list of rows that names them, with a row of every kind. listed() makes it the list of an
  image."""

  def __init__(self, folder):
    self.root = folder
    os.makedirs(folder)
    L = release_list

    def row(name, result, *logs, **more):
      return {"name": name, "result": result, "ran_on": "made up", "logs": [self.log(x) for x in logs], **more}
    self.ruling = ("ruling.md", self.log("ruling.md")["sha256"])
    self.rows = [row("a", L.MET, "a.txt", "a2.txt"), row("b", L.MET, "b.txt"), row("c", L.NOT_MET, "c.txt", why="1 over"),
                 row("d", L.GAP, why="no time"), row("e", L.REPLACED, by=["a", "c"]),
                 row("f", L.NOT_APPLY, why="another image"),
                 row("g", L.GAP, "g.txt", why="in part")]
    self.names = {L.MET: ("a", "b"), L.NOT_MET: ("c",), L.GAP: ("d", "g"), L.REPLACED: {"e": ("a", "c")},
                  L.NOT_APPLY: ("f",)}

  def log(self, name, text=None):
    data = (text or name).encode()
    write(data, self.root, name)
    return {"path": name, "sha256": sha(data)}

  def listed(self, image, **changed):
    """A context in which release_list.py holds this list for the image, and nothing for any other."""
    entry = {"names": self.names, "table": release_list.table_sha(self.rows), "ruling": self.ruling, **changed}
    return mock.patch.multiple(release_list, LISTS={image: tuple(entry.values())}, ROOT=self.root)

  def in_stamp(self, image, rows=None):
    return {"v6_fixed_list": {"format": release_list.FORMAT, "image_sha256": image,
                             "rows": self.rows if rows is None else rows}}
