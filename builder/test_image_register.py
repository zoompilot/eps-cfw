"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The register of all images: two images that openpilot could not tell apart are never both written. Uses registers of its own
in a temporary folder.
"""
import json
import os
import subprocess
import sys
import tempfile
import types
import unittest
from multiprocessing import get_context
from unittest import mock

import image_register as R
from build_image import Build, BuildError
from check_log import sha

BUILD, CAL_ID = R.BUILD, 0x1234
ONE, TWO = sha(b"one"), sha(b"two")


def try_claim(arguments):
  """For another process: None, or the refusal."""
  try:
    return R.claim(*arguments)
  except R.RegisterError as e:
    return str(e)


class RegisterTest(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.folder, self.register = folder.name, os.path.join(folder.name, "register.jsonl")

  def claim(self, image=ONE, kind="TEST", build=BUILD, cal_id=CAL_ID, note=""):
    R.claim(self.register, build, cal_id, image, kind, "R-S1", note)

  def image(self, data):
    path = os.path.join(self.folder, data.decode() + ".bin")
    with open(path, "wb") as f:
      f.write(data)
    return path

  def check(self, data):
    return R.check(self.register, self.image(data))

  def add_line(self, text):
    with open(self.register, "a") as f:
      f.write(text + "\n")

  def entry(self, **changed):
    return json.dumps({"build": BUILD, "cal_id": CAL_ID, "image_sha256": ONE, "kind": "TEST", "cal": "x", "time": "t",
                       **changed})


class Claim(RegisterTest):
  def test_same_numbers_other_bytes(self):
    self.claim()
    for kind in ("TEST", "CAR"):
      with self.subTest(kind), self.assertRaisesRegex(R.RegisterError, f"could not tell this image from {ONE[:12]}"):
        self.claim(TWO, kind)
    self.assertEqual(len(R.rows(self.register)), 1)

  def test_same_image_again(self):
    self.claim()
    self.claim()
    self.claim(kind="CAR")
    self.assertEqual([r["kind"] for r in R.rows(self.register)], ["TEST", "CAR"])
    self.assertTrue(self.check(b"one")[0])

  def test_other_calibration_or_build_number(self):
    self.claim()
    self.claim(TWO, cal_id=CAL_ID + 1)
    self.claim(sha(b"three"), build=BUILD - 1)
    self.assertEqual(len(R.rows(self.register)), 3)
    self.assertTrue(self.check(b"one")[0] and self.check(b"two")[0])

  def test_mutant_is_never_in_the_way(self):
    self.claim()
    self.claim(TWO, "MUTANT", note="limit off")
    self.claim(kind="CAR")
    self.assertTrue(self.check(b"one")[0])
    passed, text = self.check(b"two")
    self.assertFalse(passed)
    self.assertIn("only as a mutant", text)

  def test_car_image_needs_the_register(self):
    with self.assertRaisesRegex(R.RegisterError, "is missing"):
      self.claim(kind="CAR")
    self.assertFalse(os.path.exists(self.register))

  def test_unknown_kind(self):
    with self.assertRaises(R.RegisterError):
      self.claim(kind="car")

  def test_number_other_software_knows(self):
    taken = min(R.TAKEN)
    for kind in ("TEST", "CAR"):
      self.add_line(self.entry(cal_id=1))
      with self.subTest(kind), self.assertRaisesRegex(R.RegisterError, "is taken"):
        self.claim(kind=kind, cal_id=taken)
    self.claim(TWO, "MUTANT", cal_id=taken)
    self.claim(TWO, build=BUILD - 1, cal_id=taken)

  def test_damaged_register(self):
    for what, line in (("half a line", '{"build": 22, "cal'), ("a build that is no number", self.entry(build="0x16")),
                       ("a short checksum", self.entry(image_sha256="ab")), ("an unknown kind", self.entry(kind="car")),
                       ("an empty line", "")):
      with self.subTest(what):
        with open(self.register, "w") as f:
          f.write(self.entry() + "\n" + line + "\n")
        with self.assertRaisesRegex(R.RegisterError, "line 2 is no entry"):
          self.claim()

  def test_many_builds_at_the_same_moment(self):
    """24 images with the same numbers from three processes: one is entered."""
    with get_context("spawn").Pool(3) as pool:
      answers = pool.map(try_claim, [(self.register, BUILD, CAL_ID, sha(b"%d" % i), "TEST", "x") for i in range(24)],
                         chunksize=1)
    self.assertEqual((answers.count(None), len(R.rows(self.register))), (1, 1))


class Check(RegisterTest):
  def test_image_that_is_not_entered(self):
    self.claim()
    passed, text = self.check(b"two")
    self.assertFalse(passed)
    self.assertIn("is not in the register", text)

  def test_clash_written_by_hand(self):
    self.claim()
    self.add_line(self.entry(image_sha256=TWO))
    for data in (b"one", b"two"):
      passed, text = self.check(data)
      self.assertFalse(passed)
      self.assertIn("looks like", text)

  def test_one_image_with_two_numbers(self):
    self.claim()
    self.add_line(self.entry(cal_id=CAL_ID + 1))
    self.assertIn("more than one", self.check(b"one")[1])

  def test_entered_with_a_taken_number(self):
    self.add_line(self.entry(cal_id=min(R.TAKEN)))
    passed, text = self.check(b"one")
    self.assertFalse(passed)
    self.assertIn("taken", text)

  def test_scan_and_command(self):
    """An image built elsewhere is entered from its .diff.json. The command's exit code is what other tools use."""
    folder = os.path.join(self.folder, "images")
    os.mkdir(folder)
    name = os.path.join(folder, f"x_b{BUILD:02x}_R-S1")
    for ending, data in ((".bin", b"one"),
                         (".diff.json", json.dumps({"cal": {"name": "R-S1", "cal_id": CAL_ID}}).encode())):
      with open(name + ending, "wb") as f:
        f.write(data)

    def command(*arguments):
      return subprocess.run([sys.executable, "-I", R.__file__, *arguments, "--register", self.register],
                            capture_output=True, text=True)
    self.assertEqual(command("check", name + ".bin").returncode, 1)
    self.assertIn("1 entered", command("scan", folder).stdout)
    r = command("check", name + ".bin")
    self.assertEqual(r.returncode, 0)
    self.assertTrue(r.stdout.startswith("CAL_ID PASS: "), r.stdout)
    self.add_line("{")
    self.assertEqual(command("check", name + ".bin").returncode, 1)


class InTheBuilder(RegisterTest):
  """reports.Reports.emit asks the register before it writes a file."""

  def emit(self, image, for_car=False, mutant=""):
    """(the refusal or None, how many files were written)."""
    out = os.path.join(self.folder, "out")
    files = lambda: len(os.listdir(out)) if os.path.isdir(out) else 0
    before = files()
    b = Build(types.SimpleNamespace(for_car=for_car, cal="R-S1", out=out, mutant=mutant, image_register=self.register),
              lambda *_: None)
    b.img, b.cal_id, b.C = image, CAL_ID, types.SimpleNamespace(BUILD_ID=BUILD)
    text = {name: mock.Mock(return_value="") for name in ("map_text", "cal_text", "report_text")}
    with mock.patch.multiple(b, car_gate=mock.Mock(), diff_json=mock.Mock(return_value={}), **text):
      try:
        b.emit()
      except BuildError as e:
        return str(e), files() - before
    return None, files() - before

  def test_second_image_with_the_same_numbers(self):
    self.assertEqual(self.emit(b"one"), (None, 6))
    refusal, written = self.emit(b"two")
    self.assertTrue(refusal.startswith("CAL_ID: openpilot could not tell this image from"))
    self.assertEqual(written, 0)
    self.assertEqual(self.emit(b"two", mutant="gain off"), (None, 6))

  def test_real_register(self):
    """Every entry is readable, and no two images of it look the same."""
    rows = R.rows(R.REGISTER)
    self.assertTrue(rows)
    for r in rows:
      self.assertIsNone(R.clash(rows, r["build"], r["cal_id"], r["image_sha256"]) if r["kind"] != "MUTANT" else None)


if __name__ == "__main__":
  unittest.main()
