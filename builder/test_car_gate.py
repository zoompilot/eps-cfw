"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The last gate before an image for a car. Each test starts from a case that passes and takes one thing away.
"""
import json
import os
import struct
import types
import unittest
from unittest import mock

import car_gate as G
import image_fixtures as F
import image_values as IV
import release_list
import spec_hash
from image_fixtures import B, CR, needs_all_inputs, sha
from stock_image import SWID_AT, SWID_NEW, SWID_OLD

STOCK, RAISED, FLOOR = [1724, 1724, 1379, 862, 862, 862], [1724, 1724, 1379, 1130, 1247, 862], 862
HOLD, AT = "this image is on hold", 0x40


def made_up_spec(hold=HOLD, **changed):
  """The part of consts.py the gate asks. A raised calibration is allowed only while there is no hold."""
  cals = {n: {"cal6": {"ceil6": list(c)}} for n, c in (("K-S0", STOCK), ("R-S0", STOCK), ("R-S1", RAISED))}

  def v6_for_car(name, image_sha=None):
    return not (hold and cals[name]["cal6"]["ceil6"] != STOCK)
  return types.SimpleNamespace(**{"V6_CALS": cals, "STK6": tuple(STOCK), "STK_FLOOR": FLOOR, "V6_HOLD": hold,
                                  "REL_T0": 1728,
                                  "v6_for_car": v6_for_car,
                                  "v6_over_ok": lambda image_sha, ceiling, table: max(ceiling, table) <= 1728, **changed})


def torque_block(ceilings, sets=0x0120, floor=FLOOR):
  words = [IV.CAL6_MAGIC, sets << 16 | sets ^ 0xFFFF, 1 << 16, floor, *ceilings, *[5296] * 6, 0, 0]
  return bytes(AT) + struct.pack(">18I", *words)


class Hold(unittest.TestCase):
  """hold_refusal: the spec's answer, and the image's own torque block against its name."""

  def test_allowed(self):
    for name, block, hold in (("K-S0", torque_block(STOCK, sets=0), HOLD), ("R-S0", torque_block(STOCK), HOLD),
                              ("R-S1", torque_block(RAISED), "")):
      with self.subTest(name):
        self.assertIsNone(G.hold_refusal(name, block, AT, made_up_spec(hold)))

  def test_refused(self):
    for what, name, block, C, text in (
        ("a raised image under a hold", "R-S1", torque_block(RAISED), made_up_spec(), HOLD),
        ("a spec that has no such function", "R-S0", torque_block(STOCK), made_up_spec("", v6_for_car=None),
         "no v6_for_car"),
        ("an answer that is only truthy", "R-S1", torque_block(RAISED), made_up_spec("", v6_for_car=lambda *_: "yes"),
         "is not True"),
        ("raised ceilings under a stock name", "R-S0", torque_block(RAISED), made_up_spec(""), "under the name"),
        ("a raised floor under a stock name", "R-S0", torque_block(STOCK, floor=FLOOR + 1), made_up_spec(),
         "under the name"),
        ("a calibration for tests", "R-S1-NC", torque_block(RAISED), made_up_spec(""), "not a calibration of the spec")):
      with self.subTest(what):
        self.assertIn(text, G.hold_refusal(name, block, AT, C))

  def test_version_text(self):
    img = bytearray(SWID_AT + 1)
    for byte, passes in ((SWID_NEW, True), (SWID_OLD, False), (0xFF, False)):
      img[SWID_AT] = byte
      self.assertEqual(G.version_text_refusal(img) is None, passes)


class Gate(F.ImageTest):
  """The whole gate, on the release image, with a made-up list, proof stamp and owner decision."""

  def setUp(self):
    super().setUp()
    self.records = F.Records(os.path.join(self.folder, "records"))
    self.stamp_path, self.owner_path = (os.path.join(self.folder, f) for f in ("stamp.json", "owner.json"))
    self.b = self.finish(self.build())
    self.image = self.b.image_sha

  def complete(self, b=None):
    """(stamp, owner decision) with everything the gate wants for the build."""
    b = b or self.b
    stamp = {"format": "zoompilot-eps-m1-proof-stamp/2", "cave_bin_sha256": b.cave_sha, "cave_elf_sha256": b.elf_sha,
             "build_id": self.C.BUILD_ID, "cal_version": self.C.CAL_VERSION, "layout_version": self.C.LAYOUT_VERSION,
             "consts_sha256": spec_hash.spec_hashes(F.SPEC, self.C)[0],
             "confirmed_cals_sha256": sha(F.read(F.SPEC, "confirmed_cals.py")),
             "spec_dir": "spec", "cal_name": "R-S1", "cal_id": b.cal_id, "cal_block_sha256": sha(b.cal_blob),
             "image_sha256": b.image_sha}
    owner = {"format": "zoompilot-eps-m1-owner-release/1", "image_sha256": b.image_sha, "cal_name": "R-S1",
             "cal_id": b.cal_id,
             "decision": "approved", "owner": "a test", "date": "2026-01-01"}
    return {**stamp, **self.records.in_stamp(b.image_sha)}, owner

  def ask(self, stamp, owner, b=None, listed=True):
    """The gate's problems, None if the image passes. stamp and owner: an object, a file's text, or None for no file."""
    b = b or self.b
    for path, data in ((self.stamp_path, stamp), (self.owner_path, owner)):
      if os.path.exists(path):
        os.remove(path)
      if data is not None:
        F.write((data if isinstance(data, str) else json.dumps(data)).encode(), path)
    b.a.proof_stamp, b.a.owner_decision, b.checks = self.stamp_path, self.owner_path, []
    with self.records.listed(b.image_sha if listed else "0" * 64):
      try:
        b.car_gate(b.image_sha)
      except B.BuildError as e:
        text = str(e)
        self.assertTrue(text.startswith("car build refused: "))
        return text[len("car build refused: "):].split("; ")

  def test_complete(self):
    self.assertIsNone(self.ask(*self.complete()))
    self.assertEqual([c[0] for c in self.b.checks], ["E.1c", "E.2", "E.3"])

  def test_every_field(self):
    """Each field of the stamp and of the decision, changed alone and left out alone, is the one reason named."""
    stamp, owner = self.complete()
    self.assertEqual(set(self.b.stamp_fields(self.image)) | {"v6_fixed_list"}, set(stamp))
    self.assertEqual(set(self.b.owner_fields(self.image)) | {"owner", "date"}, set(owner))

    def other(v):
      return v + 1 if isinstance(v, int) else v[:-1] + ("0" if v[-1] != "0" else "1")

    def cases(data, free=()):
      for k, v in data.items():
        yield k, {a: x for a, x in data.items() if a != k}
        yield k, {**data, k: ""}
        if k not in free:
          yield k, {**data, k: other(v)}
    listed = stamp.pop("v6_fixed_list")
    for k, changed in cases(stamp):
      with self.subTest(stamp=k, value=changed.get(k)):
        problems = self.ask({**changed, "v6_fixed_list": listed}, owner)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn(f"proof stamp {k} = ", problems[0])
    for k, changed in cases(owner, free=("owner", "date")):
      with self.subTest(owner=k, value=changed.get(k)):
        problems = self.ask({**stamp, "v6_fixed_list": listed}, changed)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn(f"owner decision lacks {k}" if k in ("owner", "date") else f"owner decision {k} = ", problems[0])
    self.assertEqual(self.ask(stamp, owner), ["the stamp holds no release list (format, image_sha256, rows)"])

  def test_every_row(self):
    """Each row left out of the stamp. test_release_list.py has the other faults of a row."""
    stamp, owner = self.complete()
    for i, row in enumerate(self.records.rows):
      changed = {**stamp, **self.records.in_stamp(self.image, [*self.records.rows[:i], *self.records.rows[i + 1:]])}
      with self.subTest(row["name"]):
        self.assertIn(f"row {row['name']!r}: missing", self.ask(changed, owner))

  def test_file_missing_or_unreadable(self):
    stamp, owner = self.complete()
    self.assertEqual([p.split(" (")[0] for p in self.ask(None, None)],
                     ["proof stamp missing", "owner decision file missing"])
    for text, reason in ((None, "missing"), ("", "unreadable"), ("{", "unreadable"), ("[]", "unreadable"),
                         ('"approved"', "unreadable")):
      with self.subTest(text):
        for problems, what in ((self.ask(text, owner), "proof stamp"), (self.ask(stamp, text), "owner decision file")):
          self.assertEqual(len(problems), 1, problems)
          self.assertTrue(problems[0].startswith(f"{what} {reason}"), problems)

  def test_unlisted_image(self):
    """An image without a list in release_list.py is refused however complete its stamp is, and even if the spec allows it."""
    c = self.build(letter="C")
    c.a.image_register = os.path.join(self.folder, "another_register.jsonl")
    self.finish(c)
    self.assertFalse(release_list.applies(c.image_sha))
    with mock.patch.multiple(self.C, v6_for_car=lambda *_: True, v6_over_ok=lambda *_: True):
      self.assertIsNone(self.ask(*self.complete(c), b=c))                              # with a list it would pass
      want = f"no proof list for image {c.image_sha[:12]}: a car build needs one in release_list.py"
      self.assertEqual(self.ask(*self.complete(c), b=c, listed=False), [want])
      self.assertIn(want, self.ask(None, None, b=c, listed=False))
      for name, value in (("rows of a listed image", self.records.in_stamp(release_list.IMAGE)), ("no rows", {})):
        with self.subTest(name):
          stamp, owner = self.complete(c)
          del stamp["v6_fixed_list"]
          self.assertEqual(self.ask({**stamp, **value}, owner, b=c, listed=False), [want])
      # the stamp and decision of the listed image
      stamp, owner = self.complete(c)
      stamp["image_sha256"] = owner["image_sha256"] = release_list.IMAGE_ALL
      self.assertIn(want, self.ask(stamp, owner, b=c, listed=False))

  def test_spec_does_not_allow_the_image(self):
    complete = self.complete()
    for name, answer, text in (("v6_for_car", False, "consts.v6_for_car(R-S1) is not True"),
                               ("v6_over_ok", False, "over 1728")):
      with self.subTest(name), mock.patch.object(self.C, name, lambda *_: answer):
        problems = self.ask(*complete)
        self.assertTrue(problems and all(p.startswith("not for a car: ") for p in problems), problems)
        self.assertIn(text, problems[-1])

  def test_stock_version_text(self):
    self.b.img[SWID_AT] = SWID_OLD
    problems = self.ask(*self.complete())
    self.assertTrue(any("another version text" in p for p in problems), problems)

  def test_torque_block_under_another_name(self):
    self.b.a.cal = "K-S0"
    self.assertTrue(any("under the name of a calibration that is not, K-S0" in p for p in self.ask(*self.complete())))
    self.assertEqual(self.b.img[CR.CAL6_ADDR:CR.CAL6_ADDR + 4], F.be(IV.CAL6_MAGIC))

  @needs_all_inputs
  def test_whole_car_build(self):
    """Without the two files it is refused. With them it writes the bytes of the test build, under a car image's name."""
    self.out = os.path.join(self.folder, "refused")
    text = self.refuse("car build refused", "--for-car")
    self.assertIn("proof stamp missing", text)
    self.assertIn("owner decision file missing", text)
    stamp, owner = self.complete()
    self.assertIsNone(self.ask(stamp, owner))
    register = os.path.join(self.folder, "car.jsonl")
    files = "--proof-stamp", self.stamp_path, "--owner-decision", self.owner_path, "--image-register", register
    F.write(b"", register)
    with self.records.listed(self.image):
      b = self.run_build("--for-car", *files, "--out", os.path.join(self.folder, "car"))
    self.assertEqual((b.image_sha, b.stem), (self.image, f"ksd5-m1_b16_R-S1_{self.image[:12]}"))
    self.assertTrue(all(c[2] == "PASS" for c in b.checks))
    self.assertIn("no proof list" if not release_list.applies(self.image) else "row ",
                  self.refuse("car build refused", "--for-car", *files))


if __name__ == "__main__":
  unittest.main()
