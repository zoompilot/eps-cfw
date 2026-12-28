"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

v6_fixed_list.py: a made-up list of seven rows, whole, then one planted error at a time; each has to refuse and to name its cause. No row here is a proof.
"""
import copy
import hashlib
import json
import os
import tempfile
import unittest
from unittest import mock

import v6_fixed_list as F

sha = lambda b: hashlib.sha256(b).hexdigest()      # noqa: E731

TRIAL = "2ff6f3af7a8cdf8a00ddb41210d49aa80eb4414f8dd850ad613e0e9a90b8796b"      # the trial form of the same image


class FixedList(unittest.TestCase):
  def setUp(self):
    d = tempfile.TemporaryDirectory()
    self.addCleanup(d.cleanup)
    self.root = os.path.join(d.name, "in")
    os.mkdir(self.root)
    self.write("ruling.md", b"agreed\n")
    log = lambda n, b: [{"path": n, "sha256": self.write(n, b)}]      # noqa: E731
    row = lambda n, k, logs, **x: dict(name=n, result=k, ran_on="made up", logs=logs, **x)      # noqa: E731
    self.rows = [row("a", F.MET, log("a.txt", b"a\n") + log("a2.txt", b"a2\n")), row("b", F.MET, log("b.txt", b"b\n")), row("c", F.NOT_MET, log("c.txt", b"c\n"), why="1 over"),
                 row("d", F.GAP, [], why="no time"), row("e", F.REPLACED, [], by=["a", "c"]),
                 row("f", F.NOT_APPLY, [], why="another image"), row("g", F.GAP, log("g.txt", b"g\n"), why="in part")]
    self.names = {F.MET: ("a", "b"), F.NOT_MET: ("c",), F.GAP: ("d", "g"), F.REPLACED: {"e": ("a", "c")}, F.NOT_APPLY: ("f",)}
    p = mock.patch.multiple(F, NAMES=self.names, TABLE_SHA256=F.table_sha(self.rows), RULING=("ruling.md", sha(b"agreed\n")))
    p.start()
    self.addCleanup(p.stop)

  def write(self, n, b):
    with open(os.path.join(self.root, n), "wb") as f:
      f.write(b)
    return sha(b)

  def ask(self, rows=None, image=F.IMAGE, pin=False, **top):
    rows = self.rows if rows is None else rows
    s = {"v6_fixed_list": {"format": F.FORMAT, "image_sha256": F.IMAGE, "rows": rows}, **top}
    with mock.patch.object(F, "TABLE_SHA256", F.table_sha(rows) if pin else F.TABLE_SHA256):
      return F.problems(s, image, self.root)

  def changed(self, i, **x):
    r = copy.deepcopy(self.rows)
    r[i].update(x)
    return r

  def refused(self, got, text):
    self.assertTrue(any(text in g for g in got), (text, got))

  def test_whole_list_passes(self):
    self.assertEqual(self.ask(), [])

  def test_missing_row(self):
    for i in range(7):
      for pin in (False, True):      # pin: also when the checksum of the table was typed for the wrong list
        self.refused(self.ask(self.rows[:i] + self.rows[i + 1:], pin=pin), f"row '{'abcdefg'[i]}': missing")

  def test_extra_row(self):
    for k in F.KINDS:
      r = self.rows + [dict(name="new", result=k, ran_on="x", logs=[])]
      self.refused(self.ask(r, pin=True), "row 'new': not in the reviewer's list")
      self.assertTrue(self.ask(r))

  def test_row_twice(self):
    self.refused(self.ask(self.rows + [self.rows[0]], pin=True), "row 'a': 2 times")

  def test_every_other_result(self):
    for i, r in enumerate(self.rows):
      for k in (*F.KINDS, "pass", "MET", "met ", None, True):
        if k != r["result"]:
          self.refused(self.ask(self.changed(i, result=k), pin=True), f"row '{r['name']}': ")

  def test_changed_text_order_or_field(self):
    self.refused(self.ask(self.changed(0, ran_on="something else")), "not the one the reviewer read")
    self.refused(self.ask(self.rows[::-1]), "not the one the reviewer read")
    self.refused(self.ask(self.changed(0, note="x"), pin=True), "row 'a': fields")
    self.refused(self.ask(self.changed(0, ran_on=" "), pin=True), "what it ran on")

  def test_log_changed_gone_or_none(self):
    self.write("a2.txt", b"a3\n")
    self.refused(self.ask(), "row 'a': a2.txt has")
    self.write("a2.txt", b"a2\n")
    self.assertEqual(self.ask(), [])
    os.remove(os.path.join(self.root, "c.txt"))
    self.refused(self.ask(), "row 'c': c.txt is not there")
    for i in (0, 2):
      self.refused(self.ask(self.changed(i, logs=[]), pin=True), "no log")

  def test_changed_log_with_its_own_new_checksum(self):
    new = self.write("b.txt", b"other\n")
    self.refused(self.ask(self.changed(1, logs=[{"path": "b.txt", "sha256": new}])), "not the one the reviewer read")

  def test_path_out_of_the_folder(self):
    out = os.path.join(os.path.dirname(self.root), "out.txt")
    with open(out, "wb") as f:
      f.write(b"b\n")
    os.symlink(out, os.path.join(self.root, "link.txt"))
    for p in ("../out.txt", out, "link.txt", "", None):
      self.refused(self.ask(self.changed(1, logs=[{"path": p, "sha256": sha(b"b\n")}]), pin=True), "row 'b': path")

  def test_replaced_by(self):
    self.refused(self.ask(self.changed(4, by=["b"]), pin=True), "row 'e': replaced by")
    r = copy.deepcopy(self.rows)
    del r[4]["by"]
    self.refused(self.ask(r, pin=True), "row 'e': fields")
    for by in ((), ("d",), ("e",), ("f",), ("nobody",)):      # by nothing, a gap, itself, a row that doesn't apply, a row that isn't there
      with mock.patch.dict(F.NAMES, {F.REPLACED: {"e": by}}):
        self.refused(self.ask(self.changed(4, by=list(by)), pin=True), "taken by no row that ran")

  def test_why(self):
    for i in (2, 3, 5, 6):
      for w in ("", "  ", None, 5):
        self.refused(self.ask(self.changed(i, why=w), pin=True), f"row '{'abcdefg'[i]}': doesn't say why")
      r = copy.deepcopy(self.rows)
      del r[i]["why"]
      self.refused(self.ask(r, pin=True), "doesn't say why")
    for i in (0, 4):
      self.refused(self.ask(self.changed(i, why="x"), pin=True), f"row '{'abcdefg'[i]}': fields")

  def test_gap_log_is_checked_too(self):
    self.write("g.txt", b"other\n")
    self.refused(self.ask(), "row 'g': g.txt has")

  def test_doesnt_apply_or_gap_called_met(self):
    for i in (3, 5, 6):
      r = self.changed(i, result=F.MET, logs=self.rows[0]["logs"])
      del r[i]["why"]
      self.refused(self.ask(r, pin=True), "result 'met', the reviewer's is")

  def test_said(self):
    self.assertIn("did not run", F.said())
    self.assertIn("7 rows, 2 met, 1 not met as written (no objection), 2 gaps (not run), 1 not run and replaced by other rows, 1 don't apply", F.said())

  def test_old_form_beside_it(self):
    for k in ("proofs", "v6_sections", "v6_images"):
      self.refused(self.ask(**{k: []}), f"the stamp carries {k}")

  def test_other_image(self):
    other = "0" + F.IMAGE[1:]
    self.assertFalse(F.applies(other) or F.applies(F.IMAGE[:12]) or F.applies(None))
    self.refused(self.ask(image=other), "for 19393dc82d1a and 59f571e2d2d3 only")
    self.assertFalse(F.applies(TRIAL))
    self.refused(self.ask(image=TRIAL), "for 19393dc82d1a and 59f571e2d2d3 only, not for 2ff6f3af7a8c")
    s = {"v6_fixed_list": {"format": F.FORMAT, "image_sha256": other, "rows": self.rows}}
    self.refused(F.problems(s, F.IMAGE, self.root), "the fixed list is for image")

  def test_ruling_and_form(self):
    self.write("ruling.md", b"agreed, later changed\n")
    self.refused(self.ask(), "ruling.md has")
    for s in ({}, {"v6_fixed_list": None}, {"v6_fixed_list": {"format": F.FORMAT, "image_sha256": F.IMAGE, "rows": {}}}):
      self.refused(F.problems(s, F.IMAGE, self.root), "holds no fixed list")
    self.refused(F.problems({"v6_fixed_list": {"format": "x", "image_sha256": F.IMAGE, "rows": self.rows}}, F.IMAGE, self.root), "format 'x'")

  def test_name_typed_in_two_kinds(self):
    with mock.patch.dict(F.NAMES, {F.GAP: ("d", "g", "a")}):
      self.refused(self.ask(), "typed twice")

  def test_nothing_typed_in_refuses(self):
    for k in ("TABLE_SHA256", "RULING"):
      with mock.patch.object(F, k, None):
        self.refused(F.problems({"v6_fixed_list": {"format": F.FORMAT, "image_sha256": F.IMAGE, "rows": self.rows}}, F.IMAGE, self.root), "not typed in yet")


class SecondImage(unittest.TestCase):
  """59f571e2 has its own list: the form is the same code, so here only that each image is asked for its own rows, checksum and ruling"""
  def setUp(self):
    d = tempfile.TemporaryDirectory()
    self.addCleanup(d.cleanup)
    self.root = d.name
    for n in ("a.txt", "ruling.md"):
      with open(os.path.join(self.root, n), "wb") as f:
        f.write(b"a\n")
    self.rows = [dict(name="a", result=F.MET, ran_on="made up", logs=[{"path": "a.txt", "sha256": sha(b"a\n")}]), dict(name="g", result=F.GAP, ran_on="no car", logs=[], why="no time")]
    p = mock.patch.multiple(F, NAMES_ALL={F.MET: ("a",), F.NOT_MET: (), F.GAP: ("g",), F.REPLACED: {}, F.NOT_APPLY: ()}, TABLE_ALL=F.table_sha(self.rows),
                            RULING_ALL=("ruling.md", sha(b"a\n")))
    p.start()
    self.addCleanup(p.stop)

  def ask(self, rows=None, image=F.IMAGE_ALL, says=None):
    return F.problems({"v6_fixed_list": {"format": F.FORMAT, "image_sha256": says or image, "rows": self.rows if rows is None else rows}}, image, self.root)

  def test_its_own_list(self):
    self.assertEqual(self.ask(), [])
    self.assertIn("2 rows, 1 met, 0 not met as written (no objection), 1 gaps (not run)", F.said(F.IMAGE_ALL))
    self.assertIn("141 rows", F.said())

  def test_one_list_never_serves_the_other(self):
    self.assertTrue(any("missing" in g for g in self.ask(image=F.IMAGE)))
    self.assertTrue(any("the fixed list is for image 19393dc82d1a" in g for g in self.ask(says=F.IMAGE)))

  def test_planted(self):
    for rows, text in ((self.rows[:1], "row 'g': missing"), ([dict(self.rows[0], ran_on="x"), self.rows[1]], "not the one the reviewer read"),
                       ([self.rows[0], dict(name="g", result=F.MET, ran_on="x", logs=self.rows[0]["logs"])], "result 'met', the reviewer's is")):
      self.assertTrue(any(text in g for g in self.ask(rows)), text)
    with open(os.path.join(self.root, "ruling.md"), "ab") as f:
      f.write(b"later\n")
    self.assertTrue(any("ruling.md has" in g for g in self.ask()))

  def test_no_ruling_refuses(self):
    with mock.patch.object(F, "RULING_ALL", None):
      self.assertTrue(any("not typed in yet" in g for g in self.ask()))

  def test_typed_in(self):
    if not os.environ.get("EPS_PROOF_ROWS_ALL"):
      self.skipTest("EPS_PROOF_ROWS_ALL unset: the private proof list isn't in this repo")
    mock.patch.stopall()
    with open(os.environ["EPS_PROOF_ROWS_ALL"]) as f:
      rows = json.load(f)
    self.assertEqual(F.problems({"v6_fixed_list": {"format": F.FORMAT, "image_sha256": F.IMAGE_ALL, "rows": rows}}, F.IMAGE_ALL), [])


class TypedIn(unittest.TestCase):
  """the reviewer's real list, as it stands in the module and in the reviewer's own file, which is private (EPS_PROOF_ROWS)"""
  def setUp(self):
    if not os.environ.get("EPS_PROOF_ROWS"):
      self.skipTest("EPS_PROOF_ROWS unset: the private proof list isn't in this repo")
    with open(os.environ["EPS_PROOF_ROWS"]) as f:
      self.rows = json.load(f)
    self.s = {"v6_fixed_list": {"format": F.FORMAT, "image_sha256": F.IMAGE, "rows": self.rows}}

  def test_whole(self):
    self.assertEqual(F.problems(self.s, F.IMAGE), [])
    self.assertEqual([len(F.NAMES[k]) for k in F.KINDS], [24, 12, 17, 67, 21])

  def test_every_old_name_is_in(self):
    import v6_gate
    self.assertEqual({f"{i}/{c}" for i, cs in v6_gate.SECTIONS.items() for c in cs} - {r["name"] for r in self.rows}, set())

  def test_each_row_gone_and_each_result_changed(self):
    for i, r in enumerate(list(self.rows)):
      self.s["v6_fixed_list"]["rows"] = self.rows[:i] + self.rows[i + 1:]
      self.assertTrue(any(f"row {r['name']!r}: missing" == g for g in F.problems(self.s, F.IMAGE)))
      if r["result"] != F.MET:
        self.s["v6_fixed_list"]["rows"] = self.rows[:i] + [dict(r, result=F.MET)] + self.rows[i + 1:]
        self.assertTrue(any(g.startswith(f"row {r['name']!r}: ") and "result 'met'" in g for g in F.problems(self.s, F.IMAGE)))


if __name__ == "__main__":
  unittest.main()
