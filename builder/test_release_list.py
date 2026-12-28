"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

release_list.py: a proof stamp passes only with exactly the rows listed for its image. Most tests use a made-up list with a row
of every kind (image_fixtures.Records) and change one thing at a time. The real lists are checked as far as they are in this
repository; their rows with the paths of the logs are private (EPS_PROOF_ROWS, EPS_PROOF_ROWS_ALL).
"""
import copy
import json
import os
import tempfile
import unittest

import release_list as L
from image_fixtures import Records, sha, write

OTHER = "2ff6f3af7a8cdf8a00ddb41210d49aa80eb4414f8dd850ad613e0e9a90b8796b"          # an image without a list


class MadeUpList(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.outside = folder.name
    self.records = Records(os.path.join(folder.name, "records"))
    self.rows = self.records.rows

  def ask(self, rows=None, image=L.IMAGE, listed=None, follow=False, **more):
    """The problems of a stamp with these rows. follow: the checksum of the table is the one of these rows, as if a wrong list
    had been written into release_list.py."""
    rows = self.rows if rows is None else rows
    listed = dict(listed or {}, **({"table": L.table_sha(rows)} if follow else {}))
    with self.records.listed(image, **listed):
      return L.problems({**self.records.in_stamp(image, rows), **more}, image)

  def changed(self, i, **fields):
    rows = copy.deepcopy(self.rows)
    rows[i].update(fields)
    return rows

  def without(self, i, field):
    rows = copy.deepcopy(self.rows)
    del rows[i][field]
    return rows

  def refused(self, problems, text):
    self.assertTrue(any(text in p for p in problems), (text, problems))

  def test_whole_list(self):
    for image in (L.IMAGE, L.IMAGE_ALL):
      with self.subTest(image[:8]):
        self.assertEqual(self.ask(image=image), [])

  def test_row_missing_added_or_twice(self):
    for i, row in enumerate(self.rows):
      for follow in (False, True):
        self.refused(self.ask([*self.rows[:i], *self.rows[i + 1:]], follow=follow), f"row {row['name']!r}: missing")
      self.refused(self.ask([*self.rows, row], follow=True), f"row {row['name']!r}: 2 times")
    for kind in L.KINDS:
      rows = [*self.rows, {"name": "new", "result": kind, "ran_on": "x", "logs": []}]
      self.refused(self.ask(rows, follow=True), "row 'new': not in this image's list")
      self.refused(self.ask(rows), "the table is not the listed one")

  def test_every_other_result(self):
    for i, row in enumerate(self.rows):
      for result in (*L.KINDS, "pass", "MET", "met ", None, True):
        if result != row["result"]:
          with self.subTest(row["name"], result=result):
            self.refused(self.ask(self.changed(i, result=result), follow=True), f"row {row['name']!r}: ")

  def test_row_that_was_not_met_called_met(self):
    for i in (2, 3, 5, 6):
      rows = self.changed(i, result=L.MET, logs=self.rows[0]["logs"])
      del rows[i]["why"]
      self.refused(self.ask(rows, follow=True), f"result 'met', listed as {self.rows[i]['result']!r}")

  def test_text_order_or_field_changed(self):
    self.refused(self.ask(self.changed(0, ran_on="something else")), "the table is not the listed one")
    self.refused(self.ask(self.rows[::-1]), "the table is not the listed one")
    self.refused(self.ask(self.changed(0, note="x"), follow=True), "row 'a': fields")
    self.refused(self.ask(self.changed(0, ran_on=" "), follow=True), "row 'a': doesn't say what it ran on")
    for i, row in enumerate(self.rows):
      for field in set(row) - {"name"}:
        with self.subTest(row["name"], without=field):
          self.refused(self.ask(self.without(i, field), follow=True), f"row {row['name']!r}: fields")

  def test_reason(self):
    for i in (2, 3, 5, 6):
      for why in ("", "  ", None, 5):
        self.refused(self.ask(self.changed(i, why=why), follow=True), f"row {self.rows[i]['name']!r}: doesn't say why")
    for i in (0, 4):                                       # a row that needs none must not have one
      self.refused(self.ask(self.changed(i, why="x"), follow=True), f"row {self.rows[i]['name']!r}: fields")

  def test_log_changed_missing_or_absent(self):
    self.records.log("a2.txt", "changed")
    self.refused(self.ask(), "row 'a': a2.txt has")
    self.records.log("a2.txt")
    self.assertEqual(self.ask(), [])
    self.records.log("g.txt", "changed")                   # the log of a row that is a gap counts too
    self.refused(self.ask(), "row 'g': g.txt has")
    self.records.log("g.txt")
    os.remove(os.path.join(self.records.root, "c.txt"))
    self.refused(self.ask(), "row 'c': c.txt is not there")
    for i in (0, 2):
      self.refused(self.ask(self.changed(i, logs=[]), follow=True), f"row {self.rows[i]['name']!r}: no log")
    for logs in (None, "b.txt", ["b.txt"], [{"path": "b.txt"}]):
      self.refused(self.ask(self.changed(1, logs=logs), follow=True), "row 'b': logs are not")
    self.records.log("c.txt")
    new = self.records.log("b.txt", "changed")             # with its own new checksum in the stamp
    self.refused(self.ask(self.changed(1, logs=[new])), "the table is not the listed one")

  def test_log_outside_the_records(self):
    outside = os.path.join(self.outside, "out.txt")
    write(b"b", outside)
    os.symlink(outside, os.path.join(self.records.root, "link.txt"))
    for path in ("../out.txt", outside, "link.txt", "", None):
      with self.subTest(path):
        self.refused(self.ask(self.changed(1, logs=[{"path": path, "sha256": sha(b"b")}]), follow=True), "row 'b': path")

  def test_replaced_row(self):
    self.refused(self.ask(self.changed(4, by=["b"]), follow=True), "row 'e': replaced by")
    # nothing, a gap, itself, a row that doesn't apply, no row at all
    for by in ((), ("d",), ("e",), ("f",), ("nobody",)):
      with self.subTest(by):
        names = {**self.records.names, L.REPLACED: {"e": by}}
        self.refused(self.ask(self.changed(4, by=list(by)), listed={"names": names}, follow=True),
                     "row 'e': no row that ran took its place")

  def test_list_of_another_image(self):
    with self.records.listed(L.IMAGE_ALL):
      self.refused(L.problems(self.records.in_stamp(L.IMAGE), L.IMAGE_ALL),
                   f"the release list is for image {L.IMAGE[:12]}")
      self.refused(L.problems(self.records.in_stamp(OTHER), OTHER), f"no proof list for image {OTHER[:12]}")

  def test_signed_record(self):
    self.records.log("ruling.md", "changed later")
    self.refused(self.ask(), "ruling.md has")

  def test_form_of_the_stamp(self):
    listed = self.records.in_stamp(L.IMAGE)["v6_fixed_list"]
    for stamp in ({}, {"v6_fixed_list": None}, {"v6_fixed_list": {**listed, "rows": {}}},
                  {"v6_fixed_list": {**listed, "more": 1}},
                  *({"v6_fixed_list": {k: v for k, v in listed.items() if k != field}} for field in listed)):
      with self.subTest(sorted(stamp.get("v6_fixed_list") or ())), self.records.listed(L.IMAGE):
        self.refused(L.problems(stamp, L.IMAGE), "holds no release list")
    with self.records.listed(L.IMAGE):
      self.refused(L.problems({"v6_fixed_list": {**listed, "format": "x"}}, L.IMAGE), "format 'x'")
    for old in ("proofs", "v6_sections", "v6_images"):
      self.refused(self.ask(**{old: []}), f"the stamp carries {old}")

  def test_incomplete_list_in_the_builder(self):
    names = self.records.names
    for listed in ({"table": None}, {"ruling": None}, {"names": {**names, L.MET: ()}}):
      with self.subTest(listed):
        self.refused(self.ask(listed=listed), "this image's list is not complete")
    self.refused(self.ask(listed={"names": {**names, L.GAP: ("d", "g", "a")}}), "listed twice")

  def test_summary(self):
    with self.records.listed(L.IMAGE):
      text = L.summary(L.IMAGE)
    self.assertIn("7 rows: 2 met, 1 not met as written (no objection), 2 gaps (not run), "
                  "1 not run and replaced by other rows, 1 don't apply", text)


class RealLists(unittest.TestCase):
  """The two lists in release_list.py. They belong to signed records and must not change."""

  def test_only_two_images(self):
    self.assertEqual(set(L.LISTS), {L.IMAGE, L.IMAGE_ALL})
    self.assertEqual((L.IMAGE[:8], L.IMAGE_ALL[:8]), ("19393dc8", "59f571e2"))
    for image in (OTHER, "0" + L.IMAGE[1:], L.IMAGE[:12], L.IMAGE.upper(), "", None):
      with self.subTest(image):
        self.assertFalse(L.applies(image))
        self.assertIn("no proof list for image", L.problems(self.empty(image), image)[0])

  def empty(self, image):
    return {"v6_fixed_list": {"format": L.FORMAT, "image_sha256": image, "rows": []}}

  def test_data_is_unchanged(self):
    """The names, the checksum of the table and the signed record of each image, and what they must add up to."""
    for image, counts, digest in ((L.IMAGE, [24, 12, 17, 67, 21],
                                   "8b21ef5cc2c821573ceb7adb9fc410993368c56bc3b1dae9e622ec7d2c71d223"),
                                  (L.IMAGE_ALL, [10, 1, 4, 0, 0],
                                   "63ed95cbbe5a40842615b413b649ca40236a12b03ddb1210a83a1d3753be9e00")):
      names, table, ruling = L.LISTS[image]
      with self.subTest(image[:8]):
        self.assertEqual(sha(json.dumps([[names, table, ruling]], sort_keys=True).encode()), digest)
        self.assertEqual([len(names[k]) for k in L.KINDS], counts)
        ran = {*names[L.MET], *names[L.NOT_MET]}
        self.assertTrue(all(by and set(by) <= ran for by in names[L.REPLACED].values()))
        self.assertIn(f"list of {sum(counts)} rows", L.summary(image))

  def test_every_listed_row_is_needed(self):
    for image in L.LISTS:
      problems, names = L.problems(self.empty(image), image), L.LISTS[image][0]
      with self.subTest(image[:8]):
        self.assertEqual({p for p in problems if p.endswith(": missing")},
                         {f"row {n!r}: missing" for k in L.KINDS for n in names[k]})
        self.assertTrue(any("the table is not the listed one" in p for p in problems))

  def private_rows(self, variable):
    path = os.environ.get(variable, "")
    if not os.path.isfile(path):
      self.skipTest(f"{variable} is not set: the rows with their logs are private")
    with open(path) as f:
      return json.load(f)

  def test_private_rows(self):
    for image, variable in ((L.IMAGE, "EPS_PROOF_ROWS"), (L.IMAGE_ALL, "EPS_PROOF_ROWS_ALL")):
      with self.subTest(image[:8]):
        rows = self.private_rows(variable)
        stamp = self.empty(image)
        stamp["v6_fixed_list"]["rows"] = rows
        self.assertEqual(L.problems(stamp, image), [])
        for i, row in enumerate(rows):
          stamp["v6_fixed_list"]["rows"] = [*rows[:i], *rows[i + 1:]]
          self.assertIn(f"row {row['name']!r}: missing", L.problems(stamp, image))
          if row["result"] != L.MET:
            stamp["v6_fixed_list"]["rows"] = [*rows[:i], dict(row, result=L.MET), *rows[i + 1:]]
            self.assertTrue(any(p.startswith(f"row {row['name']!r}: ") and "result 'met'" in p
                                for p in L.problems(stamp, image)))


if __name__ == "__main__":
  unittest.main()
