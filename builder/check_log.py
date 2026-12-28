"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The numbered checks of a build: each one passes, is skipped with a reason, or stops the build.
"""
import hashlib


class BuildError(Exception):
  """The build is refused. The message starts with the id of the check that refused it."""


def sha(data):
  return hashlib.sha256(data).hexdigest()


class CheckLog:
  """Base of build_image.Build: records every check as (id, name, "PASS" / "SKIP" / "FAIL", detail) and prints it."""

  def __init__(self, args, log=print):
    self.a = args
    self.log = log
    self.checks = []

  def ok(self, cid, name, detail=""):
    self.checks.append((cid, name, "PASS", detail))
    self.log(f"  PASS {cid} {name}" + (f": {detail}" if detail else ""))

  def fail(self, cid, name, detail):
    self.checks.append((cid, name, "FAIL", detail))
    raise BuildError(f"{cid} {name}: {detail}")

  def skip(self, cid, name, why):
    """An optional input is missing. A test build records the check as skipped; a car build is refused."""
    if getattr(self.a, "for_car", False):
      self.fail(cid, name, f"{why} (a car build runs every check)")
    self.checks.append((cid, name, "SKIP", why))
    self.log(f"  SKIP {cid} {name}: {why}")

  def need(self, cond, cid, name, detail_fail, detail_ok=""):
    """Pass if cond holds, else stop the build. A detail may be a callable: it runs only on the branch taken."""
    if not cond:
      self.fail(cid, name, detail_fail() if callable(detail_fail) else detail_fail)
    self.ok(cid, name, detail_ok() if callable(detail_ok) else detail_ok)

  def take(self, rows):
    """Record (id, name, result, detail) rows made by one of the check modules."""
    for cid, name, result, detail in rows:
      (self.ok if result == "PASS" else self.skip if result == "SKIP" else self.fail)(cid, name, detail)
