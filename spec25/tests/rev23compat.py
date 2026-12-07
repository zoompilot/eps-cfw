"""Revision 2.3 behaviour rebuilt on the revision 2.4 code, one switch per 2.4 change, for the attribution of every
golden change against the 2.3 vectors kept in tests/golden/rev23/ (2.3 = spec23, firmware BUILD 0x05).

  compat(changes_on=()) -> context manager; inside it AngleRef (and every subclass) behaves as revision 2.3 except for
  the 2.4 changes named in changes_on. With changes_on = () it must reproduce every 2.3 golden byte for byte.

Changes (names used in the report's change table):
  gapdet   A: call-gap detector (tick words, fade witness) -> gap_reset + reason 12; off = only predicted gaps
  stalet   A: staleness in TCNT_1 counts; off = in cave calls
  fade0    A: forcing the stock fade sets the slot reference to the delivered output (0 after a gap); off = 2.3
  bounds   B: CAL_BOUNDS + cap-slope rule in validate_cal, and the v3 reshape; off = 2.3 validate_cal, 2.3 tables
  fwrange  C: the cave's range check of the block at magic init; off = magic/version/length/sum only
  scrub    C: rolling re-check of the calibration sum and the per-call range check of the output-bounding words;
           off = checked at magic init only
  sanity   D: state invariants -> reason 13 + re-init; off = none
  calv5    CAL_VERSION 5; off = 4 (only the cal_id on page IDENT can show it)
  wire     BUILD_ID 0x06; off = 0x05
"""
import contextlib

import angle_ref_mazda as A
import consts as C
import rev24compat as R24

CHANGES = ("gapdet", "stalet", "fade0", "bounds", "fwrange", "scrub", "sanity", "calv5", "wire")
ON = set()
_HOOKS = ("stage_ticks", "stale_due", "fade_entry", "stage_scrub", "state_ok")
_BASE = {k: getattr(A.AngleRef, k) for k in _HOOKS}
_BASE_RANGES = A.Cal.ranges_ok


def _stage_ticks(self):
  if "gapdet" in ON:
    return _BASE["stage_ticks"](self)
  _BASE["stage_ticks"](self)          # keep the words current (state block only), never report a gap
  return False


def _stale_due(self):
  if "stalet" in ON:
    return _BASE["stale_due"](self)
  return self.st("since_good") >= self.cal.s32("stale_ticks")


def _fade_entry(self, gain_in):
  if "fade0" in ON:
    _BASE["fade_entry"](self, gain_in)


def _stage_scrub(self, *a):
  if "scrub" in ON:
    _BASE["stage_scrub"](self, *a)
  else:
    self._live_ok = True              # 2.3 had no range check: every word reaches the arithmetic


def _state_ok(self):
  return _BASE["state_ok"](self) if "sanity" in ON else True


def _ranges_ok(self):
  return _BASE_RANGES(self) if "fwrange" in ON else True


_PATCH = {"stage_ticks": _stage_ticks, "stale_due": _stale_due, "fade_entry": _fade_entry,
          "stage_scrub": _stage_scrub, "state_ok": _state_ok}


@contextlib.contextmanager
def compat(changes_on=()):
  """spec25: revision 2.3 = revision 2.4 (rev24compat with every 2.5 change off) minus the 2.4 changes."""
  with R24.compat(()):
    with _compat23(changes_on) as cls:
      yield cls


@contextlib.contextmanager
def _compat23(changes_on=()):
  """Re-entrant: the state in force when entered (hooks, switches, constants) is restored on exit, so a test running
  under compat(()) can nest rev22compat (which itself enters compat(()))."""
  saved = {k: getattr(C, k) for k in ("REV24_BOUNDS", "REV24_RESHAPE", "CAL_VERSION", "BUILD_ID")}
  saved_hooks = {k: A.AngleRef.__dict__[k] for k in _HOOKS}
  saved_ranges = A.Cal.ranges_ok
  saved_on = set(ON)
  ON.clear()
  ON.update(changes_on)
  for k, f in _PATCH.items():
    setattr(A.AngleRef, k, f)
  A.Cal.ranges_ok = _ranges_ok
  try:
    C.REV24_BOUNDS = C.REV24_RESHAPE = "bounds" in ON
    C.CAL_VERSION = 5 if "calv5" in ON else 4
    C.BUILD_ID = 0x06 if "wire" in ON else 0x05
    yield A.AngleRef
  finally:
    for k, v in saved.items():
      setattr(C, k, v)
    for k, f in saved_hooks.items():
      setattr(A.AngleRef, k, f)
    A.Cal.ranges_ok = saved_ranges
    ON.clear()
    ON.update(saved_on)
