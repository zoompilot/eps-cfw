"""Revision 2.4 behaviour rebuilt on the revision 2.5 code, one switch per 2.5 change, for the attribution of every
golden change against the 2.4 vectors kept in tests/golden/rev24/ (2.4 = spec24, firmware BUILD 0x06, commit acf0e3f).

  compat(changes_on=()) -> context manager; inside it AngleRef behaves as revision 2.4 except for the 2.5 changes
  named in changes_on. With changes_on = () it must reproduce every 2.4 golden byte for byte. The engage-seed routine
  is a separate model (engage_seed.py) that 2.4 does not have; a 2.4 vector never runs it.

Changes (names used in the report's change table):
  permit   the main cave writes the seed permit pair (state block 0x080/0x082) at the end of every call; off = not
  seedtele page TBAR byte 6 = the seed routine's count; off = 0
  (revision 2.5.2: inside compat the cross-field calibration rules are off, consts.CROSS_ON; 2.4 and 2.5 had none.
   Revision 2.5.3: inside compat lock_a / cap_a / taper_zero_a have their 640 deg bounds again, consts.LOCK_BOUNDS_25;
   2.4's lock is 520 deg. Revision 2.5.4: inside compat the busy-0x6B2 counter hand-back is off,
   AngleRef.tx_hand_back returns False; 2.4 to 2.5.3 had none)
  calv6    calibration v6: seed_n / seed_n_cmp before sum_fix (4128 bytes), CAL_VERSION 6; off = v5 layout (4124)
  lock     lock_a 484 deg with the owner's tags; off = 520 deg tagged [open] (cap_a / taper_zero_a are 470 in both)
  block    main state block 0x200 bytes (the seed block above it); off = 0x300
  wire     BUILD_ID 0x07; off = 0x06
  gaparm   a reported CALL_GAP call disarms after the intake (ARMED 0 on its frame); off = 2.4 (a STANDBY on that call
           arms it)
  scrub    64 halfwords per call, rotating range check (8 words) plus the before-use words; off = 2.4 (256 halfwords,
           all 126 range words every call)
  caladdr  CAL_ADDR 0x4EC00; off = 0x4E000
  caltotal with cal_state != 1 intake and feedback read no calibration word; off = 2.4 (they read it whatever cal_state)
"""
import contextlib

import angle_ref_mazda as A
import consts as C
from rev254compat import law254

CHANGES = ("permit", "seedtele", "calv6", "lock", "block", "wire", "gaparm", "scrub", "caltotal", "caladdr")
ON = set()
_BASE = {"write_permit": A.AngleRef.write_permit, "seed_count_byte": A.AngleRef.seed_count_byte,
         "gap_disarm": A.AngleRef.gap_disarm, "cal_live": A.AngleRef.cal_live,
         "tx_hand_back": A.AngleRef.tx_hand_back}
LOCK_24 = (520 * C.A_PER_DEG, "[open] lock")
OPEN_24 = {"cap_a": "[open] from lock", "taper_zero_a": "[open] from lock"}


def _write_permit(self):
  if "permit" in ON:
    _BASE["write_permit"](self)


def _gap_disarm(self):
  if "gaparm" in ON:
    _BASE["gap_disarm"](self)


def _cal_live(self):
  return _BASE["cal_live"](self) if "caltotal" in ON else True


def _tx_hand_back(self):
  return False          # revision 2.5.4 only (not a 2.5 change): off for every older revision


def _seed_count_byte(self):
  return _BASE["seed_count_byte"](self) if "seedtele" in ON else 0


@contextlib.contextmanager
def compat(changes_on=()):
  """Re-entrant (restores what was in force on entry), so rev23compat can enter it with () first. Revision 2.6.0:
  every older revision runs the 2.5.4 loop law (rev254compat.law254), entered first."""
  with law254():
    with _compat(changes_on) as cls:
      yield cls


@contextlib.contextmanager
def _compat(changes_on=()):
  names = ("CAL_VERSION", "BUILD_ID", "STATE_SIZE", "SCRUB_HALFWORDS", "CAL_ADDR", "CODE_HEADROOM_BUILD4")
  saved = {k: getattr(C, k) for k in names}
  saved_layout = C.REV25_LAYOUT
  saved_cross = C.CROSS_ON
  saved_bounds = {k: C.CAL_BOUNDS[k] for k in C.LOCK_BOUNDS_25}
  saved_def = {k: C.CAL_DEFAULT[k] for k in ("lock_a", "cap_a", "taper_zero_a")}
  saved_hooks = {k: A.AngleRef.__dict__[k] for k in _BASE}
  saved_on = set(ON)
  ON.clear()
  ON.update(changes_on)
  A.AngleRef.write_permit = _write_permit
  A.AngleRef.seed_count_byte = _seed_count_byte
  A.AngleRef.gap_disarm = _gap_disarm
  A.AngleRef.cal_live = _cal_live
  A.AngleRef.tx_hand_back = _tx_hand_back
  try:
    C.CROSS_ON = False
    C.CAL_BOUNDS.update(C.LOCK_BOUNDS_25)
    C.CAL_VERSION = 6 if "calv6" in ON else 5
    C.set_rev25_layout("calv6" in ON)
    C.BUILD_ID = 0x07 if "wire" in ON else 0x06
    C.STATE_SIZE = 0x200 if "block" in ON else 0x300
    C.SCRUB_HALFWORDS = 64 if "scrub" in ON else C.SCRUB_HALFWORDS_24
    C.CAL_ADDR = 0x4EC00 if "caladdr" in ON else C.CAL_ADDR_24
    C.CAL_HEADROOM = C.CAVE_END + 1 - C.CAL_ADDR - C.CAL_LENGTH
    C.CODE_HEADROOM_BUILD4 = C.CAL_ADDR - C.CODE_END_BUILD4
    if "lock" not in ON:
      C.CAL_DEFAULT["lock_a"] = LOCK_24
      for k, tag in OPEN_24.items():
        C.CAL_DEFAULT[k] = (C.CAL_DEFAULT[k][0], tag)
    yield A.AngleRef
  finally:
    for k, v in saved.items():
      setattr(C, k, v)
    C.set_rev25_layout(saved_layout)
    C.CROSS_ON = saved_cross
    C.CAL_BOUNDS.update(saved_bounds)
    C.CAL_DEFAULT.update(saved_def)
    for k, f in saved_hooks.items():
      setattr(A.AngleRef, k, f)
    ON.clear()
    ON.update(saved_on)
