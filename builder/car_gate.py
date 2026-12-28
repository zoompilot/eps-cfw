"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The gate for an image that may go into a car (--for-car). It comes after every other check of the build, and no option
switches any part of it off. The finished image must
  - be one of the two images in release_list.py,
  - come with a proof stamp that names exactly this image, cave, calibration and spec, and holds the image's list,
  - come with an owner decision that names exactly this image,
  - answer with our own version text, and be an image the spec allows in a car.
"""
import json
import os
import struct

import image_values as IV
import limit_tables as LT
import release_list
from check_log import BuildError, sha
from stock_image import CR, SWID_AT, SWID_NEW

STAMP_FORMAT = "zoompilot-eps-m1-proof-stamp/2"
OWNER_FORMAT = "zoompilot-eps-m1-owner-release/1"


def version_text_refusal(img):
  """openpilot and the flash kit know an EPS with angle control by its version text alone. Our code behind stock's text
  would look like a stock EPS."""
  if img[SWID_AT] == SWID_NEW:
    return None
  return f"our code behind another version text: byte {SWID_AT:#x} is {img[SWID_AT]:#04x}, ours is {SWID_NEW:#04x}"


def hold_refusal(name, img, torque_at, C):
  """consts.v6_for_car must say True for this calibration and image. It sees only the name, so whether the torque is raised
  is read from the image's own torque block too."""
  known = C.V6_CALS.get(name)
  if known is None:
    return f"{name} is not a calibration of the spec (V6_CALS)"
  if getattr(C, "v6_for_car", None) is None:
    return "the spec has no v6_for_car"
  if C.v6_for_car(name, sha(img)) is not True:
    return f"consts.v6_for_car({name}) is not True: {getattr(C, 'V6_HOLD', '') or 'no reason given'}"
  block = IV.cal6_parse(img[torque_at:torque_at + IV.CAL6_BYTES])
  raised = block["raise_mask"] != 0 and any(max(a, block["ceil_floor"]) > max(b, C.STK_FLOOR)
                                            for a, b in zip(block["ceil6"], C.STK6))
  if raised and list(known["cal6"]["ceil6"]) == list(C.STK6):
    return (f"the image's torque block is raised (ceil6 {block['ceil6']}) under the name of a calibration that is "
            f"not, {name}")
  return None


def torque_refusal(img, torque_at, C):
  """The largest ceiling and the largest word of either limit table, as consts.v6_over_ok judges them for this image."""
  ceiling = max(IV.cal6_parse(img[torque_at:torque_at + IV.CAL6_BYTES])["ceil6"])
  table = max(x for at in (LT.APP_VALS, LT.MON_VALS) for x in struct.unpack_from(f">{LT.N_KNOTS}h", img, at))
  if C.v6_over_ok(sha(img), ceiling, table):
    return None
  return f"ceiling {ceiling}, limit table {table}: over {C.REL_T0}, and not the one image allowed to be ({sha(img)[:12]})"


def read_json(path, what):
  """(the object, None) or (None, why not)."""
  if not path or not os.path.isfile(path):
    return None, f"{what} missing ({path})"
  try:
    with open(path) as f:
      data = json.load(f)
  except ValueError as e:
    return None, f"{what} unreadable: {e}"
  return (data, None) if isinstance(data, dict) else (None, f"{what} unreadable: not a JSON object")


def differences(data, want, what):
  return [f"{what} {k} = {data.get(k)!r}, need {v!r}" for k, v in want.items() if data.get(k) != v]


class CarGate:
  def car_gate(self, image_sha):
    """Raises BuildError with every reason at once."""
    img, C = bytes(self.img), self.C
    reasons = (version_text_refusal(img), hold_refusal(self.a.cal, img, CR.CAL6_ADDR, C),
               torque_refusal(img, CR.CAL6_ADDR, C))
    problems = [f"not for a car: {why}" for why in reasons if why]
    listed = release_list.applies(image_sha)
    if not listed:
      problems.append(f"no proof list for image {image_sha[:12]}: a car build needs one in release_list.py")
    stamp, why = read_json(self.a.proof_stamp, "proof stamp")
    if why:
      problems.append(why)
    else:
      problems += differences(stamp, self.stamp_fields(image_sha), "proof stamp")
      if listed:
        problems += release_list.problems(stamp, image_sha)
    decision, why = read_json(self.a.owner_decision, "owner decision file")
    if why:
      problems.append(why)
    else:
      problems += differences(decision, self.owner_fields(image_sha), "owner decision")
      problems += [f"owner decision lacks {k}" for k in ("owner", "date") if not decision.get(k)]
    if problems:
      raise BuildError("car build refused: " + "; ".join(problems))
    self.ok("E.1c", "the spec allows this image in a car, and its torque block agrees with its name")
    self.ok("E.2", "the proof stamp names this cave, spec and image", release_list.summary(image_sha))
    self.ok("E.3", "the owner decision names this image")

  def stamp_fields(self, image_sha):
    """What the proof stamp must say besides the image's list."""
    C = self.C
    return {"format": STAMP_FORMAT, "cave_bin_sha256": self.cave_sha, "cave_elf_sha256": self.elf_sha,
            "build_id": C.BUILD_ID, "cal_version": C.CAL_VERSION, "layout_version": C.LAYOUT_VERSION,
            "consts_sha256": self.spec_files["consts.py"], "confirmed_cals_sha256": self.spec_files["confirmed_cals.py"],
            "spec_dir": self.spec_label, "cal_name": self.a.cal, "cal_id": self.cal_id,
            "cal_block_sha256": sha(self.cal_blob), "image_sha256": image_sha}

  def owner_fields(self, image_sha):
    return {"format": OWNER_FORMAT, "image_sha256": image_sha, "cal_name": self.a.cal, "cal_id": self.cal_id,
            "decision": "approved"}
