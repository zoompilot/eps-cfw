"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Which spec is this? The only place in the builder that hashes the spec's files.

One sha256 stands for the values of the spec: consts.spec_sha256(), which covers every file in consts.SPEC_FILES. A spec
without that function has all its values in consts.py, and the sha256 of that file stands for it. Three things carry it: the
header the firmware build generates (check 4.20 compares it), the reports, and the proof stamp of a car build.
"""
import os
import re

from check_log import BuildError, sha

# The builder imports these. calibration.py is not in every spec.
MODULES = ("consts.py", "reference_model.py", "engage_seed.py", "confirmed_cals.py")
OPTIONAL_MODULES = ("calibration.py",)
SHA256 = r"[0-9a-f]{64}"
IN_HEADER = re.compile(rf"(?:consts\.py|spec) sha256 ({SHA256})\b")


def spec_hashes(folder, consts):
  """(the sha256 that stands for the spec, {file: sha256}) of the spec in this folder, imported as consts."""
  own = getattr(consts, "SPEC_FILES", None)
  whole = getattr(consts, "spec_sha256", None)
  if (own is None) != (whole is None) or own is not None and "consts.py" not in own:
    raise BuildError("0.1 spec: consts.py must have both SPEC_FILES, with itself in it, and spec_sha256(), or neither")
  present = tuple(f for f in OPTIONAL_MODULES if os.path.isfile(os.path.join(folder, f)))
  files = {}
  for name in (*MODULES, *present, *(own or ())):
    path = os.path.join(folder, name)
    if not os.path.isfile(path):
      raise BuildError(f"0.1 spec folder {folder} lacks {name}")
    with open(path, "rb") as f:
      files[name] = sha(f.read())
  value = whole() if whole else files["consts.py"]
  if not isinstance(value, str) or not re.fullmatch(SHA256, value):
    raise BuildError(f"0.1 spec: spec_sha256() gives {value!r}, not a sha256")
  return value, files


def hash_in_header(text):
  """The sha256 in the firmware's generated header gen_consts.h. None unless there is exactly one."""
  found = set(IN_HEADER.findall(text))
  return found.pop() if len(found) == 1 else None
