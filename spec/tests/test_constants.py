"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The layout: versions, the state block, the flash regions and the redirected pointers.
"""
import ast
import hashlib
import os

from helpers import A, C
from scenarios import HERE

SPEC = os.path.dirname(HERE)


def test_the_constants_fit_together():
  assert C.v6_asserts()
  assert (C.BUILD_ID, C.CAL_VERSION, C.LAYOUT_VERSION) == (0x16, 12, 5)


def test_the_state_block():
  """No two words overlap, each is aligned to its size, and all but the last word of the block, which survives a restart,
  lie inside its first 256 bytes."""
  end = 0
  for name, (off, kind) in sorted(C.STATE_FIELDS.items(), key=lambda x: x[1][0]):
    size = 8 if kind == "b8" else A.SIZE[kind]
    assert off >= end and (kind == "b8" or off % size == 0), name
    end = off + size
    assert end <= C.STATE_USED == 0x100 or C.TK_KEEP_OFF <= off and end <= C.STATE_SIZE, name
  assert C.STATE_FIELDS["rl_hi"] == (0x0E0, "s16") and C.STATE_FIELDS["away"] == (0x0E2, "s16")
  assert C.STATE_FIELDS["env_w"] == (0x0DC, "u32")


def test_the_redirected_pointers():
  """Region 1 is frozen, so a function of it is replaced by changing the pointer it is called through. All 24 of them, and
  three by name: the unit change of the output, and the divide of the self-check, go to functions of the other regions."""
  assert len(C.R2_LITERALS) == 24 and set(C.R2_LITERALS) == set(C.R2_LITERAL_FUNCS)
  assert C.R2_LITERALS[0x4DE68] == ("mul_shr14", 0x4BBD4, "mul_shr14_env") and C.R2_LITERAL_FUNCS[0x4DE68] == "stage_output"
  assert C.R2_LITERALS[0x4DE60] == ("mul_shr16", 0x4BBE0, "mul_shr16_v53")
  assert C.R2_LITERALS[0x4E14C] == ("udiv24", 0x4BC0C, "udiv24_v6") and C.R2_LITERAL_FUNCS[0x4E14C] == "steer"


def test_the_flash_regions():
  assert C.CAVE_REGIONS[-1] == (C.R3_ORG, C.R3_END)
  assert (C.R3_ORG, C.R3_END, C.CAL6_ADDR) == (0x574B0, 0x57BA0, 0x57BA0)
  assert (C.R2_ORG, C.R2_END, C.CAL53_ADDR) == (0x5B1DC, 0x5BFE4, 0x5BFE4)


# ---- the hash over the spec -----------------------------------------------------------------------------------------
def spec_imports(path):
  """The files of spec/ that a Python file imports, anywhere in it."""
  out = set()
  for n in ast.walk(ast.parse(open(path).read())):
    names = [a.name for a in n.names] if isinstance(n, ast.Import) else [n.module] if isinstance(n, ast.ImportFrom) else []
    out |= {f"{m}.py" for m in names if m and os.path.isfile(os.path.join(SPEC, f"{m}.py"))}
  return out


def test_the_hash_covers_every_file_the_header_is_made_from():
  """SPEC_FILES holds consts.py, what the header generator imports from spec/, and all that those import in turn. A file
  missing there could change without the builder noticing that the compiled code is older."""
  todo = {"consts.py"} | spec_imports(os.path.join(os.path.dirname(SPEC), "firmware", "gen", "gen_consts.py"))
  assert {"reference_model.py", "engage_seed.py"} <= todo
  seen = set()
  while todo:
    name = todo.pop()
    seen.add(name)
    todo |= spec_imports(os.path.join(SPEC, name)) - seen
  assert len(C.SPEC_FILES) == len(set(C.SPEC_FILES)) and seen <= set(C.SPEC_FILES)


def test_spec_sha256(tmp_path, monkeypatch):
  """The hash as the generator and the builder may work it out themselves. One byte changed in any of the files changes
  it."""
  parts = [n.encode() + b"\0" + open(os.path.join(SPEC, n), "rb").read() + b"\0" for n in C.SPEC_FILES]
  want = hashlib.sha256(b"".join(parts))
  assert C.spec_sha256() == want.hexdigest()
  for name in C.SPEC_FILES:
    (tmp_path / name).write_bytes(open(os.path.join(SPEC, name), "rb").read())
  monkeypatch.setattr(C, "__file__", str(tmp_path / "consts.py"))
  assert C.spec_sha256() == want.hexdigest()
  for name in C.SPEC_FILES:
    good = (tmp_path / name).read_bytes()
    (tmp_path / name).write_bytes(good + b"\n")
    assert C.spec_sha256() != want.hexdigest(), name
    (tmp_path / name).write_bytes(good)
