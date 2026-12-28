"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Joins the linked regions into what the image builder and the emulator read. build.sh calls it after the last link.

  1. Changes the call literals of region 1: the 24 words that hold the address of a function in region 1 and from now on
     name its replacement in region 2, 3 or 4, or in region 1's tail (src/cave.h). Each word has to be where the spec
     says and hold the address it says.
  2. Writes cave.bin: region 1's code, erased bytes, the tail.
  3. Changes the same words in cave.elf.
  4. Writes regions.json: address, length and sha256 of each region, every changed word, and the spec that was used.

usage: EPS_SPEC_DIR=... python3 -I assemble.py OUTDIR
"""
import hashlib
import json
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "checks"))
from build_output import Build, Elf, Refused, need  # noqa: E402

R1_ORG = 0x4BB00


def sha(b):
  return hashlib.sha256(b).hexdigest()


def change_call_literals(b, r1):
  """Region 1 with its call literals changed, and what was changed: {address: {old, old_symbol, new, new_symbol}}."""
  own = b.symbols("cave_r1.nm", "tT")
  new = {**b.symbols("cave2.nm"), **b.symbols("cave3.nm")}
  out, changed = bytearray(r1), {}
  for line in b.text("src/gen_call_literals.txt").splitlines():
    at, old_name, old, new_name, function = line.split()
    at, old = int(at, 16), int(old, 16)
    where = f"the word at {at:#x} by which {function} calls {old_name}"
    need(own.get("_" + old_name) == old, f"{where}: {old_name} is not at {old:#x} (consts.R2_LITERALS) in this build")
    lo = own["_" + function]
    hi = min((a for a in own.values() if a > lo), default=R1_ORG + len(r1))
    found = [a for a in range((lo + 3) & ~3, hi - 3, 4) if r1[a - R1_ORG:a - R1_ORG + 4] == struct.pack(">I", old)]
    need(found == [at], f"{where}: found at {[hex(a) for a in found]}")
    need("_" + new_name in new, f"{where}: there is no {new_name} in regions 2 to 4 or the tail")
    to = new["_" + new_name]
    struct.pack_into(">I", out, at - R1_ORG, to)
    changed[f"{at:#x}"] = {"old": f"{old:#x}", "old_symbol": old_name, "new": f"{to:#x}", "new_symbol": new_name}
  return bytes(out), changed


def change_elf(path, changed):
  elf = Elf(path)
  data, (addr, at, size) = bytearray(elf.data), elf.sections[".text"]
  for word, row in changed.items():
    o = at + int(word, 16) - addr
    need(at <= o < at + size and data[o:o + 4] == struct.pack(">I", int(row["old"], 16)),
         f"cave.elf: {word} is not {row['old']}")
    struct.pack_into(">I", data, o, int(row["new"], 16))
  with open(path, "wb") as f:
    f.write(data)


def main():
  b = Build(sys.argv[1])
  before, tail = b.read("cave_v52.bin"), b.read("cave1t.bin")
  code, changed = change_call_literals(b, before)
  gap = b.define("R1T_ORG") - R1_ORG - len(code)
  need(gap >= 0, f"region 1's code reaches its tail: {-gap} bytes too long")
  r1 = code + b"\xff" * gap + tail
  with open(b.path("cave.bin"), "wb") as f:
    f.write(r1)
  change_elf(b.path("cave.elf"), changed)

  def region(name, org, file, data, **more):
    return {"name": name, "org": org, "file": file, "length": len(data), "sha256": sha(data), **more}
  regions = [region("r1", R1_ORG, "cave.bin", r1,
                    v52_sha256=sha(before), code_length=len(code), code_sha256=sha(code))]
  for k in (2, 3, 4):
    file = f"cave{k}.bin"
    regions.append(region(f"r{k}", b.define(f"R{k}_ORG"), file, b.read(file), end_limit=b.define(f"R{k}_END")))
  in_tail = [w for w, row in changed.items() if row["new_symbol"] == "stage_clamp_v6"]
  spec = os.environ["EPS_SPEC_DIR"]
  of_consts = next(line.split()[-1] for line in b.header.splitlines() if "consts.py sha256" in line)
  now = {f: sha(open(os.path.join(spec, f), "rb").read()) for f in ("consts.py", "reference_model.py")}
  doc = {
    "regions": regions,
    "tail": {"function": "stage_clamp_v6", "org": b.define("R1T_ORG"), "length": len(tail), "sha256": sha(tail),
             "end_limit": b.define("R1T_END")},
    "tail_literals": {w: changed[w] for w in in_tail},
    "literals": {w: row for w, row in changed.items() if w not in in_tail},
    "spec": {"gen_consts_consts_sha256": of_consts, **{f"{f}_sha256_at_build": h for f, h in now.items()},
             "spec_dir": spec},
  }
  with open(b.path("regions.json"), "w") as f:
    json.dump(doc, f, indent=1)
  for r in regions:
    room = "" if r["name"] == "r1" else f", {r['end_limit'] - r['org'] - r['length']} free"
    print(f"region {r['name'][1]}: {r['length']} bytes at {r['org']:#x}{room}")
  print(f"{len(changed)} call literals changed")


if __name__ == "__main__":
  try:
    main()
  except Refused as e:
    sys.exit(f"REFUSED: {e}")
