"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Negative control for the amended 8.6 refuse rule (criteria.md, amendment A86, 2026-12-08). One deliberately wrong
cave/spec PAIR in which a refusal really does change control behaviour: on every busy-0x6B2 hand-back the cave, and
the matching spec class, also step the latched motor reference ref_m16 by one count (1/16 deg). Cave and spec agree
on every call (so the spec-mismatch part of the rule cannot see it), but the refused run's control state never
reconverges with the good run's and its slot moves on ticks where the cave read the same inputs. The amended rule
must fail on it; the same mutant cave run against the unmodified spec must fail the zero-mismatch part.

Not a change to the cave or the spec: the mutant is built into proof/out/<image>/neg86/ by proof/build_neg.sh (this
file as its APPLY_PY) and the spec class is only installed by proof/loopx.py --neg86-spec for those runs.

The whole-firmware image: the builder refuses the mutant at its check 4.19 (Capstone and objdump disagree on 2 of
its instructions), and a negative control is not a reason to relax the builder, so `image` makes the TEST image the
way the builder lays a cave in: the evaluated image with its cave bytes replaced by the mutant's (0xFF up to the
calibration block), then re-sealed with build_m1.seal (CRC-A, CRC-B, SUM-16) and
checked with build_m1.verify_seals. Only the cave bytes and the seal words may differ from the evaluated image.

usage:
  neg86.py NAME SRC_DIR                    apply the cave edit to SRC_DIR/cave.c (build_neg.sh calls it this way)
  neg86.py image BASE_IMG CAVE_DIR OUT     the TEST image with CAVE_DIR/cave.bin in place of the evaluated cave
  neg86.py --list                          the control names
"""
import os
import sys

# anchor: the last line of tx_send's hand-back branch, as neg/apply.py 0b9185b9 uses it
PAGE = '      ST->page_ix = (uint8_t)((ST->page_ix - 1) & PAGE_MASK);\n'
CONTROLS = {
  "neg_a86_hb_ref_m16": [(PAGE + "      return;\n", PAGE + "      ST->ref_m16 = ST->ref_m16 + 1;\n      return;\n")],
}


def spec_class(name, A):
  """The spec side of the pair: AngleRef whose tx_hand_back makes the same extra write as the cave edit."""
  assert name == "neg_a86_hb_ref_m16", name

  class HandBackRefM16(A.AngleRef):
    """Hands back as the spec says, then steps ref_m16 by +1 (s32 wrap, as the cave's -fwrapv add)."""

    def tx_hand_back(self):
      if not super().tx_hand_back():
        return False
      v = self.st("ref_m16") + 1
      self.set("ref_m16", ((v + (1 << 31)) % (1 << 32)) - (1 << 31))
      return True
  return HandBackRefM16


def make_image(base, cave_dir, out):
  here = os.path.dirname(os.path.abspath(__file__))
  sys.path.insert(0, os.path.join(os.path.dirname(here), "builder"))
  sys.path.insert(0, os.environ["EPS_SPEC_DIR"])
  import build_m1 as BM  # noqa: E402  (read-only import: its seal functions)
  import consts as C  # noqa: E402
  img = bytearray(open(base, "rb").read())
  cave = open(os.path.join(cave_dir, "cave.bin"), "rb").read()
  lo, hi = C.CAVE_START, C.CAL_ADDR
  if lo + len(cave) > hi:
    raise SystemExit(f"mutant cave {len(cave)} B does not fit below the calibration block")
  img[lo:hi] = cave + b"\xff" * (hi - lo - len(cave))
  BM.seal(img)
  bad = [v for v in BM.verify_seals(img) if not v[3]]
  if bad:
    raise SystemExit(f"seals do not verify: {bad}")
  b0 = open(base, "rb").read()
  seal_words = {a + i for a, n in ((BM.CRC_A[2], 4), (BM.CRC_B[2], 4), (BM.SUM[2], 2)) for i in range(n)}
  diff = [i for i in range(len(img)) if img[i] != b0[i] and not (lo <= i < hi) and i not in seal_words]
  if diff:
    raise SystemExit(f"bytes outside the cave and the seal words differ: {[hex(i) for i in diff[:8]]}")
  open(out + ".tmp", "wb").write(bytes(img))
  os.replace(out + ".tmp", out)
  print(f"{out}: cave {len(cave)} B, {sum(1 for i in range(len(img)) if img[i] != b0[i])} bytes differ from {base}")


def main():
  if sys.argv[1] == "--list":
    print(" ".join(CONTROLS))
    return
  if sys.argv[1] == "image":
    make_image(*sys.argv[2:5])
    return
  name, src = sys.argv[1], sys.argv[2]
  p = os.path.join(src, "cave.c")
  s = open(p).read()
  for old, new in CONTROLS[name]:
    if s.count(old) != 1:
      raise SystemExit(f"{name}: anchor occurs {s.count(old)} times in cave.c, want 1")
    s = s.replace(old, new)
  open(p, "w").write(s)


if __name__ == "__main__":
  main()
