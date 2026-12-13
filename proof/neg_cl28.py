"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.8 (proof/criteria_28.md U1, owner-approved 2026-12-11): the mutant caves verify/closedloop87_28 needs for
8.7's judged negative controls, rebuilt on the 2.8 sources because the 2.6.4 controls they used no longer apply (their
anchors are gone in 2.8; proof/out/neg28/NOT_APPLICABLE.txt). Same intent, one control each, edits listed below:

  neg_c28_no_range_check          (N3K9, the K7/K8 constructions; was neg_no_range_check) init and scrub range checks off:
                                ranges_ok returns 1, row_words_ok_i / row_words_ok return 1 (word_ok is deleted in 2.8)
  neg_c28_no_cross_release_bound  (N4pp; was neg_no_cross_release_bound) cross_ok without the release_bound rule and
                                without the 2.7 hand_over rule that also bounds the release ramp
  neg_c28_old_lock_bounds         (N6W; was neg_old_lock_bounds) the cap_a and taper_zero_a range rows widened to 102399 /
                                102400 A (640 deg); lock_a left the block in 2.8, so its row is not there to widen
  neg_c28_n5m                     (N5M) proof/neg_n5m.py's two edits (rate limiter removed, slew monitor off), unchanged

Built by proof/build_neg.sh with this file as APPLY_PY (NEG_EXTRA_CFLAGS=-fno-jump-tables, as the 2.8 firmware build)
into verify/closedloop87_28/out/prop/<name>; built as verify/closedloop87_28/run87.py names when one is missing.

usage:
  neg_cl28.py NAME SRC_DIR      apply NAME's edits to SRC_DIR (build_neg.sh calls it this way)
  neg_cl28.py --list
"""
import os
import sys

SIG = "NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {\n"
ROWI = ("static inline __attribute__((always_inline)) int32_t row_words_ok_i(const struct cal_row *r, int32_t i0, "
        "int32_t cnt) {\n")
CONTROLS = {
  "neg_c28_no_range_check": [
    ("cave.c", "NOINLINE int32_t ranges_ok(void) {\n", "NOINLINE int32_t ranges_ok(void) {\n  return 1;\n"),
    ("cave.c", ROWI, ROWI + "  if (r) return 1;                         /* control */\n"),
    ("cave.c", "static int32_t row_words_ok(int32_t k, int32_t i0, int32_t cnt) {\n",
     "static int32_t row_words_ok(int32_t k, int32_t i0, int32_t cnt) {\n  if (k >= 0) return 1;                     /* control */\n"),
  ],
  "neg_c28_no_cross_release_bound": [
    ("cave.c", "    if (ticks > RELEASE_BOUND_TICKS) return 0;\n", "    (void)ticks;\n"),
    ("cave.c", "    if (CAL_S32(CAL_law_stock_n) + ticks > HAND_OVER_TICKS) return 0;\n", ""),
  ],
  "neg_c28_old_lock_bounds": [
    ("gen_consts.h", "  {1, 76799u, 0x004C, 1, 14},", "  {1, 102399u, 0x004C, 1, 14},"),
    ("gen_consts.h", "  {0, 76800u, 0x0050, 1, 15},", "  {0, 102400u, 0x0050, 1, 15},"),
  ],
  "neg_c28_n5m": [
    ("cave.c", SIG, SIG + "  ST->rl_slot = 1 << 20;\n"),
    ("cave.c", "  if (s == 0) return 1;\n", "  if (s == 0 || s) return 1;\n"),
  ],
}


def main():
  if sys.argv[1] == "--list":
    print(" ".join(CONTROLS))
    return
  name, src = sys.argv[1], sys.argv[2]
  for fn, old, new in CONTROLS[name]:
    p = os.path.join(src, fn)
    s = open(p).read()
    if s.count(old) != 1:
      sys.exit(f"{name}: anchor occurs {s.count(old)} times in {fn}: {old!r}")
    open(p, "w").write(s.replace(old, new))


if __name__ == "__main__":
  main()
