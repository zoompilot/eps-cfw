"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.9 (moved from proof/neg28_direct_apply.py): the two double-fault caves tests/test_neg_direct.py needs to
kill neg_no_cross_spd_axis_order directly (its rule is subsumed by spd_axis_fixed, so the second fault bypasses that rule in both caves):

  neg_d28_axis_fixed_off         the cave with spd_axis_fixed's axis comparison removed
  neg_d28_axis_fixed_off_order   the same, plus neg_no_cross_spd_axis_order's edit (spd_axis_order removed)

usage (build_neg.sh calls it): neg28_direct_apply.py NAME SRC_DIR
"""
import os
import sys

FIXED = ("      if (CAL_S32I(CAL_auth_d, i) < lim || ax[i] != AX[i]) return 0;\n",
         "      if (CAL_S32I(CAL_auth_d, i) < lim || (ax[i] != AX[i] && 0)) return 0;\n")
ORDER = ("  if (ax[0] != 0) return 0;\n  for (int32_t i = 0; i < N_SPD - 1; i++)\n    if (ax[i + 1] <= ax[i]) return 0;\n", "")
CONTROLS = {"neg_d28_axis_fixed_off": [FIXED], "neg_d28_axis_fixed_off_order": [FIXED, ORDER]}


def main():
  name, src = sys.argv[1], sys.argv[2]
  p = os.path.join(src, "cave.c")
  s = open(p).read()
  for old, new in CONTROLS[name]:
    if s.count(old) != 1:
      sys.exit(f"{name}: anchor occurs {s.count(old)} times: {old!r}")
    s = s.replace(old, new)
  open(p, "w").write(s)


if __name__ == "__main__":
  main()
