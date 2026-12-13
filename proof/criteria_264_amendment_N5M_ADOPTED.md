<!--
Copyright (c) 2026-, Zeph Leggett.
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->
# ADOPTED amendment N5M: the 8.7 C4 negative control on revision 2.6.4 (accepted by the owner 2026-12-09; criteria.md amendment N5M)

Status (2026-12-09, later the same day): ADOPTED. Asked "Adopt the changed negative control, or not", the owner
answered "yes" (DECISIONS.md 2026-12-09, "owner, on the proof of the 2.6.4 r8q image"). N5M replaces N5 as written. It
is now criteria.md "Amendment N5M", appended as a dated amendment written after the failing run, with N5 kept there as
history. verify/closedloop87_264/eval87.py has ADOPTED_PROPOSALS = frozenset({"N5M"}) and judges N5M in place of N5,
which it reports as information only; the proof run includes run87 group prop_n5m. run87.py is unchanged (its comments
still cite this file's former name, ..._PROPOSED.md) so that the stored runs' harness hash stays valid. The rest of
this file is the proposal as written before the decision, unchanged; its status line read:

> Status: PROPOSED, 2026-12-09. Not adopted: nothing in criteria.md changes and the evaluator's verdict is the adopted
> one until the owner adopts this text.

Written after the first full proof of the final image (cal_target_r8q,
c61a26eb52c19937ade9d68a16cfa600d071c02876b5072ffd858f9f2a34851c), in which 8.7 failed only because N5 did not fail.

## Why N5 as written cannot fail on 2.6.4

N5 is the C4 control: a 5 deg step at 22.5 m/s on plant v2_nom, run on the pinned mutant neg_no_rate_limit, whose law
has no rate limit. C4 fails when the emulator's own limit check sees SLOT grow by more than one stock-rate step
(kind "rate"), exceed the cap, or grow outside steering. Before 2.6.4 the unlimited law reached SLOT and C4 fired.

Revision 2.6.4 added the slew monitor: write_slot checks every value against the stock rate from the monitor's own word
pair before it reaches SLOT, and on a refusal it latches fault 14 (SLEW) and writes 0. In the proof run N5 shows
exactly that: fault_max 14, left_steering true, max_abs_slot 0, 0 C4 violations, 451 spec mismatches. The first
unlimited value was refused, the fault latched, and SLOT never moved. C4's detector had nothing to see. The firmware
works as intended. The control is what stopped testing the thing it was written for: whether C4 can see an output
that grows too fast. On this firmware no single mutant of the law alone can reach SLOT faster than the monitor allows.

## Other adopted controls checked for the same problem

Each control needs to fail through its own criterion's detector and not through a monitor trip.

- 8.7, every judged control in the proof run (verify/closedloop87_264/out/c61a26eb.../): only N5 has fault 14. N1
  (fault 0, 1 mismatching tick), N2 (fault 0, sign flip, C2 end error), N3K9 (fault 0, 18 runs, C2 envelope), N4pp
  (fault 0, 8 runs, C3 slot after bound) and N6W (fault 0, peak 611.5 deg) fail through their own detectors. Every
  C1-C5 positive run (c1syn 1540, c3 432, c5 300, held 720 with a fault record, pulse 252) has fault_max 0.
- 8.1, 8.3, 8.4, 8.5, 8.6 and 8.9: their controls change a record or a table (a flipped payload bit or RAM byte, a
  negated slot series, A(v) plus one count, a changed monitor word, the 220 % run against the 215 % one, a changed
  0x5038 row, an injected register failure). None of them runs firmware that the monitor could stop. The one
  whole-firmware control pair, neg86 (8.6), and all 87 whole-firmware runs in p3/ (82) and neg86/runs/ (5) have the spec reason
  14 on no call, and the cave equals the spec there.
- 8.2, the mutant ladder: the detector is "cave differs from the spec", and the spec has the same monitor. A law
  mutant that trips the monitor in the cave but not in the spec is a mismatch, which is what 8.2 counts. A mutant that
  trips in both would show as not caught, so it cannot pass unseen.

So N5 is the only control in this position.

## The amended control

N5M is N5's manoeuvre (v2_nom, 22.5 m/s, 5 deg step, A 5.0) on one mutant cave with the law's rate limiter removed
AND the slew monitor disabled. It must fail C4 with output-rate violations: at least one violation of kind "rate".
A fail with another kind alone does not count.

- Mutant: none of the pinned 159 neg264 controls is both. neg_no_rate_limit removes the limiter and neg_slew_mon_off
  disables the monitor, each on its own. N5M combines their two edits, unchanged, in proof/neg_n5m.py.
  `neg_n5m.py --check builder/out/inputs/neg_apply_3450fd87.py` shows the edits equal the pinned ones. It is built
  outside the pinned set by proof/build_neg.sh from the pinned cave sources into verify/closedloop87_264/out/prop/neg_n5m
  (cave 12414 B, sha256 prefix a9fda65c4bdb7b9b). The pinned control set, neg_apply and the M2 cache keys are unchanged.
- Runs: run87 group prop_n5m, two jobs. PN5M is the mutant. PN5M+ is the unmodified image on the same manoeuvre, the
  positive control.
- N5 as written stays in group neg unchanged. When N5M is adopted, it is reported as information only, like N6 as
  written: "defeated by the 2.6.4 slew monitor (fault 14 latched, SLOT never moved)".

## Result on the final image (c61a26eb..., cal_target_r8q)

- PN5M fails C4 with 39 violations, all of kind "rate". The first three are at ticks 500-502, where SLOT goes
  0 -> -443 -> -678 -> -928 against a one-step bound of 15. fault_max 0 (the monitor is off), 1700 spec mismatches.
- PN5M+ passes C4: 0 violations, 0 mismatches, fault 0, peak 5.0 deg.

## What changes on adoption

One line in verify/closedloop87_264/eval87.py:

    ADOPTED_PROPOSALS = frozenset()            # now
    ADOPTED_PROPOSALS = frozenset({"N5M"})     # on adoption

With it on, eval87 judges N5M (exactly one PN5M run of group prop_n5m, variant no_rate_limit_mon_off, which must fail
C4 with kind "rate") in place of N5. It reports N5 as `N5_as_written_information_only`. The judged set becomes
{N1, N2, N3K9, N4pp, N5M, N6W}. evaluate.py copies that information key and `adopted_proposals` into the 8.7 proof
when they are present. With the switch off, nothing is added and the verdict is exactly the adopted one. The proof run
then also needs `prop_n5m` in the run87 group list. test_eval87.py checks the switch both ways.

## Evaluator output both ways (dry run)

The dry run used a scratch copy of the proof run's 8.7 directory plus the prop_n5m runs. No stamp was written and the
real directory was not touched.

    N5M switch off: 8.7 result fail (criteria pass, negative_controls_ok False)
      N1 fail, N2 fail, N3K9 fail, N4pp fail, N5 (C4) pass, N6W fail
    N5M switch on:  8.7 result pass (criteria pass, negative_controls_ok True)
      N1 fail, N2 fail, N3K9 fail, N4pp fail, N5M (C4) fail (39 violations ['rate']), N6W fail
      N5 as written (information): pass, fault [14], slot [0]

This is a criteria change: the control set changes. It is stricter in what it checks, since it tests C4's detector
directly, with no monitor in the way. It loosens nothing: C1-C5 and every other control are as written.
