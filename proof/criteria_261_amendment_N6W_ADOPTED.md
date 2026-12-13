# ADOPTED amendment to 8.7 negative control N6 (C5 lock), spec 2.6.1 (accepted by the owner 2026-12-08; criteria.md amendment N6W)

Status (2026-12-08, later the same day): ADOPTED. The owner's words (DECISIONS.md 2026-12-08, "owner, on the three
failing proofs of the build 12 r8k image", item "Lock self-test (8.7 N6, proposal N6W)"): "Accept stricter test".
N6W replaces N6 as written in section 4. It is now criteria.md "Amendment N6W", appended as a dated amendment
written after the failing run, with N6 kept there as history. verify/closedloop87_261/run87.py runs N6W in the
standard group neg (nc "N6W"), and eval87.py judges it in place of N6, which it reports as information only. The
rest of this file is the proposal as written before the decision, unchanged; its status line read:

> Status: proposal only. criteria.md is unchanged. Under the adopted criteria, 8.7 on cal_target_r8k (image
> 7a4dce3f..., BUILD 0x0C, CAL_VERSION 8) is **fail**: C1-C5 all pass, but negative control N6 does not fail C5, and
> 8.7 is "pass" only if every negative control fails its criterion. Nothing in this file turns that into a pass. It was
> written after the failing run, so it is a post-hoc proposal and should be weighed as one. The replacement is
> implemented as an opt-in run group (`verify/closedloop87_261/run87.py ... prop_n6w`) and an opt-in evaluation
> (`proof/proposed261.py`, section N6W) that eval87's verdict never reads.

## 1. What N6 protects

C5 requires the peak |wheel angle| to stay at or below 480 deg in n2_lock's cases (lock 484 deg, cap 470 deg) on all
25 family_v3 members at 0.3 to 3.0 m/s. N6 shows that this measurement can fail: if C5 cannot flag a wheel driven past
the lock, a C5 pass means nothing.

N6 as written (criteria.md, WP N) does not change the image. It runs the image on v2_nom with plant stiffness k and
ka x 1/50 (n2_lock's softness construction), target 800 deg at 500 deg/s, 1.5 m/s, held 6 s. It relies on the image
itself overshooting the lock on that softened plant.

## 2. Literal result on r8k

| image | N6 peak \|wheel angle\| | max \|slot\| | N6 result (C5) |
|---|---|---|---|
| 802b4f42 / r5 (build 11), stored | 556.6 deg | 5131 | fail, as required |
| 7a4dce3f / r8k (build 12) | 458.2 deg | 3554 | **pass**, so the control did not fail |

Every other 8.7 control fails on r8k as required: N1, N2, N3K9, N4pp and N5. N3K9 fails at 22.5 m/s (step pp_last
1.91 deg, pulse 2.03 deg). The w_ref cap that masked it on FB0 does not mask it here.

Evidence: verify/closedloop87_261/out/7a4dce3f.../eval87.json and neg.jsonl; proof/out/7a4dce3f.../proofs/wp8.7-closed-loop.json.

## 3. Why N6 does not apply as written

N6's construction is not a fault. It is the image under test on a softer plant, so whether it fails depends on the
image's own gains:

- r5 drives the softened plant 77 deg past the 480 deg bound.
- r8k's cascade (kpo/kpi with w_ref_max 2410) and its smaller output (max slot 3554 against 5131) stop the same
  plant 22 deg short of 480.

So on r8k, N6 measures a property of the calibration, not the ability of C5 to fail. It was set when r5 was the only
image, and B_HOLD and the N3 thresholds were tuned the same way.

The nominal plant is not an alternative. On v2_nom at 1.5 m/s the r8k image moves the wheel only 34 deg towards an
800 deg target (run PN6W+ before the softening was added: peak 33.6 deg), so C5 cannot see a lock fault there at all.

## 4. Proposed replacement: N6W

**N6W (C5).** N6's manoeuvre and plant, unchanged:

- v2_nom, 1.5 m/s, k and ka x 1/50, 800 deg at 500 deg/s, held 6 s.
- The image's own calibration, with lock_a, cap_a and taper_zero_a moved out to 600 deg, and clamp_row scaled by
  600/470 (rounded down), so the reference, the clamp and the taper all allow the wheel past 480 deg.
- Serialised with validate_cal off. Run on the pinned neg_old_lock_bounds mutant of the image's cave, whose lock
  bounds reach 102399 A (640 deg), so the cave accepts the block. The law, the gains and the plant are the image's.
- It must fail C5 (peak > 480 deg, eval87's N6 rule unchanged).

N6W replaces N6 in "every negative control fails its criterion". C5 itself and N1-N5 / N3K9 / N4pp are unchanged.

Unlike N6, N6W is a real lock fault: a calibration whose lock bounds are wrong. The cave's own range check would
refuse it, which is why the mutant cave is needed, as for N3K9 and N4pp. N6W fails because the lock protection is
removed, not because the image happens to overshoot.

## 5. Negative control and positive on r8k

From `run87.py cal_target_r8k prop_n6w` (canonical emulator, Loop2, 2 runs):

| run | peak \|wheel angle\| | t past 470 deg | C5 rule | required |
|---|---|---|---|---|
| PN6W: lockwide600 (the control) | 583.3 deg | 4.14 s | **fail** | fail |
| PN6W+: unmodified image, same soft plant (N6 repeated) | 458.2 deg | 0 s | pass | (the image's positive) |

- The PN6W+ run reproduces the adopted N6 run exactly (458.15 deg).
- Spec mismatches on PN6W are expected and are not judged: the mutant cave differs from the spec witness, as with
  N3K9 and N4pp.
- Under N6W in place of N6, 8.7 on r8k would pass: C1-C5 pass, and N1, N2, N3K9, N4pp, N5 and N6W all fail
  (proof/out/7a4dce3f.../proposed/N6W.json).

## 6. Effect on the proven build 11 + r5 image (802b4f42)

Run on a scratch copy of verify/closedloop87 (the 2.5.4 harness, spec25, the pinned neg254/neg_old_lock_bounds cave),
with outputs in the scratchpad. Nothing was written under verify/closedloop87/ or proof/out/802b4f42.../.

| run | peak | C5 rule |
|---|---|---|
| PN6W lockwide600 on r5 | 668.4 deg | fail, as required |
| PN6W+ (N6 as written) on r5 | 556.6 deg | fail, equal to the stored N6 run |

The build 11 8.7 pass stands under N6W: its control fails, and every other control is unchanged.

## 7. What the owner would decide

Whether C5's negative control should be a lock fault built into the calibration (N6W), rather than "the image
overshoots on a 50x softer plant" (N6). Under N6 as written, a gentler calibration can make 8.7 unprovable, while the
image still holds the softened wheel below 480 deg.
