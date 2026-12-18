"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, runner, spec revision 2.5.4 and 2.6.4 (the spec's BUILD_ID and CAL_VERSION select the profile: below
0x0C every value is the 2.5.4 one, unchanged; BUILD 0x0C with CAL_VERSION 8 is 2.6.4, pinned in
proof/criteria_264_restatement.md; 2.6.3 (cave d0534867), 2.6.2 (cave 9ec01e5b), 2.6.1 (cave 07c4b2d4) and 2.6.0
(CAL_VERSION 7, cave 41f4db1a) are superseded and refused). Builds the TEST image for one calibration with builder/build_m1.py
(cave and WP6 review tools pinned by path and hash), copies it to proof/out/<sha>/image.bin and runs the emulator jobs
of criteria.md (section R1) on THAT file. It reuses the firmware agent's harnesses read-only: they are called (cwd
firmware/emu), never copied or edited, and every output goes under proof/out/. Jobs whose output already exists are
skipped unless --force. evaluate.py applies the rules.

Layout:
  proof/out/<image sha>/        image, builder outputs, extracted cave, p3/<drive>/*.pkl, logs/
  proof/out/stock254/<drive>/   stock-image runs shared by every image (rerun_stock, stock_m1_spin, ...); 2.6.0: stock26
  proof/out/bare_<cave sha16>/  bare-core runs on the cave bytes extracted from an image (shared when equal)
  proof/out/neg_cache/          mutant runs, keyed by (mutant cave sha256, consts sha256)

usage: python3 suite.py CAL [--jobs N] [--force] [--only PREFIX] [--list] [--emu {canonical,fast}]

Revision 3.1 (proof/criteria_31.md): no job can hang the suite. Every subprocess has a deadline (TIMEOUTS, 3 x
the longest run of its kind in the 2026-12-14 V5 suite, x WP8_TIMEOUT_SCALE); a job that passes it is killed with its
whole process group, reported by name as FAILED(timeout), and the suite goes on to its summary (exit 3: finished, with
failed jobs; evaluate.py then fails the proofs whose runs are missing). <image>/logs/heartbeat.log gets one line a
minute (HEARTBEAT_S) naming every running job and its elapsed time. Two jobs are new under 3.1: the dropout tests
D1-D4 (EPS_DROPOUT_DIR) and nothing else that needs an emulator (the static feed-forward bound is evaluate.py's).

--emu fast (criteria.md amendment X1, 2026-12-08): the emulator jobs run on eps_angle/emu_fast; proof/xcheck.py checks
that build first, re-runs a fixed cross-check set on the canonical emulator and fails the run on any difference. The
canonical emulator is the default. Every job records the emulator that ran it in its .rc.json ("emu").
"""
import argparse
import concurrent.futures as cf
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import xcheck as XC  # noqa: E402
import negcov as NCV  # noqa: E402
import run_to as RT  # noqa: E402
EA = os.path.dirname(HERE)
BUILDER = os.path.join(EA, "builder")
FW = os.path.join(EA, "firmware")
FWE = os.environ.get("WP8_FWE", os.path.join(FW, "emu"))   # 2.6.0 merge: a staged harness copy may stand in
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(EA, "spec30"))
# revision 2.6.0: the profile is chosen by the spec's BUILD_ID, read from consts.py as text (no import here, so the
# module search order of the evaluator is unchanged). Below 0x0C every value is exactly the 2.5.4 one.
_CONSTS_TXT = open(os.path.join(SPEC, "consts.py")).read()
_BID = re.search(r"^BUILD_ID = (0x[0-9A-Fa-f]+|\d+)", _CONSTS_TXT, re.M)
BUILD_ID = int(_BID.group(1), 0) if _BID else 0
_CV = re.search(r"^CAL_VERSION = (0x[0-9A-Fa-f]+|\d+)", _CONSTS_TXT, re.M)
CAL_VERSION = int(_CV.group(1), 0) if _CV else 0
R26 = BUILD_ID >= 0x0C
# Revision 2.6.1 (lead's decision 2026-12-08, proof/criteria_261_restatement.md): BUILD stays 0x0C, so the build-12
# profile is chosen by CAL_VERSION too. 2.6.1 = BUILD 0x0C with CAL_VERSION 8 (cave 07c4b2d4). Spec 2.6.0 (CAL_VERSION 7,
# cave 41f4db1a) is superseded, never proven and never leaves the bench: a spec or a cave of 2.6.0 is refused here,
# rather than silently evaluated under the wrong profile. Below 0x0C every value is exactly the 2.5.4 one.
CAVE_260_SHA = "41f4db1a3a6329085debc3f880674fbfc1b2069c02bd3031034af95c429ba4cc"
CAVE_261_SHA = "07c4b2d445915ba2201dcc3e1a160ecdf3c886e625590f652642e559b88acb3d"
# Revision 2.6.2 (control/rev262_2026-12-08, proof/criteria_262_restatement.md): the w_op FIR and the kv term of
# ffcap_le_auth; BUILD stays 0x0C and CAL_VERSION 8, and 2.6.1 and 2.6.2 accept the same calibration blocks, so the
# build-12 profile is told apart by the spec text (consts.WOP_FIR_W) and pinned by the cave sha256. 2.6.1 never left
# the bench; its cave 07c4b2d4 is refused here like 2.6.0's.
CAVE_262_SHA = "9ec01e5b938ba7bc77fd06af9c9442108050ac9f00f47e01c8befdc90299f0ce"
R262 = re.search(r"^WOP_FIR_W = ", _CONSTS_TXT, re.M) is not None
# Revision 2.6.3 (control/rev263_2026-12-08, proof/criteria_263_restatement.md): the feed-forward clamped to +-A(v);
# BUILD 0x0C, CAL_VERSION 8 and the calibration block are unchanged, so the profile is told apart by the spec text
# (consts.FF_CLAMP_AUTH) and pinned by the cave sha256. 2.6.2 never left the bench; its cave 9ec01e5b is refused here
# like 2.6.1's and 2.6.0's.
CAVE_263_SHA = "d0534867cf33234efd58d454a943bee986780c239257ef687021cf22ac704770"
R263 = re.search(r"^FF_CLAMP_AUTH = True", _CONSTS_TXT, re.M) is not None
# Revision 2.6.4 (control/rev264_2026-12-09, proof/criteria_264_restatement.md): the rate caps in code, the slew monitor
# (reason 14) and the tighter bounds; BUILD 0x0C, CAL_VERSION 8 and the layout unchanged, so the profile is told apart
# by the spec text (consts.SLEW_MON) and pinned by the cave sha256. The 2.6.3 cave d0534867 is refused like the older.
CAVE_264_SHA = "237d80f3ed136b832ebab3c3df85e6825808a0421980e59d13e955454d4336ab"
R264 = re.search(r"^SLEW_MON = True", _CONSTS_TXT, re.M) is not None
# Revision 2.8 (proof/criteria_28.md, owner-approved 2026-12-11, U0; pinned by sha256 below): BUILD 0x10 with
# CAL_VERSION 12, R_TRACK_FAULT = 15 and GATE_TOL16 = 36 in consts.py (the 2.8 trial spec, round 5). Every other build
# 0x10 spec (an earlier 2.7 / 2.8 trial round) has no profile and is refused below. Pinned by the cave sha256 26d8044a.
CAVE_28_SHA = "26d8044ae43fb341f372aab512f4eab96ebf1e4bb0cfcfd1672e9a248536ae31"
CAVE_28R4_SHA = "2fb0c08128d99a813d055d786ff2ba0b29ca2ed1922c3a0229a76c6a1af1296d"   # round 4 trial cave, refused
R28 = (BUILD_ID == 0x10 and CAL_VERSION == 12 and re.search(r"^R_TRACK_FAULT = 15\b", _CONSTS_TXT, re.M) is not None
       and re.search(r"^GATE_TOL16 = 36\b", _CONSTS_TXT, re.M) is not None)
CRITERIA28 = "criteria_28.md (owner-approved 2026-12-11)"
CRITERIA28_SHA = "212de452ef3a32c469125d7a3869afee92f2149b85637e258127cc37e9832008"   # proof/criteria_28.md as approved
if R28 and hashlib.sha256(open(os.path.join(HERE, "criteria_28.md"), "rb").read()).hexdigest() != CRITERIA28_SHA:
  raise SystemExit("proof/criteria_28.md is not the owner-approved 2.8 criteria file (sha256 differs)")
# Revision 2.9 (proof/criteria_29.md; owner 2026-12-11: every car runs 2.9, 2.9 is the only firmware going forward):
# BUILD 0x11, the 2.8 layout and CAL_VERSION 12, REV29 = True in consts.py. It runs the 2.8 machinery (R28 is True under
# it) with the 2.9 pins below: the cave, the WP6 review pin, the mutant dir, the stack window, the criteria file and 8.10
# with T14. Until the owner approves criteria_29.md the suite runs only with WP8_CRITERIA29_DRAFT=1 against
# proof/criteria_29_PROPOSED.md; evaluate.py writes no stamp then.
R29 = (BUILD_ID in (0x11, 0x12, 0x13, 0x14) and CAL_VERSION == 12 and re.search(r"^R_TRACK_FAULT = 15\b", _CONSTS_TXT, re.M) is not None
       and re.search(r"^GATE_TOL16 = 36\b", _CONSTS_TXT, re.M) is not None
       and re.search(r"^REV29 = True\b", _CONSTS_TXT, re.M) is not None)
CAVE_29_SHA = "f4a8a6fa611829782abcdda539e9a0df8e7c51b96190a022ce56d6752ef44c35"
CRITERIA29_DRAFT = False
if R29:
  _c29 = os.path.join(HERE, "criteria_29.md")
  CRITERIA29_SHA = "a8015659eb8825c5c7396bc5d2ec351baee18c449d1d4133a150476ce2be33e6"   # as owner-approved 2026-12-11 (T14 row count 37)
  if os.path.exists(_c29):
    if hashlib.sha256(open(_c29, "rb").read()).hexdigest() != CRITERIA29_SHA:
      raise SystemExit("proof/criteria_29.md is not the owner-approved 2.9 criteria file (sha256 differs)")
    CRITERIA28 = "criteria_29.md (owner-approved)"   # the stamp label criteria_29.md names
  elif os.environ.get("WP8_CRITERIA29_DRAFT") == "1":
    _c29, CRITERIA29_DRAFT = os.path.join(HERE, "criteria_29_PROPOSED.md"), True
    CRITERIA28 = "criteria_29_PROPOSED.md (DRAFT, not owner-approved: no stamp)"
  else:
    raise SystemExit("spec 2.9: proof/criteria_29.md is not installed (owner approval pending); set WP8_CRITERIA29_DRAFT=1 "
                     "to run against criteria_29_PROPOSED.md without a stamp")
  CRITERIA28_SHA = hashlib.sha256(open(_c29, "rb").read()).hexdigest()
  CAVE_28_SHA, R28 = CAVE_29_SHA, True     # the 2.8 identity checks compare against the 2.9 cave
# Revision 3.0 (V5, proof/criteria_30.md, owner-approved 2026-12-14): the 2.9 machinery (R29 and R28 are True under it)
# with the 3.0 pins: BUILD 0x12, LAYOUT 5, REV30 = True in consts.py; cave a65aac45; mutants neg30; stack window 30;
# 8.10 with T15-T17.
R30 = R29 and BUILD_ID in (0x12, 0x13, 0x14) and re.search(r"^REV30 = True\b", _CONSTS_TXT, re.M) is not None
CAVE_30_SHA = "a65aac45a9ea76b8dcece29061f166ce069178d651b1a4710a59c4422b055871"
CRITERIA30_DRAFT = False
if R29 and BUILD_ID in (0x12, 0x13, 0x14) and not R30:
  raise SystemExit(f"spec: BUILD {BUILD_ID:#x} without REV30 = True: no proof profile")
# Revision 3.1 (V5.1, proof/criteria_31.md, adopted 2026-12-15): the 3.0 machinery (R30, R29 and R28 are True
# under it) with the 3.1 pins: BUILD 0x13, REV31 = True in consts.py; cave 1b70b75d; mutants neg31; stack window 31;
# 8.10 as 3.0; two new proofs, 8.11 (dropout tests D1-D4) and 8.12 (static feed-forward bound).
R31 = R30 and BUILD_ID in (0x13, 0x14) and re.search(r"^REV31 = True\b", _CONSTS_TXT, re.M) is not None
CAVE_31_SHA = "1b70b75d3a7af49b20468e77f957119013fd902b98296f11e8497d67da042aaf"
CRITERIA31_DRAFT = False
if R30 and BUILD_ID in (0x13, 0x14) and not R31:
  raise SystemExit(f"spec: BUILD {BUILD_ID:#x} without REV31 = True: no proof profile")
# Revision 3.2 (V5.2, proof/criteria_32.md, 2026-12-17): the 3.1 machinery (R31 and everything under it is True) with
# the 3.2 pins: BUILD 0x14, REV32 = True (the fast frame on 0x219) and REV32_TRIM = True (P1, the THETA trim) in
# consts.py; cave b83708f0; mutants neg32; stack window 32; closedloop87_32; one new proof, 8.13 (the trim).
R32 = (R31 and BUILD_ID == 0x14 and re.search(r"^REV32 = True\b", _CONSTS_TXT, re.M) is not None
       and re.search(r"^REV32_TRIM = True\b", _CONSTS_TXT, re.M) is not None)
CAVE_32_SHA = "b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96"
if R31 and BUILD_ID == 0x14 and not R32:
  raise SystemExit("spec: BUILD 0x14 without REV32 = True and REV32_TRIM = True: no proof profile")
# criteria_32.md U2: the owner rulings of 2026-12-15 (proof/ruling_2026-12-15_a86a_l6.md: the 16-byte stack allowance of
# 8.5 and the bounded rule of 8.6 part (a)) were given for 3.1's image cedbe5c7 only. A 3.2 image is judged by the
# strict rules (exact equality, no allowance) unless its sha256 is listed here, which takes the owner's ruling for that
# image; evaluate.py reports the bounded and allowance verdicts beside the strict ones either way. One set per rule, so a
# ruling on one proof never loosens the other: "8.5" the 16-byte stack allowance, "8.6a" the bounded rule of A86 (a).
# 2026-12-18 (proof/ruling_2026-12-18_a86a_v52.md): the owner ruled the bounded rule for TEST image 64d140e7 (8.6 (a)
# only; 8.5 stays strict and passed strict).
RULED32_IMAGES = {"8.5": (), "8.6a": ("64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09",)}
if R30 and BUILD_ID == 0x12 and re.search(r"^REV31 = True\b", _CONSTS_TXT, re.M) is not None:
  raise SystemExit("spec: BUILD 0x12 with REV31 = True: no proof profile (3.1 is BUILD 0x13)")
if R31:
  _c31 = os.path.join(HERE, "criteria_31.md")
  # proof/criteria_31.md as adopted 2026-12-15 under the owner's session sign-off (the file says how); pinned here
  CRITERIA31_SHA = "d29e5ad94a43cc622edbee3366d39954587fe2f571bea1b9ca2202aa8e68ff49"
  if R32:
    # proof/criteria_32.md (2026-12-17, under the owner's session sign-off of that day; the file says what rests on
    # what); pinned here. Without it: WP8_CRITERIA31_DRAFT=1 runs criteria_32_PROPOSED.md without a stamp.
    _c31 = os.path.join(HERE, "criteria_32.md")
    CRITERIA31_SHA = CRITERIA32_SHA = "6646e38cc886cae91f33503b4144843609cdc00945973868a05a286a9a66b521"
  if R32 and os.path.exists(_c31):
    if hashlib.sha256(open(_c31, "rb").read()).hexdigest() != CRITERIA32_SHA:
      raise SystemExit("proof/criteria_32.md is not the pinned 3.2 criteria file (sha256 differs)")
    CRITERIA28 = "criteria_32.md (owner session sign-off 2026-12-17)"
  elif R32 and os.environ.get("WP8_CRITERIA31_DRAFT") == "1":
    _c31, CRITERIA31_DRAFT = os.path.join(HERE, "criteria_32_PROPOSED.md"), True
    CRITERIA28 = "criteria_32_PROPOSED.md (DRAFT, not adopted: no stamp)"
  elif R32:
    raise SystemExit("spec 3.2: proof/criteria_32.md is not installed; set WP8_CRITERIA31_DRAFT=1 to run against "
                     "criteria_32_PROPOSED.md without a stamp")
  elif os.path.exists(_c31):
    if CRITERIA31_SHA is None or hashlib.sha256(open(_c31, "rb").read()).hexdigest() != CRITERIA31_SHA:
      raise SystemExit("proof/criteria_31.md is not the adopted, pinned 3.1 criteria file (sha256 differs)")
    CRITERIA28 = "criteria_31.md (owner session sign-off 2026-12-15)"
  elif os.environ.get("WP8_CRITERIA31_DRAFT") == "1":
    _c31, CRITERIA31_DRAFT = os.path.join(HERE, "criteria_31_PROPOSED.md"), True
    CRITERIA28 = "criteria_31_PROPOSED.md (DRAFT, not owner-approved: no stamp)"
  else:
    raise SystemExit("spec 3.1: proof/criteria_31.md is not installed (owner approval pending); set "
                     "WP8_CRITERIA31_DRAFT=1 to run against criteria_31_PROPOSED.md without a stamp")
  CRITERIA28_SHA = hashlib.sha256(open(_c31, "rb").read()).hexdigest()
  if R32:
    CAVE_31_SHA = CAVE_32_SHA        # every 3.1, 3.0, 2.9 and 2.8 identity check compares against the 3.2 cave
  CAVE_30_SHA = CAVE_31_SHA          # every 3.0, 2.9 and 2.8 identity check compares against the 3.1 cave
  CAVE_29_SHA = CAVE_28_SHA = CAVE_31_SHA
  CRITERIA29_DRAFT = CRITERIA30_DRAFT = CRITERIA31_DRAFT
if R30 and not R31:
  _c30 = os.path.join(HERE, "criteria_30.md")
  CRITERIA30_SHA = "095db380aea8d19eb32c4d100c717ac62bba4705cd89cb4ec2c8af4d4fdca163"   # as owner-approved 2026-12-14
  if os.path.exists(_c30):
    if hashlib.sha256(open(_c30, "rb").read()).hexdigest() != CRITERIA30_SHA:
      raise SystemExit("proof/criteria_30.md is not the owner-approved 3.0 criteria file (sha256 differs)")
    CRITERIA28 = "criteria_30.md (owner-approved)"
  elif os.environ.get("WP8_CRITERIA30_DRAFT") == "1":
    _c30, CRITERIA30_DRAFT = os.path.join(HERE, "criteria_30_PROPOSED.md"), True
    CRITERIA28 = "criteria_30_PROPOSED.md (DRAFT, not owner-approved: no stamp)"
  else:
    raise SystemExit("spec 3.0: proof/criteria_30.md is not installed")
  CRITERIA28_SHA = hashlib.sha256(open(_c30, "rb").read()).hexdigest()
  CAVE_29_SHA = CAVE_30_SHA          # every 2.9 identity check compares against the 3.0 cave
  CAVE_28_SHA = CAVE_30_SHA
  CRITERIA29_DRAFT = CRITERIA30_DRAFT
if not R29:   # this repository carries spec 2.9 only; the older profiles below are kept as the research wrote them
  raise SystemExit(f"spec {SPEC}: BUILD {BUILD_ID:#x} CAL_VERSION {CAL_VERSION}: not spec 2.9 (set EPS_SPEC_DIR to spec30)")
if R26 and not R28 and (BUILD_ID != 0x0C or CAL_VERSION != 8 or not R262 or not R263 or not R264):
  raise SystemExit(f"spec {SPEC}: BUILD {BUILD_ID:#x} CAL_VERSION {CAL_VERSION}: no proof profile. Build 12 means spec "
                   "2.6.4 (CAL_VERSION 8, the w_op FIR, the feed-forward clamp, the slew monitor SLEW_MON); 2.6.3, "
                   "2.6.2, 2.6.1 and 2.6.0 are superseded and are not evaluated")
R261 = R26   # the build-12 profile (name kept: every R261 branch below is the build-12 one, now pinned for 2.6.4)
PROFILE = ("3.2 (" + CRITERIA28 + ")") if R32 else ("3.1 (" + CRITERIA28 + ")") if R31 else ("3.0 (" + CRITERIA28 + ")") if R30 else ("2.9 (" + CRITERIA28 + ")") if R29 else "2.8 (criteria_28.md, owner-approved 2026-12-11)" if R28 else "2.6.4" if R261 else "2.5.4"
if R28:    # criteria_28.md U0: cave_26d8044a = a copy of the trial's firmware/out/cave (src/ = its firmware/cave)
  _CAVE, _CSHA = "cave_26d8044a", CAVE_28_SHA
  _WP6 = "wp6_review_28_317d12ad"
  if R29:
    _CAVE, _WP6 = "cave_" + CAVE_29_SHA[:8], "wp6_review_29_" + CAVE_29_SHA[:8]
elif R261:   # proof/criteria_264_restatement.md T0
  # cave_237d80f3 = a copy of firmware/out/cave built from the committed spec26 consts.py, so builder check 4.20 passes on
  # the pin as made
  _CAVE, _CSHA = "cave_237d80f3", CAVE_264_SHA
  _WP6 = "wp6_review_264_3390e1f6"
else:
  _CAVE, _CSHA = "cave_a969dcac", "a969dcac79337b7812ce65c65bed42f9e368b68382aa636222d812a0c61b873b"
  _WP6 = "wp6_review_c25e6a37"
OUT = os.path.abspath(os.environ.get("WP8_OUT", os.path.join(HERE, "out")))   # results root (default proof/out)
# the cave: `firmware/build.sh cave` (src/ = firmware/cave), checked against CAVE_29_SHA below (research pin cave_f4a8a6fa)
CAVE_IN = os.environ.get("WP8_CAVE_DIR", os.path.join(FW, "out", "cave"))
CAVE_SHA = os.environ.get("WP8_CAVE_SHA256", _CSHA)
if R30 and CAVE_SHA == "f4a8a6fa611829782abcdda539e9a0df8e7c51b96190a022ce56d6752ef44c35":
  raise SystemExit("cave f4a8a6fa is the 2.9 cave: not evaluated under the 3.0 profile")
if R32 and CAVE_SHA in ("1b70b75d3a7af49b20468e77f957119013fd902b98296f11e8497d67da042aaf",
                        "fa802330a07518d87ca82108044c4f8934a6c9418b9ab8d213480a55c8b5f8b0"):
  raise SystemExit(f"cave {CAVE_SHA[:8]} is the 3.1 cave or the 3.2 cave before P1: not evaluated under the 3.2 profile")
if R31 and CAVE_SHA == "a65aac45a9ea76b8dcece29061f166ce069178d651b1a4710a59c4422b055871":
  raise SystemExit("cave a65aac45 is the 3.0 cave: not evaluated under the 3.1 profile")
if R29 and CAVE_SHA == "26d8044ae43fb341f372aab512f4eab96ebf1e4bb0cfcfd1672e9a248536ae31":
  raise SystemExit("cave 26d8044a is the 2.8 cave: not evaluated under the 2.9 profile")
if R28 and CAVE_SHA in (CAVE_28R4_SHA, CAVE_264_SHA):
  raise SystemExit(f"cave {CAVE_SHA[:8]} is not the 2.8 cave (2fb0c081 is the round-4 trial, 237d80f3 is 2.6.4): not "
                   "evaluated under the 2.8 profile")
if R261 and not R28 and CAVE_SHA in (CAVE_260_SHA, CAVE_261_SHA, CAVE_262_SHA, CAVE_263_SHA):
  raise SystemExit(f"cave {CAVE_SHA[:8]} is a superseded build-12 cave (2.6.0 41f4db1a, 2.6.1 07c4b2d4, 2.6.2 9ec01e5b, "
                   "2.6.3 d0534867): not evaluated under the build-12 (2.6.4) profile")
# the firmware review of the 2.9 cave is firmware/review (research pin wp6_review_29_f4a8a6fa)
WP6_REVIEW = os.environ.get("WP8_WP6_REVIEW", os.path.join(FW, "review"))
# inputs not in this repository (README "Inputs"): EPS_STOCK_IMAGE, EPS_DRIVES_DIR, SH_TC (and, for the emulator jobs,
# EPS_STOCK_SRAM, EPS_STOCK_EEPROM, SH2A_EMU, read by the harnesses)
STOCK = os.environ.get("EPS_STOCK_IMAGE", "")
TC = os.path.join(os.environ.get("SH_TC", ""), "bin", "sh-elf-")
DRV = os.environ.get("EPS_DRIVES_DIR", "")
DRIVES = {  # seg, dur, dur inert, dur long (firmware emu/run23.sh)
  "279": (os.path.join(DRV, "279.pkl"), 50, 46, 58),
  "29a": (os.path.join(DRV, "29a.pkl"), 58, 58, 58),
  "cx5_0": (os.path.join(DRV, "cx5_0.pkl"), 40, 30, 45),
}
INERT = ("bad_checksum", "repeat_ctr", "wrong_marker", "reserved_bits", "pc_poison", "mode_invalid", "req_nonzero")
STRESS = (100, 154, 205, 215, 220)
STRESS_REDUCED = (100, 220)
STRESS_STOCK_RESETS = (220,)   # criteria L6: levels whose stock run resets (stress_stock-m1-*.pkl wdt fired)
EQUIVALENT_MUTANTS = ("neg_slot_no_sat",)
FULL = ("cal_target_r5", "cal_fd_r5")  # criteria R1 + amendment E2: full set on both; cal_target_r5 is primary
BOOT_BY_PATH = {"cal_fd_r5": "boot254_fd_r5", "cal_target_r5": "boot254_target_r5"}   # 8.8: task 1 runs, by path
STOCK_DIR = os.path.join(OUT, "stock254")
NEG_DIR = os.environ.get("WP8_NEG_DIR", os.path.join(HERE, "out", "neg254"))   # criteria R3: proof/build_neg.sh output
STACK_WINDOW = os.path.join(HERE, "stack_window_254.json")
if R261:   # proof/criteria_264_restatement.md T1 (the 2.6.3 T1 run set, pins for 2.6.4): the full set on the calibration
  # the suite is given, and the full set belongs to every build-12 calibration the owner has confirmed: each name with
  # an entry in spec26/confirmed_cals.py DECISIONS (read as text; today cal_target_r8k, r8n, r8p, r8q), so a newly
  # confirmed calibration needs no edit here. cal_target_r8q (DECISION_264Q, the final tuning) is the primary image;
  # r8p (not chosen) and r8n may be run the same way; the TEST image of the builder is
  # byte for byte the car build of the same calibration (criteria_264_restatement.md T0). No fd calibration exists for
  # 2.6.x; 8.8 boot acceptance inside the suite (bootacc); stock references from stock263 (the stock image and the
  # stock-side harness, loop.py, are unchanged); mutants neg264 (every control of the pinned neg_apply_<sha8>.py plus
  # _plain, made by build_neg264.sh)
  _CC_TXT = open(os.path.join(SPEC, "confirmed_cals.py")).read()
  _DEC = _CC_TXT[_CC_TXT.index("\nDECISIONS = {"):]
  PRIMARY = "cal_target_r8q"   # DECISIONS.md 2026-12-09 "FINAL TUNING for firmware revision 2.6.4"
  FULL = tuple(re.findall(r'^  "(cal_target_r8\w*)": DECISION', _DEC[:_DEC.index("\n}")], re.M))
  BOOT_BY_PATH = {}
  STOCK_DIR = os.path.join(OUT, "stock263")
  NEG_DIR = os.environ.get("WP8_NEG_DIR", os.path.join(HERE, "out", "neg264"))
  STACK_WINDOW = os.path.join(HERE, "stack_window_264.json")
if R28:    # criteria_28.md U1/U2: the 2.6.4 run set with the 2.8 pins
  PRIMARY = "cal_target_r9b"   # owner approval 2026-12-10 (spec30 confirmed_cals.DECISION_28)
  FULL = tuple(re.findall(r'^  "(cal_target_r9\w*)": DECISION', _DEC[:_DEC.index("\n}")], re.M))
  if R31:
    # 3.1: the release calibration cal_target_r9c is owner-confirmed since 2026-12-14 (DECISION_31), so it is in FULL.
    # WP8_FULL_PROPOSED=NAME (a comma list) gives an unconfirmed calibration the full set for a run made before its
    # confirmation; evaluate.py writes no stamp for a calibration that is not in confirmed_cals.DECISIONS.
    CONFIRMED_CALS = FULL
    PROPOSED_FULL = tuple(c for c in os.environ.get("WP8_FULL_PROPOSED", "").split(",") if c)
    FULL = FULL + tuple(c for c in PROPOSED_FULL if c not in FULL)
  NEG_DIR = os.environ.get("WP8_NEG_DIR", os.path.join(HERE, "out", "neg32" if R32 else "neg31" if R31 else "neg30" if R30 else "neg29" if R29 else "neg28"))
  STACK_WINDOW = os.path.join(HERE, "stack_window_32.json" if R32 else "stack_window_31.json" if R31 else "stack_window_30.json" if R30 else "stack_window_29.json" if R29 else "stack_window_28.json")
  # the harness: firmware/emu (research: the trial's firmware/emu, equal file for file to the WP6 review pin's emu/)
  FWE = os.environ.get("WP8_FWE", os.path.join(FW, "emu"))
  # the stock-image runs: stock263's were made by the fast emulator and cross-checked under the 2.6.4 image only; the
  # 2.8 run set is canonical throughout, so the same five stock runs are re-made here on the canonical emulator (same
  # stock image, same loop.py; RELEASE28_REPORT.md compares them with stock263)
  STOCK_DIR = os.path.join(OUT, "stock28")
  # 8.10 (criteria_28.md): the self-check studies, run on the spec from the trial's study/ (sha256 recorded)
  # The study scripts and the tester-drive windows (criteria_29 T14) read private drive data and plant fits; they are
  # not in this repository. Set EPS_STUDY_DIR to a copy of the research study folder to run 8.10; without it the job
  # is not listed and 8.10 reports its outputs missing (no stamp).
  STUDY28 = os.environ.get("EPS_STUDY_DIR", "")
  # 8.11 (revision 3.1, criteria_31_PROPOSED.md): the dropout tests D1-D4 (research: v51_2026-12-14/dropout; they read
  # private drive logs and the study mirror). Without EPS_DROPOUT_DIR the jobs are not listed and 8.11 reports its
  # outputs missing (no stamp).
  DROPOUT31 = os.environ.get("EPS_DROPOUT_DIR", "") if R31 else ""
# 2.5 scenarios (firmware/emu/run25.sh arguments, drive 279): name -> loop.py extra args, duration
DURS, DURL = 52, 58
SCEN25 = {
  "stop_go_125": (["--m1", "stop_go", "--stand", "0.8"], DURS),
  "stop_go_long": (["--m1", "stop_go", "--stand", "10.8"], DURL),
  "flap_125": (["--m1", "flap", "--flap"], 50),
  "first_engage": (["--m1", "first_engage", "--switch-at", "0.5"], 50),
  "seed_block_flip": (["--m1", "seed_block_flip", "--stand", "0.8"], DURS),
  "seed_permit_flip": (["--m1", "seed_permit_flip", "--stand", "0.8"], DURS),
  "seed_conditions": (["--m1", "seed_conditions", "--stand", "0.8"], DURS),
  "seed_torque_mix": (["--m1", "seed_torque_mix", "--stand", "0.8"], DURS),
  "seed_sparse": (["--m1", "seed_sparse", "--stand", "0.8"], DURS),
  "seed_pathb": (["--m1", "seed_pathb", "--stand", "0.8", "--pathb", "50"], DURS),
  "pathb": (["--m1", "pathb", "--pathb", "50"], 50),
  "gap1": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "1"], 50),
  "gap5": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "5"], 50),
  "gap250": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "250"], 50),
  "slow": (["--m1", "slow", "--slow-ms", "6,8,9"], 50),
  "state_flip": (["--m1", "inject", "--inject", "state_flip"], 50),
  "cal_flip_range": (["--m1", "inject", "--inject", "cal_flip_range"], 50),
  "cal_flip_table": (["--m1", "inject", "--inject", "cal_flip_table"], 50),
  "cal_flip_seed_n": (["--m1", "inject", "--inject", "cal_flip_seed_n"], 50),
  "cal_flip_seed_n_stop": (["--m1", "inject", "--inject", "cal_flip_seed_n", "--stand", "0.8"], DURS),
  "cal_extreme": (["--m1", "inject", "--inject", "cal_extreme"], 50),
  "test_torque_stop_free": (["--free-cave", "--stand", "0.8", "--ramhash"], DURS),
  "test_torque_stop_timed": (["--stand", "0.8", "--ramhash"], DURS),
}
SCEN25_REDUCED = ("stop_go_125", "flap_125", "test_torque_stop_free", "test_torque_stop_timed")
# shared stock-image runs (criteria R1), drive 279
STOCK_RUNS = {
  "rerun_stock": ([], 50),
  "rerun_stock_m1_good": (["--m1", "good"], 50),
  "stock_m1_spin": (["--m1", "spin_m1"], 50),
  "stock_stop_go": (["--m1", "stop_go", "--stand", "0.8"], DURS),
  "stock_torque_stop": (["--stand", "0.8", "--ramhash"], DURS),
}
# the firmware runner's L3 corpus (neg/run_all.sh), for mutants the goldens do not catch
L3 = ["--rand", "1", "--len", "400", "--rand22", "1", "--len22", "400", "--rand23", "1", "--seq23", "1", "--len23", "400",
      "--rand24", "1", "--len24", "400", "--fam24", "gaps,pathb,slow,calflip,exits", "--rand25", "2", "--len25", "3000"]


def sha(b):
  return hashlib.sha256(b).hexdigest()


# Revision 3.1: a deadline for every subprocess, seconds. Each is 3 x the longest run of its kind in the V5 suite of
# 2026-12-14 (proof/out/<24c06ac3>/logs/*.rc.json, neg_cache/*/run.rc.json, bare_*/*.rc.json, s28 file times), rounded
# up; the emulator jobs of that run were on the fast emulator, so on the canonical one (1.6-1.9 x slower on
# whole-firmware runs, emu_fast/README.txt) they get CANON_SCALE more. WP8_TIMEOUT_SCALE multiplies all of them.
TIMEOUTS = [            # (job name prefix, seconds, an emulator job); first match wins
  ("stock_", 240, False),         # 80 s, canonical in that run
  ("bootacc", 1050, False),       # 341 s, canonical in that run
  ("s28_studies", 9000, False),   # 1037 s in V5, 1744 s in the loaded 3.1 dry run; run_s28.sh has a deadline per study
  ("dropout_d", 5400, False),     # D1-D4 took 120-220 s each alone on 10 cores (2026-12-14); since 2026-12-15 D1 has
                                  # 15 drives and D2 / D4 half as many runs again, and each test's 10 workers share the
                                  # machine with 7 other jobs at --jobs 8
  ("bare_ticks", 2600, True),     # 860 s
  ("bare_unit", 2300, True),      # 758 s
  ("bare_seed_unit", 800, True),  # 256 s
  ("bare_cost", 1450, True),      # 475 s
  ("p3_", 650, True),             # 207 s
  ("neg_", 3900, True),           # 1291 s for a whole mutant; applied to each ladder step
  ("negcov_", 2250, True),        # 749 s; applied to each corpus
]
T_BUILD, T_TOOL, T_NEGCAL = 1800, 600, 3900   # the builder (and its negative-control builds), objdump, one LC run
CANON_SCALE = 2.0
TIMEOUT_SCALE = float(os.environ.get("WP8_TIMEOUT_SCALE", "1"))
FAILED = {}             # job or step name -> "FAILED(timeout)" / "FAILED(exit N)", in the order they failed
HB = None               # the heartbeat (run_to.Heartbeat), set by main()


def deadline(name, emu_job=None):
  """Seconds a job may take. emu_job: None = from the table."""
  for pre, t, emu in TIMEOUTS:
    if name.startswith(pre):
      break
  else:
    t, emu = T_BUILD, False
  emu = emu if emu_job is None else emu_job
  return t * TIMEOUT_SCALE * (CANON_SCALE if emu and EMU["mode"] != "fast" else 1.0)


def run_step(name, argv, timeout, **kw):
  """One subprocess of the suite with its deadline; a timeout is recorded under `name` and reported, never raised.
  Returns the exit code (run_to.TIMEOUT_RC on a timeout)."""
  if HB:
    HB.begin(name)
  try:
    rc, timed_out = RT.run(argv, timeout, **kw)
  finally:
    if HB:
      HB.end(name)
  if timed_out:
    FAILED[name] = "FAILED(timeout)"
    print(f"{time.strftime('%H:%M:%S')} {name}: FAILED(timeout) after {timeout:.0f} s", flush=True)
  return rc


def env():
  if R28:   # the 2.8 spec reads REV27; run_boot.sh's loop runs use the 2.8 harness
    return dict(os.environ, EPS_SPEC_DIR=SPEC, PYTHONDONTWRITEBYTECODE="1", REV27="1", BOOT_FWE=FWE, PY=sys.executable)
  return dict(os.environ, EPS_SPEC_DIR=SPEC, PYTHONDONTWRITEBYTECODE="1")


def build(cal, out, cwd=None):
  shutil.rmtree(out, ignore_errors=True)
  rc, so, se, timed_out = RT.run_capture([sys.executable, "-I", "-B", os.path.join(BUILDER, "build_m1.py"), "--cave-dir", CAVE_IN,
                                          "--cave-sha256", CAVE_SHA, "--wp6-review", WP6_REVIEW, "--cal", cal, "--test", "--out", out,
                                          "--spec", SPEC], T_BUILD * TIMEOUT_SCALE, env=env(), cwd=cwd)
  open(out + ".log", "w").write(so + se)
  if timed_out:
    raise SystemExit(f"builder: FAILED(timeout) after {T_BUILD * TIMEOUT_SCALE:.0f} s (nothing can run without the image)")
  if rc:
    raise SystemExit(f"builder failed ({rc}): {se.strip().splitlines()[-1:]}")
  img = [f for f in os.listdir(out) if f.endswith(".bin")]
  assert len(img) == 1 and img[0].startswith("TEST-ONLY-NOT-FOR-CAR_"), img
  return os.path.join(out, img[0]), so + se


def prepare(cal, force):
  bout = os.path.join(OUT, f"build_{cal}")
  img_path, blog = build(cal, bout)
  img = open(img_path, "rb").read()
  ih = sha(img)
  D = os.path.join(OUT, ih)
  os.makedirs(D, exist_ok=True)
  if force:
    for sub in ("p3", "neg", "boot", "logs", "proofs"):
      shutil.rmtree(os.path.join(D, sub), ignore_errors=True)
  def put(src, dst):           # never rewrite a file a running job may be reading: copy only when absent or different
    if not (os.path.isfile(dst) and open(dst, "rb").read() == open(src, "rb").read()):
      shutil.copyfile(src, dst)
  put(img_path, os.path.join(D, "image.bin"))
  put(img_path, os.path.join(D, os.path.basename(img_path)))     # the builder's name: TEST-ONLY-NOT-FOR-CAR_...
  stem = os.path.basename(img_path)[:-4]
  for f in os.listdir(bout):
    if f != stem + ".bin":
      put(os.path.join(bout, f), os.path.join(D, "builder" + f[len(stem):]))
  open(os.path.join(D, "builder.log"), "w").write(blog)
  # the cave as it sits IN THE IMAGE, plus the build's symbol table and disassembly (made from its ELF)
  cave_bin = open(os.path.join(CAVE_IN, "cave.bin"), "rb").read()
  cd = os.path.join(D, "cave")
  os.makedirs(cd, exist_ok=True)
  ext = img[0x4BB00:0x4BB00 + len(cave_bin)]
  if not os.path.isfile(os.path.join(cd, "cave.dis")):         # written once; later invocations only re-check it
    open(os.path.join(cd, "cave.bin"), "wb").write(ext)
    for f in ("cave.nm", "cave.elf"):
      shutil.copyfile(os.path.join(CAVE_IN, f), os.path.join(cd, f))
    with open(os.path.join(cd, "cave.dis.tmp"), "w") as f:
      rc, timed_out = RT.run([TC + "objdump", "-d", "-z", os.path.join(cd, "cave.elf")], T_TOOL * TIMEOUT_SCALE, stdout=f)
    if rc:
      raise SystemExit(f"objdump of the cave: {'FAILED(timeout)' if timed_out else f'exit {rc}'}")
    os.replace(os.path.join(cd, "cave.dis.tmp"), os.path.join(cd, "cave.dis"))
  if open(os.path.join(cd, "cave.bin"), "rb").read() != ext:
    raise SystemExit(f"{cd}/cave.bin is not the cave in the image")
  meta = {"cal": cal, "image_sha256": ih, "image_builder_path": img_path, "spec_dir": SPEC,
          "consts_sha256": sha(open(os.path.join(SPEC, "consts.py"), "rb").read()),
          "cave_in": CAVE_IN, "cave_in_sha256": sha(cave_bin), "cave_extracted_sha256": sha(ext),
          "cave_extracted_equals_input": ext == cave_bin, "stock_sha256": sha(open(STOCK, "rb").read()),
          "wp6_review": WP6_REVIEW, "full_set": cal in FULL, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
  json.dump(meta, open(os.path.join(D, "meta.json"), "w"), indent=1)
  return D, meta


def bare_dir(meta):
  return os.path.join(OUT, "bare_" + meta["cave_extracted_sha256"][:16])


def jobs(D, cal, meta):
  img = os.path.join(D, "image.bin")
  cd = os.path.join(D, "cave")
  py = [sys.executable, "-I"]
  full = cal in FULL
  J = []   # (name, argv, cwd, output that marks it done, log)

  def add(name, argv, out, cwd=FWE, log=None):
    J.append((name, argv, cwd, out, log or os.path.join(D, "logs", name + ".log")))

  # ---- shared stock-image runs (proof/out/stock253/279; criteria R1 for reuse from stock251) ----
  seg279 = DRIVES["279"][0]
  for nm, (extra, dur) in STOCK_RUNS.items():
    out = os.path.join(STOCK_DIR, "279", nm + ".pkl")
    add("stock_" + nm, py + ["loop.py", STOCK, out, "--seg", seg279, "--dur", str(dur), "--no-spec"] + extra, out,
        log=out[:-4] + ".log")
  p3 = os.path.join(D, "p3")
  build_dir = ["--build", cd]

  def loop(drv, name, extra, dur, image=img):
    seg = DRIVES[drv][0]
    out = os.path.join(p3, drv, name + ".pkl")
    add(f"p3_{drv}_{name}", py + ["loop.py", image, out, "--seg", seg, "--dur", str(dur), "--cal", cal] + extra
        + build_dir, out)

  # ---- 8.1 / 8.3 / 8.4 / 8.6 / 8.5 (criteria R1) ----
  drives = ("279", "cx5_0", "29a") if full else ("279", "cx5_0")
  for drv in drives:
    seg, dur, duri, durl = DRIVES[drv]
    loop(drv, "test_free", ["--free-cave"], dur)
    loop(drv, "test_timed", [], dur)
    if drv == "29a":
      continue
    loop(drv, "m1_good", ["--m1", "good"], dur)
    if drv == "279" or full:
      for v in INERT:
        loop(drv, "m1_" + v, ["--m1", v], duri)
      loop(drv, "m1_gap_silence", ["--m1", "gap_silence"], durl)
    v_list = ("override_torque", "back_to_torque", "refuse", "gap_inject_predicted", "gap_inject_unpredicted",
              "speed_status", "speed_silence_long") if full else (   # criteria L9: harness 2.4 rename
              ("override_torque", "back_to_torque", "refuse", "speed_status") if drv == "279" else ("override_torque",))
    for v in v_list:
      loop(drv, "m1_" + v, ["--m1", v], dur)
    if drv == "279":
      if full:
        for v in ("exit_inject", "exit_inject_hard"):
          loop(drv, "m1_" + v, ["--m1", v], dur)
      loop(drv, "m1_spin", ["--m1", "spin_m1"], dur)
      for lv in (STRESS if full else STRESS_REDUCED):
        loop(drv, f"stress_test-m1-{lv}", ["--m1", "good", "--slow", str((lv - 100) * 1024 // 100)], 50)
      for lv in STRESS_STOCK_RESETS:   # criteria L6: the free-cave identity at the levels where stock resets
        loop(drv, f"stress_test_free-m1-{lv}", ["--m1", "good", "--free-cave", "--slow", str((lv - 100) * 1024 // 100)], 50)
      if full:
        out = os.path.join(p3, drv, "census_test_m1.pkl")
        add("p3_279_census", py + ["census.py", img, out, "--seg", seg, "--m1", "good", "--dur", str(dur)], out)
  # ---- 8.9: the 2.5 scenarios on 279 ----
  for nm, (extra, dur) in SCEN25.items():
    if full or nm in SCEN25_REDUCED:
      loop("279", nm, extra, dur)
  # ---- criteria L3 / L8 (lead, 2.5.3): runs through proof/loopx.py (loop.py unchanged, imported) ----
  def loopx(name, pre, extra, dur, drv="279", image=img, build=cd, odir=None):
    out = os.path.join(odir or os.path.join(p3, drv), name + ".pkl")
    add(f"p3_{drv}_{name}", py + [os.path.join(HERE, "loopx.py")] + pre + ["--", image, out, "--seg", DRIVES[drv][0],
        "--dur", str(dur), "--cal", cal] + extra + ["--build", build], out)
  if full:
    loopx("sw_test_torque_stop_free", ["--stackwatch", os.path.join(p3, "279", "sw_test_torque_stop_free.npz")],
          SCEN25["test_torque_stop_free"][0], DURS)
    loopx("seed_torque_rx", [], ["--m1", "seed_torque_rx", "--stand", "0.8"], DURS)
    sg = os.path.join(p3, "279", "stop_go_125.pkl")
    if os.path.exists(sg):   # the gap ends at stop_go_125's seed call on this image (the would-be seed tick)
      import pickle
      t_seed = pickle.load(open(sg, "rb"))["seed"]["seeds"][0][0]
      loopx("seed_gap_pre", ["--pre-gap-at", f"{t_seed:.6f}", "--pre-gap-s", "0.050"],
            ["--m1", "seed_gap_pre", "--stand", "0.8"], DURS)
  # ---- amendment A86 (8.6 refuse, 2026-12-08): on every drive with a refuse run, the --free-cave refuse/good pair
  # (rule a) and the timed refuse/good pair re-run through loopx --specside (rules c, d: the spec state per call; the
  # evaluator checks they reproduce m1_refuse / m1_good). Negative control on 279: the neg86 cave/spec pair (rules a,
  # c, d must fail) and the neg86 cave against the true spec (rule b must fail).
  for drv in (("279", "cx5_0") if full else ("279",)):
    dur = DRIVES[drv][1]
    loop(drv, "m1_refuse_free", ["--m1", "refuse", "--free-cave"], dur)
    loop(drv, "m1_good_free", ["--m1", "good", "--free-cave"], dur)
    for v in ("refuse", "good"):   # side records outside p3/ (P0, 8.4 and 8.9 sweep every p3/*/*.pkl as a run)
      loopx(f"sx_m1_{v}", ["--specside", a86_side(D, drv, f"sx_m1_{v}")], ["--m1", v], dur, drv=drv)
  # the neg86 runs are of another image, so they live in neg86/runs, not p3/
  nimg, ncd, nd = neg86_paths(D)
  nrun = os.path.join(nd, "runs")
  dur = DRIVES["279"][1]
  for v in ("refuse", "good"):
    loopx(f"neg86_m1_{v}_free", ["--neg86-spec", NEG86], ["--m1", v, "--free-cave"], dur, image=nimg, build=ncd,
          odir=nrun)
    loopx(f"neg86_sx_m1_{v}", ["--neg86-spec", NEG86, "--specside", os.path.join(nrun, f"neg86_sx_m1_{v}.side.pkl")],
          ["--m1", v], dur, image=nimg, build=ncd, odir=nrun)
  loopx("neg86_truespec_m1_refuse", [], ["--m1", "refuse"], dur, image=nimg, build=ncd, odir=nrun)
  # corrupt calibration: the builder's boot_accept variant of THIS image (variants only, no emulator)
  boot = os.path.join(D, "boot")
  corrupt = os.path.join(boot, "variants", "TEST-ONLY-NOT-FOR-CAR_neg_cal_corrupt_resealed.bin")
  loop("279", "m1_cal_corrupt", ["--m1", "good"], 46, image=corrupt)
  # ---- 8.8: boot acceptance (BOOT_BY_PATH: the task 1 runs, read by path; any other calibration runs it here) ----
  if cal not in BOOT_BY_PATH:
    named = [f for f in os.listdir(D) if f.startswith("TEST-ONLY-NOT-FOR-CAR_") and f.endswith(".bin")][0]
    ba = os.path.join(D, "bootacc")
    add("bootacc", ["bash", os.path.join(BUILDER, "run_boot.sh"), os.path.join(D, named), CAVE_IN, ba, cal],
        os.path.join(ba, "loopsum_cal_corrupt.json"), cwd=BUILDER)
  # ---- 8.10 (revision 2.8 only, criteria_28.md): the self-check and hand-rule studies on the spec ----
  if R28 and STUDY28:
    s28 = os.path.join(D, "s28")
    add("s28_studies", ["bash", os.path.join(HERE, "run_s28.sh"), STUDY28, SPEC, s28] + ([cal] if R31 else []),
        os.path.join(s28, "done"), cwd=HERE, log=os.path.join(D, "logs", "s28_studies.log"))
  # ---- 8.11 (revision 3.1, criteria_31_PROPOSED.md): the dropout tests D1-D4 on the spec, each its own job; the test's
  # whole output is the job's log, its last line the verdict evaluate.py reads (proof/run_dropout.sh)
  if R31 and DROPOUT31:
    dd = os.path.join(D, "dropout")
    for k, t in enumerate(("t1_logged.py", "t2_override.py", "t3_wrong_eps.py", "t4_plans.py"), 1):
      add(f"dropout_d{k}", ["bash", os.path.join(HERE, "run_dropout.sh"), DROPOUT31, SPEC, cal, t, os.path.join(dd, f"d{k}.txt")],
          os.path.join(dd, f"d{k}.txt"), cwd=HERE)
  # ---- 8.2 bare core (shared by cave bytes) and mutants ----
  bare = bare_dir(meta)
  add("bare_ticks", py + ["ticks.py", cd, "--json", os.path.join(bare, "ticks.json")], os.path.join(bare, "ticks.json"),
      log=os.path.join(bare, "ticks.log"))
  add("bare_unit", py + ["unit.py", cd, "--json", os.path.join(bare, "unit.json")], os.path.join(bare, "unit.json"),
      log=os.path.join(bare, "unit.log"))
  add("bare_seed_unit", py + ["seed_unit.py", cd, "--json", os.path.join(bare, "seed_unit.json")],
      os.path.join(bare, "seed_unit.json"), log=os.path.join(bare, "seed_unit.log"))
  add("bare_cost", py + ["cost.py", cd, "--json", os.path.join(bare, "cost.json")], os.path.join(bare, "cost.json"),
      log=os.path.join(bare, "cost.log"))
  # amendment M2 (2026-12-08): the cache key covers the mutant cave, the whole spec directory, the harness, the ladder
  # and the emulator (negcov.components); the components go into key.json now and into verdict.json when it runs.
  # Verdicts under the old key (mutant cave + consts.py) are not read by new runs.
  # (the directories are made when the job runs, so listing the jobs, e.g. in evaluate.py, writes nothing)
  for v, nd, comp in neg_dirs():
    PREP[nd] = (os.path.join(NEG_DIR, v), comp)
    add("neg_" + v[4:], ["NEG", nd], os.path.join(nd, "verdict.json"), log=os.path.join(nd, "run.log"))
  if not os.path.isfile(os.path.join(NEG_DIR, "_plain", "cave.bin")):
    # the mutant directory is not prepared: one job stands for it (listed as todo; running it stops the suite)
    add("neg_not_prepared", ["NEGPREP", NEG_DIR], os.path.join(NEG_DIR, "_plain", "cave.bin"))
    return J
  # M2: the shared ladder's coverage on the plain build the mutants were made from (L1 and L3 corpora)
  pd, pcomp = plain_cov_dir()
  PREP[pd] = (os.path.join(NEG_DIR, "_plain"), pcomp)
  add("negcov_plain", ["COV", pd], os.path.join(pd, "cov.json"), log=os.path.join(pd, "run.log"))
  return J


PREP = {}   # M2 cache dir -> (mutant source dir, key components): filled by jobs(), made by prep_dir() when run


def prep_dir(nd):
  if os.path.isfile(os.path.join(nd, "key.json")):
    return
  src, comp = PREP[nd]
  os.makedirs(nd, exist_ok=True)
  for f in ("cave.bin", "cave.nm", "cave.elf", "cave.dis"):
    if os.path.isfile(os.path.join(src, f)):
      shutil.copyfile(os.path.join(src, f), os.path.join(nd, f))
  json.dump(comp, open(os.path.join(nd, "key.json"), "w"), indent=1)


def emulator_version():
  return EMU["rec"]["build_id"] if EMU["mode"] == "fast" else XC.canonical_id(FWE)


def harness_dir():
  return XC.FAST_FWE if EMU["mode"] == "fast" else FWE


def neg_dirs():
  """[(mutant, its cache dir under the M2 key, key components)] for every mutant of NEG_DIR"""
  out = []
  ev = emulator_version()
  if not os.path.isdir(NEG_DIR):   # not prepared yet: listed as one missing job (see neg_missing), no FileNotFoundError
    return out
  for v in sorted(os.listdir(NEG_DIR)):
    src = os.path.join(NEG_DIR, v)
    if not v.startswith("neg_") or not os.path.isfile(os.path.join(src, "cave.bin")):
      continue
    comp = NCV.components(src, SPEC, harness_dir(), L3, ev)
    out.append((v, os.path.join(OUT, "neg_cache", f"{v}_k2_{NCV.key(comp)}"), comp))
  return out


def plain_cov_dir():
  comp = NCV.components(os.path.join(NEG_DIR, "_plain"), SPEC, harness_dir(), L3, emulator_version())
  return os.path.join(OUT, "neg_cache", f"_plain_cov_k2_{NCV.key(comp)}"), comp


def run_cov(pd, log, cwd, env_):
  """M2: the plain build through the shared ladder's L1 and L3 corpora; the executed cave PCs of each (ticks.py writes
  ticks_executed_pcs.txt into its build dir) are kept as cov_L1.txt / cov_L3.txt, their union in cov.json."""
  py = [sys.executable, "-I"]
  steps = [("L1", py + ["ticks.py", pd, "--golden-only", "--json", os.path.join(pd, "vs_spec_L1.json")]),
           ("L3", py + ["ticks.py", pd] + L3 + ["--json", os.path.join(pd, "vs_spec_L3.json")])]
  res = {"levels": {}, "key_components": json.load(open(os.path.join(pd, "key.json")))}
  pcs = set()
  with open(log, "w") as f:
    for lv, argv in steps:
      rc = run_step(f"negcov_plain[{lv}]", argv, deadline("negcov_"), cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=env_)
      res["levels"][lv] = rc
      if rc == RT.TIMEOUT_RC:      # no coverage file to keep: the job fails, cov.json is not written
        return rc
      os.replace(os.path.join(pd, "ticks_executed_pcs.txt"), os.path.join(pd, f"cov_{lv}.txt"))
      pcs |= NCV.read_pcs(os.path.join(pd, f"cov_{lv}.txt"))
  res["pcs"] = sorted(pcs)
  res["ok"] = all(v == 0 for v in res["levels"].values())     # the plain build must match the spec on both corpora
  json.dump(res, open(os.path.join(pd, "cov.json"), "w"))
  return 0 if res["ok"] else 1


# levels of the per-image run (M2 "LC"): ticks.py's calibration-drawn random corpora on the image's calibration only
LC = ["--rand", "6", "--len", "400", "--rand22", "3", "--len22", "1500", "--rand23", "0", "--rand24", "1", "--len24", "400",
      "--fam24", "gaps,pathb,slow,calflip,exits", "--rand25", "0", "--rand26", "0"]


def negcal_plan(D):
  """M2 per image, the coverage condition: (index record, the mutants that need level LC). Reads only; runs nothing."""
  meta = json.load(open(os.path.join(D, "meta.json")))
  plain = open(os.path.join(NEG_DIR, "_plain", "cave.bin"), "rb").read()
  pd, _ = plain_cov_dir()
  idx = {"rule": "criteria.md amendment M2 (2026-12-08)", "plain_cave_sha256": sha(plain),
         "cave_equals_plain": meta["cave_extracted_sha256"] == sha(plain), "shared_coverage_dir": pd}
  cov = json.load(open(os.path.join(pd, "cov.json"))) if os.path.exists(os.path.join(pd, "cov.json")) else None
  img_pcs, runs = NCV.image_coverage(D)
  idx["image_runs_with_coverage"] = runs
  idx["image_pcs"] = len(img_pcs)
  if cov is None:
    idx["shared_pcs"] = None
    uncovered = set(img_pcs)
  else:
    idx["shared_pcs"] = len(cov["pcs"])
    uncovered = img_pcs - set(cov["pcs"])
  idx["uncovered_pcs"] = [f"{a:#07x}" for a in sorted(uncovered)]
  todo = []
  for v, nd, comp in neg_dirs():
    if (v in EQUIVALENT_MUTANTS or not idx["cave_equals_plain"]
            or NCV.affected(os.path.join(NEG_DIR, v), os.path.join(NEG_DIR, "_plain"), uncovered)):
      todo.append(v)
  idx["affected"] = todo
  return idx, todo


def negcal_key(D, v):
  """What a level LC verdict depends on (tooling, 2026-12-15): the M2 key components of the mutant (its cave, the spec
  tree, the harness, the emulator) with the LC argv as the ladder, and the image. A stored LC verdict is reused only
  under the same key, so a verdict made before a spec, harness or emulator change is rerun, never read."""
  comp = NCV.components(os.path.join(NEG_DIR, v), SPEC, harness_dir(), LC, emulator_version())
  comp["ladder"] = {"LC": ["ticks_imgcal.py"] + list(LC)}
  comp["image_sha256"] = sha(open(os.path.join(D, "image.bin"), "rb").read())
  return comp


def negcal_one(D, v):
  """Level LC for one mutant on the image's calibration: (mutant, its LC record). The record is D/negcal/<v>/verdict.json;
  one that exists under the same key (negcal_key) is returned without a run."""
  fast = EMU["mode"] == "fast"
  img = os.path.join(D, "image.bin")
  nd = os.path.join(D, "negcal", v)
  vj = os.path.join(nd, "verdict.json")
  kc = negcal_key(D, v)
  if os.path.exists(vj):
    old = json.load(open(vj))
    if old.get("key_components") == kc:
      return v, old
    stale = f"{nd}.stale-{time.strftime('%Y%m%d-%H%M%S')}"     # made under another spec / harness / emulator: kept aside
    os.replace(nd, stale)
    print(f"{time.strftime('%H:%M:%S')} negcal {v}: stored LC verdict is under another key, moved to {stale}; rerun", flush=True)
  shutil.rmtree(nd, ignore_errors=True)
  os.makedirs(nd)
  for f in ("cave.bin", "cave.nm", "cave.elf", "cave.dis"):
    if os.path.isfile(os.path.join(NEG_DIR, v, f)):
      shutil.copyfile(os.path.join(NEG_DIR, v, f), os.path.join(nd, f))
  argv = [sys.executable, "-I", os.path.join(HERE, "ticks_imgcal.py"), img, "--", nd] + LC + [
          "--json", os.path.join(nd, "vs_spec_LC.json")]
  with open(os.path.join(nd, "run.log"), "w") as f:
    rc = run_step(f"negcal_{v[4:]}[LC]", argv, T_NEGCAL * TIMEOUT_SCALE * (1.0 if fast else CANON_SCALE),
                  cwd=XC.FAST_FWE if fast else FWE, stdout=f, stderr=subprocess.STDOUT, env=emu_env(fast))
  r = {"LC": rc, "caught_LC": rc == 1, "emu": emulator_version(), "argv": argv, "key_components": kc}
  if rc == RT.TIMEOUT_RC:        # no verdict is stored: the mutant stays "not run" for evaluate.py and for a rerun
    return v, dict(r, timeout=True)
  json.dump(r, open(vj + ".tmp", "w"))
  os.replace(vj + ".tmp", vj)
  return v, r


def negcal(D, workers):
  """M2 per image: the coverage condition, then level LC (ticks_imgcal.py) for every mutant whose changed bytes touch
  a cave PC this image executed and the shared ladder did not, and always for the listed equivalent mutants. Writes
  D/negcal/index.json."""
  idx, todo = negcal_plan(D)
  with cf.ThreadPoolExecutor(max(1, workers)) as ex:
    idx["per_mutant_LC"] = dict(ex.map(lambda v: negcal_one(D, v), todo))
  os.makedirs(os.path.join(D, "negcal"), exist_ok=True)
  json.dump(idx, open(os.path.join(D, "negcal", "index.json"), "w"), indent=1)
  return idx


NEG86 = "neg_a86_hb_ref_m16"


def a86_side(D, drv, name):
  os.makedirs(os.path.join(D, "a86side", drv), exist_ok=True)  # loopx writes the side record here; nothing else makes it
  return os.path.join(D, "a86side", drv, name + ".side.pkl")


def neg86_paths(D):
  nd = os.path.join(D, "neg86")
  return (os.path.join(nd, f"TEST-ONLY-NOT-FOR-CAR_{NEG86}.bin"), os.path.join(nd, "cave"), nd)


def stage_neg86(D):
  """Amendment A86 negative control: the mutant cave (proof/build_neg.sh from the pinned sources, proof/neg86.py as
  the edit) and the TEST image of this image with that cave (neg86.py image: cave bytes replaced, re-sealed)."""
  nimg, ncd, nd = neg86_paths(D)
  if os.path.isfile(nimg) and os.path.isfile(os.path.join(ncd, "cave.dis")):
    return
  os.makedirs(nd, exist_ok=True)
  with open(os.path.join(nd, "build.log"), "w") as f:
    for what, argv in (("stage_neg86[cave]", ["bash", os.path.join(HERE, "build_neg.sh"), os.path.join(CAVE_IN, "src"),
                                              os.path.join(HERE, "neg86.py"), NEG86, ncd]),
                       ("stage_neg86[image]", [sys.executable, "-I", "-B", os.path.join(HERE, "neg86.py"), "image",
                                               os.path.join(D, "image.bin"), ncd, nimg])):
      rc = run_step(what, argv, T_TOOL * TIMEOUT_SCALE, env=env(), stdout=f, stderr=subprocess.STDOUT)
      if rc:      # the A86 negative-control image is an input of the job list: without it the suite cannot go on
        raise SystemExit(f"{what}: {FAILED.get(what, f'exit {rc}')} (see {os.path.join(nd, 'build.log')})")


def stage_variants(D):
  """boot_accept.py variants for this image (files only, no emulator), for the corrupt-calibration run."""
  boot = os.path.join(D, "boot", "variants")
  if os.path.isfile(os.path.join(boot, "TEST-ONLY-NOT-FOR-CAR_neg_cal_corrupt_resealed.bin")):
    return
  named = [f for f in os.listdir(D) if f.startswith("TEST-ONLY-NOT-FOR-CAR_") and f.endswith(".bin")][0]
  rc = run_step("stage_variants", [sys.executable, "-I", os.path.join(BUILDER, "boot_accept.py"), "variants",
                                   os.path.join(D, named), boot], T_TOOL * TIMEOUT_SCALE, env=env(),
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  if rc:
    raise SystemExit(f"stage_variants: {FAILED.get('stage_variants', f'exit {rc}')}")


EMU = {"mode": "canonical", "rec": None}   # set by main(): --emu


def emu_env(fast):
  e = env()
  e["SH2A_EMU"] = XC.CANON_EMU       # the canonical emulator: SH2A_EMU as the suite was started (xcheck.CANON_EMU)
  if fast:
    e["SH2A_EMU"] = EMU["rec"]["emulator_dir"]
  return e


def emu_of(j):
  """The emulator recorded for a job's output: "canonical", a fast build id, or None (no record: an older run)."""
  p = j[4][:-4] + ".rc.json"
  return json.load(open(p)).get("emu") if os.path.exists(p) else None


def run_neg(nd, log, cwd=None, env_=None, timeout=None):
  """A mutant against the spec: goldens first (ticks.py exit 1 = some mismatch = caught); if not caught, the firmware
  runner's L3 corpus; if still not caught and the mutant is a seed control, seed_unit --n 2000."""
  cwd = cwd or FWE
  env_ = env_ or env()
  py = [sys.executable, "-I"]
  steps = [("L1", py + ["ticks.py", nd, "--golden-only", "--json", os.path.join(nd, "vs_spec_L1.json")]),
           ("L3", py + ["ticks.py", nd] + L3 + ["--json", os.path.join(nd, "vs_spec_L3.json")])]
  if os.path.basename(nd).startswith("neg_seed_"):
    steps.append(("L4", py + ["seed_unit.py", nd, "--n", "2000", "--json", os.path.join(nd, "vs_spec_L4.json")]))
  else:   # criteria L4 (lead, 2.5.3): main-hook controls get unit.py --only24, as firmware/neg/run_all.sh does
    steps.append(("L4", py + ["unit.py", nd, "--only24", "--json", os.path.join(nd, "vs_spec_L4.json")]))
  res = {"levels": {}}
  if os.path.exists(os.path.join(nd, "key.json")):     # M2: the key's components travel with the verdict
    res["key_components"] = json.load(open(os.path.join(nd, "key.json")))
  nm = "neg_" + os.path.basename(nd).split("_k2_")[0][4:]
  with open(log, "w") as f:
    for lv, argv in steps:
      rc = run_step(f"{nm}[{lv}]", argv, timeout if timeout is not None else deadline("neg_"), cwd=cwd, stdout=f,
                    stderr=subprocess.STDOUT, env=env_)
      res["levels"][lv] = rc
      if rc == RT.TIMEOUT_RC:      # a ladder step that did not finish is not a verdict: nothing is stored, the mutant
        return rc                  # stays "not run" (evaluate.py fails 8.2 on it) and a rerun starts it again
      if rc == 1:
        res["caught_at"] = lv
        break
  res["caught"] = "caught_at" in res
  json.dump(res, open(os.path.join(nd, "verdict.json"), "w"))
  return 0


def stock_key(argv):
  """What a shared stock-image run depends on (tooling, 2026-12-15): the stock image, the spec identity the harness
  stamps into the pickle (cavemu.SPEC_ID: consts.py and angle_ref_mazda.py), the harness, the emulator and the argv.
  Kept beside the output as <name>.key.json; a stock run under another key is set aside and made again, so a run left
  by an earlier or interrupted suite cannot stand in for this one (the X1 cross-check then compares like with like)."""
  return {"stock_image_sha256": sha(open(STOCK, "rb").read()),
          "spec_id": {f: sha(open(os.path.join(SPEC, f), "rb").read()) for f in ("consts.py", "angle_ref_mazda.py")},
          "harness_sha256": NCV.tree_sha(harness_dir(), (".py",)), "emulator": emulator_version(), "argv": argv}


def stale_reason(j):
  """Why an existing output of job j must not count as done, or None. Never a judgement of the result: only whether the
  file is the finished output of this job under this run's inputs."""
  name, argv, cwd, out, log = j
  rcp = log[:-4] + ".rc.json"
  if not os.path.exists(rcp):
    return "no run record beside it (its run was interrupted before it finished)"
  try:
    rc = json.load(open(rcp))
  except ValueError:
    return "its run record is not readable"
  if rc.get("timeout"):
    return "its run record says FAILED(timeout)"
  if name.startswith("stock_"):
    kp = out[:-4] + ".key.json"
    key = stock_key(argv)
    if os.path.exists(kp):
      if json.load(open(kp)) != key:
        return "made under another key (stock image, spec identity, harness, emulator or argv changed)"
    else:      # a run from before the key file: accepted only if its own records show this run's inputs, then keyed
      import pickle
      try:
        r = pickle.load(open(out, "rb"))
      except Exception:
        return "not a readable pickle"
      sid = r.get("spec_id") or {}
      if (rc.get("argv") != argv or rc.get("emu") != (EMU["rec"]["build_id"] if EMU["mode"] == "fast" else "canonical")
              or r.get("img_sha256") != key["stock_image_sha256"]
              or sid.get("consts_sha256") != key["spec_id"]["consts.py"]
              or sid.get("angle_ref_sha256") != key["spec_id"]["angle_ref_mazda.py"]):
        return "made under another stock image, spec identity, emulator or argv (no key file; its own records differ)"
      json.dump(key, open(kp, "w"), indent=1)
  return None


def run_job(j, force):
  name, argv, cwd, out, log = j
  if os.path.exists(out) and not force:
    why = stale_reason(j)
    if why is None:
      return name, "skipped (exists)", 0.0
    aside = f"{out}.stale-{time.strftime('%Y%m%d-%H%M%S')}"
    os.replace(out, aside)
    print(f"{time.strftime('%H:%M:%S')} {name}: existing output not used: {why}; kept as {aside}; running it again", flush=True)
  if argv[0] == "NEGPREP":
    raise SystemExit(f"{argv[1]} is not prepared: run proof/build_neg29.sh (with EPS_SPEC_DIR set) first (it builds every mutant of the pinned "
                     "neg_apply and _plain from the pinned cave sources)")
  if argv[0] in ("NEG", "COV"):
    prep_dir(argv[1])
  os.makedirs(os.path.dirname(out), exist_ok=True)
  os.makedirs(os.path.dirname(log), exist_ok=True)
  if os.path.exists(log[:-4] + ".rc.json"):      # the record of an earlier run of this job: not this run's
    os.remove(log[:-4] + ".rc.json")
  t0 = time.time()
  fast = EMU["mode"] == "fast" and (argv[0] in ("NEG", "COV") or cwd == FWE)   # bootacc (cwd builder/) stays canonical
  emu = EMU["rec"]["build_id"] if fast else "canonical"
  if argv[0] == "NEG":
    rc = run_neg(argv[1], log, cwd=XC.FAST_FWE if fast else FWE, env_=emu_env(fast))
  elif argv[0] == "COV":
    rc = run_cov(argv[1], log, cwd=XC.FAST_FWE if fast else FWE, env_=emu_env(fast))
  else:
    with open(log, "w") as f:
      rc = run_step(name, argv, deadline(name), cwd=XC.FAST_FWE if fast else cwd, stdout=f, stderr=subprocess.STDOUT,
                    env=emu_env(fast))
  timed_out = rc == RT.TIMEOUT_RC and (name in FAILED or any(k.startswith(name + "[") for k in FAILED))
  if timed_out:
    FAILED.setdefault(name, "FAILED(timeout)")
    if os.path.isfile(out):      # a half-written output must not count as done (evaluate.py reads it by path)
      os.replace(out, out + ".timeout")
  if name.startswith("stock_") and not timed_out and os.path.isfile(out):
    json.dump(stock_key(argv), open(out[:-4] + ".key.json", "w"), indent=1)
  json.dump({"rc": rc, "argv": argv, "cwd": cwd, "wall_s": round(time.time() - t0, 1), "emu": emu,
             "timeout": timed_out, "end": time.strftime("%Y-%m-%d %H:%M:%S")}, open(log[:-4] + ".rc.json.tmp", "w"))
  os.replace(log[:-4] + ".rc.json.tmp", log[:-4] + ".rc.json")     # the run record appears whole or not at all
  return name, "FAILED(timeout)" if timed_out else f"exit {rc}", time.time() - t0


NEG_FIRST = tuple(n for n in os.environ.get("WP8_NEG_FIRST", "").split(",") if n)   # mutants to run before the others


def order(name):
  """Scheduling priority (lower first): the reuse checks, the stock references, then the image's runs by proof.
  Tooling, 2026-12-15 (fail fast): the proofs that are quick to settle go before the long mutant ladder: the stress
  and fault-injection runs (8.5, 8.6) lead the image's runs, the dropout tests (8.11), the studies (8.10), boot
  acceptance (8.8) and the bare-core runs follow, then the shared ladder's coverage run (level LC waits for it), then
  the mutants named in WP8_NEG_FIRST (a comma list: those most likely to be missed), then the rest of the ladder."""
  pri = [("stock_rerun_stock", 0), ("stock_", 1), ("p3_279_m1_good", 2), ("p3_279_stress_", 2.5), ("p3_279_neg86_", 3), ("p3_279_sx_", 3),
         ("p3_279_test_", 3), ("p3_279_m1_", 4),
         ("p3_279_stop_go_125", 5), ("p3_279_", 6), ("p3_cx5_0_", 7), ("p3_29a_", 7.5), ("dropout_d", 8), ("bootacc", 8.2), ("s28_studies", 8.4),
         ("bare_", 9), ("negcov_", 9.5), ("neg_", 11)]
  if name.startswith("neg_") and name in NEG_FIRST:
    return 10, name
  return next((p for k, p in pri if name.startswith(k)), 12), name


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("cal")
  ap.add_argument("--jobs", type=int, default=2)
  ap.add_argument("--force", action="store_true")
  ap.add_argument("--only", default="")
  ap.add_argument("--list", action="store_true")
  ap.add_argument("--emu", choices=("canonical", "fast"), default="canonical")
  # tooling, 2026-12-15: a suite run in stages. --only takes a comma list of prefixes, --skip leaves prefixes out;
  # --no-xcheck ends a staged (partial) invocation without the X1 cross-check and without writing emulator.json, so
  # the image has no X1 record until a closing invocation without these options runs the cross-check on the whole job
  # list (evaluate.py judges X1 from that record only)
  ap.add_argument("--skip", default="")
  ap.add_argument("--no-xcheck", action="store_true")
  x = ap.parse_args()
  RT.install_abort()     # SIGTERM / SIGINT: every running job's process group is killed, nothing more is written
  if x.emu == "fast":   # checked before anything runs: the harness copy, the library and its manifest
    EMU["mode"], EMU["rec"] = "fast", XC.identity(FWE)
    print(f"emulator: FAST build {EMU['rec']['build_id']} (lib sha256 {EMU['rec']['lib_sha256'][:16]}, "
          f"{EMU['rec']['emulator_dir']}); cross-check on the canonical emulator follows the jobs", flush=True)
  global HB
  D, meta = prepare(x.cal, x.force)
  # revision 3.1: the heartbeat, one line a period with every running job and its elapsed time (and, for the 8.10
  # studies, the study run_s28.sh is on)
  def _s28_step(n):
    try:
      nm, t0 = open(os.path.join(D, "s28", "current")).read().split()
      return f" (study {nm} {time.time() - float(t0):.0f} s)" if n == "s28_studies" else ""
    except (OSError, ValueError):
      return ""
  if not x.list:
    HB = RT.Heartbeat(os.path.join(D, "logs", "heartbeat.log"), extra=_s28_step).start()
    print(f"heartbeat: {HB.path} (every {HB.period:.0f} s)", flush=True)
  print(f"spec {SPEC} consts.py sha256 {meta['consts_sha256']}")
  print(f"image {meta['image_sha256']} -> {D}", flush=True)
  if not meta["cave_extracted_equals_input"]:
    raise SystemExit("cave bytes in the image differ from the builder's input cave.bin")
  stage_variants(D)
  stage_neg86(D)
  only, skip = tuple(x.only.split(",")), tuple(p for p in x.skip.split(",") if p)
  J = sorted((j for j in jobs(D, x.cal, meta) if j[0].startswith(only) and not (skip and j[0].startswith(skip))),
             key=lambda j: order(j[0]))
  partial = bool(x.only or skip)
  if x.list:
    for j in J:
      print(j[0], "done" if os.path.exists(j[3]) else "todo")
    return
  HB.total = len(J)
  with cf.ThreadPoolExecutor(x.jobs) as ex:
    futs = [ex.submit(run_job, j, x.force) for j in J]
    for f in cf.as_completed(futs):
      n, st, dt = f.result()
      print(f"{time.strftime('%H:%M:%S')} {n}: {st} ({dt:.0f} s)", flush=True)
  if not partial:   # amendment M2: per-image coverage condition and level LC (needs the p3 runs and negcov_plain)
    idx = negcal(D, x.jobs)
    print(f"M2: cave equals plain build {idx['cave_equals_plain']}; image cave PCs {idx['image_pcs']}, shared ladder "
          f"{idx['shared_pcs']}, uncovered {len(idx['uncovered_pcs'])}; level LC run for {idx['affected']}", flush=True)
  if EMU["mode"] == "fast" and x.no_xcheck:
    print("staged invocation (--no-xcheck): no X1 cross-check and no emulator.json from this invocation; the closing "
          "invocation (no --only / --skip / --no-xcheck) runs it", flush=True)
  elif EMU["mode"] == "fast":
    # amendment X1: the cross-check (fast and canonical re-runs of a fixed job set, compared byte for byte). It runs
    # one job at a time (each job is one fast and one canonical process). Any difference fails the whole run.
    ok, res = XC.run(D, J, EMU["rec"], FWE, emu_env(False), run_neg, emu_of,
                     log=lambda s: print(f"{time.strftime('%H:%M:%S')} {s}", flush=True), workers=x.jobs)
    rec = dict(EMU["rec"], mode="fast", xcheck_ok=ok, xcheck_jobs=sorted(res["jobs"]),
               job_emulators={j[0]: emu_of(j) for j in J})
    json.dump(rec, open(os.path.join(D, "emulator.json"), "w"), indent=1)
    if not ok:
      bad = [n for n, r in res["jobs"].items() if not r["ok"]]
      raise SystemExit(f"FAST EMULATOR CROSS-CHECK FAILED: {bad} differ from the canonical emulator "
                       f"(see {os.path.join(D, 'xcheck', 'xcheck.json')}); this run is not evidence")
    print(f"cross-check: {len(res['jobs'])} jobs identical on the canonical emulator "
          f"({res['fraction']['whole_firmware_selected']}/{res['fraction']['whole_firmware_jobs']} whole-firmware jobs)")
  finish(D, J)


def finish(D, J):
  """Revision 3.1: the suite's own summary, always reached: every job that failed on its deadline, by name. Exit 3
  when there is one (run_all.sh still runs evaluate.py, which fails the proofs whose runs are missing)."""
  if HB:
    HB.stop()
  todo = [j[0] for j in J if not os.path.exists(j[3])]
  summ = {"jobs": len(J), "failed": dict(FAILED), "outputs_missing": todo, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
          "timeout_scale": TIMEOUT_SCALE, "emulator": EMU["mode"]}
  json.dump(summ, open(os.path.join(D, "suite_summary.json"), "w"), indent=1)
  print(f"suite: {len(J)} jobs, {len(FAILED)} failed on a deadline, {len(todo)} without an output", flush=True)
  for n, why in FAILED.items():
    print(f"  {n}: {why}", flush=True)
  for n in todo:
    if n not in FAILED:
      print(f"  {n}: no output (see its log)", flush=True)
  if FAILED:
    sys.exit(3)


if __name__ == "__main__":
  main()
