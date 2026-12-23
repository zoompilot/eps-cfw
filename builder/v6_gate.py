"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6's part of the car gate. V5.3's gate asks for the proofs 8.1 to 8.8 alone; 8.9 to 8.15 and X1 rested on the suite writing a stamp only when every section
has passed, so a stamp from another source got through. V6's gate names every section of V6's proof and reads its log.

The stamp's part: "v6_sections": {"section/column": {"result": "pass", "image_sha256": the image it ran on, "log": path, "log_sha256": ...}}
What a log has to end with is never taken from the stamp (seven planted stamps got through on their own words). The gate builds the line itself, see closing():
section and column, what became of it, the number of checks fixed for it in CHECKS, the image. A failure anywhere in the log refuses it.
The three STANDING rows never pass: "result" is their standing text, and the owner's words come from proof/v6_owner_decisions.json, written by hand for exactly this image, not from the stamp.
The list below is typed here on purpose and not taken from proof/v6_profile.py: test_v6_gate.py compares the two, so that a row which vanishes from one is seen in the other.
"""
import hashlib
import json
import os
import re

SUITE = ("P0", "wp8.1-stock-identity", "wp8.2-cave-equals-spec", "wp8.3-motor-output", "wp8.4-limits", "wp8.5-timing-stress", "wp8.6-fault-injection", "wp8.7-closed-loop",
         "wp8.8-builder-and-boot-acceptance", "wp8.9-rev25-scenarios", "wp8.10-rev31-selfcheck", "wp8.11-rev31-dropout", "wp8.12-rev31-ff-bound", "wp8.13-rev32-trim", "wp8.14-rev33-safety",
         "wp8.15-rc4-build-i", "X1-fast-emulator-crosscheck")
RELEASE, FIXTURES = "R-S1", ("K-S0", "R-S0")
# section: the columns it has to be there for ("all": once per cave)
SECTIONS = {**{i: ("R-S1",) for i in SUITE},
  "spec_v6": ("all",),
  "unit_v6": ("R-S1", "K-S0", "R-S0"),
  "n4": ("K-S0", "R-S0"),
  "n6": ("R-S1", "K-S0"),
  "f1": ("K-S0", "R-S0"),
  "f2": ("R-S0",),
  "m9": ("R-S1",),
  "fullscale": ("R-S1", "K-S0"),
  "rom_line_spec": ("all",),
  "twin": ("R-S1",),
  "h1_h2_opening": ("R-S1",),
  "healthy_disturbed": ("R-S1",),
  "k4": ("R-S1",),
  "t2_light_hand": ("R-S1",),
  "d02s9": ("R-S1",),
  "handramp": ("R-S1",),
  "stockexit": ("R-S1",),
  "n1s": ("R-S1",),
  "faults6": ("R-S1",),
  "faults6_fixtures": ("K-S0", "R-S0"),
  "m8_bound": ("all",),
  "image_pair": ("R-S1",),
  "class_a_k2k3_ratio": ("R-S1",),
  "dead_law": ("R-S1",),
  "steering_at_the_fault": ("R-S1",),
  "law_fault_1.5s": ("R-S1",),
  "same_law_20_130": ("R-S1",),
  "same_law_tests_1_to_4": ("R-S1",),
  "limiter_909": ("R-S1",),
  "letting_go_and_exits": ("R-S1",),
  "takeover_and_speed_slope": ("R-S1",),
  "stand_downs_closed_roads": ("R-S1",),
  "envelope_edge_line": ("R-S1",),
  "closed_set_vs_v52": ("R-S1",),
  "set5_only": ("R-S1",),
  "tracking_vs_v52_from_60": ("R-S1",),
  "stability_floor_from_60": ("R-S1",),
  "cycle_corpus_final_main": ("all",),
  "d13_ff_controls": ("R-S1",),
  "d13_hook_exhaustive": ("R-S1",),
  "neg_direct_final_block": ("R-S1",),
  "g9_onset_margin": ("R-S1",),
  "g9b_large_moves": ("R-S1",),
  "envelope_follows_reference": ("R-S1",),
  "loss_of_torque_line": ("R-S1",),
  "s3a_sealed_names_mac": ("R-S1",),
  "s3b_sealed_names_drive": ("R-S1",),
  "wet_stuck_motor_printed": ("R-S1",),
  "stuck_motor_shown_figures": ("R-S1",),
  "k1_stuck_motor_balance": ("R-S1",),
  "clamp_on_every_steering_tick": ("R-S1",),
  "one_release_step": ("R-S1",),
  "d19b_light_hand": ("R-S1",),
  "k1_stuck_motor": ("R-S1",),
  "slew_margin_a": ("R-S1",),
  "slew_margin_b": ("R-S1",),
  "end_a": ("R-S1",),
  "warning_bit": ("R-S1",),
  "raised_return": ("R-S1",),
  "cal_id_unique": ("R-S1",),
  "ruled_table": ("R-S1",),
  "table_caps": ("R-S1",),
  "wet_protections_kept": ("R-S1",),
  "firmware_checks_printed_cells": ("R-S1",),
  "printed_block_complete": ("R-S1",),
  "safety_review": ("R-S1",),
  "cancel_ends_every_pull": ("R-S1",),
  "car_file": ("R-S1",),
  "constants": ("R-S1",),
  "endings_same_tick": ("R-S1",),
  "host_cap": ("R-S1",),
  "reversed_torque_found_in_time": ("R-S1",),
  "switch_word_and_live_cells": ("R-S1",)}
STANDING = {"class_a_k2k3_ratio": "KNOWN_FAIL", "law_fault_1.5s": "KNOWN_FAIL", "stability_floor_from_60": "AS TODAY, FLOOR NOT MET"}          # how these read, always; never a pass
# checks each section has to have done, "section/column": number. Typed at the re-pin from the frozen lists. A section without a number here is refused
CHECKS = {}
DECISIONS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "proof", "v6_owner_decisions.json")
FIELDS = ("result", "image_sha256", "log", "log_sha256")
# a log that holds one of these shows no proof. The first list also for a known failing row, whose log may well say FAIL
BROKEN = re.compile(r"^\s*(?:Traceback \(most recent call last\)|NOT JUDGED\b|NOT A PROOF\b|ERROR\b|INCOMPLETE\b|REFUSED\b)")
FAILED = re.compile(r"^\s*(?:FAILED\b|FAIL\b|KNOWN FAILURE\b|MISS\b|.*\bexit (?:code )?-?[1-9]\d*\b)")
# a count or a verdict that reports a failure, anywhere in the line and in any case. No bare word: healthy logs are full of "fails_validate_cal ... ok" and "planted: refused".
# This is the second net only. The proof rests on who writes the closing line: from the job's exit code, its number of checks and its result, never from its text
COUNTED = re.compile(r"\b[1-9]\d* (?:\w+ ){0,2}(?:failed|failures?|errors?|skipped|missed|missing)\b|[:=] *(?:fail|failed|failure)\b[.!]?\s*$|(?<!\b0 )(?<!none )(?<!not )\bfailed[.!]?\s*$|^\s*(?:\w+\.)*\w*(?:Error|Exception)\b *:"
                     r"|\b(?:segmentation|bus) (?:fault|error)\b|\bverdict\W+fail|\bkilled\b\W*$", re.I)
SHORT = re.compile(r"\b(\d+) of (?:the )?(\d+)\b(?: \w+){0,2} (?:pass|passed|passes|ok|run|ran|done|closed|equal|caught)\b", re.I)


def failure(line, standing=False):
  """does this line of a log report a failure"""
  if BROKEN.match(line):
    return True
  return not standing and bool(FAILED.match(line) or COUNTED.search(line) or any(int(a) < int(b) for a, b in SHORT.findall(line)))


def closing(k, image, n):
  """the one line that closes this section on this image"""
  return f"{k}: {STANDING.get(k.split('/')[0], 'closed')}, {n} checks, image {image}"


def owner_accepts(section, image, path=None):
  """None if the owner has accepted this known failing row for exactly this image, else what is missing"""
  try:
    with open(path or DECISIONS) as f:
      d = json.load(f)
    d = d.get(section) if isinstance(d, dict) else None
  except (OSError, ValueError) as e:
    return f"no readable record of the owner's words ({type(e).__name__})"
  if not isinstance(d, dict):
    return "no word of the owner on this row"
  if any(not isinstance(d.get(f), str) or not d[f].strip() for f in ("decision", "owner_words", "date", "image_sha256")):
    return "the owner's record is incomplete (decision, owner_words, date, image_sha256)"
  if d["image_sha256"] != image:
    return f"the owner's words are about image {d['image_sha256'][:12]}, not this one"
  return None if d["decision"] == "accepted" else f"the owner's decision is {d['decision']!r}"


def sha(path):
  h = hashlib.sha256()
  with open(path, "rb") as f:
    while b := f.read(1 << 20):
      h.update(b)
  return h.hexdigest()


def problems(stamp, image_sha, base="", checks=None, decisions=None):
  """every reason why this stamp does not show V6's whole proof for this image; [] = it does. image_sha: the image that is to be flashed; a section on a fixture or once per
  cave names the image it ran on in the stamp's "v6_images" ({"R-S1": sha, "K-S0": sha, "R-S0": sha}). The closing line is the last line of its log; the
  suite's sections share one log, whose last lines are exactly their closing lines, each once"""
  S, imgs = (stamp or {}).get("v6_sections"), (stamp or {}).get("v6_images")
  if not isinstance(S, dict) or not isinstance(imgs, dict):
    return ["the stamp names no sections of V6's proof (v6_sections, v6_images)"]
  checks = CHECKS if checks is None else checks
  out = [] if imgs.get(RELEASE) == image_sha else [f"the stamp's release image is {str(imgs.get(RELEASE))[:12]}, not this one"]
  if set(imgs) != {RELEASE, *FIXTURES} or any(not isinstance(v, str) for v in imgs.values()) or len(set(imgs.values())) != len(imgs):
    return out + [f"v6_images has to name {RELEASE}, {', '.join(FIXTURES)}, each with its own sha256"]
  want = {f"{i}/{c}": c for i, cs in SECTIONS.items() for c in cs}
  out += [f"section {k}: missing" for k in want if k not in S] + [f"section {k}: not a section of V6's proof" for k in S if k not in want]
  used = {}
  for k, c in want.items():
    r, i = S.get(k), k.split("/")[0]
    if r is None:
      if k in S:
        out.append(f"section {k}: empty")
      continue
    if not isinstance(r, dict) or any(not isinstance(r.get(f), str) or not r[f].strip() for f in FIELDS):
      out.append(f"section {k}: without {', '.join(f for f in FIELDS if not isinstance(r, dict) or not isinstance(r.get(f), str) or not r[f].strip())}")
      continue
    image, due, p, why = imgs[RELEASE if c == "all" else c], STANDING.get(i, "pass"), os.path.join(base, r["log"]), []
    if r["result"] != due:
      why.append(f"{r['result']!r}, not {due!r}")
    if i in STANDING and (w := owner_accepts(i, image_sha, decisions)):
      why.append(w)
    if r["image_sha256"] != image:
      why.append(f"ran on image {r['image_sha256'][:12]}, not on {c}'s")
    n = checks.get(k)
    if type(n) is not int or n < 1:
      why.append("the number of its checks is not fixed (CHECKS, at the re-pin)")
    if not os.path.isfile(p):
      why.append(f"its log {r['log']} is not there")
    elif sha(p) != r["log_sha256"]:
      why.append("its log is not the one of the stamp")
    else:
      with open(p, errors="replace") as f:
        L = [x.strip() for x in f.read().splitlines() if x.strip()]
      line, says = closing(k, image, n), [x for x in L if x.startswith(k + ":")]
      bad = next((x for x in L if x != line and failure(x, i in STANDING)), None)
      if bad:
        why.append(f"its log holds a failure: {bad[:80]}")
      if i in SUITE:
        end = L[-len(SUITE):]
        if end.count(line) != 1:
          why.append("its closing line is not at the end of the suite's log, once")
        elif {x.split(":")[0] for x in end} - {f"{q}/{RELEASE}" for q in SUITE}:
          why.append("the suite's log does not end with the closing lines of its sections and nothing else")
      elif not L or L[-1] != line:
        why.append("its closing line is not the last line of its log")
      if any(x != line for x in says):
        why.append(f"its log also says: {next(x for x in says if x != line)[:80]}")
    who = "the suite" if i in SUITE else k          # the suite's sections share the evaluation's log, nothing else shares one
    if used.setdefault(os.path.realpath(p), who) != who:
      why.append(f"the same log as {used[os.path.realpath(p)]}")
    if why:
      out.append(f"section {k}: " + "; ".join(why))
  return out
