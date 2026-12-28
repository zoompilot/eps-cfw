"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The proof form for TWO images, each with a list of its own. The first, 19393dc8: the reviewer's fixed list (REVIEW_cure.md, S and W) in place of the old suite and release_gate's sections, which never ran on it. The second, 59f571e2 (the same firmware raised on every
assist set): what was run on it, and what is carried over from the first (NAMES_ALL). Every other image keeps the old rule.

The stamp's part, and nothing of the old form beside it:
  "release_list": {"format": FORMAT, "image_sha256": the image, "rows": [{"name", "result", "ran_on", "logs": [{"path", "sha256"}, ...]}, ...]}
  and "by": [names of rows] in a row that reads REPLACED, only there; "why": a text in a row that reads NOT_MET, GAP or NOT_APPLY, only there.
A result is said as it is, one of KINDS; nothing here calls a row that isn't met a pass. The names of all rows, kind by kind, and one checksum over the whole table are typed below from
the reviewer's written list. So a row that is missing, more, or changed in any word refuses, also where the stamp agrees with itself. The checksum of every log is computed again from the file.
Without the reviewer's list typed in (TABLE_SHA256 None), the form refuses.
"""
import hashlib
import json
import os

IMAGE = "19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08"
FORMAT = "zoompilot-eps-v6-fixed-list/1"
MET, NOT_MET, GAP, REPLACED, NOT_APPLY = KINDS = ("met", "not met as written, no objection", "gap", "not run, replaced by", "doesn't apply")
# the reviewer's rows by kind; REPLACED: {name: (the rows that take its place)}. TABLE_SHA256: table_sha() of the rows as the reviewer read them. RULING: (path, sha256) of the reviewer's agreement
# --- typed in from rows_19393dc8.json 3c8496f7 (fill26.py), unchanged
NAMES = {
  MET: (
    "run_02_motor_side", "run_03_start_up", "run_04_every_write", "run_05_bad_messages", "run_06_stack_and_timer", "run_08_output_check_code",
    "run_09_whole_firmware_against_library", "run_10_assist_settings", "run_11_parts_switched_on", "run_12_spec_tests", "run_13_second_emulator",
    "run_15_far_edges", "build_and_its_checks", "builder_tests", "restore_to_v52", "calibration_words", "damaged_calibration", "dead_cells", "cancel",
    "raise_after_override", "steering_fault_warning", "healthy_under_25_mph", "openpilot_side", "held_back_drives",
  ),
  NOT_MET: (
    "run_01_beside_factory", "run_07_computing_time", "run_14_fast_fade_at_speed", "run_16_runaway_and_stuck", "damaged_limit_word",
    "damaged_output_word_v52_beside", "factory_filter_memory_stuck", "failed_program", "motor_faults", "loss_of_torque", "same_as_v52_from_68_mph",
    "driver_hand_25_to_67_mph",
  ),
  GAP: (
    "gap_healthy_25_to_68_mph", "gap_above_68_mph_held_back", "gap_wet_road_and_load", "gap_real_car", "gap_under_6_mph", "gap_planted_code_errors",
    "gap_skipped_tests", "gap_hand_with_stiffness", "healthy_disturbed/R-S1", "letting_go_and_exits/R-S1", "stand_downs_closed_roads/R-S1",
    "closed_set_vs_v52/R-S1", "s3a_sealed_names_mac/R-S1", "s3b_sealed_names_drive/R-S1", "wet_stuck_motor_printed/R-S1", "safety_review/R-S1",
    "car_file/R-S1",
  ),
  REPLACED: {
    "P0/R-S1": ("build_and_its_checks",),
    "wp8.1-stock-identity/R-S1": ("run_01_beside_factory",),
    "wp8.2-cave-equals-spec/R-S1": ("run_08_output_check_code",),
    "wp8.3-motor-output/R-S1": ("run_02_motor_side",),
    "wp8.4-limits/R-S1": ("run_04_every_write", "damaged_limit_word",),
    "wp8.5-timing-stress/R-S1": ("run_06_stack_and_timer", "run_07_computing_time",),
    "wp8.6-fault-injection/R-S1": ("run_05_bad_messages", "damaged_calibration",),
    "wp8.7-closed-loop/R-S1": ("run_09_whole_firmware_against_library",),
    "wp8.8-builder-and-boot-acceptance/R-S1": ("run_03_start_up", "builder_tests",),
    "wp8.9-rev25-scenarios/R-S1": ("run_09_whole_firmware_against_library",),
    "wp8.10-rev31-selfcheck/R-S1": ("run_11_parts_switched_on", "run_12_spec_tests",),
    "wp8.11-rev31-dropout/R-S1": ("run_05_bad_messages",),
    "wp8.12-rev31-ff-bound/R-S1": ("run_12_spec_tests",),
    "wp8.13-rev32-trim/R-S1": ("run_12_spec_tests",),
    "wp8.14-rev33-safety/R-S1": ("run_11_parts_switched_on",),
    "wp8.15-rc4-build-i/R-S1": ("run_11_parts_switched_on",),
    "X1-fast-emulator-crosscheck/R-S1": ("run_13_second_emulator",),
    "spec_v6/all": ("run_12_spec_tests",),
    "unit_v6/R-S1": ("run_12_spec_tests",),
    "n6/R-S1": ("run_09_whole_firmware_against_library",),
    "m9/R-S1": ("run_09_whole_firmware_against_library",),
    "fullscale/R-S1": ("run_12_spec_tests",),
    "rom_line_spec/all": ("build_and_its_checks",),
    "twin/R-S1": ("run_09_whole_firmware_against_library",),
    "h1_h2_opening/R-S1": ("held_back_drives",),
    "k4/R-S1": ("run_16_runaway_and_stuck",),
    "t2_light_hand/R-S1": ("motor_faults",),
    "d02s9/R-S1": ("run_02_motor_side",),
    "handramp/R-S1": ("driver_hand_25_to_67_mph", "healthy_under_25_mph",),
    "stockexit/R-S1": ("run_05_bad_messages",),
    "n1s/R-S1": ("run_05_bad_messages",),
    "faults6/R-S1": ("run_05_bad_messages", "run_15_far_edges", "run_16_runaway_and_stuck", "damaged_output_word_v52_beside",),
    "m8_bound/all": ("run_06_stack_and_timer", "run_07_computing_time",),
    "dead_law/R-S1": ("failed_program",),
    "steering_at_the_fault/R-S1": ("failed_program",),
    "law_fault_1.5s/R-S1": ("failed_program",),
    "same_law_20_130/R-S1": ("same_as_v52_from_68_mph",),
    "same_law_tests_1_to_4/R-S1": ("same_as_v52_from_68_mph",),
    "takeover_and_speed_slope/R-S1": ("driver_hand_25_to_67_mph", "healthy_under_25_mph",),
    "set5_only/R-S1": ("run_10_assist_settings",),
    "tracking_vs_v52_from_60/R-S1": ("calibration_words",),
    "stability_floor_from_60/R-S1": ("calibration_words",),
    "cycle_corpus_final_main/all": ("run_07_computing_time",),
    "d13_ff_controls/R-S1": ("run_08_output_check_code",),
    "d13_hook_exhaustive/R-S1": ("damaged_output_word_v52_beside", "run_08_output_check_code",),
    "neg_direct_final_block/R-S1": ("run_08_output_check_code",),
    "g9_onset_margin/R-S1": ("calibration_words",),
    "g9b_large_moves/R-S1": ("calibration_words", "run_16_runaway_and_stuck",),
    "loss_of_torque_line/R-S1": ("loss_of_torque",),
    "stuck_motor_shown_figures/R-S1": ("motor_faults",),
    "clamp_on_every_steering_tick/R-S1": ("run_09_whole_firmware_against_library",),
    "one_release_step/R-S1": ("run_14_fast_fade_at_speed",),
    "d19b_light_hand/R-S1": ("motor_faults",),
    "slew_margin_a/R-S1": ("run_09_whole_firmware_against_library",),
    "slew_margin_b/R-S1": ("calibration_words",),
    "end_a/R-S1": ("run_15_far_edges",),
    "warning_bit/R-S1": ("steering_fault_warning",),
    "raised_return/R-S1": ("raise_after_override",),
    "cal_id_unique/R-S1": ("build_and_its_checks",),
    "ruled_table/R-S1": ("build_and_its_checks",),
    "table_caps/R-S1": ("build_and_its_checks",),
    "cancel_ends_every_pull/R-S1": ("cancel",),
    "constants/R-S1": ("build_and_its_checks",),
    "endings_same_tick/R-S1": ("same_as_v52_from_68_mph", "run_09_whole_firmware_against_library",),
    "host_cap/R-S1": ("openpilot_side",),
    "reversed_torque_found_in_time/R-S1": ("motor_faults",),
    "switch_word_and_live_cells/R-S1": ("build_and_its_checks",),
  },
  NOT_APPLY: (
    "unit_v6/K-S0", "unit_v6/R-S0", "n4/K-S0", "n4/R-S0", "n6/K-S0", "f1/K-S0", "f1/R-S0", "f2/R-S0", "fullscale/K-S0", "faults6_fixtures/K-S0",
    "faults6_fixtures/R-S0", "image_pair/R-S1", "class_a_k2k3_ratio/R-S1", "limiter_909/R-S1", "envelope_edge_line/R-S1",
    "envelope_follows_reference/R-S1", "k1_stuck_motor_balance/R-S1", "k1_stuck_motor/R-S1", "wet_protections_kept/R-S1",
    "firmware_checks_printed_cells/R-S1", "printed_block_complete/R-S1",
  ),
}
TABLE_SHA256 = "f3880338f227d2f750fb20a6a5184fbce30c1c66eb47115197fa997972b1aa5e"
RULING = ("zoompilot-research/eps_angle/v6_2026-12-21/decisions/REVIEW_gate_19393dc8.md", "4dbeaf01f2d626be64f9f96e2eb890fa85870ab0ed201276010635c3c7beae6c")
# --- end
# 59f571e2: rows_59f571e2.json. Set 5 is the first image's, and every set is set 5's, call for call; its gaps are the first image's and three of its own
IMAGE_ALL = "59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7"
NAMES_ALL = {
  MET: ("both_images_from_source", "what_changed", "set_5_same_as_19393dc8", "every_set_same_as_set_5", "against_the_spec", "output_check_code", "spec_tests", "builder_tests",
        "start_up", "whole_firmware_on_a_drive"),
  NOT_MET: ("carried_not_met",),
  GAP: ("carried_gaps", "gap_this_image_in_a_car", "gap_other_sets_plant_and_hand", "gap_other_sets_whole_firmware"),
  REPLACED: {},
  NOT_APPLY: (),
}
TABLE_ALL = "a3564c3f189a4daa4f5de4db344e9525cf79d883212811155e03cac68c2ba561"
RULING_ALL = ("zoompilot-research/eps_angle/v6_all_2026-12-27/decisions/REVIEW_59f571e2_2.md", "4e143601b9cbfc7659e7939dc5e6c28ecfd5cd88962316ec5a7ef066cf7346cd")
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))      # paths in the stamp are relative to the folder beside this checkout, where the private proof record lies


def applies(image_sha):
  return image_sha in (IMAGE, IMAGE_ALL)


def form(image_sha):
  """(names, table checksum, ruling) of this image's own list; read here, so that one image's list never serves the other"""
  return (NAMES_ALL, TABLE_ALL, RULING_ALL) if image_sha == IMAGE_ALL else (NAMES, TABLE_SHA256, RULING)


def said(image_sha=IMAGE):
  """how this image was judged, for the builder's own texts"""
  names = form(image_sha)[0]
  n = {k: len(names[k]) for k in KINDS}
  more = ("; two of these rows stand for the 12 rows not met and the 17 gaps of 19393dc8, which were accepted for a CX-5 on assist set 5 only"
          if image_sha == IMAGE_ALL else "")
  return (f"the old proof suite (WP8 and V6's sections) did not run on this image; the reviewer's fixed list was used in its place: {sum(n.values())} rows, {n[MET]} met, "
          f"{n[NOT_MET]} not met as written (no objection), {n[GAP]} gaps (not run), {n[REPLACED]} not run and replaced by other rows, {n[NOT_APPLY]} don't apply{more}")


def table_sha(rows):
  return hashlib.sha256(json.dumps(rows, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode()).hexdigest()


def file_problem(path, want, root):
  """None if this file, inside root, has this checksum"""
  if not isinstance(path, str) or not path or os.path.isabs(path):
    return f"path {path!r} is not one below the project folder"
  p = os.path.realpath(os.path.join(root, path))
  if not p.startswith(os.path.realpath(root) + os.sep):
    return f"path {path!r} leads out of the project folder"
  if not os.path.isfile(p):
    return f"{path} is not there"
  h = hashlib.sha256()
  with open(p, "rb") as f:
    while b := f.read(1 << 20):
      h.update(b)
  return None if h.hexdigest() == want else f"{path} has {h.hexdigest()[:12]}, not {str(want)[:12]}"


def problems(stamp, image_sha, root=None):
  """every reason why this stamp doesn't show the reviewer's list for this image; [] = it does"""
  root = root or ROOT
  if not applies(image_sha):
    return [f"the fixed lists are for {IMAGE[:12]} and {IMAGE_ALL[:12]} only, not for {str(image_sha)[:12]}"]
  names_of, table, ruling = form(image_sha)
  want = {n: k for k in KINDS for n in names_of[k]}
  if table is None or ruling is None or not names_of[MET]:
    return ["the fixed list: the reviewer's rows are not typed in yet (NAMES, TABLE_SHA256, RULING)"]
  if len(want) != sum(len(names_of[k]) for k in KINDS):
    return ["the fixed list: a name is typed twice in NAMES"]
  out = [w for w in (file_problem(*ruling, root),) if w]
  out += [f"the stamp carries {k} of the old form beside the fixed list" for k in ("proofs", "v6_sections", "v6_images") if k in stamp]
  L = stamp.get("release_list")
  if not isinstance(L, dict) or set(L) != {"format", "image_sha256", "rows"} or not isinstance(L["rows"], list):
    return out + ["the stamp holds no fixed list (format, image_sha256, rows)"]
  if L["format"] != FORMAT:
    out.append(f"fixed list format {L['format']!r}, need {FORMAT!r}")
  if L["image_sha256"] != image_sha:
    out.append(f"the fixed list is for image {str(L['image_sha256'])[:12]}")
  names = [r.get("name") if isinstance(r, dict) else None for r in L["rows"]]
  out += [f"row {n!r}: missing" for n in want if n not in names]
  out += [f"row {n!r}: not in the reviewer's list" for n in dict.fromkeys(map(str, names)) if n not in want]
  out += [f"row {n!r}: {names.count(n)} times" for n in want if names.count(n) > 1]
  for r in L["rows"]:
    if not isinstance(r, dict) or r.get("name") not in want:
      continue
    n, k, why = r["name"], want[r["name"]], []
    if set(r) != {"name", "result", "ran_on", "logs"} | ({"by"} if k == REPLACED else set()) | ({"why"} if k in (NOT_MET, GAP, NOT_APPLY) else set()):
      why.append(f"fields {sorted(r)}")
    if r.get("result") != k:
      why.append(f"result {r.get('result')!r}, the reviewer's is {k!r}")
    if k == REPLACED:
      by = names_of[REPLACED][n]
      if r.get("by") != list(by):
        why.append(f"replaced by {r.get('by')!r}, the reviewer names {list(by)!r}")
      if not by or any(want.get(b) not in (MET, NOT_MET) for b in by):
        why.append("its place is taken by no row that ran")
    if k in (NOT_MET, GAP, NOT_APPLY) and (not isinstance(r.get("why"), str) or not r["why"].strip()):
      why.append("doesn't say why")
    if not isinstance(r.get("ran_on"), str) or not r["ran_on"].strip():
      why.append("doesn't say what it ran on")
    logs = r.get("logs")
    if not isinstance(logs, list) or any(not isinstance(x, dict) or set(x) != {"path", "sha256"} for x in logs):
      why.append("logs are not [{path, sha256}]")
    elif not logs and k in (MET, NOT_MET):
      why.append("no log")
    else:
      why += [w for x in logs if (w := file_problem(x["path"], x["sha256"], root))]
    if why:
      out.append(f"row {n!r}: " + "; ".join(why))
  if table_sha(L["rows"]) != table:
    out.append(f"the table is not the one the reviewer read ({table_sha(L['rows'])[:12]}, not {table[:12]})")
  return out
