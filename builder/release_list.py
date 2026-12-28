"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The images that may be built for a car, and what was tested on each. Only two are listed. A car build of any other image
is refused, however complete its proof stamp is.

Each image has a list of rows. A row is one test run, one known gap or one older test, and has a name and a result. The
names, the results and a checksum over the whole table are written down here. The proof stamp of a car build must hold
the same table:

  "v6_fixed_list": {"format": FORMAT, "image_sha256": the image,
                   "rows": [{"name", "result", "ran_on", "logs": [{"path", "sha256"}, ...]}, ...]}

with two more fields where they belong and nowhere else: "by" (the rows that took its place) in a REPLACED row, and "why" in
a NOT_MET, GAP or NOT_APPLY row. A missing, added or changed row refuses the build. So does a log file that is missing or
has another checksum. A row that was not met is never called a pass.

The names, results and checksums below belong to signed records. Changing one refuses the image it belongs to.
"""
import hashlib
import json
import os

FORMAT = "zoompilot-eps-v6-fixed-list/1"
MET, NOT_MET, GAP, REPLACED, NOT_APPLY = KINDS = ("met", "not met as written, no objection", "gap",
                                                  "not run, replaced by", "doesn't apply")

# ---- the image that raises the torque on assist set 5 only ---------------------------------------------------------------
# REPLACED: {row: (the rows that took its place)}
IMAGE = "19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08"
NAMES = {
  MET: (
    "run_02_motor_side", "run_03_start_up", "run_04_every_write", "run_05_bad_messages", "run_06_stack_and_timer",
    "run_08_output_check_code",
    "run_09_whole_firmware_against_library", "run_10_assist_settings", "run_11_parts_switched_on", "run_12_spec_tests",
    "run_13_second_emulator",
    "run_15_far_edges", "build_and_its_checks", "builder_tests", "restore_to_v52", "calibration_words",
    "damaged_calibration", "dead_cells", "cancel",
    "raise_after_override", "steering_fault_warning", "healthy_under_25_mph", "openpilot_side", "held_back_drives",
  ),
  NOT_MET: (
    "run_01_beside_factory", "run_07_computing_time", "run_14_fast_fade_at_speed", "run_16_runaway_and_stuck",
    "damaged_limit_word",
    "damaged_output_word_v52_beside", "factory_filter_memory_stuck", "failed_program", "motor_faults", "loss_of_torque",
    "same_as_v52_from_68_mph",
    "driver_hand_25_to_67_mph",
  ),
  GAP: (
    "gap_healthy_25_to_68_mph", "gap_above_68_mph_held_back", "gap_wet_road_and_load", "gap_real_car",
    "gap_under_6_mph", "gap_planted_code_errors",
    "gap_skipped_tests", "gap_hand_with_stiffness", "healthy_disturbed/R-S1", "letting_go_and_exits/R-S1",
    "stand_downs_closed_roads/R-S1",
    "closed_set_vs_v52/R-S1", "s3a_sealed_names_mac/R-S1", "s3b_sealed_names_drive/R-S1",
    "wet_stuck_motor_printed/R-S1", "safety_review/R-S1",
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
    "faults6/R-S1": ("run_05_bad_messages", "run_15_far_edges", "run_16_runaway_and_stuck",
                     "damaged_output_word_v52_beside",),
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
    "unit_v6/K-S0", "unit_v6/R-S0", "n4/K-S0", "n4/R-S0", "n6/K-S0", "f1/K-S0", "f1/R-S0", "f2/R-S0", "fullscale/K-S0",
    "faults6_fixtures/K-S0",
    "faults6_fixtures/R-S0", "image_pair/R-S1", "class_a_k2k3_ratio/R-S1", "limiter_909/R-S1", "envelope_edge_line/R-S1",
    "envelope_follows_reference/R-S1", "k1_stuck_motor_balance/R-S1", "k1_stuck_motor/R-S1", "wet_protections_kept/R-S1",
    "firmware_checks_printed_cells/R-S1", "printed_block_complete/R-S1",
  ),
}
TABLE_SHA256 = "f3880338f227d2f750fb20a6a5184fbce30c1c66eb47115197fa997972b1aa5e"      # table_sha() of its rows
# the signed record: path and sha256
RULING = ("zoompilot-research/eps_angle/v6_2026-12-21/decisions/REVIEW_gate_19393dc8.md",
          "4dbeaf01f2d626be64f9f96e2eb890fa85870ab0ed201276010635c3c7beae6c")

# ---- the same firmware with the torque raised on every assist set ----------------------------------------------------------
# On set 5 it behaves call for call like the first image, and on every other set like set 5. Its gaps are those of the first
# image and three of its own.
IMAGE_ALL = "59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7"
NAMES_ALL = {
  MET: ("both_images_from_source", "what_changed", "set_5_same_as_19393dc8", "every_set_same_as_set_5",
        "against_the_spec", "output_check_code", "spec_tests", "builder_tests",
        "start_up", "whole_firmware_on_a_drive"),
  NOT_MET: ("carried_not_met",),
  GAP: ("carried_gaps", "gap_this_image_in_a_car", "gap_other_sets_plant_and_hand", "gap_other_sets_whole_firmware"),
  REPLACED: {},
  NOT_APPLY: (),
}
TABLE_ALL = "a3564c3f189a4daa4f5de4db344e9525cf79d883212811155e03cac68c2ba561"
RULING_ALL = ("zoompilot-research/eps_angle/v6_all_2026-12-27/decisions/REVIEW_59f571e2_2.md",
              "4e143601b9cbfc7659e7939dc5e6c28ecfd5cd88962316ec5a7ef066cf7346cd")

LISTS = {IMAGE: (NAMES, TABLE_SHA256, RULING), IMAGE_ALL: (NAMES_ALL, TABLE_ALL, RULING_ALL)}
# Paths in a stamp start at the folder beside this checkout, where the private test records are kept.
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))


def applies(image_sha):
  return image_sha in LISTS


def summary(image_sha):
  """One sentence for the reports: how many rows of each kind the image has."""
  n = {k: len(LISTS[image_sha][0][k]) for k in KINDS}
  more = ("; two of its rows stand for the 12 rows not met and the 17 gaps of image 19393dc8, which were accepted for a CX-5 on "
          "assist set 5 only" if image_sha == IMAGE_ALL else "")
  return (f"judged by its own list of {sum(n.values())} rows: {n[MET]} met, {n[NOT_MET]} not met as written (no objection), {n[GAP]} "
          f"gaps (not run), {n[REPLACED]} not run and replaced by other rows, {n[NOT_APPLY]} don't apply{more}")


def table_sha(rows):
  return hashlib.sha256(json.dumps(rows, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode()).hexdigest()


def file_problem(path, want, root):
  """Why this file is not the one with this sha256 inside root, or None."""
  if not isinstance(path, str) or not path or os.path.isabs(path):
    return f"path {path!r} is not a relative path"
  p = os.path.realpath(os.path.join(root, path))
  if not p.startswith(os.path.realpath(root) + os.sep):
    return f"path {path!r} leads out of the records folder"
  if not os.path.isfile(p):
    return f"{path} is not there"
  h = hashlib.sha256()
  with open(p, "rb") as f:
    while block := f.read(1 << 20):
      h.update(block)
  return None if h.hexdigest() == want else f"{path} has sha256 {h.hexdigest()[:12]}, not {str(want)[:12]}"


def row_problems(row, kind, names, kinds, root):
  """Why one row is not as listed. kinds: {row name: listed result}."""
  why, name = [], row["name"]
  needs_reason = kind in (NOT_MET, GAP, NOT_APPLY)
  if set(row) != {"name", "result", "ran_on",
                  "logs"} | ({"by"} if kind == REPLACED else set()) | ({"why"} if needs_reason else set()):
    why.append(f"fields {sorted(row)}")
  if row.get("result") != kind:
    why.append(f"result {row.get('result')!r}, listed as {kind!r}")
  if kind == REPLACED:
    by = names[REPLACED][name]
    if row.get("by") != list(by):
      why.append(f"replaced by {row.get('by')!r}, listed {list(by)!r}")
    if not by or any(kinds.get(b) not in (MET, NOT_MET) for b in by):
      why.append("no row that ran took its place")
  if needs_reason and (not isinstance(row.get("why"), str) or not row["why"].strip()):
    why.append("doesn't say why")
  if not isinstance(row.get("ran_on"), str) or not row["ran_on"].strip():
    why.append("doesn't say what it ran on")
  logs = row.get("logs")
  if not isinstance(logs, list) or any(not isinstance(x, dict) or set(x) != {"path", "sha256"} for x in logs):
    why.append("logs are not [{path, sha256}]")
  elif not logs and kind in (MET, NOT_MET):
    why.append("no log")
  else:
    why += [w for x in logs if (w := file_problem(x["path"], x["sha256"], root))]
  return why


def problems(stamp, image_sha, root=None):
  """Every reason why this stamp does not hold the image's list. [] when it does."""
  root = root or ROOT
  if not applies(image_sha):
    return [f"no proof list for image {str(image_sha)[:12]}: only {IMAGE[:12]} and {IMAGE_ALL[:12]} have one"]
  names, table, ruling = LISTS[image_sha]
  kinds = {n: k for k in KINDS for n in names[k]}
  if table is None or ruling is None or not names[MET]:
    return ["release_list.py: this image's list is not complete"]
  if len(kinds) != sum(len(names[k]) for k in KINDS):
    return ["release_list.py: a row name is listed twice"]
  out = [w for w in (file_problem(*ruling, root),) if w]
  out += [f"the stamp carries {k}, which has no meaning here" for k in ("proofs", "v6_sections", "v6_images")
          if k in stamp]
  listed = stamp.get("v6_fixed_list")
  if not isinstance(listed, dict) or set(listed) != {"format", "image_sha256", "rows"} or not isinstance(listed["rows"],
                                                                                                         list):
    return out + ["the stamp holds no release list (format, image_sha256, rows)"]
  if listed["format"] != FORMAT:
    out.append(f"release list format {listed['format']!r}, need {FORMAT!r}")
  if listed["image_sha256"] != image_sha:
    out.append(f"the release list is for image {str(listed['image_sha256'])[:12]}")
  found = [r.get("name") if isinstance(r, dict) else None for r in listed["rows"]]
  out += [f"row {n!r}: missing" for n in kinds if n not in found]
  out += [f"row {n!r}: not in this image's list" for n in dict.fromkeys(map(str, found)) if n not in kinds]
  out += [f"row {n!r}: {found.count(n)} times" for n in kinds if found.count(n) > 1]
  for row in listed["rows"]:
    if isinstance(row, dict) and row.get("name") in kinds:
      why = row_problems(row, kinds[row["name"]], names, kinds, root)
      if why:
        out.append(f"row {row['name']!r}: " + "; ".join(why))
  if table_sha(listed["rows"]) != table:
    out.append(f"the table is not the listed one ({table_sha(listed['rows'])[:12]}, not {table[:12]})")
  return out
