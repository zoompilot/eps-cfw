"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The rows of V6's whole proof and the images each one runs on. builder/v6_gate.py asks a stamp for every one of them before it
makes a car file; test_v6_gate.py compares that list with this one, so that a row which vanishes from one is seen in the other.

Roles: one release image, the raised one (R-S1); K-S0 and R-S0 are fixtures and are never released; "all" is one run for all.
This is the list, not a result. The image 19393dc8 did NOT pass it: the old suite (P0, wp8.*, X1) was not run on it, and
builder/v6_fixed_list.py is the exception made for that one image. No tool for these rows is in this repo unless named in README.md.
"""
import os

RELEASE = "R-S1"
FIXTURES = ("K-S0", "R-S0")
R, K0, R0 = "release", "K-S0", "R-S0"

# (row, roles it runs on)
ITEMS = [
  ("P0", (R,)),
  ("wp8.1-stock-identity", (R,)),
  ("wp8.2-cave-equals-spec", (R,)),
  ("wp8.3-motor-output", (R,)),
  ("wp8.4-limits", (R,)),
  ("wp8.5-timing-stress", (R,)),
  ("wp8.6-fault-injection", (R,)),
  ("wp8.7-closed-loop", (R,)),
  ("wp8.8-builder-and-boot-acceptance", (R,)),
  ("wp8.9-rev25-scenarios", (R,)),
  ("wp8.10-rev31-selfcheck", (R,)),
  ("wp8.11-rev31-dropout", (R,)),
  ("wp8.12-rev31-ff-bound", (R,)),
  ("wp8.13-rev32-trim", (R,)),
  ("wp8.14-rev33-safety", (R,)),
  ("wp8.15-rc4-build-i", (R,)),
  ("X1-fast-emulator-crosscheck", (R,)),
  ("spec_v6", ("all",)),
  ("unit_v6", (R, K0, R0)),
  ("n4", (K0, R0)),
  ("n6", (R, K0)),
  ("f1", (K0, R0)),
  ("f2", (R0,)),
  ("m9", (R,)),
  ("fullscale", (R, K0)),
  ("rom_line_spec", ("all",)),
  ("twin", (R,)),
  ("h1_h2_opening", (R,)),
  ("healthy_disturbed", (R,)),
  ("k4", (R,)),
  ("t2_light_hand", (R,)),
  ("d02s9", (R,)),
  ("handramp", (R,)),
  ("stockexit", (R,)),
  ("n1s", (R,)),
  ("faults6", (R,)),
  ("faults6_fixtures", (K0, R0)),
  ("m8_bound", ("all",)),
  ("image_pair", (R,)),
  ("class_a_k2k3_ratio", (R,)),
  ("dead_law", (R,)),
  ("steering_at_the_fault", (R,)),
  ("law_fault_1.5s", (R,)),
  ("same_law_20_130", (R,)),
  ("same_law_tests_1_to_4", (R,)),
  ("limiter_909", (R,)),
  ("letting_go_and_exits", (R,)),
  ("takeover_and_speed_slope", (R,)),
  ("stand_downs_closed_roads", (R,)),
  ("envelope_edge_line", (R,)),
  ("closed_set_vs_v52", (R,)),
  ("set5_only", (R,)),
  ("tracking_vs_v52_from_60", (R,)),
  ("stability_floor_from_60", (R,)),
  ("cycle_corpus_final_main", ("all",)),
  ("d13_ff_controls", (R,)),
  ("d13_hook_exhaustive", (R,)),
  ("neg_direct_final_block", (R,)),
  ("g9_onset_margin", (R,)),
  ("g9b_large_moves", (R,)),
  ("envelope_follows_reference", (R,)),
  ("loss_of_torque_line", (R,)),
  ("s3a_sealed_names_mac", (R,)),
  ("s3b_sealed_names_drive", (R,)),
  ("wet_stuck_motor_printed", (R,)),
  ("stuck_motor_shown_figures", (R,)),
  ("k1_stuck_motor_balance", (R,)),
  ("clamp_on_every_steering_tick", (R,)),
  ("one_release_step", (R,)),
  ("d19b_light_hand", (R,)),
  ("k1_stuck_motor", (R,)),
  ("slew_margin_a", (R,)),
  ("slew_margin_b", (R,)),
  ("end_a", (R,)),
  ("warning_bit", (R,)),
  ("raised_return", (R,)),
  ("cal_id_unique", (R,)),
  ("ruled_table", (R,)),
  ("constants", (R,)),
  ("car_file", (R,)),
  ("host_cap", (R,)),
  ("endings_same_tick", (R,)),
  ("switch_word_and_live_cells", (R,)),
  ("cancel_ends_every_pull", (R,)),
  ("reversed_torque_found_in_time", (R,)),
  ("table_caps", (R,)),
  ("wet_protections_kept", (R,)),
  ("firmware_checks_printed_cells", (R,)),
  ("printed_block_complete", (R,)),
  ("safety_review", (R,)),
]
# Lines that fail and stay so until the owner decides. No result file turns one into a pass; an acceptance is recorded beside it, for one
# image, in OWNER_DECISIONS, which is written by hand and is not in this repo.
OWNER_DECISIONS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "v6_owner_decisions.json")
STANDING = {
  "stability_floor_from_60": ("AS TODAY, FLOOR NOT MET", "as stable as V5.2, which misses the floor as well: no worse than today, not good"),
  "class_a_k2k3_ratio": ("KNOWN_FAIL", "stuck-motor ratio against V5.3 above the line in 682 and 664 of 1748 cells"),
  "law_fault_1.5s": ("KNOWN_FAIL", "worst 1.58 s against a line of 1.5 s; V5.3 1.84 to 2.27 s"),
}


def cells(release=RELEASE):
  """[(row, column)] of the result table: column is an image name or "all"."""
  return [(i, release if r == R else r) for i, roles in ITEMS for r in roles]
