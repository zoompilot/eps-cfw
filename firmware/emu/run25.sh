#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP6 proof 3 at spec revision 2.5 (EPS_SPEC_DIR, required): whole-firmware runs on drive 279 (the only logged drive
# that reaches state 6; every stop is synthesised by replacing the 0x202 speed). One emulator process per call of this
# script; run at most two or three at once.
# usage: run25.sh RUN...   (or run25.sh all; run25.sh list prints the run names and the scenario map)
# Results: results25/$P3/279/NAME.pkl and NAME.log (P3 defaults to p3; the dry run uses P3=p3dry DRY_DUR=4, every
# run then lasts DRY_DUR virtual seconds, which shows the plumbing but reaches no state 6). Analysis: analyze25.py.
#
# Run -> proof_scenarios.SCENARIOS (spec25/proof_scenarios.py) and HANDOFF_25 section 4 step 6:
#   stop_go_125 (first_drive, --stand 0.8)           stop_go_seed_125, seed_register_contract
#   stop_go_25 (target_r5_n25)                       stop_go_seed_25
#   stop_go_off (first_drive_n750) + stock_stop_go   stop_go_seed_off (state timeline vs the stock image, same frames)
#   stop_go_long (--stand 10.8 --dur 58)             stop_go_seed_long
#   flap_125, flap_25 (--m1 flap --flap)             flap_creep
#   override_torque                                   override_exit_no_seed
#   first_engage (--switch-at 0.5)                    first_engage_no_seed
#   seed_block_flip, seed_permit_flip                 seed_block_flip, seed_permit_flip
#   seed_conditions, seed_torque_mix, seed_sparse     seed_conditions (0x211 / SPEED_BAD; torque frame in the last 5;
#                                                     no frame for 9 ticks)
#   seed_pathb (--pathb 50 from the stand), pathb     gap_pathb (seed side, main side)
#   gap1, gap5, gap250 (gap_inject_unpredicted)       gap_n1, gap_n5, gap_n250
#   slow (--slow-ms 6,8,9)                            slow_calls
#   state_flip                                        state_flip
#   cal_flip_range, cal_flip_table, cal_flip_seed_n   cal_flip_runtime (cal_flip_seed_n_stop: the same flip with a
#                                                     stop after it, for "the seed routine never writes after it")
#   cal_extreme                                       cal_extreme_runtime
#   inert (7 variants, --dur 46)                      inert_frames
#   stock_torque_stop, test_torque_stop_free,
#   test_torque_stop_timed (no --m1, --ramhash)       stock_frames_stop_identity
#   census                                            (read-width census, REPORT 9.4; seed snapshot words included)
#   stress205, stress230, stock_stress205,
#   stock_stress230 (--slow, stop_go)                 (stress, the run_stress.sh mechanism, on the 2.5 image)
#   not a loop.py run: cycle_classes = cost.py (results25/cost25.json); seed_register_contract is checked in every
#   run with the seed hook (loop.py contract check, analyze25.py).
cd "$(dirname "$0")"
export EPS_SPEC_DIR=${EPS_SPEC_DIR:?set EPS_SPEC_DIR (eps_angle/spec25)}
# inputs not in this repository (README "Inputs"); test images: firmware/mk_image.py into firmware/images/
SEG=${EPS_DRIVES_DIR:?set EPS_DRIVES_DIR}/279.pkl
STOCK=${EPS_STOCK_IMAGE:?set EPS_STOCK_IMAGE}
: "${EPS_STOCK_SRAM:?set EPS_STOCK_SRAM}" "${EPS_STOCK_EEPROM:?set EPS_STOCK_EEPROM}" "${SH2A_EMU:?set SH2A_EMU}"
# CAL=tr5 (2026-12-06, the owner's choice for the first car image): cal_target_r5 (CAL_ID 0xF272, seed_n 125) is the
# primary image, its seed-off twin test25_target_r5_n750, results in results25/p3_tr5/; default: cal_first_drive
if [ "${CAL:-}" = tr5 ]; then
  IMG=../images/test25_target_r5.bin; IMG750=../images/test25_target_r5_n750.bin; P3=${P3:-p3_tr5}
else
  IMG=../images/test25_first_drive.bin; IMG750=../images/test25_first_drive_n750.bin
fi
IMG25=../images/test25_target_r5_n25.bin
P3=${P3:-p3}
DUR=50; DURS=52; DURL=58; DURI=46
if [ -n "${DRY_DUR:-}" ]; then DUR=$DRY_DUR; DURS=$DRY_DUR; DURL=$DRY_DUR; DURI=$DRY_DUR; fi
R=../results25/$P3/279
mkdir -p "$R"
INERT="bad_checksum repeat_ctr wrong_marker reserved_bits pc_poison mode_invalid req_nonzero"
ALL="stop_go_125 stop_go_25 stop_go_off stock_stop_go stop_go_long flap_125 flap_25 override_torque first_engage
seed_block_flip seed_permit_flip seed_conditions seed_torque_mix seed_sparse seed_pathb pathb gap1 gap5 gap250 slow
state_flip cal_flip_range cal_flip_table cal_flip_seed_n cal_flip_seed_n_stop cal_extreme inert stock_torque_stop
test_torque_stop_free test_torque_stop_timed census stress205 stress230 stock_stress205 stock_stress230"
r() {   # r NAME SCRIPT ARGS...
  local name=$1; shift
  local t0=$SECONDS
  python3 -I "$@" > "$R/$name.log" 2>&1
  echo "279 $name exit $? ($((SECONDS - t0)) s): $(tail -1 "$R/$name.log" | cut -c1-300)"
}
lp() { local name=$1 img=$2; shift 2; r "$name" loop.py "$img" "$R/$name.pkl" --seg "$SEG" "$@"; }
[ "${1:-}" = list ] && { echo "$ALL"; exit 0; }
[ "${1:-}" = all ] && set -- $ALL
for what in "$@"; do
  case $what in
    stop_go_125) lp $what $IMG --m1 stop_go --stand 0.8 --dur $DURS ;;
    stop_go_25) lp $what $IMG25 --m1 stop_go --stand 0.8 --dur $DURS --cal cal_target_r5 ;;
    stop_go_off) lp $what $IMG750 --m1 stop_go --stand 0.8 --dur $DURS ;;
    stock_stop_go) lp $what $STOCK --no-spec --m1 stop_go --stand 0.8 --dur $DURS ;;
    stop_go_long) lp $what $IMG --m1 stop_go --stand 10.8 --dur $DURL ;;
    flap_125) lp $what $IMG --m1 flap --flap --dur $DUR ;;
    flap_25) lp $what $IMG25 --m1 flap --flap --dur $DUR --cal cal_target_r5 ;;
    override_torque) lp $what $IMG --m1 override_torque --dur $DUR ;;
    first_engage) lp $what $IMG --m1 first_engage --switch-at 0.5 --dur $DUR ;;
    seed_block_flip|seed_permit_flip|seed_conditions|seed_torque_mix|seed_sparse)
      lp $what $IMG --m1 $what --stand 0.8 --dur $DURS ;;
    seed_pathb) lp $what $IMG --m1 seed_pathb --stand 0.8 --pathb 50 --dur $DURS ;;
    pathb) lp $what $IMG --m1 pathb --pathb 50 --dur $DUR ;;
    gap1|gap5|gap250) lp $what $IMG --m1 gap_inject_unpredicted --gap-ticks ${what#gap} --dur $DUR ;;
    slow) lp $what $IMG --m1 slow --slow-ms 6,8,9 --dur $DUR ;;
    state_flip|cal_flip_range|cal_flip_table|cal_flip_seed_n|cal_extreme) lp $what $IMG --m1 inject --inject $what --dur $DUR ;;
    cal_flip_seed_n_stop) lp $what $IMG --m1 inject --inject cal_flip_seed_n --stand 0.8 --dur $DURS ;;
    inert) for v in $INERT; do lp m1_$v $IMG --m1 $v --dur $DURI; done ;;
    stock_torque_stop) lp $what $STOCK --no-spec --stand 0.8 --ramhash --dur $DURS ;;
    test_torque_stop_free) lp $what $IMG --free-cave --stand 0.8 --ramhash --dur $DURS ;;
    test_torque_stop_timed) lp $what $IMG --stand 0.8 --ramhash --dur $DURS ;;
    census) r census_test_m1 census.py $IMG "$R/census_test_m1.pkl" --seg "$SEG" --m1 good --dur $DUR ;;
    stress205|stress230) lp $what $IMG --m1 stop_go --stand 0.8 --dur $DURS --slow $(( (${what#stress} - 100) * 1024 / 100 )) ;;
    stock_stress205|stock_stress230) lp $what $STOCK --no-spec --m1 stop_go --stand 0.8 --dur $DURS --slow $(( (${what#stock_stress} - 100) * 1024 / 100 )) ;;
    *) echo "unknown run $what" ;;
  esac
done
