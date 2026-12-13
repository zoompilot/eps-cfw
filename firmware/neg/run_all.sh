#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP6 negative controls, revision 2.5: build every control (neg/apply.py), run it against the spec until a corpus
# catches it, then against its own class on that same corpus (must give 0 mismatches: the build is the intended
# mutation). One emulator process per invocation; NEG_ONLY="neg_a neg_b" restricts the list (to split into lanes).
# Escalation against the spec, first level that catches it wins (ticks.py exit 1 = some mismatch):
#   L1  goldens only (36 scenario + 14 seed goldens)
#   L2  goldens + random25 (gen25 closed loop with seed-path attacks; --rand25 $R25 --len25 3000)
#   L3  goldens + one short sequence per older corpus (random, random22, random23, random24 400 ticks) + random25
#   L4  proof 1: unit.py --only24 (main controls; the sweeps see corrupted-but-in-range blocks, both CRC wraps) or
#       seed_unit.py --n $NSU (seed controls)
# Against the class: main controls: ticks.py --ref CLASS at the catching level (L4: at L3, and the sweeps have no
# --ref); seed controls ("seed:NAME"): ticks.py --seed-ref NAME at the catching level (L4: seed_unit.py --seed-ref).
# A control no level catches is reported as NOT CAUGHT, never dropped. Results: results25/neg/<name>_*.{json,log},
# one summary line per control on stdout.
set -uo pipefail
export EPS_SPEC_DIR=${EPS_SPEC_DIR:?set EPS_SPEC_DIR (spec29)}
echo "spec $EPS_SPEC_DIR consts.py sha256 $(shasum -a 256 "$EPS_SPEC_DIR/consts.py" | cut -d' ' -f1)"
HERE=$(cd "$(dirname "$0")/.." && pwd)
cd "$HERE/emu"
R=${NEG_R:-../results25/neg}   # revision 2.6.4: NEG_R=../results264/neg for the 2.6.4 controls
mkdir -p $R
R25=${R25:-4}
NSU=${NSU:-2000}
L2="--only25 --rand25 $R25 --len25 3000"
# L3's random24 left out the gen24 families "flips" and "mixed" at spec 2.5 (they poke mode_class outside {0, 1}, where
# spec 2.5 and the C differed by design, so a control looked caught by that known case; seen with
# neg_seed_no_main_magic, 2026-12-06). Spec 2.5.1 (cave 85303428) closes it: full ticks.py, random24 all families,
# 154000 ticks, 0 mismatch, 0 spec exceptions (results25/ticks.log). Restored 2026-12-06; FAM24 can still narrow it.
L3="--rand 1 --len 400 --rand22 1 --len22 400 --rand23 1 --seq23 1 --len23 400 --rand24 1 --len24 400 ${FAM24:+--fam24 $FAM24} --rand25 2 --len25 3000"
tk() {  # tk NAME TAG ARGS... -> runs ticks.py, prints "exit|last line"
  local n=$1 tag=$2; shift 2
  python3 -I ticks.py "../out/$n" "$@" --json "$R/${n#neg_}_$tag.json" > "$R/${n#neg_}_$tag.log" 2>&1
  echo "$?|$(tail -1 "$R/${n#neg_}_$tag.log" | cut -c1-260)"
}
for v in ${NEG_ONLY:-$(python3 -I ../neg/apply.py --list)}; do
  ../build.sh "$v" > "$R/${v#neg_}_build.log" 2>&1 || { echo "$v | BUILD FAILED"; continue; }
  cls=$(python3 -I -c "import sys; sys.path.insert(0,'../neg'); import apply; print(apply.CONTROLS['$v'][0] or '')")
  seed=0; case $v in neg_seed_*) seed=1;; esac
  lvl=""; spec=""
  for L in L1 L2 L3; do
    case $L in L1) a="--golden-only";; L2) a="$L2";; L3) a="$L3";; esac
    [ $seed = 0 ] && [ $L = L2 ] && continue          # main controls: random25 runs inside L3
    out=$(tk "$v" "spec_$L" $a)
    spec="$L ${out}"
    if [ "${out%%|*}" = 1 ]; then lvl=$L; break; fi
  done
  if [ -z "$lvl" ]; then
    if [ $seed = 1 ]; then
      python3 -I seed_unit.py "../out/$v" --n $NSU --json "$R/${v#neg_}_spec_L4.json" > "$R/${v#neg_}_spec_L4.log" 2>&1
    else
      python3 -I unit.py "../out/$v" --only24 --json "$R/${v#neg_}_spec_L4.json" > "$R/${v#neg_}_spec_L4.log" 2>&1
    fi
    e=$?
    spec="L4 $e|$(tail -1 "$R/${v#neg_}_spec_L4.log" | cut -c1-260)"
    [ $e = 1 ] && lvl=L4
  fi
  [ -z "$lvl" ] && spec="NOT CAUGHT (L1-L4); last: $spec"
  vc="(no class)"
  if [ -n "$cls" ] && [ -n "$lvl" ]; then
    case $cls in seed:*) rf=(--seed-ref "${cls#seed:}");; *) rf=(--ref "$cls");; esac
    case $lvl in L1) a="--golden-only";; L2) a="$L2";; *) a="$L3";; esac
    if [ $seed = 1 ] && [ $lvl = L4 ]; then
      python3 -I seed_unit.py "../out/$v" --n $NSU "${rf[@]}" --json "$R/${v#neg_}_class_L4.json" > "$R/${v#neg_}_class_L4.log" 2>&1
      vc="L4 $?|$(tail -1 "$R/${v#neg_}_class_L4.log" | cut -c1-200)"
    else
      t=$lvl; [ $lvl = L4 ] && t=L3
      vc="$t $(tk "$v" "class_$t" $a "${rf[@]}")"
    fi
  fi
  echo "$v | caught at ${lvl:-none} | vs spec: $spec | vs ${cls:-none}: $vc"
done
