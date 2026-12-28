#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# Compiles the firmware, links it into its four regions of flash (src/cave.h) and checks the result.
#
#   firmware/build.sh cave [OUTDIR]        OUTDIR: default firmware/out/cave. An earlier build there is replaced.
#
# Needs SH_TC (the sh-elf GCC 15.2 toolchain) and EPS_STOCK_IMAGE (your backup of the stock flash); see README.md.
# The exit code is 0 only if every check in checks/build_checks.py passed.
#
# What the image builder and the emulator read from OUTDIR:
#   cave.bin             region 1 with its tail
#   cave2.bin ...        regions 2, 3 and 4
#   regions.json         where each region goes, and every word of region 1 that was changed after the link
#   cave.elf .nm .dis    all regions in one file, its symbols and its disassembly
#   cave2.elf, cave3.elf the links of regions 2 and 4, and of region 3 and the tail
#   cave_r1.elf          region 1's own link, before those words were changed; cave_v52.bin is its code
#   cave_v52ref.bin      the older region 1 that the image builder compares this one with (checks/region1_pin.py)
#   src/                 the sources with the generated files
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
[ "${1:-}" = cave ] || { echo "usage: $0 cave [OUTDIR]" >&2; exit 2; }
SH_TC=$(cd "${SH_TC:?set SH_TC to the folder of the sh-elf toolchain (README.md)}" && pwd)
export EPS_SPEC_DIR=${EPS_SPEC_DIR:-$HERE/../spec}
[[ $EPS_SPEC_DIR = /* ]] || EPS_SPEC_DIR=$PWD/$EPS_SPEC_DIR
P=$SH_TC/bin/sh-elf-
OUT=${2:-$HERE/out/cave}
# only empty a folder that an earlier build made
if [ -d "$OUT" ] && [ ! -f "$OUT/cflags.txt" ] && [ ! -f "$OUT/cave.elf" ] && [ -n "$(find "$OUT" -mindepth 1 -maxdepth 1 | head -n 1)" ]; then
  echo "$OUT is not empty and not from an earlier build: choose another folder" >&2; exit 2
fi
rm -rf "$OUT"; mkdir -p "$OUT/src" "$OUT/rtl"; OUT=$(cd "$OUT" && pwd)
: > "$OUT/cflags.txt"                  # marks the folder as ours, also if the build stops early
S=$OUT/src

# ---- 1. generate the constants from the spec, and compile ----
CAVE_GEN_DIR=$S python3 -I "$HERE/gen/gen_consts.py" > /dev/null
cp "$HERE"/src/*.[chS] "$HERE/src/cave.ld" "$HERE/checks/smin_hazard.c" "$S/"

# -fwrapv: overflow wraps, as in the spec. -fno-strict-aliasing: RAM is reached through casts of fixed addresses.
CFLAGS="-m2a-nofpu -mb -Os -std=c11 -ffreestanding -fno-builtin -fno-common -fno-pic -fno-asynchronous-unwind-tables
        -fno-ident -fwrapv -fno-strict-aliasing -fno-jump-tables -Wall -Wextra -Werror"
echo $CFLAGS > "$OUT/cflags.txt"
DUMPS="-fdump-rtl-outof_cfglayout -fdump-rtl-split1"            # for checks/smin_gate.py
for f in arith controller engage_seed safety_checks raised_torque smin_hazard; do
  ${P}gcc $CFLAGS $DUMPS -dumpdir "$OUT/rtl/" -dumpbase $f.c -I"$S" -c "$S/$f.c" -o "$OUT/$f.o"
done
for f in entry_main entry_engage; do ${P}gcc -m2a-nofpu -mb -I"$S" -c "$S/$f.S" -o "$OUT/$f.o"; done

# ---- 2. link each region, and write its code, symbols and disassembly ----
link() {      # link NAME SCRIPT OBJECTS... [--just-symbols=ELF]
  local name=$1 script=$2; shift 2
  ${P}ld -EB -nostdlib --no-undefined --build-id=none -L "$S" -T "$S/$script" \
    -Map "$OUT/$name.map" -o "$OUT/$name.elf" "$@"
  ${P}nm -n "$OUT/$name.elf" > "$OUT/$name.nm"
  ${P}objdump -d -z "$OUT/$name.elf" > "$OUT/$name.dis"
}
code() {      # code FILE ELF SECTIONS...
  local file=$1 elf=$2; shift 2
  ${P}objcopy -O binary $(printf -- ' -j %s' "$@") --gap-fill 0xff "$OUT/$elf" "$OUT/$file"
}
cd "$OUT"
R1="entry_main.o entry_engage.o arith.o controller.o engage_seed.o"
link cave_r1 cave.ld $R1
link cave3 gen_region3.ld raised_torque.o --just-symbols=cave_r1.elf
link cave2 gen_region2.ld safety_checks.o --just-symbols=cave_r1.elf --just-symbols=cave3.elf
code cave_v52.bin cave_r1.elf .text .rodata
code cave1t.bin cave3.elf .text1t
code cave3.bin cave3.elf .text3 .rodata3
code cave2.bin cave2.elf .text2 .rodata2
code cave4.bin cave2.elf .text4
${P}readelf -S -W cave_r1.elf > cave.sections

# ---- 3. everything in one file, and region 1's calls into the other regions ----
${P}objcopy --rename-section .text=.text2 --rename-section .rodata=.rodata2 safety_checks.o safety_checks_r2.o
${P}objcopy --rename-section .text=.text3 --rename-section .rodata=.rodata3 raised_torque.o raised_torque_r3.o
link cave cave_all.ld $R1 safety_checks_r2.o raised_torque_r3.o
python3 -I "$HERE/checks/region1_pin.py" "$OUT"
python3 -I "$HERE/assemble.py" "$OUT"
${P}objdump -d -z cave.elf > cave.dis
shasum -a 256 cave*.bin cave*.elf > cave.sha256

# ---- 4. check ----
python3 -I "$HERE/checks/build_checks.py" "$OUT"
rm -r rtl smin_hazard.o
