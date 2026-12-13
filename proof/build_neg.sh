#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8: build one negative-control cave from the PINNED release-candidate sources (builder/out/inputs/cave_<sha>/src)
# and a PINNED copy of firmware/neg/apply.py, with firmware/build.sh's compiler flags and link, into OUT. Does not
# touch firmware/ (build.sh regenerates firmware/cave/gen_consts.h and copies the live sources; this does neither).
#   build_neg.sh SRC_DIR APPLY_PY VARIANT OUT        VARIANT = cave (no edit, must reproduce the input cave.bin) | neg_<name>
set -euo pipefail
TC=${SH_TC:?set SH_TC}
P=$TC/bin/sh-elf-
SRC=${1:?src}; APPLY=${2:?apply.py}; V=${3:?variant}; OUT=${4:?out}
rm -rf "$OUT"; mkdir -p "$OUT/src"
cp "$SRC"/{tramp.S,tramp_seed.S,arith.c,cave.c,seed.c,cave.h,gen_consts.h,gen_snapshot.h,gen_layout.ld,gen_entries.ld,gen_entries.txt,cave.ld} "$OUT/src/"
case $V in
  cave) ;;
  neg_*) python3 -I "$APPLY" "$V" "$OUT/src" ;;
  *) echo "unknown variant $V"; exit 2 ;;
esac
S=$OUT/src
CFLAGS="-m2a-nofpu -mb -Os -std=c11 -ffreestanding -fno-builtin -fno-common -fno-pic -fno-asynchronous-unwind-tables
        -fno-ident -fwrapv -fno-strict-aliasing -Wall -Wextra -Werror"
# revision 2.8 (build_neg28.sh): the 2.8 firmware build adds -fno-jump-tables; empty for every earlier profile
CFLAGS="$CFLAGS${NEG_EXTRA_CFLAGS:+ $NEG_EXTRA_CFLAGS}"
ASFLAGS="-m2a-nofpu -mb"
OBJS=""
for s in tramp.S tramp_seed.S arith.c cave.c seed.c; do
  o=$OUT/${s%.*}.o
  case $s in
    *.c) ${P}gcc $CFLAGS -I"$S" -c "$S/$s" -o "$o" ;;
    *.S) ${P}gcc $ASFLAGS -I"$S" -c "$S/$s" -o "$o" ;;
  esac
  OBJS="$OBJS $o"
done
${P}ld -EB -nostdlib --no-undefined -L "$S" -T "$S/cave.ld" -Map "$OUT/cave.map" --build-id=none -o "$OUT/cave.elf" $OBJS
${P}objcopy -O binary -j .text -j .rodata --gap-fill 0xff "$OUT/cave.elf" "$OUT/cave.bin"
${P}nm -n "$OUT/cave.elf" > "$OUT/cave.nm"
${P}objdump -d -z "$OUT/cave.elf" > "$OUT/cave.dis"
(cd "$OUT" && shasum -a 256 cave.bin > cave.sha256)
echo "$V $(cut -c1-16 "$OUT/cave.sha256")"
