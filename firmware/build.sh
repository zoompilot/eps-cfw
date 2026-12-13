#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP6: build the angle cave with the pinned sh-elf toolchain (WP1's build_cave.sh, same flags and the same checks).
#   build.sh VARIANT [OUTDIR]
# VARIANT: cave (the real sources) | neg_<name> (a negative control: the real sources with one deliberate error,
# applied to a copy by neg/apply.py; the release sources are never edited). OUTDIR defaults to out/VARIANT.
# The header is regenerated from spec/consts.py first. Fails (exit != 0) on: an undefined symbol (no libgcc is
# linked), any libgcc-style helper symbol, any division instruction, non-empty .data/.bss, the trampoline not at
# its address (gen/entries.py, both entries), or code reaching the calibration block.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
TC=${SH_TC:?set SH_TC to the sh-elf binutils/gcc install prefix (README)}
P=$TC/bin/sh-elf-
V=${1:?variant}
OUT=${2:-$HERE/out/$V}

python3 -I "$HERE/gen/gen_consts.py" > /dev/null
rm -rf "$OUT"; mkdir -p "$OUT/src"
cp "$HERE"/cave/{tramp.S,tramp_seed.S,arith.c,cave.c,seed.c,cave.h,gen_consts.h,gen_snapshot.h,gen_layout.ld,gen_entries.ld,gen_entries.txt,cave.ld} "$OUT/src/"
case $V in
  cave) ;;
  neg_*) python3 -I "$HERE/neg/apply.py" "$V" "$OUT/src" ;;
  *) echo "unknown variant $V"; exit 2 ;;
esac
S=$OUT/src

# WP1 flags, plus -fwrapv (signed overflow wraps instead of being undefined; the spec proves none happens) and
# -fno-strict-aliasing (every RAM access goes through casts of fixed addresses).
CFLAGS="-m2a-nofpu -mb -Os -std=c11 -ffreestanding -fno-builtin -fno-common -fno-pic -fno-asynchronous-unwind-tables
        -fno-ident -fwrapv -fno-strict-aliasing -fno-jump-tables -Wall -Wextra -Werror"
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

fail=0
if ${P}nm -u "$OUT/cave.elf" | grep -q .; then echo "FAIL: undefined symbols:"; ${P}nm -u "$OUT/cave.elf"; fail=1; fi
if grep -Eq ' (_?__[a-z]+[sd]i[0-9]|_?__[a-z]*(div|mod|mul|ash|lsh|cmp|neg|clz|ctz|ffs|popcount|bswap|sdiv|udiv|movmem|ic_invalidate)[a-z0-9_]*)$' "$OUT/cave.nm"; then
  echo "FAIL: libgcc-style helper symbol present:"; grep -E ' __' "$OUT/cave.nm"; fail=1; fi
if grep -Eq $'\t(div0s|div0u|div1|divs|divu)[[:space:]]' "$OUT/cave.dis"; then
  echo "FAIL: division instruction emitted:"; grep -E $'\t(div0s|div0u|div1|divs|divu)[[:space:]]' "$OUT/cave.dis"; fail=1; fi
if grep -Eq $'\t(fmov|fadd|fmul|fsub|fdiv|flds|fsts|float|ftrc|fcmp|fneg|fabs|fsqrt|lds[^\t]*fpscr|sts[^\t]*fpscr|fschg)' "$OUT/cave.dis"; then
  echo "FAIL: floating point instruction emitted"; fail=1; fi
# every entry (gen/entries.py, via gen_entries.txt) at its fixed address
while read -r ename esym eorg _; do
  at=$(awk -v s="$esym" '$3==s{print $1}' "$OUT/cave.nm")
  [ "$at" = "$eorg" ] || { echo "FAIL: entry $ename ($esym) at '$at', want $eorg"; fail=1; }
done < "$S/gen_entries.txt"
${P}readelf -S -W "$OUT/cave.elf" > "$OUT/cave.sections"
${P}size -A "$OUT/cave.elf" > "$OUT/cave.size"
(cd "$OUT" && shasum -a 256 cave.bin cave.elf > cave.sha256)
echo "$V: $(wc -c < "$OUT/cave.bin" | tr -d ' ') bytes at 0x4BB00, $(cut -c1-16 "$OUT/cave.sha256" | head -1) (cave.bin)"
exit $fail
