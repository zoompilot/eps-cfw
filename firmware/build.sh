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
# V6 (V6_IMPL_SPEC revision 2, V6-B8): a third link step, region 3 (cave6.c at R3_ORG, gen_layout6.ld, against region
# 1's symbols); region 2 is linked against regions 1 and 3; every gate below that covered region 2 covers region 3 too;
# the literal list is checked against V6-L1 (21 literals, 24 with D05 steps 7-9); the region-1 sha check is unchanged.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
TC=${SH_TC:?set SH_TC to the sh-elf binutils/gcc install prefix (README)}
P=$TC/bin/sh-elf-
V=${1:?variant}
OUT=${2:-$HERE/out/$V}

# The spec given decides what is built (EPS_SPEC_DIR, else spec30), and V6=1 must agree with it:
#   spec30 (3.2, BUILD 0x14), V6 unset  -> V5.2: region 1 alone
#   spec60 (consts.set_rev6), V6=1      -> V6: region 1 with its changes, regions 2, 3 and 4
#   anything else is refused (exit 2).
SPECD=${EPS_SPEC_DIR:-$HERE/../spec30}
REV=$(python3 -I -B - "$SPECD" <<'PY'
import os, sys
sd, v6 = sys.argv[1], os.environ.get("V6", "")
if not os.path.isfile(os.path.join(sd, "consts.py")):
  sys.exit(f"build.sh: REFUSED: no consts.py in the spec directory {sd} (set EPS_SPEC_DIR)")
if v6 not in ("", "0", "1"):
  sys.exit(f"build.sh: REFUSED: V6={v6!r} (1 = V6, unset = V5.2)")
sys.path.insert(0, sd)
import consts as C
if hasattr(C, "set_rev6"):
  if v6 != "1":
    sys.exit(f"build.sh: REFUSED: {sd} is the V6 spec but V6=1 is not set. V6: V6=1 EPS_SPEC_DIR=spec60. V5.2: EPS_SPEC_DIR=spec30, V6 unset")
  print("v6")
elif C.BUILD_ID == 0x14 and not hasattr(C, "REV33"):
  if v6 == "1":
    sys.exit(f"build.sh: REFUSED: V6=1 but {sd} is V5.2's spec. V6: EPS_SPEC_DIR=spec60. V5.2: unset V6")
  print("v52")
else:
  sys.exit(f"build.sh: REFUSED: {sd} is neither the V6 spec nor V5.2's (3.2, BUILD 0x14)")
PY
) || exit 2
if [ "$REV" = v52 ]; then
  SRC="tramp.S tramp_seed.S arith.c cave.c seed.c cave.h cave.ld"
else
  SRC="tramp.S tramp_seed.S arith.c cave.c seed.c cave.h cave.ld cave53.c cave6.c"
fi
rm -rf "$OUT"; mkdir -p "$OUT/src"
CAVE_GEN_DIR=$OUT/src python3 -I "$HERE/gen/gen_consts.py" > /dev/null      # the generated files go into the build's own copy
for f in $SRC; do cp "$HERE/cave/$f" "$OUT/src/"; done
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
[ $fail = 0 ] || exit $fail
if [ "$REV" = v52 ]; then      # V5.2 is region 1 alone: done
  (cd "$OUT" && shasum -a 256 cave.bin cave.elf > cave.sha256)
  echo "$V: $(wc -c < "$OUT/cave.bin" | tr -d ' ') bytes at 0x4BB00, $(cut -c1-16 "$OUT/cave.sha256" | head -1) (cave.bin)"
  exit 0
fi

# ---- revision 3.3: region 1 is V5.2's cave as built above (pinned for the release sources); region 2 is cave53.c,
# linked at R2_ORG against region 1's symbols; then the two call-target literals of R2_LITERALS are repointed.
# V5.3 tk_count (owner 2026-12-20, a fixed-size rewrite): region 1 is V5.2's cave except tk_count's 22 changed bytes
# inside 0x4C034..0x4C04D. V5.2's own region 1 is rebuilt here from the same sources (-DTK_COUNT_V52 selects V5.2's
# tk_count, kept in cave.c) and must still be b83708f0; the canonical region 1 must differ from it in exactly those 22
# bytes, with every symbol at the same address, and is pinned as V52TK_CAVE_SHA.
#   was: [ "$got" = "$V52_CAVE_SHA" ] on cave_v52.bin (region 1 = V5.2's cave, byte for byte)
V52_CAVE_SHA=b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96
V52TK_CAVE_SHA=d3fe584283a1d9ce6fddef73a88a82345e6070b71caf3b2287ca874afda83a94   # V5.2 + tk_count (b)
TK_LO=0x4C034; TK_HI=0x4C04E; TK_BYTES=22
# V6 (owner): one more word of region 1 differs, TC_BAND_T's 80 km/h knot, 400 instead of V5.2's 320: one byte, bound to that number here.
# With 320 put back the bytes must be V52TK_CAVE_SHA again.
BAND80=400
mv "$OUT/cave.bin" "$OUT/cave_v52.bin"
mkdir -p "$OUT/v52ref"
${P}gcc $CFLAGS -DTK_COUNT_V52 -I"$S" -c "$S/cave.c" -o "$OUT/v52ref/cave.o"
REFOBJS=$(for o in $OBJS; do [ "$(basename "$o")" = cave.o ] && echo "$OUT/v52ref/cave.o" || echo "$o"; done)
${P}ld -EB -nostdlib --no-undefined -L "$S" -T "$S/cave.ld" --build-id=none -o "$OUT/v52ref/cave.elf" $REFOBJS
${P}objcopy -O binary -j .text -j .rodata --gap-fill 0xff "$OUT/v52ref/cave.elf" "$OUT/cave_v52ref.bin"
${P}nm -n "$OUT/v52ref/cave.elf" > "$OUT/v52ref/cave.nm"
if [ "$V" = cave ]; then
  got=$(shasum -a 256 "$OUT/cave_v52ref.bin" | cut -d' ' -f1)
  [ "$got" = "$V52_CAVE_SHA" ] || { echo "FAIL: the V5.2 reference build is not V5.2's cave (sha256 $got, want $V52_CAVE_SHA)"; exit 1; }
  cmp -s "$OUT/cave.nm" "$OUT/v52ref/cave.nm" || { echo "FAIL: a region-1 symbol moved against V5.2"; diff "$OUT/v52ref/cave.nm" "$OUT/cave.nm" | head; exit 1; }
  python3 -I - "$OUT/cave_v52ref.bin" "$OUT/cave_v52.bin" $TK_LO $TK_HI $TK_BYTES "$OUT/cave.nm" $BAND80 $V52TK_CAVE_SHA <<'PY' || { echo "FAIL: region 1 differs from V5.2 outside tk_count's 22 bytes and the band's 80 km/h word"; exit 1; }
import hashlib, sys
a, b = open(sys.argv[1], "rb").read(), open(sys.argv[2], "rb").read()
lo, hi, n = int(sys.argv[3], 16), int(sys.argv[4], 16), int(sys.argv[5])
assert len(a) == len(b), (len(a), len(b))
d = [0x4BB00 + i for i in range(len(a)) if a[i] != b[i]]
w = next(int(q.split()[0], 16) for q in open(sys.argv[6]) if q.split()[2] == "_TC_BAND_T") + 16
W = lambda z: int.from_bytes(z[w - 0x4BB00:w - 0x4BB00 + 4], "big")
assert (W(a), W(b)) == (320, int(sys.argv[7])), ("the band's 80 km/h word", W(a), W(b))
e = [x for x in d if not w <= x < w + 4]
assert all(lo <= x < hi for x in e) and len(e) == n and len(d) == n + 1, [hex(x) for x in d]
assert hashlib.sha256(b[:w - 0x4BB00] + (320).to_bytes(4, "big") + b[w - 0x4BB00 + 4:]).hexdigest() == sys.argv[8], "with 320 put back it is not V5.2's cave with tk_count"
print(f"region 1 vs V5.2: {len(e)} bytes changed, all in {lo:#x}..{hi - 1:#x} (tk_count), and the band's 80 km/h word at {w:#x}: 320 -> {W(b)}; with 320 back the same as before")
PY
fi
# the SMIN/SMAX gate (firmware/review/smin_gate.py): every source of both regions recompiled with the two RTL dumps
# (checked to give the same .text as the build's objects), scanned for the hazard; none allowed. The V5.2 reference
# cave.c must show exactly tk_count's (the gate's positive control).
G=$OUT/smin_gate; GR=$OUT/smin_gate_v52ref; rm -rf "$G" "$GR"; mkdir -p "$GR/cave"
for s in arith.c cave.c seed.c cave53.c cave6.c; do   # V6: and region 3's source
  d=$G/${s%.c}; mkdir -p "$d"
  ( cd "$d" && ${P}gcc $CFLAGS -I"$S" -c "$S/$s" -o dump.o -fdump-rtl-outof_cfglayout -fdump-rtl-split1 -dumpbase "$s" )
  ref=$OUT/${s%.c}.o; case $s in cave53.c|cave6.c) ${P}gcc $CFLAGS -I"$S" -c "$S/$s" -o "$d/plain.o"; ref=$d/plain.o ;; esac
  ${P}objcopy -O binary -j .text "$d/dump.o" "$d/dump.text"; ${P}objcopy -O binary -j .text "$ref" "$d/plain.text"
  cmp -s "$d/dump.text" "$d/plain.text" || { echo "FAIL: smin gate: the RTL dumps changed $s's code"; exit 1; }
done
( cd "$GR/cave" && ${P}gcc $CFLAGS -DTK_COUNT_V52 -I"$S" -c "$S/cave.c" -o dump.o -fdump-rtl-outof_cfglayout -fdump-rtl-split1 -dumpbase cave.c )
python3 -I "$HERE/review/smin_gate.py" "$G" --json "$OUT/smin_gate.json" || { echo "FAIL: smin gate"; exit 1; }
python3 -I "$HERE/review/smin_gate.py" "$GR" --expect cave:tk_count > "$OUT/smin_gate_v52ref.txt" || {
  cat "$OUT/smin_gate_v52ref.txt"; echo "FAIL: smin gate positive control (V5.2's tk_count not found)"; exit 1; }
tail -1 "$OUT/smin_gate_v52ref.txt" | sed 's/^/positive control: /'
rm -f "$G"/*/*.outof_cfglayout "$G"/*/*.split1 "$GR"/*/*.outof_cfglayout "$GR"/*/*.split1
${P}gcc $CFLAGS -I"$S" -c "$S/cave53.c" -o "$OUT/cave53.o"
cp "$OUT/cave.elf" "$OUT/cave_r1.elf"      # region 1's own link (V5.2's cave.elf, unpatched)
# V6 (V6-L3, V6-B8): region 3 = cave6.c at R3_ORG, against region 1's symbols only (it may not name region 2); same flags
# and the same gates as region 2. Region 2 is then linked against regions 1 and 3 (stage_v53 calls region 3's scrub6,
# nothing else of region 3 (D08a: rel_stock6 is gone)). D08 6.2: cave6.c's products wrap as s32 on corrupted cal6 words and the
# spec's reading needs it, so the flag is asserted for this compile.
case " $(echo $CFLAGS) " in *" -fwrapv "*) ;; *) echo "FAIL: cave6.c must be compiled with -fwrapv (D08 6.2)"; exit 1 ;; esac
${P}gcc $CFLAGS -I"$S" -c "$S/cave6.c" -o "$OUT/cave6.o"
${P}ld -EB -nostdlib --no-undefined -T "$S/gen_layout6.ld" --just-symbols="$OUT/cave_r1.elf" -Map "$OUT/cave3.map" --build-id=none \
  -o "$OUT/cave3.elf" "$OUT/cave6.o"
${P}objcopy -O binary -j .text3 -j .rodata3 --gap-fill 0xff "$OUT/cave3.elf" "$OUT/cave3.bin"
${P}objcopy -O binary -j .text1t "$OUT/cave3.elf" "$OUT/cave1t.bin"      # stage_clamp_v6, region 1's tail (appended to cave.bin below)
${P}nm -n "$OUT/cave3.elf" > "$OUT/cave3.nm"
${P}objdump -d -z -j .text3 -j .text1t "$OUT/cave3.elf" > "$OUT/cave3.dis"
if ${P}nm -u "$OUT/cave3.elf" | grep -q .; then echo "FAIL: region 3 undefined symbols"; ${P}nm -u "$OUT/cave3.elf"; fail=1; fi
if ${P}nm "$OUT/cave6.o" | grep -Eq ' U _?__'; then echo "FAIL: region 3 needs a libgcc helper"; ${P}nm "$OUT/cave6.o" | grep ' U '; fail=1; fi
if grep -Eq $'\t(div0s|div0u|div1|divs|divu)[[:space:]]' "$OUT/cave3.dis"; then echo "FAIL: region 3 division instruction"; fail=1; fi
if grep -Eq $'\t(fmov|fadd|fmul|fsub|fdiv|flds|fsts|float|ftrc|fcmp|fneg|fabs|fsqrt|lds[^\t]*fpscr|sts[^\t]*fpscr|fschg)' "$OUT/cave3.dis"; then
  echo "FAIL: region 3 floating point instruction"; fail=1; fi
${P}size -A "$OUT/cave3.elf" > "$OUT/cave3.size"
# V6: region 3's code tables are compact encodings of the header's (cave6.c): their bytes in cave3.bin must equal
# gen_consts.h's lists entry by entry, and the words scrub6 writes out as special cases must be the header's rows.
python3 -I - "$OUT" "$V" <<'PY' || fail=1
import re, struct, sys
out = sys.argv[1]
hdr = open(f"{out}/src/gen_consts.h").read()
def lst(n):
  return [int(x, 0) for x in re.search(r"#define %s\s+\{([^}]*)\}" % n, hdr).group(1).replace(" ", "").split(",")]
def num(n):
  return int(re.search(r"#define %s\s+(\S+)" % n, hdr).group(1), 0)
nm = {l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/cave3.nm") if len(l.split()) == 3 and l.split()[1] in "rR"}
org = min(v for l in open(f"{out}/cave3.nm") if len(l.split()) == 3 and l.split()[1] in "tT" for v in [int(l.split()[0], 16)] if v >= num("R3_ORG"))
b = open(f"{out}/cave3.bin", "rb").read()
def rd(sym, fmt, n):
  return list(struct.unpack_from(">%d%s" % (n, fmt), b, nm["_" + sym] - org))
rules = [(int(a, 0), int(b, 0)) for a, b in
         re.findall(r"\{(0x[0-9A-Fa-f]+)u?,\s*(0x[0-9A-Fa-f]+)u?\}", re.search(r"#define CAL6_RULES_INIT \{(.*?)\n\}", hdr, re.S).group(1))]
lo, sp, ek = [r[0] for r in rules], [r[1] for r in rules], lst("ENV_K_T_INIT")
want = {"ENV_K4": ("B", [k >> 4 for k in ek])}      # D19: C6SPAN is in region 2 (its gate follows the region-2 link)
assert "_C6SPAN" not in nm and "_C6LO" not in nm, "D19: scrub6 and its table are in region 2"
# N1 GATE (D08a): up to REL_T0 at 8 a tick, any larger slot the law can hold at 11, each to 0 within 216 ticks, and cross_ok's release ramp (region 1, from STOCK_TABLE_MAX) is the tier-0 bound
if sys.argv[2] == "cave":
  t0, sd, fd, st, rb = (num(n) for n in ("REL_T0", "REL_STEP_D", "REL_FAST_D", "STOCK_TABLE_MAX", "RELEASE_BOUND_TICKS"))
  assert sd == 8 and fd in (9, 10, 11) and t0 <= sd * 216, "N1: a release step needs more than 216 ticks"
  assert -(-t0 // 8) == -(-st // 8) and -(-t0 // 7) == -(-st // 7) and -(-st // 6) > rb, "hand-over: cross_ok's release ramp is not the tier-0 bound"
assert all(k % 16 == 0 and 0 < k < 4096 for k in ek), "ENV_K_T: an entry not encodable as ENV_K4"
assert list(zip(lo[:3], sp[:3])) == [(num("CAL6_MAGIC"), 0), (0, 0xFFFFFFFF), (0, 0xFFFFFFFF)], \
  "cal6 rule table: words 0..2 are not the rows scrub6 writes out (magic; any; any)"
for k, (f, v) in want.items():
  got = rd(k, f, len(v))
  assert got == v, f"region 3 table {k}: {got} != the header's {v}"
print("region 3 table: ENV_K4 equals gen_consts.h")
PY
${P}ld -EB -nostdlib --no-undefined -T "$S/gen_layout53.ld" --just-symbols="$OUT/cave_r1.elf" --just-symbols="$OUT/cave3.elf" \
  -Map "$OUT/cave2.map" --build-id=none -o "$OUT/cave2.elf" "$OUT/cave53.o"
${P}objcopy -O binary -j .text2 -j .rodata2 --gap-fill 0xff "$OUT/cave2.elf" "$OUT/cave2.bin"
${P}objcopy -O binary -j .text4 "$OUT/cave2.elf" "$OUT/cave4.bin"      # region 4 (from cave53.c, so that it can call region 2)
${P}nm -n "$OUT/cave2.elf" > "$OUT/cave2.nm"
${P}objdump -d -z -j .text2 -j .text4 "$OUT/cave2.elf" > "$OUT/cave2.dis"
if ${P}nm -u "$OUT/cave2.elf" | grep -q .; then echo "FAIL: region 2 undefined symbols"; ${P}nm -u "$OUT/cave2.elf"; fail=1; fi
if ${P}nm "$OUT/cave53.o" | grep -Eq ' U _?__'; then echo "FAIL: region 2 needs a libgcc helper"; ${P}nm "$OUT/cave53.o" | grep ' U '; fail=1; fi
if grep -Eq $'\t(div0s|div0u|div1|divs|divu)[[:space:]]' "$OUT/cave2.dis"; then echo "FAIL: region 2 division instruction"; fail=1; fi
if grep -Eq $'\t(fmov|fadd|fmul|fsub|fdiv|flds|fsts|float|ftrc|fcmp|fneg|fabs|fsqrt|lds[^\t]*fpscr|sts[^\t]*fpscr|fschg)' "$OUT/cave2.dis"; then
  echo "FAIL: region 2 floating point instruction"; fail=1; fi
${P}size -A "$OUT/cave2.elf" > "$OUT/cave2.size"
# D19: scrub6 and C6SPAN are in region 2. The table's bytes must be the header's CAL6_RULES_INIT spans for words 3..16, and in the canonical build the
# lower bounds and word 17's two halves must be the text the header and consts state (a mutant may change them).
python3 -I - "$OUT" "$V" <<'PY' || fail=1
import re, struct, sys
out, v = sys.argv[1:3]
hdr, src = open(f"{out}/src/gen_consts.h").read(), open(f"{out}/src/cave53.c").read()
num = lambda n: int(re.search(r"#define %s\s+(\S+)" % n, hdr).group(1), 0)
nm = {l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/cave2.nm") if len(l.split()) == 3 and l.split()[1] in "tTrR"}
rules = [(int(a, 0), int(b, 0)) for a, b in
         re.findall(r"\{(0x[0-9A-Fa-f]+)u?,\s*(0x[0-9A-Fa-f]+)u?\}", re.search(r"#define CAL6_RULES_INIT \{(.*?)\n\}", hdr, re.S).group(1))]
tc = num("CAL6_W_TCWA")
assert len(rules) == num("CAL6_WORDS") == tc + 1 == 18 and "_scrub6" in nm, "cal6 rule table: not 18 words, or scrub6 is not in region 2"
assert not any("C6SPAN" in k for k in nm) and not any(x in src for x in ("CAL6_W_FLOOR", "CAL6_W_RL", "CAL6_W_PACE")), "a cal6 word nobody reads is named in cave53.c"
assert [x for x in re.findall(r"C6W\((\w+)\)", src) if x == "CAL6_W_LIM"] == ["CAL6_W_LIM"] * 2, "cal6 word 16 is read in d_limit_v6 and at V6's switch"
# d_limit_v6's tables (here): the stock line, the axis and the reciprocals, entry by entry
lst = lambda n: [int(x, 0) for x in re.search(r"#define %s\s+\{([^}]*)\}" % n, hdr).group(1).replace(" ", "").split(",")]
b2 = open(f"{out}/cave2.bin", "rb").read()
for k, f in (("STK6", "i"), ("AXIS6", "B"), ("RECIP6", "H")):
  if v == "cave" or "_" + k in nm:
    assert list(struct.unpack_from(">%d%s" % (len(lst(k + "_INIT")), f), b2, nm["_" + k] - num("R2_ORG"))) == lst(k + "_INIT"), f"region 2 table {k}"
ce, n6 = num("CAL6_W_CEIL"), num("N_SPD")
assert all(rules[i] == (1, num("D_LIMIT_V6_MAX") - 1) for i in range(ce, ce + n6)), "the ceiling row's rule is not what scrub6 tests"
if v == "cave":
  for t in ("  } else if (ix - CAL6_W_CEIL < N_SPD) {", "    if (w - 1u > (uint32_t)D_LIMIT_V6_MAX - 1u) goto bad;",
            "    if (hh - 32u > 0x7FFFu - 32u || lh - 70u > 600u - 70u) goto bad;"):
    assert src.count(t) == 1, f"scrub6: {t.strip()} not found once"
print("scrub6: the ceiling row's bounds and word 17 as stated; floor, rate row and pace are named nowhere")
PY
# R10: each literal is located in this build (the one aligned word inside its containing function that holds the old
# target's address in this build) so a region-1 mutant that moves the pools still builds. The canonical build (variant
# cave, the only one without the neg_ prefix) also asserts the fixed addresses of gen_r2_literals.txt, V5.2's values
# and exactly 6 changed bytes; a mutant whose literal cannot be found exactly once fails the build.
# NEG_REPOINT_MODE=mutant is for negative builds (their driver isn't in this repo) and
# never honoured for the canonical build (variant cave, whose exact asserts are unchanged): a literal found a number of
# times other than its expected count is not an error; EVERY occurrence found (0, 1 or 2) is repointed, and each
# literal's symbol, function, expected and found counts and the words repointed are written to repoint.json, for that
# driver to check. A literal found its expected number of times is repointed
# exactly as before (the NTH word), so a build without a mutation is byte-identical to the canonical one 
python3 -I - "$OUT" "$S/gen_r2_literals.txt" "$V" <<'PY' || { echo "FAIL: $V: the region-1 literals cannot be patched"; exit 1; }
import hashlib, json, os, struct, sys
out, lits, variant = sys.argv[1], sys.argv[2], sys.argv[3]
canonical = variant == "cave"
assert canonical or variant.startswith("neg_"), variant
mm = not canonical and os.environ.get("NEG_REPOINT_MODE") == "mutant"
mrec = []
# rc4 build_i: the containing function is gen_r2_literals.txt's fifth column (consts.R2_LITERAL_FUNCS), and an old
# target may have several literals (S2's helpers) or several words in one pool (stage_loop's two iabs words: 0x4DA20 is
# the first). Was:
# CONTAINER = {"fw_tick_body": "fw_tick", "frame_slow": "stage_telemetry",   # the function whose pool holds the literal
#              "stage_ff": "stage_loop"}                                     # rc4: the third literal (items F, V)
# NTH: (index, count) of the literal among the aligned words of its container that hold the old target's address
NTH = {0x4DA20: (0, 2)}
r1nm = sorted((int(l.split()[0], 16), l.split()[2].lstrip("_")) for l in open(f"{out}/cave.nm")
              if len(l.split()) == 3 and l.split()[1] in "Tt")
r1sym = {n: a for a, n in r1nm}
org1, org2 = 0x4BB00, None
r1 = bytearray(open(f"{out}/cave_v52.bin", "rb").read())
syms = {l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/cave2.nm") if len(l.split()) == 3}
r2 = open(f"{out}/cave2.bin", "rb").read()
# D19: region 2 starts at a 4-aligned address, so its start is the lowest text symbol itself, no longer a 256-byte boundary
org2 = min(a for l in open(f"{out}/cave2.nm") if len(l.split()) == 3 and l.split()[1] in "tT" for a in [int(l.split()[0], 16)] if a >= 0x50000)      # region 4's functions are in the same link
hdr = open(f"{out}/src/gen_consts.h").read()
assert f"#define R2_ORG" in hdr
hdef = lambda n: int([l for l in hdr.splitlines() if l.startswith(f"#define {n} ")][0].split()[2], 0)
r2org = hdef("R2_ORG")
r2end = hdef("R2_END")
assert org2 == r2org, (hex(org2), hex(r2org))
assert 0 < len(r2) and r2org + len(r2) <= r2end, "region 2 overflows R2_END"
# V6 (V6-L3): region 3, cave3.bin at R3_ORG, ending at or before R3_END (= CAL6_ADDR); its text symbols start at R3_ORG
r3org, r3end, cal6 = hdef("R3_ORG"), hdef("R3_END"), hdef("CAL6_ADDR")
# V6-L3: R3_ORG 0x57500, or 0x574C0 under section 9 rule 3 (pre-ruled, logged in DECISIONS.md when used)
assert (r3org, r3end, cal6) == (0x574B0, 0x57BA0, 0x57BA0), "V6-L3: region 3 window and cal6 address"
assert (r2org, r2end) == (0x5B1DC, hdef("CAL53_ADDR")) == (0x5B1DC, 0x5BFE4), "D19: region 2 and the enable block of a V6 build"
r3 = open(f"{out}/cave3.bin", "rb").read()
# cave3.nm also lists region 1's symbols (--just-symbols, type A): region 3's own are its text/rodata (t T r R)
syms3 = {l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/cave3.nm") if len(l.split()) == 3 and l.split()[1] in "tTrR"}
# region 1's tail: stage_clamp_v6 and nothing else, at R1T_ORG, ending 16 bytes or more before the main calibration
r1t, t_org, t_end, r1_end = open(f"{out}/cave1t.bin", "rb").read(), hdef("R1T_ORG"), hdef("R1T_END"), hdef("R1_CODE_END")
# region 4: cave4.bin at R4_ORG
r4, r4org, r4end = open(f"{out}/cave4.bin", "rb").read(), hdef("R4_ORG"), hdef("R4_END")
syms4 = {l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/cave2.nm") if len(l.split()) == 3 and l.split()[1] in "tTrR" and r4org <= int(l.split()[0], 16) < r4end}
assert (r4org, r4end) == (0x479F0, 0x48000) and syms4 and min(syms4.values()) == r4org and max(syms4.values()) < r4org + len(r4) <= r4end, f"region 4: {syms4}, {len(r4)} bytes"
assert not canonical or {"_d_limit_v6", "_sec_check"} <= set(syms4), "region 4 without d_limit_v6 or sec_check"
syms1t = {k: v for k, v in syms3.items() if v < r3org}
assert syms1t == {"_stage_clamp_v6": t_org} and (t_org, t_end, r1_end) == (0x4EF50, 0x4EFFC, 0x4EF4E), f"region 1's tail holds {syms1t}, want stage_clamp_v6 at 0x4EF50"
assert 0 < len(r1t) and t_org + len(r1t) <= t_end, "stage_clamp_v6 reaches the 16 erased bytes before the main calibration"
assert org1 + len(r1) <= t_org, f"region 1's code ({len(r1)} bytes) reaches its tail"
syms3 = {k: v for k, v in syms3.items() if v >= r3org}
assert min(syms3.values()) == r3org and max(syms3.values()) < r3org + len(r3), [hex(v) for v in syms3.values()]
assert 0 < len(r3) and r3org + len(r3) <= r3end, "region 3 overflows R3_END"
own2 = {l.split()[2] for l in open(f"{out}/cave2.nm") if len(l.split()) == 3 and l.split()[1] in "tTrR"}
assert not set(syms3) & own2, "a symbol is defined in both region 2 and region 3"
syms_new = {**syms, **syms3, **syms1t, **syms4}
done, tail_lits = {}, {}
nlits = 0
for line in open(lits):
  lit52, old, val52, new, cont = line.split()
  lit52, val52 = int(lit52, 16), int(val52, 16)
  nlits += 1
  val = r1sym[old]                                   # the old target's address in this build
  lo = r1sym[cont]
  hi = min(a for a, n in r1nm if a > lo) if any(a > lo for a, n in r1nm) else org1 + len(r1)
  hits = [a for a in range((lo + 3) & ~3, hi - 3, 4) if struct.unpack_from(">I", r1, a - org1)[0] == val]
  nth, cnt = NTH.get(lit52, (0, 1))
  if mm and len(hits) != cnt:
    sel = hits                                       # mutant mode: every occurrence found
  else:
    assert len(hits) == cnt, f"{old}'s literal ({val:#x}) found {len(hits)} times in {cont} {lo:#x}..{hi:#x}, want {cnt}"
    sel = [hits[nth]]
  tgt = syms_new["_" + new]
  assert (r2org <= tgt < r2org + len(r2) or r3org <= tgt < r3org + len(r3) or r4org <= tgt < r4org + len(r4) or (new, tgt) == ("stage_clamp_v6", t_org)) and tgt % 2 == 0   # V6: region 2 or 3, or the tail
  if mm:
    mrec.append({"literal_v52": f"{lit52:#x}", "symbol": old, "function": cont, "new_symbol": new, "expected": cnt,
                 "found": len(hits), "found_at": [f"{a:#x}" for a in hits], "repointed": [f"{a:#x}" for a in sel]})
  for lit in sel:
    # was (two and three literals): assert r1.count(struct.pack(">I", val)) == 1 (S2's and iabs's targets have many words)
    if canonical:
      assert (lit, val) == (lit52, val52), f"canonical build: literal {lit:#x} = {val:#x}, want {lit52:#x} = {val52:#x}"
    cur = struct.unpack_from(">I", r1, lit - org1)[0]
    assert cur == val
    struct.pack_into(">I", r1, lit - org1, tgt)
    done[f"{lit:#x}"] = {"old": f"{val:#x}", "old_symbol": old, "new": f"{tgt:#x}", "new_symbol": new}
# review R8: the spec this build was generated from (gen_consts.h's header), and for the canonical build the check that
# it is the spec on disk now (gen_consts.py just ran from it); recorded in regions.json for every consumer to compare
import os
gen_sha = [l.split()[-1] for l in hdr.splitlines() if l.startswith(" * consts.py sha256 ")]
assert len(gen_sha) == 1, "gen_consts.h names no consts.py sha256"
spec = {"gen_consts_consts_sha256": gen_sha[0]}
sd = os.environ.get("EPS_SPEC_DIR")
if sd:
  for f in ("consts.py", "angle_ref_mazda.py"):
    spec[f"{f}_sha256_at_build"] = hashlib.sha256(open(os.path.join(sd, f), "rb").read()).hexdigest()
  spec["spec_dir"] = sd
if canonical:
  assert spec.get("consts.py_sha256_at_build") == gen_sha[0], "canonical build: gen_consts.h is not from the spec on disk"
base = open(f"{out}/cave_v52.bin", "rb").read()
diff = [i for i in range(len(base)) if base[i] != r1[i]]
assert all(any(int(k, 16) - org1 <= i < int(k, 16) - org1 + 4 for k in done) for i in diff), "region 1 changed outside the literals"
# V6-L1: V5.3's 17 rows unchanged, plus d_limit, g_ok, slew_ok, taper and (D10) stage_output's mul_shr14 (22); plus
# stage_clamp when D05 step 7 is built (stage_clamp_v6 exists: +1) and both tx_checksum literals when step 8 is
# (tx_checksum_v6 exists: +2); 25 with both. A V6 function
# without its rows, or a row without its function, fails. Was (V5.3): assert len(done) == nlits == 17
rows = {int(l.split()[0], 16): tuple(l.split()[1:]) for l in open(lits)}
V53_ROWS = {0x4E7F8: ("fw_tick_body", "fw_tick_body_v53"), 0x4E554: ("frame_slow", "frame_slow_v53"),
            # 0x4DA20 keeps V5.2's iabs (item U is out)
                       # image 5: 0x4DA18 keeps V5.2's stage_ff (items F and V are out)
            **{a: ("mul_shr16", "mul_shr16_v53") for a in (0x4D304, 0x4D3A4, 0x4D5AC, 0x4D6C4, 0x4DA10, 0x4DE60)},
            **{a: ("interp", "interp_v53") for a in (0x4D6C0, 0x4DA14)},
            **{a: ("interp_floor", "interp_floor_v53") for a in (0x4D3B4, 0x4D3D4, 0x4D6D0, 0x4DB28, 0x4E138)}}
V6_ROWS = {0x4E110: ("d_limit", "d_limit_v6", "steer"), 0x4D0F4: ("g_ok", "g_ok_v6", "stage_gate"),
           0x4D21C: ("slew_ok", "slew_ok_v6", "write_slot"), 0x4DA1C: ("taper", "taper_v6", "stage_loop")}
if "_stage_clamp_v6" in syms_new:
  V6_ROWS[0x4E114] = ("stage_clamp", "stage_clamp_v6", "steer")
if "_tx_checksum_v6" in syms_new:
  V6_ROWS.update({0x4E298: ("tx_checksum", "tx_checksum_v6", "frame_fast"), 0x4E4B8: ("tx_checksum", "tx_checksum_v6", "frame_slow")})
# V6-C9 (D10, superseding D09's option m): stage_output's single mul_shr14(x, ginv) literal 0x4DE68 is retargeted to
# region 3's mul_shr14_env, an added word; 0x4DE60 stays V5.3's mul_shr16_v53 row. Every V6 build has it: a region 3
# without mul_shr14_env fails here, a row on another target fails below.
assert "_mul_shr14_env" in syms3, "V6-C9: region 3 has no mul_shr14_env"
V6_ROWS[0x4DE68] = ("mul_shr14", "mul_shr14_env", "stage_output")
# V6-C11 (D19): track_check's one udiv24 (inlined in steer), in every V6 build
assert "_udiv24_v6" in syms3 and "_udiv24_v6" not in own2, "V6-C11: region 3 has no udiv24_v6"
V6_ROWS[0x4E14C] = ("udiv24", "udiv24_v6", "steer")
# V6-C12 (image 5): fw_tick's last call
assert "_write_permit_v6" in own2 and "_stage_ff_v53" not in own2, "V6-C12: region 2 has no write_permit_v6, or still stage_ff_v53"
V6_ROWS[0x4E7FC] = ("write_permit", "write_permit_v6", "fw_tick")
# V6-C14: the second computation, before stage_authority
V6_ROWS[0x4E120] = ("stage_authority", "sec_check", "steer")
assert {a: (r[0], r[2]) for a, r in rows.items() if a in V53_ROWS} == V53_ROWS, "V6-L1: V5.3's 17 literal rows changed"
assert {a: (r[0], r[2], r[3]) for a, r in rows.items() if a not in V53_ROWS} == V6_ROWS, \
  f"V6-L1: the V6 literal rows are not the spec's for this build ({sorted(hex(a) for a in rows if a not in V53_ROWS)})"
# fourth freeze (NEG_REPOINT_MODE=mutant): a mutant may repoint more or fewer words than its rows. D10: 22 base, + 1 with
# step 7, + 2 with step 8 (22 / 23 / 25 as built). Was (V6 rev 2-3):
# assert nlits == len(rows) == 17 + len(V6_ROWS) and nlits in (21, 22, 23, 24) and (mm or len(done) == nlits), (nlits, done)
n7, n8 = "_stage_clamp_v6" in syms_new, "_tx_checksum_v6" in syms_new
assert nlits == len(rows) == 15 + len(V6_ROWS) == 23 + n7 + 2 * n8 and (mm or len(done) == nlits), (nlits, done)
if mm:
  json.dump({"variant": variant, "mode": "mutant", "literals": mrec,
             "not_as_expected": [r for r in mrec if r["found"] != r["expected"]]}, open(f"{out}/repoint.json", "w"), indent=1)
  for r in mrec:
    if r["found"] != r["expected"]:
      print(f"repoint (mutant mode): {r['symbol']} in {r['function']}: found {r['found']}, expected {r['expected']}; "
            f"repointed {r['repointed']}")
# rc4: was "exactly 6 changed bytes" (two literals whose V5.2 and region-2 values differ in 3 bytes each); with the
# third literal the count is the bytes in which each literal's V5.2 and new words differ, 3 per literal for these values
want = sum(sum(1 for j in range(4) if struct.pack(">I", int(d["old"], 16))[j] != struct.pack(">I", int(d["new"], 16))[j])
           for d in done.values())
# rc4 build_i: was (len(diff) == want and want <= 9) for three literals; each literal word's V5.2 and region-2 values
# differ in at most 3 bytes (both inside 0x0004xxxx / 0x0005xxxx), so at most 3 per literal
assert not canonical or (len(diff) == want and want <= 3 * nlits), f"canonical build: {len(diff)} bytes changed, want {want}"
# rc4 build_i ruling A.1 (iii): the 5a site is what iabs_5a's argument assumes, and 0x4DA20 is loaded only at the three
# call sites the review lists, each feeding a jsr / jsr/n on the loaded register; every repointed literal is used only
# as a call target (its every load reaches a jsr / jsr/n / jmp on that register, no mova points at it).
#   4d9b4 bt.s 4d9d6 / mov r0,r4      4d9b8 mov.l @0x4da20,r0 (iabs) / mov.l @0x4da24,r5 (0x7fffffff)
#   4d9bc jsr/n @r0 (PR = 0x4d9be)    4d9be movi20 #320,r1 / cmp/gt r1,r0 / bf.s 4d9d6 / mov r11,r1
#   4d9c8 shll2 r10 / add r10,r1 / dmuls.l r11,r1 / sts mach,r1 / cmp/pz r1 / bt 4d9d6 / neg r11,r10
#   4d9d6 add r10,r11 / movi20 #312,r4 / jsr @r8 / mov.l @(16,r15),r5
# r0 is read once after the call (cmp/gt at 0x4d9c2); both paths then reach the jsr @r8 at 0x4d9dc with no read of r0
# (r0 is not an argument register) and that call clobbers it.
SITE = bytes.fromhex("8d0f 6403 d019 d51a 404b 01000140 3017 8f07 61b3 4a08 31ac 31bd 010a 4111 8900 6abb 3bac 04000138 480b 55f4".replace(" ", ""))
if canonical:
  got = bytes(r1[0x4D9B4 - org1:0x4D9B4 - org1 + len(SITE)])
  assert got == SITE, f"5a site bytes changed: {got.hex()}"
  assert struct.unpack_from(">I", base, 0x4DA24 - org1)[0] == 0x7FFFFFFF, "5a: m at the site is not 0x7FFFFFFF"
print("5a gate: site bytes 0x4d9b4..0x4d9df as assumed, m = 0x7fffffff")
code1 = bytes(r1)
r1 = code1 + b"\xff" * (t_org - org1 - len(code1)) + r1t      # region 1, the erased bytes up to R1T_ORG, stage_clamp_v6
tail_lits = {k: d for k, d in done.items() if d["new_symbol"] == "stage_clamp_v6"}      # its word points into region 1 itself: not one of the literals into regions 2 and 3
assert len(tail_lits) == 1 or not canonical
done = {k: d for k, d in done.items() if k not in tail_lits}
open(f"{out}/cave.bin", "wb").write(r1)
sha = lambda b: hashlib.sha256(b).hexdigest()
json.dump({"regions": [{"name": "r1", "org": org1, "file": "cave.bin", "length": len(r1), "sha256": sha(bytes(r1)),
                        "v52_sha256": sha(base), "code_length": len(code1), "code_sha256": sha(code1)},
                       {"name": "r2", "org": r2org, "file": "cave2.bin", "length": len(r2), "sha256": sha(r2),
                        "end_limit": r2end},
                       {"name": "r3", "org": r3org, "file": "cave3.bin", "length": len(r3), "sha256": sha(r3),
                        "end_limit": r3end},
                       {"name": "r4", "org": r4org, "file": "cave4.bin", "length": len(r4), "sha256": sha(r4), "end_limit": r4end}],
           "tail": {"function": "stage_clamp_v6", "org": t_org, "length": len(r1t), "sha256": sha(r1t), "end_limit": t_end}, "tail_literals": tail_lits,
           "literals": done, "spec": spec}, open(f"{out}/regions.json", "w"), indent=1)
print(f"region 1: {len(r1)} bytes at {org1:#x}, {len(diff)} bytes changed ({nlits} literals {', '.join(done)}); "
      f"region 2: {len(r2)} bytes at {r2org:#x}..{r2org + len(r2) - 1:#x} ({r2end - r2org - len(r2)} free before {r2end:#x}); "
      f"region 3: {len(r3)} bytes at {r3org:#x}..{r3org + len(r3) - 1:#x} ({r3end - r3org - len(r3)} free before {r3end:#x}); "
      f"region 4: {len(r4)} bytes at {r4org:#x} ({r4end - r4org - len(r4)} free), {', '.join(sorted(syms4))}")
PY
# rc4 build_i ruling A.1 (iii) and A.2: every repointed literal is used only as a call target, and 0x4DA20 is loaded only
# at the three call sites the review lists (review/lit_gate.py on region 1's own disassembly; mutants: all but the sites)
LITS=$(python3 -I -c 'import json,sys; print(" ".join(k[2:] for k in (lambda d: sorted({**d["literals"], **d["tail_literals"]}))(json.load(open(sys.argv[1])))))' "$OUT/regions.json")   # as patched (a mutant's pools move)
SITES=      # image 5: 0x4DA20 is V5.2's again
python3 -I "$HERE/review/lit_gate.py" "$OUT/cave.dis" $LITS $SITES > "$OUT/lit_gate.txt" || { cat "$OUT/lit_gate.txt"; echo "FAIL: literal gate"; exit 1; }
tail -1 "$OUT/lit_gate.txt"
# cave.elf / cave.nm / cave.dis / cave.map cover both regions (proof side, INTERFACE_CHANGES R2): one link of every object
# (cave53.o's sections renamed .text2 / .rodata2 and placed at R2_ORG), then the two literals patched in the file.
# Checked: its loadable bytes are exactly cave.bin at 0x4BB00 and cave2.bin at R2_ORG.
${P}objcopy --rename-section .text=.text2 --rename-section .rodata=.rodata2 "$OUT/cave53.o" "$OUT/cave53_r2.o"
${P}objcopy --rename-section .text=.text3 --rename-section .rodata=.rodata3 "$OUT/cave6.o" "$OUT/cave6_r3.o"   # V6: region 3
R2O=$(awk '/^#define R2_ORG/{print $3}' "$S/gen_consts.h"); R2E=$(awk '/^#define R2_END/{print $3}' "$S/gen_consts.h")
R3O=$(awk '/^#define R3_ORG/{print $3}' "$S/gen_consts.h"); R3E=$(awk '/^#define R3_END/{print $3}' "$S/gen_consts.h")
R4O=$(awk '/^#define R4_ORG/{print $3}' "$S/gen_consts.h"); R4E=$(awk '/^#define R4_END/{print $3}' "$S/gen_consts.h")
R1TO=$(awk '/^#define R1T_ORG/{print $3}' "$S/gen_consts.h")
cat > "$S/cave_all.ld" <<LD
INCLUDE cave.ld
MEMORY { CODE2 (rx) : ORIGIN = $R2O, LENGTH = $R2E - $R2O
         CODE3 (rx) : ORIGIN = $R3O, LENGTH = $R3E - $R3O
         CODE4 (rx) : ORIGIN = $R4O, LENGTH = $R4E - $R4O }
SECTIONS
{
  .text1t $R1TO : { *(.text1t) } > CODE
  .text2 $R2O : { *(.text2) } > CODE2
  .rodata2 ALIGN(4) : { *(.rodata2) } > CODE2
  .text4 $R4O : { *(.text4) } > CODE4
  .text3 $R3O : { *(.text3) } > CODE3
  .rodata3 ALIGN(4) : { *(.rodata3) } > CODE3
}
LD
${P}ld -EB -nostdlib --no-undefined -L "$S" -T "$S/cave_all.ld" -Map "$OUT/cave.map" --build-id=none -o "$OUT/cave.elf" $OBJS "$OUT/cave53_r2.o" "$OUT/cave6_r3.o"
python3 -I - "$OUT" "$P" <<'PY' || fail=1
import json, struct, subprocess, sys
out, P = sys.argv[1], sys.argv[2]
reg = json.load(open(f"{out}/regions.json"))
elf = f"{out}/cave.elf"
def secs():
  d = {}
  for l in subprocess.run([P + "readelf", "-S", "-W", elf], capture_output=True, text=True, check=True).stdout.splitlines():
    f = l.replace("[ ", "[").split()
    if len(f) > 6 and f[1] in (".text", ".rodata", ".text1t", ".text2", ".rodata2", ".text3", ".rodata3", ".text4"):
      d[f[1]] = (int(f[3], 16), int(f[4], 16), int(f[5], 16))
  return d
d = secs()
b = bytearray(open(elf, "rb").read())
t_at, t_off, t_sz = d[".text"]
for lit, v in {**reg["literals"], **reg["tail_literals"]}.items():
  lit, old, new = int(lit, 16), int(v["old"], 16), int(v["new"], 16)
  assert t_at <= lit < t_at + t_sz
  o = t_off + lit - t_at
  assert struct.unpack_from(">I", b, o)[0] == old, f"combined link: literal {lit:#x} is not {old:#x}"
  struct.pack_into(">I", b, o, new)
open(elf, "wb").write(b)
def dump(names):
  chk = f"{out}/chk.bin"
  a = []
  for n in names:
    a += ["-j", n]
  subprocess.run([P + "objcopy", "-O", "binary", *a, "--gap-fill", "0xff", elf, chk], check=True)
  return open(chk, "rb").read()
assert dump([".text", ".rodata", ".text1t"]) == open(f"{out}/cave.bin", "rb").read(), "combined cave.elf region 1 != cave.bin"
assert dump([".text2"] + ([".rodata2"] if ".rodata2" in d else [])) == open(f"{out}/cave2.bin", "rb").read(), \
  "combined cave.elf region 2 != cave2.bin"
assert dump([".text3"] + ([".rodata3"] if ".rodata3" in d else [])) == open(f"{out}/cave3.bin", "rb").read(), \
  "combined cave.elf region 3 != cave3.bin"   # V6
assert dump([".text4"]) == open(f"{out}/cave4.bin", "rb").read(), "combined cave.elf region 4 != cave4.bin"
ph = subprocess.run([P + "readelf", "-l", "-W", elf], capture_output=True, text=True, check=True).stdout
assert f"{reg['regions'][1]['org']:#010x}" in ph.replace("0x000", "0x000"), "region 2 not in a PT_LOAD segment"
assert f"{reg['regions'][2]['org']:#010x}" in ph, "region 3 not in a PT_LOAD segment"   # V6
import os; os.remove(f"{out}/chk.bin")
print("cave.elf: all three regions, literals patched, bytes = cave.bin + cave2.bin + cave3.bin")
PY
${P}nm -n "$OUT/cave.elf" > "$OUT/cave.nm"
${P}objdump -d -z "$OUT/cave.elf" > "$OUT/cave.dis"
(cd "$OUT" && shasum -a 256 cave.bin cave.elf cave_r1.elf cave_v52.bin cave2.bin cave2.elf cave3.bin cave3.elf cave1t.bin cave4.bin > cave.sha256)
echo "$V: $(wc -c < "$OUT/cave.bin" | tr -d ' ') bytes at 0x4BB00 + $(wc -c < "$OUT/cave2.bin" | tr -d ' ') bytes in region 2 + $(wc -c < "$OUT/cave3.bin" | tr -d ' ') bytes in region 3, $(cut -c1-16 "$OUT/cave.sha256" | head -1) (cave.bin)"
# (image 5: the axis gate went with stage_ff_v53; region 1's stage_ff reads its five tables through interp and interp_floor as in V5.2)
[ "$(awk '$3=="_cal_rows"{print $1}' "$OUT/cave.nm")" = 0004eca0 ] || { echo "FAIL: V6-C13: region 1's cal_rows is not at 0x4ECA0"; fail=1; }
# HOOK GATE
# D13 build gate: mul_shr14_env (cave6.c) equals region 1's mul_shr14 only while |x| x ginv < 2^32 and, in the zone,
# m x f < 2^32. This gate fails the build when anything that keeps x and ginv inside that domain is gone. The canonical build only (a mutant
# may break it on purpose).
#
#  A  bounds, from the generated header: |x| <= D_LIMIT_V6_MAX (and L_FALLBACK <= it), ginv <= 2^GINV_SHIFT / g_min's lowest
#     accepted value; the two products fit.
#  B  g_min and d_max are io rows: stage_scrub checks their ranges on every call, before stage_gate.
#  C  sources: ginv has one writer, g_ok, behind the g_min..g_max test and the check that the cached value is
#     floor(2^24 / G); in->dlim is written by snapshot (0), d_limit (dead in V6) and d_limit_v6 (min of d_max, the row and a
#     stock word trusted only in 1..D_LIMIT_V6_MAX); stage_output saturates x to in->dlim in the statement before the hook.
#  D  who gets there: stage_output has one caller, steer, after d_limit; steer's callers run it only for R_STEERING, and
#     stage_gate returns that only after g_ok. In the image: stage_output's address is in steer's pool alone, and
#     mul_shr14_env's only at stage_output's literal 0x4DE68.
if [ "$V" = cave ]; then
python3 -I - "$OUT" <<'PY' || { echo "FAIL: hook gate"; fail=1; }
import json
import re
import struct
import sys

out = sys.argv[1]
err = []


def need(ok, what):
  if not ok:
    err.append(what)


hdr = open(f"{out}/src/gen_consts.h").read()


def num(n):
  return int(re.search(r"#define %s\s+(\S+)" % n, hdr).group(1), 0)


rows = {m.group(4): (i, int(m.group(1), 0), int(m.group(2), 0)) for i, m in enumerate(
  re.finditer(r"^  \{(-?\d+), (\d+)u?, (0x[0-9A-Fa-f]+), \d+, \d+\},\s+/\* (\w+):", hdr, re.M))}
io = [int(x) for x in re.search(r"#define IO_ROWS_INIT \{([^}]*)\}", hdr).group(1).split(",")]
g_lo, x_max, gs, ss = rows["g_min"][1], num("D_LIMIT_V6_MAX"), num("GINV_SHIFT"), num("SLOT_SHIFT")
ginv_max = (1 << gs) // g_lo if g_lo > 0 else 1 << 62
need(ss == 14, f"A: SLOT_SHIFT {ss}")
need(1 <= num("L_FALLBACK") <= x_max, "A: L_FALLBACK outside 1..D_LIMIT_V6_MAX")
need(x_max * ginv_max < 1 << 32, f"A: |x| x ginv reaches {x_max} x {ginv_max} >= 2^32")
need(((x_max * ginv_max) >> 14) * 65535 < 1 << 32, "A: m x f reaches 2^32")
need(rows["d_max"][1] >= 1, "A: d_max's row accepts a value below 1")
for n in ("g_min", "d_max"):
  need(rows[n][0] in io, f"B: {n} is not an io row (checked on every call)")

src = {}
for f in ("cave.c", "cave53.c", "cave6.c"):
  t = open(f"{out}/src/{f}").read()
  t = re.sub(r"/\*.*?\*/", " ", t, flags=re.S)
  src[f] = re.sub(r"\s+", " ", re.sub(r"//[^\n]*", " ", t))


def body(f, name):
  """The text of `name`'s definition in f (comments and line breaks gone)."""
  for m in re.finditer(r"\b%s\([^(){};]*\) \{" % name, src[f]):
    d, k = 1, m.end()
    while d:
      d += {"{": 1, "}": -1}.get(src[f][k], 0)
      k += 1
    return src[f][m.start():k]
  return ""


def writers(member):
  got = []
  for f, t in src.items():
    for m in re.finditer(r"->\s*%s\s*(?:=(?!=)|\+=|-=|\*=|\|=|&=|\^=|<<=|>>=|\+\+|--)\s*([^;]*);" % member, t):
      fn = [n for n in re.findall(r"\b([a-z_][a-z_0-9]*)\([^(){};]*\) \{", t[:m.start()]) if n not in ("if", "for", "while", "switch")][-1]
      got.append((f, fn, m.group(1).strip()))
  return got


g_ok, dl6, so, steer = body("cave.c", "g_ok"), body("cave53.c", "d_limit_v6"), body("cave.c", "stage_output"), body("cave.c", "steer")
need(writers("ginv") == [("cave.c", "g_ok", "ginv")], f"C: writers of ginv {writers('ginv')}")
need("if (!(CAL_S32(CAL_g_min) <= g && g <= CAL_S32(CAL_g_max))) return 0;" in g_ok, "C: g_ok's G range test")
need("int64_t p = (int64_t)ginv * (int64_t)g; if (g != ST->g_cached || !(0 <= p && p <= ((int64_t)1 << GINV_SHIFT) && "
     "((int64_t)1 << GINV_SHIFT) < p + g)) { ginv = recip24(g);" in g_ok, "C: g_ok's check of the cached ginv")
need(writers("dlim") == [("cave.c", "snapshot", "0"), ("cave.c", "d_limit", "imin(d_max, lim)"), ("cave53.c", "d_limit_v6", "dl")],
     f"C: writers of dlim {writers('dlim')}")
need("int32_t own = 1 <= L && L <= (int32_t)(lw & 0xFFFFu);" in dl6 and "if (!own) L = D_LIMIT_V6_MAX;" in dl6 and "if (raised && own && ST->rl_hi >= 0 && v < (int32_t)(lw >> 16))" in dl6 and "int32_t dl = imin(m, L);" in dl6 and
     "int32_t m = imin(CAL_S32(CAL_d_max), imax(row6(row, v), STK_FLOOR));" in dl6 and
     len(re.findall(r"\bdl = ", dl6)) == 1, "C: d_limit_v6's dlim expression")
need("x = ssat(x, in->dlim); int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);" in so, "C: stage_output's saturation before the hook")

calls = [(f, len(re.findall(r"\bstage_output\(", t))) for f, t in src.items()]
need(calls == [("cave.c", 2), ("cave53.c", 0), ("cave6.c", 0)] and "stage_output(in, d, gain, taper_k, theta_a)" in steer and
     0 < steer.find("d_limit(in);") < steer.find("stage_output("), f"D: callers of stage_output {calls}")
gate = body("cave.c", "stage_gate")
need("if (ST->cal_state != 1 || !g_ok(in)) return R_CAL_INVALID;" in gate and gate.count("return R_STEERING;") == 1 and
     gate.find("!g_ok(in)") < gate.find("return R_STEERING;"), "D: stage_gate's R_STEERING without g_ok")
for f, fn in (("cave53.c", "fw_tick_body_v53"), ("cave.c", "fw_tick_body")):
  b = body(f, fn)
  need(len(re.findall(r"\bsteer\(in, theta_a\)", b)) == 1 and
       re.search(r"if \(reason != R_STEERING\) \{[^{}]*\} else \{[^}]*steer\(in, theta_a\);", b), f"D: {fn} runs steer outside R_STEERING")
need(sum(len(re.findall(r"\bsteer\(", t)) for t in src.values()) == 3 + len(re.findall(r"\bvoid steer\([^)]*\);", src["cave.c"])), "D: another caller of steer")

reg = {r["name"]: (r["org"], open(f"{out}/{r['file']}", "rb").read()) for r in json.load(open(f"{out}/regions.json"))["regions"]}
nm = {}
for f in ("cave.nm", "cave3.nm"):
  nm.update({l.split()[2]: int(l.split()[0], 16) for l in open(f"{out}/{f}") if len(l.split()) == 3 and l.split()[1] in "tT"})


def pool(addr):
  return [org + i for org, b in reg.values() for i in range(0, len(b) - 3, 4) if struct.unpack_from(">I", b, i)[0] == addr]


need(pool(nm["_mul_shr14_env"]) == [0x4DE68], f"D: mul_shr14_env named at {[hex(a) for a in pool(nm['_mul_shr14_env'])]}")
so_at, st0 = pool(nm["_stage_output"]), nm["_steer"]
st1 = min(a for a in nm.values() if st0 < a < 0x4F00C)
need(len(so_at) == 1 and st0 <= so_at[0] < st1, f"D: stage_output named at {[hex(a) for a in so_at]}, steer {st0:#x}..{st1:#x}")

print("hook gate: " + ("FAIL " + "; ".join(err) if err else
      f"|x| <= {x_max}, ginv <= {ginv_max}: |x| x ginv <= {x_max * ginv_max} < 2^32, one path in, dlim and ginv rewritten on it  PASS"))
sys.exit(bool(err))
PY
fi
exit $fail
