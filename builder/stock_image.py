"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What the builder knows about the stock image: the places it may change, the places it must never change, and the words
that look like references into our areas but are not.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware"))
import cave_regions as CR  # noqa: E402
import limit_tables as LT  # noqa: E402
import sh2a_scan as S  # noqa: E402
from check_log import BuildError  # noqa: E402

STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
SIZE = 0x60000
BOOT_END = 0x8000

# ---- places the builder changes ----------------------------------------------------------------------------------
# Checks 2.0 to 2.14 compare these with the spec and with the bytes of the stock image.
HOOK_LIT = 0x490CC                 # the literal of `mov.l @(0x490CC,pc),r3` at 0x49042, called by `jsr @r3` at 0x49044
HOOK_INSN, HOOK_INSN_BYTES = 0x49042, bytes.fromhex("d322430b")
LKAS_OUTPUT = 0x0004A43A           # the stock function the main hook literal names
SEED_INSN_BYTES = bytes.fromhex("db314b4b")          # 0x48B38 `mov.l @(0x48c00,pc),r11`, 0x48B3A `jsr/n @r11`
SWID_AT, SWID_OLD, SWID_NEW = 0x37ED7, 0x2D, 0x2B    # software ID: the immediate of `mov #0x2d,r2` at 0x37ED6
F188_HANDLER, F188_DID_REC = 0x37ED0, 0x43334        # the handler of data identifier F188, and its table record
# The transmit ID table: literal 0x38DB8 names 0x42C74, read only by `mov.w @(r0,r2),r13` at 0x38C44. It holds ID << 2
# of each message handle. The spec changes one entry (consts.TX_ID_SITE).
TXID_LIT, TXID_TABLE, TXID_READER = 0x38DB8, 0x42C74, 0x38C44
CAVE_GAP_LO, INIT_BYTE = 0x4BAB1, 0x4BAB0            # one byte of stock init data (0x00); erased flash follows it
CAVE_FLASH_END = 0x50000
TAIL_SECTION, TAIL_FUNCTION = ".text1t", "stage_clamp_v6"   # region 1's tail: one function, at cave_regions.R1T_ORG
RAM_BLOCK = (0xFFF85D00, 0xFFF86000)                 # the RAM the patch owns

# ---- words that look like references ------------------------------------------------------------------------------
# The only aligned words of the stock image whose value falls in the cave flash or in our RAM. None is a pointer.
PINNED_WORDS = {
  0x05ADC: (0x0004FFFF, "boot block memory table 0x5AA0, entry 7: end address of an erase range"),
  0x42FEC: (0x0004F000, "record table: the 16-bit pair (0x0004, 0xF000). By value it falls near or inside the "
                        "calibration block"),
  0x43888: (0x0004BAB1, "section-copy table 0x43860: end of the one-byte init-data section 0x4BAB0"),
}
# Decoding every halfword as if it were code also finds these. No instruction starts at any of them: they are halves of
# neighbouring data words. Any other hit refuses the build.
PINNED_NONREFS = {
  ("word2", 0x08896): (0x0004D401, "literal pool 0x8894 = 0x00010004, low half, and the instruction after it (d401)"),
  ("word2", 0x43326): (0x0004FC50, "identifier table: low half of 0xF1660004 and high half of 0xFC500000"),
  ("word2", 0x433C6): (0x0004FC40, "identifier table: low half of 0xFE010004 and high half of 0xFC400000"),
  ("movi20", 0x2DD86): (0x0004FFF8, "data table 0x2DD60 (pointer words 0x00050240, 0xFFF84898): not code"),
  ("movi20", 0x2F17A): (0x0004FFF8, "data table 0x2F160 (the same pointer words): not code"),
  ("branch", 0x4B9A2): (0x0004BAFA, "literal pool word 0x4B9A0 = 0xFFF8A0AA: its low half A0AA is not a `bra`"),
}

# ---- places that must stay stock ----------------------------------------------------------------------------------
_PROTECTED = [
  (0x00000, 0x08000, "boot block"),
  (0x4BAB0, 0x4BB00, "init-data byte 0x4BAB0 and erased gap 0x4BAB1-0x4BAFF"),
  (0x55108, 0x55109, "switch that turns the monitor off (stock 0x00: monitor on)"),
  (0x56620, 0x56624, "slew limit (primary)"), (0x1D110, 0x1D114, "slew limit (monitor)"),
  (0x56654, 0x56658, "pre-slew cap (primary)"), (0x1D108, 0x1D10C, "pre-slew cap (monitor)"),
  (0x4A71E, 0x4A722, "lkas_output clamp immediate -0x8A0"), (0x4A728, 0x4A72C, "lkas_output clamp immediate -0x8A0"),
  (0x4A734, 0x4A738, "lkas_output clamp immediate +0x8A0"), (0x4A73C, 0x4A740, "lkas_output clamp immediate +0x8A0"),
  (0x1D41E, 0x1D422, "monitor clamp immediate"), (0x1D426, 0x1D42A, "monitor clamp immediate"),
  (0x1D438, 0x1D43C, "monitor clamp immediate"), (0x1D446, 0x1D44A, "monitor clamp immediate"),
  (0x56438, 0x56440, "re-arm hold, driver override threshold and ticks"), (0x5661A, 0x56620, "fade decay and ramp"),
  (0x49042, 0x49046, "main hook instructions mov.l, jsr"),
  (0x48B38, 0x48B3C, "engage hook instructions mov.l, jsr/n"),
  (0x05ADC, 0x05AE0, "pinned word 0x5ADC"), (0x42FEC, 0x42FF0, "pinned word 0x42FEC"),
  (0x43888, 0x4388C, "pinned word 0x43888"),
  (0x0C000, 0x0C002, "validity key 0xC000"), (0x5FFFE, 0x60000, "validity key complement 0x5FFFE"),
  (0x5FF82, 0x5FFFE, "bytes after the sum word"),
  (0x5B124, 0x5B1CC, "self-test pointer table, which ends on the byte before region 2's run"),
  (0x5C000, 0x5C004, "first stock code after region 2's run"),
]


def protected_ranges(variant, r3_org):
  """[(start, end, what)] that must be stock in the output, whatever else the build does (the check that every changed
  byte belongs to a declared site covers them too).
  Variant K keeps both stock limit tables. Variant R writes a table of its own in both places; checks 7.10, 7.17, 7.20a
  and 7.20c hold what it writes there byte for byte."""
  assert variant in ("K", "R"), variant
  out = list(_PROTECTED)
  if variant == "K":
    out += [(LT.APP_AXIS, LT.APP_VALS, "limit table axis 0x5665A"),
            (LT.APP_VALS, LT.APP_END, "limit table values 0x5666C"),
            (LT.MON_AXIS, LT.MON_VALS, "monitor limit table axis 0x1D11A"),
            (LT.MON_VALS, LT.MON_END, "monitor limit table values 0x1D12C")]
  for region, guards in ((2, CR.GUARDS), (3, CR.guards3(r3_org))):
    for (lo, hi), where in zip(guards, ("before", "after")):
      out.append((lo, hi, f"erased guard {lo:#x}-{hi - 1:#x} {where} region {region}"))
  return out


# ---- software ID string -------------------------------------------------------------------------------------------
def f188_string(img):
  """The answer to data identifier F188. The handler builds it from immediates in straight-line code: run that code."""
  reg, buf, length, a = {4: "CTX"}, {}, None, F188_HANDLER
  for _ in range(200):
    h = S.u16(img, a)
    n4, N, M, d = h >> 12, (h >> 8) & 0xF, (h >> 4) & 0xF, h & 0xF
    if n4 == 0xE:                                                 # mov #imm,Rn
      reg[N] = S.sx(h & 0xFF, 8) & 0xFF
    elif n4 == 5 and M == 4 and reg.get(4) == "CTX" and d == 2:   # mov.l @(8,r4),Rn: response buffer pointer
      reg[N] = ("BUF", 0)
    elif n4 == 6 and d == 3:                                      # mov Rm,Rn
      reg[N] = reg.get(M)
    elif n4 == 2 and d == 0 and isinstance(reg.get(N), tuple):    # mov.b Rm,@Rn
      buf[reg[N][1]] = reg[M]
    elif h >> 8 == 0x80 and isinstance(reg.get(M), tuple):        # mov.b R0,@(d,Rn)
      buf[reg[M][1] + d] = reg[0]
    elif n4 == 3 and d == 1:                                      # 32-bit mov.b Rm,@(disp12,Rn)
      h2 = S.u16(img, a + 2)
      if h2 >> 12 != 0 or not isinstance(reg.get(N), tuple):
        raise BuildError(f"F188 handler: unexpected 32-bit instruction at {a:#x}")
      buf[reg[N][1] + (h2 & 0xFFF)] = reg[M]
      a += 4
      continue
    elif h >> 8 == 0x81 and reg.get(M) == "CTX":                  # mov.w R0,@(d,r4): response length
      length = reg[0]
      if 2 * d != 0xC:
        raise BuildError("F188 handler: length store not at +0xC")
    elif n4 == 0xD:                                               # mov.l @(disp,PC),Rn
      reg[N] = ("LIT", S.u32(img, (a & ~3) + 4 + 4 * (h & 0xFF)))
    elif n4 == 4 and (h & 0xFF) == 0x2B:                          # jmp @Rn: the end (its delay slot is a nop)
      break
    elif h == 0x0009:
      pass
    else:
      raise BuildError(f"F188 handler: unexpected instruction {h:#06x} at {a:#x}")
    a += 2
  else:
    raise BuildError("F188 handler did not end")
  if length is None or sorted(buf) != list(range(length)) or any(not isinstance(v, int) for v in buf.values()):
    raise BuildError("F188 handler: response not fully built from immediates")
  return bytes(buf[i] for i in range(length))
