"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6: the cave's entry points, one table read by every tool (gen_consts.py writes the linker placement and the build
checks from it, mk_image.py repoints each hook literal, emu/cavemu.py enters each one the way its hook does).

Each entry is a separate routine with its own section, its own fixed address in the cave, its own hook literal in
the stock image and its own C function. Entries share nothing at run time except what their spec says they share.

Revision 2.5 has two entries: "main" (the angle cave at the lkas_output hook, literal 0x490CC) and "seed" (the
engage-seed routine, spec engage_seed.py, at the literal 0x48C00 that the jsr/n @r11 at 0x48B3A reads).

Fields:
  name            short name, used in section and file names
  symbol          the assembly entry label (tramp*.S); the hook literal is repointed to its address
  section         its own input section; the linker places it at org, nothing else goes there
  org             fixed entry address (CAVE_START + k * ENTRY_STRIDE)
  hook_site       the stock jsr that reaches the entry through the literal
  hook_literal    the literal repointed from stock_target to org
  stock_target    the literal's stock value (asserted unique in the image before patching)
  kind            "tail_jump": the entry jumps to stock_target when done (r3 = stock_target, PR untouched)
                  "call_return": the entry calls stock_target itself, then returns with rts (PR restored)
  pr              PR on arrival (the return address of the hook's jsr)
  gbr             GBR on arrival; must be preserved
  preserve        registers the caller relies on after the entry returns
  c_entry         the C function the trampoline calls
  stock_writes    stock RAM the entry may write: (address, bytes), beyond its own state block and stack. The TX buffers
                  and whatever can_transmit writes are listed for main because tx_send hands frames to it.
"""

ENTRY_STRIDE = 0x40


def entries(C):
  """The built entries, in address order. C = the spec's consts module."""
  main = {
    "name": "main", "symbol": "cave_entry", "section": ".text.entry.main", "org": C.CAVE_START,
    "hook_site": 0x49044, "hook_literal": C.HOOK_LITERAL, "stock_target": C.LKAS_OUTPUT, "kind": "tail_jump",
    "pr": 0x49048, "gbr": 0xFFF85008, "preserve": "r8-r15 GBR PR MACH MACL; r3 = 0x4A43A at the tail jump",
    "c_entry": "angle_tick", "state": (C.STATE_BASE, C.STATE_SIZE),
    "stock_writes": sorted(C.ALLOWED_STOCK_WRITES.items()) + [(0xFFF8AB20, 16)],
  }
  seed = {
    "name": "seed", "symbol": "seed_entry", "section": ".text.entry.seed", "org": C.CAVE_START + ENTRY_STRIDE,
    "hook_site": C.SEED_CALL_SITE,      # jsr/n @r11: no delay slot, PR = 0x48B3C
    "hook_literal": C.SEED_HOOK_LITERAL, "stock_target": C.SEED_HOOK_STOCK, "kind": "call_return",
    "pr": C.SEED_CALL_SITE + 2, "gbr": 0xFFF85008,
    "preserve": "r8-r15 GBR PR MACH MACL (r14 = the speed word the state machine receives at 0x48C3A)",
    "c_entry": "seed_tick", "state": (C.SEED_BASE, C.SEED_SIZE),
    "stock_writes": sorted(C.ALLOWED_SEED_STOCK_WRITES.items()),
  }
  out = [main, seed]
  for k, e in enumerate(out):
    assert e["org"] == C.CAVE_START + k * ENTRY_STRIDE, e["name"]
  return out
