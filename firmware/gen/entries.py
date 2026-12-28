"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The two places where stock's code enters ours. gen_consts.py writes the linker placement from this table, the build
checks the addresses, the image builder changes the hook words, and the emulator enters each routine as its hook does.

  main  stock's LKAS output, called every 4 ms, goes through the word at 0x490CC. That word names our main entry, which
        ends by jumping to the stock function (0x4A43A).
  seed  the state machine that decides whether steering may start calls a debounce function through the word at 0x48C00.
        That word names our second entry, which calls the stock function first and then returns (engage_seed.c).

Each entry has its own section, a fixed address and its own C function. They share no state.
"""

ENTRY_STRIDE = 0x40       # distance between the entries


def entries(C):
  """The entries in address order. C is the spec's consts module. The fields:

  name          used in section and file names
  symbol        label in entry_*.S; the hook word is changed to its address
  section       the entry's own input section; the linker puts it at org
  org           fixed address of the entry
  hook_site     the stock jsr that gets here through the hook word
  hook_literal  address of the hook word
  stock_target  what the hook word names in the stock image
  kind          tail_jump: ends with a jump to stock_target, and stock's return address (PR) is untouched
                call_return: calls stock_target itself and returns with rts
  pr, gbr       return address and GBR on arrival; both have to be the same on the way out
  preserve      the registers that the caller needs after the call
  c_entry       the C function that the entry calls
  state         (address, size) of the entry's own RAM
  stock_writes  the stock RAM it may write, as (address, bytes). For main this includes the CAN send buffers and
                what stock's can_transmit writes, because our frames go out through it.
  """
  main = {
    "name": "main", "symbol": "cave_entry", "section": ".text.entry.main", "org": C.CAVE_START,
    "hook_site": 0x49044, "hook_literal": C.HOOK_LITERAL, "stock_target": C.LKAS_OUTPUT, "kind": "tail_jump",
    "pr": 0x49048, "gbr": 0xFFF85008, "preserve": "r8-r15 GBR PR MACH MACL; r3 = 0x4A43A at the jump",
    "c_entry": "angle_tick", "state": (C.STATE_BASE, C.STATE_SIZE),
    "stock_writes": sorted(C.ALLOWED_STOCK_WRITES.items()) + [(0xFFF8AB20, 16)],
  }
  seed = {
    "name": "seed", "symbol": "seed_entry", "section": ".text.entry.seed", "org": C.CAVE_START + ENTRY_STRIDE,
    "hook_site": C.SEED_CALL_SITE,      # jsr/n @r11 has no delay slot, so PR is the next instruction
    "hook_literal": C.SEED_HOOK_LITERAL, "stock_target": C.SEED_HOOK_STOCK, "kind": "call_return",
    "pr": C.SEED_CALL_SITE + 2, "gbr": 0xFFF85008,
    "preserve": "r8-r15 GBR PR MACH MACL (r14 is the speed word that the state machine passes on at 0x48C3A)",
    "c_entry": "seed_tick", "state": (C.SEED_BASE, C.SEED_SIZE),
    "stock_writes": sorted(C.ALLOWED_SEED_STOCK_WRITES.items()),
  }
  out = [main, seed]
  for k, e in enumerate(out):
    assert e["org"] == C.CAVE_START + k * ENTRY_STRIDE, e["name"]
  return out
