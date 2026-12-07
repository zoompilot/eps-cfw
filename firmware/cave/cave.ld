/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6 linker script for the KSD5 cave (from WP1's toolchain/cave/cave.ld). Addresses come from gen_layout.ld
 * (generated from spec/consts.py):
 *   0x4BAB0           stock one-byte init-data section (0x00); 0x4BAB1-0x4BAFF stays erased
 *   CAVE_CODE_ORG ..  CODE: the entry sections first, each at its fixed address (gen_entries.ld, generated from
 *                     gen/entries.py: .text.entry.main at 0x4BB00; revision 2.5 adds .text.entry.engage at
 *                     0x4BB40), then .text and .rodata
 *   CAVE_CAL_ORG ..   CAL: calibration block (consts.CAL_ADDR), written by the image builder from serialise_cal,
 *                     not by the linker; the code must end before it.
 * No .data/.bss/COMMON: cave state lives at fixed RAM 0xFFF85D00-0xFFF85FFF through pointers.
 */
OUTPUT_FORMAT("elf32-sh")
OUTPUT_ARCH(sh)
ENTRY(cave_entry)

INCLUDE gen_layout.ld

SECTIONS
{
  .text CAVE_CODE_ORG :
  {
    INCLUDE gen_entries.ld
    *(.text .text.*)
  } > CODE

  .rodata ALIGN(4) :
  {
    *(.rodata .rodata.*)
  } > CODE

  /* collected only so their size can be asserted to be zero */
  .data_forbidden 0xFFF85D00 (NOLOAD) : { *(.data .data.* .sdata .sdata.* .got .got.* .ctors .dtors .init_array .fini_array) }
  .bss_forbidden 0xFFF85E00 (NOLOAD)  : { *(.bss .bss.* .sbss .sbss.* COMMON) }

  /DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame) *(.debug*) }
}

ASSERT(SIZEOF(.data_forbidden) == 0, "cave: .data/.got/.ctors present (initialised RAM is forbidden; use fixed addresses)")
ASSERT(SIZEOF(.bss_forbidden) == 0, "cave: .bss/COMMON present (zeroed RAM is forbidden; use fixed addresses)")
ASSERT(cave_entry == 0x4BB00, "cave: trampoline must be the first thing at 0x4BB00")
/* every entry's own address is asserted in gen_layout.ld */
ASSERT(cave_entry == CAVE_CODE_ORG, "cave: trampoline not at CAVE_CODE_ORG")
ASSERT(ADDR(.rodata) + SIZEOF(.rodata) <= CAVE_CAL_ORG, "cave: code/rodata overlap the calibration block")
