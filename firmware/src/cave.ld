/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Linker script of region 1 (cave.h). gen/gen_consts.py writes the addresses from the spec to gen_layout.ld:
 *   0x4BAB0            a stock byte (0x00); 0x4BAB1..0x4BAFF stays erased
 *   CAVE_CODE_ORG ..   the two entries, each at its fixed address (gen_entries.ld), then .text and .rodata
 *   CAVE_CAL_ORG ..    the calibration block. The image builder writes it, not the linker; the code ends before it.
 * There may be no .data, .bss or COMMON: nothing would initialise them. The state lives at fixed addresses.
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

  /* collected only so that their size can be asserted to be zero */
  .data_forbidden 0xFFF85D00 (NOLOAD) :
  {
    *(.data .data.* .sdata .sdata.* .got .got.* .ctors .dtors .init_array .fini_array)
  }
  .bss_forbidden 0xFFF85E00 (NOLOAD)  : { *(.bss .bss.* .sbss .sbss.* COMMON) }

  /DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame) *(.debug*) }
}

ASSERT(SIZEOF(.data_forbidden) == 0,
       "cave: .data/.got/.ctors present (initialised RAM is forbidden; use fixed addresses)")
ASSERT(SIZEOF(.bss_forbidden) == 0,
       "cave: .bss/COMMON present (zeroed RAM is forbidden; use fixed addresses)")
ASSERT(cave_entry == 0x4BB00, "cave: trampoline must be the first thing at 0x4BB00")
/* gen_layout.ld asserts the address of each entry */
ASSERT(cave_entry == CAVE_CODE_ORG, "cave: trampoline not at CAVE_CODE_ORG")
ASSERT(ADDR(.rodata) + SIZEOF(.rodata) <= CAVE_CAL_ORG, "cave: code/rodata overlap the calibration block")
