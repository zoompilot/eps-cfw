/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6 revision 2.5: the engage-seed routine's entry (spec engage_seed.py). Entered by `jsr/n @r11` at 0x48B3A (no
 * delay slot; literal 0x48C00 repointed here) with PR = 0x48B3C and GBR = 0xFFF85008, in place of the stock call of
 * 0x4B734. Saves PR, MACH, MACL and r11, calls 0x4B734 first exactly as stock did: jsr @r11 with r11 = 0x4B734,
 * so 0x4B734 sees every register the stock call site leaves (r11 = 0x4B734, as stock), apart from r15 lower by 16;
 * r11 is restored after it (it held this entry's address). Then calls
 * seed_tick(r14) with the speed word, restores, and returns to 0x48B3C. r8-r15 and GBR: 0x4B734 preserves r8-r14 and
 * GBR [read, spec]; seed_tick is a GCC callee (preserves r8-r14 and r15, never writes GBR, checked by
 * review/disasm). r0-r7 and T are free here (spec contract). Stack here: 16 bytes during the 0x4B734 call, 12 during
 * seed_tick's. Section .text.entry.seed at its entry address (gen/entries.py).
 */
#include "gen_consts.h"
	.section .text.entry.seed,"ax",@progbits
	.global seed_entry
	.type seed_entry,@function
seed_entry:
	sts.l	pr, @-r15
	sts.l	mach, @-r15
	sts.l	macl, @-r15
	mov.l	r11, @-r15
	mov.l	.Lstock, r11
	jsr	@r11		/* 0x4B734, su qualification: no arguments, result unused */
	nop
	mov.l	@r15+, r11
	mov.l	.Lseed, r1
	jsr	@r1
	mov	r14, r4		/* delay slot: r4 = the speed word */
	lds.l	@r15+, macl
	lds.l	@r15+, mach
	lds.l	@r15+, pr	/* PR = 0x48B3C again */
	rts
	nop
	.balign 4
.Lstock:	.long	SEED_HOOK_STOCK
.Lseed:	.long	_seed_tick
	.size seed_entry, . - seed_entry
