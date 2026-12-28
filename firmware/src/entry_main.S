/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6 trampoline: WP1's full shape (toolchain/cave/tramp_full.S), unchanged except that the two addresses come from
 * the generated header. Entered by `jsr @r3` at 0x49044 (hook literal 0x490CC repointed here) with PR = 0x49048 and
 * GBR = 0xFFF85008. Saves PR, MACH, MACL (stock is Renesas-ABI with MACL callee-saved; GCC treats MAC as
 * call-clobbered), calls angle_tick() (a GCC callee: preserves r8-r14 and r15, never writes GBR), restores, and
 * tail-jumps to lkas_output with r3 = 0x4A43A as stock leaves it. r0-r7 and T are free to clobber at this site.
 * Revision 3.2: also saves r13, sets it to STATE_BASE for the cave (cave.h st_base) and restores it.
 * Stack use here: 16 bytes (3.1: 12). Section .text.entry.main, placed at its entry address by gen_entries.ld (gen/entries.py).
 */
#include "gen_consts.h"
	.section .text.entry.main,"ax",@progbits
	.global cave_entry
	.type cave_entry,@function
cave_entry:
	sts.l	pr, @-r15
	sts.l	mach, @-r15
	sts.l	macl, @-r15
	mov.l	r13, @-r15	/* revision 3.2: r13 holds the state block's base inside the cave (cave.h st_base) */
	mov.l	.Lst, r13
	mov.l	.Ltick, r1
	jsr	@r1
	nop
	mov.l	@r15+, r13	/* stock's r13 again */
	lds.l	@r15+, macl
	lds.l	@r15+, mach
	lds.l	@r15+, pr	/* PR = 0x49048 again */
	mov.l	.Lout, r3
	jmp	@r3
	nop
	.balign 4
.Lout:	.long	LKAS_OUTPUT
.Ltick:	.long	_angle_tick
.Lst:	.long	STATE_BASE
	.size cave_entry, . - cave_entry
