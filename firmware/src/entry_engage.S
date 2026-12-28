/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * The entry from stock into seed_tick() of engage_seed.c, at 0x4BB40 (region 1, see cave.h).
 *
 * Stock runs `jsr/n @r11` at 0x48B3A to call its function 0x4B734, with the address loaded from the literal at 0x48C00.
 * That literal names this code instead. It first calls 0x4B734 as stock would have done, with every register as stock
 * left it (r11 = 0x4B734; only r15 is 16 lower). Then it calls seed_tick(r14), where r14 is the speed word that stock's
 * state machine gets next, and returns to 0x48B3C. GBR is 0xFFF85008.
 *
 * Saved here: PR, MACH, MACL and r11. 0x4B734 and GCC's code keep r8-r14 and GBR. r0-r7 and T are free at this place in
 * stock. Uses 16 bytes of stack during the first call and 12 during the second.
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
	jsr	@r11		/* 0x4B734: no arguments, its result is not used */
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
