/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * The entry from stock into angle_tick(), at 0x4BB00 (region 1, see cave.h).
 *
 * Stock runs `jsr @r3` at 0x49044 to call lkas_output (0x4A43A), with the address loaded from the literal at 0x490CC.
 * That literal names this code instead. It calls angle_tick() and then jumps to lkas_output with r3 = 0x4A43A, as if
 * stock had called it directly. PR is 0x49048 and GBR 0xFFF85008 on arrival; both are the same at the jump.
 *
 * Saved here: PR, MACH and MACL (stock's compiler expects a called function to keep MACL, GCC does not keep it), and
 * r13, which holds STATE_BASE in our code. GCC's code keeps r8-r12, r14 and r15 and never writes GBR. r0-r7 and T are
 * free at this place in stock. Uses 16 bytes of stack.
 */
#include "gen_consts.h"
	.section .text.entry.main,"ax",@progbits
	.global cave_entry
	.type cave_entry,@function
cave_entry:
	sts.l	pr, @-r15
	sts.l	mach, @-r15
	sts.l	macl, @-r15
	mov.l	r13, @-r15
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
