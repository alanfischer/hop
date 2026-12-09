| start.s — the program's entry, at offset 0 of its image. boot.s has loaded the
| image into a block of memory, relocated it and jumped here with
|   a0 the block, d0 its size, a1 a block of chip RAM for the screens, d1 its size,
|   a6 ExecBase,
| and the operating system stopped (Forbid and Disable). The stack goes at the top of
| the block; bss, which holds boot.s's relocation table until now, is cleared; then
| amiga_main(block, size, chip, chip size, ExecBase), which never returns.

	.section .text.start,"ax"
	.globl	_start
_start:
	lea	(%a0,%d0.l),%sp
	lea	__bss_start,%a2
	lea	_end,%a3
1:	cmp.l	%a3,%a2
	jcc	2f
	clr.l	(%a2)+
	jra	1b
2:	move.l	%a6,-(%sp)
	move.l	%d1,-(%sp)
	move.l	%a1,-(%sp)
	move.l	%d0,-(%sp)
	move.l	%a0,-(%sp)
	jsr	amiga_main
3:	jra	3b

| get_vbr(ExecBase): where the exception vectors are. A 68010 or later has a vector base
| register, readable only in supervisor mode, so exec's Supervisor() runs the movec; 0
| on a 68000 (AttnFlags' low byte: no 68010 or later).
	.text
	.globl	get_vbr
get_vbr:
	move.l	4(%sp),%a0
	moveq	#0,%d0
	tst.b	297(%a0)
	jeq	1f
	movem.l	%a5-%a6,-(%sp)
	move.l	%a0,%a6
	lea	2f(%pc),%a5
	jsr	-30(%a6)		| Supervisor
	movem.l	(%sp)+,%a5-%a6
1:	rts
2:	movec	%vbr,%d0
	rte

| blit_irq: level 3's interrupt, which only the blitter raises here (INTENA has nothing
| else of level 3 on). Acknowledges it (twice: once can be too early on a fast CPU) and
| starts the queue's next blit (bounce_amiga.cpp's blit_next), saving the registers a C
| function may change.
	.globl	blit_irq
blit_irq:
	movem.l	%d0-%d1/%a0-%a1,-(%sp)
	move.w	#0x0040,0xdff09c
	move.w	#0x0040,0xdff09c
	jsr	blit_next
	movem.l	(%sp)+,%d0-%d1/%a0-%a1
	rte

	.section .note.GNU-stack,"",@progbits
