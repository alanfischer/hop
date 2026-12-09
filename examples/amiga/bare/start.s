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

	.section .note.GNU-stack,"",@progbits
