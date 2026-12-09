| boot.s — the disk's boot block. Kickstart runs it from offset 12 with a6 ExecBase and
| a1 trackdisk's I/O request. It asks exec for the program's memory (any kind, so fast
| RAM where there is some) and for chip RAM for the screens, reads the image from the
| disk after the boot block, adds the load address to every longword the relocation
| table names, stops the operating system and jumps to the image (start.s). mkadf.py
| fills in the four longwords at the end.

	.text
	.globl	boot
boot:
	.ascii	"DOS"
	.byte	0
	.long	0			| checksum (mkadf.py)
	.long	880			| root block
	move.l	%a1,%a5
	move.l	memsize(%pc),%d0
	move.l	#0x10001,%d1		| MEMF_PUBLIC | MEMF_CLEAR
	jsr	-198(%a6)		| AllocMem
	move.w	#0x0f00,%d7		| red: no memory for the program
	tst.l	%d0
	jeq	fail
	move.l	%d0,%a4
	move.l	#CHIPSIZE,%d0
	move.l	#0x10003,%d1		| MEMF_PUBLIC | MEMF_CHIP | MEMF_CLEAR
	jsr	-198(%a6)
	move.w	#0x0f0f,%d7		| magenta: no chip RAM for the screens
	tst.l	%d0
	jeq	fail
	move.l	%d0,%a3

	| One cylinder (22 sectors) a DoIO: AROS's trackdisk hangs on one long read.
	move.l	loadsize(%pc),%d6	| bytes left
	move.l	%a4,%d5			| where the next ones go
	move.l	#1024,%d4		| and where they come from: after the boot block
	move.w	#0x000f,%d7		| blue: the disk couldn't be read
3:	move.l	#11264,%d3
	cmp.l	%d3,%d6
	jcc	4f
	move.l	%d6,%d3
4:	move.w	#2,28(%a5)		| CMD_READ
	move.l	%d3,36(%a5)		| io_Length
	move.l	%d5,40(%a5)		| io_Data
	move.l	%d4,44(%a5)		| io_Offset
	move.l	%a5,%a1
	jsr	-456(%a6)		| DoIO
	tst.b	31(%a5)			| io_Error
	jne	fail
	add.l	%d3,%d5
	add.l	%d3,%d4
	sub.l	%d3,%d6
	jne	3b
	move.w	#9,28(%a5)		| TD_MOTOR off
	clr.l	36(%a5)
	move.l	%a5,%a1
	jsr	-456(%a6)

	move.l	%a4,%a0
	add.l	reloff(%pc),%a0
	move.l	nreloc(%pc),%d2
	move.l	%a4,%d1
	jra	2f
1:	move.l	(%a0)+,%d0
	add.l	%d1,(%a4,%d0.l)
2:	subq.l	#1,%d2
	jcc	1b

	jsr	-636(%a6)		| CacheClearU: the code just changed
	jsr	-132(%a6)		| Forbid
	jsr	-120(%a6)		| Disable
	move.l	%a4,%a0
	move.l	memsize(%pc),%d0
	move.l	%a3,%a1
	move.l	#CHIPSIZE,%d1
	jmp	(%a4)

fail:	jsr	-120(%a6)		| Disable
	move.w	#0x7fff,0xdff096	| all DMA off: just the background colour
1:	move.w	%d7,0xdff180
	jra	1b

	.equ	CHIPSIZE, 81920
	.align	2
	.globl	memsize, loadsize, reloff, nreloc
memsize:	.long	0		| the program's block: image, bss, heap, stack
loadsize:	.long	0		| bytes to read: image and relocation table, whole sectors
reloff:		.long	0		| where the table starts in them
nreloc:		.long	0		| its entries
