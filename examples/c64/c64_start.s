; Called first thing in main: the BASIC and KERNAL ROMs mapped out ($01 = $35: RAM,
; with the I/O registers), so the program can read the RAM under them (c64.ld), and
; the VIC's raster interrupt the only one left on. Nothing uses the KERNAL after this.
; The RESTORE key's NMI, which can't be masked, now reads its vector from RAM: point
; it at an RTI. The raster interrupt itself is c64_irq, in bounce_c64.cpp.
;
; Not an .init section: the C runtime's own startup still calls the KERNAL after
; those (to pick the character set). Until main, the RAM under the KERNAL is only
; written (bss cleared, the multiply's tables filled), which reaches RAM anyway.

	.section .text.c64_take_over,"ax",@progbits
	.globl c64_take_over
c64_take_over:
	sei
	lda #$35
	sta $01
	lda #mos16lo(.Lrti)
	sta $fffa
	lda #mos16hi(.Lrti)
	sta $fffb
	lda #mos16lo(c64_irq)
	sta $fffe
	lda #mos16hi(c64_irq)
	sta $ffff
	lda #$7f		; the CIAs' interrupts off (the KERNAL's timer among them)
	sta $dc0d
	sta $dd0d
	lda $dc0d		; and any pending acknowledged
	lda $dd0d
	lda #251		; the raster interrupt at line 251, the bottom border's first
	sta $d012
	lda $d011
	and #$7f
	sta $d011
	lda #1
	sta $d019
	sta $d01a
	cli
	rts

; The raster interrupt, in the bottom border. It shows the frame it drew last once
; C64_REFRESHES_PER_FRAME refreshes have passed since the one before, then draws the
; next queued frame (bounce_c64.cpp's c64_frame) into the buffer off the screen: the
; lines of the frame two slots back (what that buffer shows) XORed again to erase
; them, its own XORed in, and the sprites' pixels that change copied. A buffer
; switched in the border is seen from the next frame's top, whole.
;
; draw_lines and memcpy use llvm-mos's caller-saved registers __rc2-__rc18: saved
; here, with __rc19/20 (the frame's address) and __rc21 (the copy at hand).

	.ifndef C64_REFRESHES_PER_FRAME
	C64_REFRESHES_PER_FRAME = 4
	.endif
	C64_QUEUE_SIZE = 16		; bounce_c64.cpp's queue_size
	C64_FRAME_N = 0
	C64_FRAME_LINES = 1
	C64_FRAME_PAGE = 17
	C64_FRAME_COPIES = 18
	C64_FRAME_COPY = 19		; to (2 bytes), from (2) each
	C64_FRAME_SHOW = 51		; the sprite registers (26), bank, $D018: copied to .Lshow
	C64_SHOW_BYTES = 28
	C64_SAVED = 20			; __rc2-__rc21

	.section .text.c64_irq,"ax",@progbits
	.globl c64_irq
c64_irq:
	pha
	txa
	pha
	tya
	pha
	lda $01
	pha
	lda #$35		; the I/O registers in (the program runs with them out)
	sta $01
	lda #1
	sta $d019		; acknowledged
	inc .Lsince
	bne 1f
	dec .Lsince		; held at 255
1:
	lda c64_pending
	bne 2f
	jmp .Ldraw
2:	lda .Lsince
	cmp #C64_REFRESHES_PER_FRAME
	bcs 9f
	jmp .Ldone		; drawn, not due yet
9:
	.irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
	lda .Lshow+\k
	sta $d000+\k
	.endr
	lda .Lshow+16
	sta $d010
	lda .Lshow+17
	sta $d017
	sta $d01d
	.irp k, 0, 1, 2, 3, 4, 5, 6, 7
	lda .Lshow+18+\k
	sta $d027+\k
	.endr
	lda $dd00
	and #$fc
	ora .Lshow+26
	sta $dd00
	lda .Lshow+27
	sta $d018
	lda #0
	sta .Lsince
	sta c64_pending

.Ldraw:
	lda c64_queue_head
	cmp c64_queue_tail
	bne 3f
	jmp .Ldone		; nothing queued
3:
	ldx #0
4:	lda mos8(__rc2),x
	pha
	inx
	cpx #C64_SAVED
	bne 4b
	lda #$34		; all RAM: bitmap A is under the I/O registers
	sta $01
	lda c64_queue_head	; erase: the lines of the frame two before
	sec
	sbc #2
	jsr .Llines
	lda c64_queue_head	; draw this frame's, leaving __rc19/20 at it
	jsr .Llines

	ldy #C64_FRAME_COPIES	; the sprites: memcpy(to, from, 63) each
	lda (__rc19),y
	beq 6f
	sta mos8(__rc21)
	ldy #C64_FRAME_COPY
5:	lda (__rc19),y
	sta mos8(__rc2)
	iny
	lda (__rc19),y
	sta mos8(__rc3)
	iny
	lda (__rc19),y
	sta mos8(__rc4)
	iny
	lda (__rc19),y
	sta mos8(__rc5)
	iny
	tya
	pha
	lda #63
	ldx #0
	jsr memcpy
	pla
	tay
	dec mos8(__rc21)
	bne 5b
6:
	ldy #C64_FRAME_SHOW + C64_SHOW_BYTES - 1	; what to show, kept for the switch
	ldx #C64_SHOW_BYTES - 1
7:	lda (__rc19),y
	sta .Lshow,x
	dey
	dex
	bpl 7b
	lda #1
	sta c64_pending
	inc c64_queue_head

	ldx #C64_SAVED - 1
8:	pla
	sta mos8(__rc2),x
	dex
	bpl 8b

.Ldone:
	pla
	sta $01
	pla
	tay
	pla
	tax
	pla
.Lrti:
	rti

; draw_lines(the lines, n, page) of queue slot A (mod C64_QUEUE_SIZE), the frame's
; address left in __rc19/20.
.Llines:
	and #C64_QUEUE_SIZE - 1
	asl
	tax
	lda c64_queue_at,x
	sta mos8(__rc19)
	clc
	adc #C64_FRAME_LINES
	sta mos8(__rc2)
	lda c64_queue_at+1,x
	sta mos8(__rc20)
	adc #0
	sta mos8(__rc3)
	ldy #C64_FRAME_PAGE
	lda (__rc19),y
	tax
	ldy #C64_FRAME_N
	lda (__rc19),y
	jmp draw_lines

	.section .bss.c64_irq_own,"aw",@nobits
.Lshow:
	.zero C64_SHOW_BYTES
.Lsince:
	.zero 1
