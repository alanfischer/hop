; Called first thing in main: the BASIC and KERNAL ROMs mapped out ($01 = $35: RAM,
; with the I/O registers), so the program can read the RAM under them (c64.ld), and
; the VIC's raster interrupt the only one left on. Nothing uses the KERNAL after this.
; The RESTORE key's NMI, which can't be masked, now reads its vector from RAM: point
; it at an RTI.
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
	lda #mos16lo(.Lirq)
	sta $fffe
	lda #mos16hi(.Lirq)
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

; The raster interrupt: shows the buffer c64_flip asks for, if any, then clears it.
; Switched in the bottom border, a new buffer is seen from the next frame's top, whole,
; with its sprites where that frame has them. c64_flip_bank: $DD00's bank bits;
; c64_flip_d018: $D018; c64_flip_sprites: $D000-$D00F, $D010, $D017 = $D01D, and the
; colours $D027-$D02E (as c64r::sprite_regs).
.Lirq:
	pha
	lda $01
	pha
	lda #$35		; the I/O registers in (the program runs with them out)
	sta $01
	lda #1
	sta $d019		; acknowledged
	lda c64_flip
	bne .Lirq_flip
	jmp .Lirq_done
.Lirq_flip:
	.irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
	lda c64_flip_sprites+\k
	sta $d000+\k
	.endr
	lda c64_flip_sprites+16
	sta $d010
	lda c64_flip_sprites+17
	sta $d017
	sta $d01d
	.irp k, 0, 1, 2, 3, 4, 5, 6, 7
	lda c64_flip_sprites+18+\k
	sta $d027+\k
	.endr
	lda $dd00
	and #$fc
	ora c64_flip_bank
	sta $dd00
	lda c64_flip_d018
	sta $d018
	lda #0
	sta c64_flip
.Lirq_done:
	pla
	sta $01
	pla
.Lrti:
	rti

	.section .bss.c64_flip,"aw",@nobits
	.globl c64_flip, c64_flip_bank, c64_flip_d018, c64_flip_sprites
c64_flip_sprites:
	.zero 26
c64_flip:
	.zero 1
c64_flip_bank:
	.zero 1
c64_flip_d018:
	.zero 1
