; Called first thing in main: interrupts off for good, and the BASIC and KERNAL ROMs
; mapped out ($01 = $35: RAM, with the I/O registers), so the program can read the RAM
; under them (c64.ld). Nothing uses the KERNAL after this. The RESTORE key's NMI,
; which can't be masked, now reads its vector from RAM: point it at an RTI.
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
	rts
.Lrti:
	rti
