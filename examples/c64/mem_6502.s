; memcpy and __memset (what llvm-mos lowers memset to) for the 6502, taking the place
; of the SDK's weak ones. Nearly every call here is small: the compiler copies and
; zeroes 12-byte vectors and arrays of three fixed12s this way, in the middle of the
; sweeps. The SDK's loops count 16 bits and step their pointers a byte at a time,
; ~35 cycles a byte; these count down Y from the end, 11 a byte (16 copying), for up
; to 128 bytes, and take whole pages first for more.
;
;   void * memcpy(void * dest, const void * src, size_t n)
;       dest __rc2/3 (kept: it's returned), src __rc4/5, n A (low) X (high)
;   void __memset(char * ptr, char value, size_t n)
;       ptr __rc2/3, value A, n X (low) __rc4 (high)

	.section .text.memcpy,"ax",@progbits
	.globl memcpy
memcpy:
	cpx #0
	bne .Lcpy_long
	cmp #129
	bcs .Lcpy_long
	tay
	beq .Lcpy_done
	dey
.Lcpy_loop:
	lda (__rc4),y
	sta (__rc2),y
	dey
	bpl .Lcpy_loop
.Lcpy_done:
	rts
.Lcpy_long:			; 129 bytes or more: X whole pages, then the rest
	sta mos8(__rc8)
	lda mos8(__rc2)
	sta mos8(__rc6)
	lda mos8(__rc3)
	sta mos8(__rc7)
	ldy #0
	cpx #0
	beq .Lcpy_rest
.Lcpy_page:
	lda (__rc4),y
	sta (__rc6),y
	iny
	bne .Lcpy_page
	inc mos8(__rc5)
	inc mos8(__rc7)
	dex
	bne .Lcpy_page
.Lcpy_rest:
	ldy mos8(__rc8)
	beq .Lcpy_done
.Lcpy_rest_loop:
	dey
	lda (__rc4),y
	sta (__rc6),y
	cpy #0
	bne .Lcpy_rest_loop
	rts

	.section .text.__memset,"ax",@progbits
	.globl __memset
__memset:
	ldy mos8(__rc4)
	bne .Lset_long
	cpx #129
	bcs .Lset_long
	stx mos8(__rc5)
	ldy mos8(__rc5)
	beq .Lset_done
	dey
.Lset_loop:
	sta (__rc2),y
	dey
	bpl .Lset_loop
.Lset_done:
	rts
.Lset_long:			; 129 bytes or more: __rc4 whole pages, then the rest
	stx mos8(__rc5)
	ldx mos8(__rc4)
	beq .Lset_rest
	ldy #0
.Lset_page:
	sta (__rc2),y
	iny
	bne .Lset_page
	inc mos8(__rc3)
	dex
	bne .Lset_page
.Lset_rest:
	ldy mos8(__rc5)
	beq .Lset_done
.Lset_rest_loop:
	dey
	sta (__rc2),y
	cpy #0
	bne .Lset_rest_loop
	rts
