; fixed8 arithmetic for the 6502: multiply, divide and square root, each giving the
; same bits as hop's own (hop::fixed8::mul_raw, div_raw, scalar_traits<fixed8>::sqrt;
; see fast_fixed8.h). All three take and return 16-bit raw values:
;
;   int16_t fast_mul8_6502(int16_t a, int16_t b)   a: A, X   b: __rc2, __rc3
;   int16_t fast_div8_6502(int16_t a, int16_t b)   result: A, X (low byte first)
;   int16_t fast_sqrt8_6502(int16_t raw)
;   Each clobbers __rc2 .. __rc14 and Y, all caller-saved.
;
; The multiply uses fast_fixed12_6502.s's 8x8 quarter-square product (fm_mul8) and its
; tables: link that in too.

; ---------------------------------------------------------------------------------
; fast_mul8_6502: a*b / 2^8, rounded to nearest (ties toward +inf), wrapped to 16 bits.
;
; The product of the magnitudes from up to four 8x8 products: |a*b| = c0 + c1*2^8 +
; c2*2^16, c0 = a0*b0, c1 = a0*b1 + a1*b0, c2 = a1*b1. Rounded, |a*b| / 2^8 is
; (c0 + 128) / 2^8 + c1 + c2 * 2^8 (127, not 128, for a negative product: ties go
; toward +inf, down in magnitude), and only its low 16 bits are kept: c2's high byte
; and c1's 17th bit fall off the top. Then the sign.
	.section .text.fast_mul8_6502,"ax",@progbits
	.globl fast_mul8_6502
.Lm_zero:
	lda #0
	tax
	rts
.Lm_ret_a:
	lda mos8(__rc4)
	ldx mos8(__rc5)
	rts
.Lm_ret_b:
	lda mos8(__rc2)
	ldx mos8(__rc3)
	rts
.Lm_ret_neg_a:
	sec
	lda #0
	sbc mos8(__rc4)
	tay
	lda #0
	sbc mos8(__rc5)
	tax
	tya
	rts
.Lm_ret_neg_b:
	sec
	lda #0
	sbc mos8(__rc2)
	tay
	lda #0
	sbc mos8(__rc3)
	tax
	tya
	rts
fast_mul8_6502:
	sta mos8(__rc4)		; a
	stx mos8(__rc5)
; Zero operands are common (axis-aligned normals, gravity along z): 0 at once.
	ora mos8(__rc5)
	beq .Lm_zero
	lda mos8(__rc2)
	ora mos8(__rc3)
	beq .Lm_zero
; So is multiplying by exactly +1 or -1 (raw $0100 or $FF00; face normals are unit
; axes): the other operand, or its negation, exactly, rounding included.
	lda mos8(__rc2)
	bne .Lm_b_not_unit
	lda mos8(__rc3)
	cmp #$01
	beq .Lm_ret_a
	cmp #$ff
	beq .Lm_ret_neg_a
.Lm_b_not_unit:
	lda mos8(__rc4)
	bne .Lm_general
	lda mos8(__rc5)
	cmp #$01
	beq .Lm_ret_b
	cmp #$ff
	beq .Lm_ret_neg_b
.Lm_general:
	lda mos8(__rc5)
	eor mos8(__rc3)
	sta mos8(__rc8)		; the product's sign, in bit 7
	lda mos8(__rc5)		; |a|
	bpl .Lm_a_pos
	sec
	lda #0
	sbc mos8(__rc4)
	sta mos8(__rc4)
	lda #0
	sbc mos8(__rc5)
	sta mos8(__rc5)
.Lm_a_pos:
	lda mos8(__rc3)		; |b|
	bpl .Lm_b_pos
	sec
	lda #0
	sbc mos8(__rc2)
	sta mos8(__rc2)
	lda #0
	sbc mos8(__rc3)
	sta mos8(__rc3)
.Lm_b_pos:
	lda #0
	sta mos8(__rc6)		; c0, low and high
	sta mos8(__rc7)
	sta mos8(__rc9)		; c1, low and high
	sta mos8(__rc10)
	sta mos8(__rc11)	; c2's low byte
; a0 times b0 and b1
	lda mos8(__rc4)
	beq .Lm_a1
	jsr .Lm_patch
	ldy mos8(__rc2)
	jsr fm_mul8
	stx mos8(__rc6)
	sta mos8(__rc7)
	ldy mos8(__rc3)
	beq .Lm_a1
	jsr fm_mul8
	stx mos8(__rc9)
	sta mos8(__rc10)
; a1 times b0 (into c1) and b1 (c2's low byte)
.Lm_a1:
	lda mos8(__rc5)
	beq .Lm_sum
	jsr .Lm_patch
	ldy mos8(__rc2)
	jsr fm_mul8
	clc
	sta mos8(__rc12)
	txa
	adc mos8(__rc9)
	sta mos8(__rc9)
	lda mos8(__rc12)
	adc mos8(__rc10)
	sta mos8(__rc10)
	ldy mos8(__rc3)
	beq .Lm_sum
	jsr fm_mul8
	stx mos8(__rc11)
.Lm_sum:
	ldx #128		; the rounding: 128, or 127 for a negative product
	bit mos8(__rc8)
	bpl .Lm_rnd
	dex
.Lm_rnd:
	txa
	clc
	adc mos8(__rc6)
	lda mos8(__rc7)
	adc #0			; (c0 + rounding) / 2^8: under 2^8, as c0 < 2^16 - 255
	clc
	adc mos8(__rc9)
	sta mos8(__rc6)		; the result, low
	lda mos8(__rc10)
	adc mos8(__rc11)
	sta mos8(__rc7)		; and high
	bit mos8(__rc8)
	bpl .Lm_done
	sec
	lda #0
	sbc mos8(__rc6)
	sta mos8(__rc6)
	lda #0
	sbc mos8(__rc7)
	sta mos8(__rc7)
.Lm_done:
	lda mos8(__rc6)
	ldx mos8(__rc7)
	rts

; The multiplicand A into fm_mul8's table operands.
.Lm_patch:
	sta fm_sl+1
	sta fm_sh+1
	eor #$ff
	sta fm_nl+1
	sta fm_nh+1
	rts

; ---------------------------------------------------------------------------------
; fast_div8_6502: a*2^8 / b, truncated toward zero, wrapped to 16 bits; b = 0
; saturates by a's sign ($7FFF or $8000).
;
; Restoring division of |a|*2^8 (24 bits, in __rc12 .. __rc14) by |b|: each step
; shifts the dividend's top bit into the remainder (__rc6, __rc7, and the carry for
; its 17th bit) and the quotient bit in behind it, so after 24 steps __rc12 .. __rc14
; hold the quotient, whose low 16 bits are the result before its sign. When |b| is
; past |a|'s high byte (every quotient that fits 16 bits), the first 8 steps
; subtract nothing and only move that byte into the remainder: start after them.
	.section .text.fast_div8_6502,"ax",@progbits
	.globl fast_div8_6502
fast_div8_6502:
	sta mos8(__rc4)
	stx mos8(__rc5)
	lda mos8(__rc2)
	ora mos8(__rc3)
	bne .Ld_go
	lda mos8(__rc5)
	bmi .Ld_sat_neg
	lda #$ff
	ldx #$7f
	rts
.Ld_sat_neg:
	lda #0
	ldx #$80
	rts
.Ld_go:
	lda mos8(__rc5)
	eor mos8(__rc3)
	sta mos8(__rc8)		; the quotient's sign
	lda mos8(__rc5)		; |a|
	bpl .Ld_a_pos
	sec
	lda #0
	sbc mos8(__rc4)
	sta mos8(__rc4)
	lda #0
	sbc mos8(__rc5)
	sta mos8(__rc5)
.Ld_a_pos:
	lda mos8(__rc3)		; |b|
	bpl .Ld_b_pos
	sec
	lda #0
	sbc mos8(__rc2)
	sta mos8(__rc2)
	lda #0
	sbc mos8(__rc3)
	sta mos8(__rc3)
.Ld_b_pos:
	lda #0
	sta mos8(__rc12)	; |a| * 2^8
	sta mos8(__rc7)		; the remainder
	lda mos8(__rc3)
	bne .Ld_short		; |b| > |a|'s high byte?
	lda mos8(__rc5)
	cmp mos8(__rc2)
	bcc .Ld_short
	lda #0
	sta mos8(__rc6)
	lda mos8(__rc4)
	sta mos8(__rc13)
	lda mos8(__rc5)
	sta mos8(__rc14)
	ldx #24
	bne .Ld_step		; always
.Ld_short:			; as after 8 steps: the high byte in the remainder
	lda mos8(__rc5)
	sta mos8(__rc6)
	lda #0
	sta mos8(__rc13)
	lda mos8(__rc4)
	sta mos8(__rc14)
	ldx #16
.Ld_step:
	asl mos8(__rc12)
	rol mos8(__rc13)
	rol mos8(__rc14)
	rol mos8(__rc6)
	rol mos8(__rc7)
	bcs .Ld_sub		; past 16 bits: past |b| too
	lda mos8(__rc6)
	cmp mos8(__rc2)
	lda mos8(__rc7)
	sbc mos8(__rc3)
	bcc .Ld_next
.Ld_sub:
	lda mos8(__rc6)
	sec
	sbc mos8(__rc2)
	sta mos8(__rc6)
	lda mos8(__rc7)
	sbc mos8(__rc3)
	sta mos8(__rc7)
	inc mos8(__rc12)	; the quotient bit
.Ld_next:
	dex
	bne .Ld_step
	bit mos8(__rc8)
	bpl .Ld_done
	sec
	lda #0
	sbc mos8(__rc12)
	sta mos8(__rc12)
	lda #0
	sbc mos8(__rc13)
	sta mos8(__rc13)
.Ld_done:
	lda mos8(__rc12)
	ldx mos8(__rc13)
	rts

; ---------------------------------------------------------------------------------
; fast_sqrt8_6502: floor(sqrt(raw * 2^8)), 0 for raw <= 0.
;
; Digit by digit, as scalar_traits<fixed8>::sqrt: the radicand raw*2^8 (24 bits, in
; __rc6 .. __rc8) shifts two bits at a time into the remainder (__rc9, __rc10), the
; trial (2*root + 1, in __rc13, __rc14) comes off it when it fits, and the root
; (__rc11, __rc12) takes the bit. The root stays under 2^12, the remainder under 2^15.
	.section .text.fast_sqrt8_6502,"ax",@progbits
	.globl fast_sqrt8_6502
.Ls_zero:
	lda #0
	tax
	rts
fast_sqrt8_6502:
	sta mos8(__rc7)
	stx mos8(__rc8)
	txa
	bmi .Ls_zero
	ora mos8(__rc7)
	beq .Ls_zero
	lda #0
	sta mos8(__rc6)
	sta mos8(__rc9)
	sta mos8(__rc10)
	sta mos8(__rc11)
	sta mos8(__rc12)
	ldx #12
.Ls_step:
	asl mos8(__rc6)		; the radicand's next two bits into the remainder
	rol mos8(__rc7)
	rol mos8(__rc8)
	rol mos8(__rc9)
	rol mos8(__rc10)
	asl mos8(__rc6)
	rol mos8(__rc7)
	rol mos8(__rc8)
	rol mos8(__rc9)
	rol mos8(__rc10)
	asl mos8(__rc11)	; root *= 2
	rol mos8(__rc12)
	lda mos8(__rc11)	; trial = 2*root + 1
	asl
	ora #1
	sta mos8(__rc13)
	lda mos8(__rc12)
	rol
	sta mos8(__rc14)
	lda mos8(__rc9)		; remainder >= trial?
	cmp mos8(__rc13)
	lda mos8(__rc10)
	sbc mos8(__rc14)
	bcc .Ls_next
	lda mos8(__rc9)		; then take it off, and set the root's bit
	sec
	sbc mos8(__rc13)
	sta mos8(__rc9)
	lda mos8(__rc10)
	sbc mos8(__rc14)
	sta mos8(__rc10)
	inc mos8(__rc11)
.Ls_next:
	dex
	bne .Ls_step
	lda mos8(__rc11)
	ldx mos8(__rc12)
	rts
