; The C64 renderer's assembly (see render.h):
;
;   extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
;   extern "C" void draw_lines_init();   // fills the row table, once
;   extern "C" uint8_t outline_lines(const c64r::outline *, const c64r::view *, uint8_t * out);
;
; draw_lines XORs a list of lines into a hi-res bitmap, the same pixels as
; c64r::draw_lines_ref: Bresenham along the longer axis from the lower end, the error
; starting at half the long side, each line's first pixel as given left out. list:
; x0, y0, x1, y1 a line, on the 256x200 viewport, which starts at bitmap column 32.
; bitmap_hi: the bitmap's page (it starts on one).
;
; outline_lines places an outline at a view, as c64r::add_outline's C++ does, and
; writes its edges to out as lines; it returns how many.
;
; Zero page: llvm-mos's caller-saved registers. In draw_lines: __rc2/3 the list,
; __rc4/5 the byte at the current pixel's row 0 of its cell, Y the row within the
; cell, __rc8 the pixel's bit; in its loops, X is the error, __rc9 the long side,
; __rc10 the short side, __rc11 pixels left.

	.section .text.draw_lines,"ax",@progbits
	.globl draw_lines
draw_lines:
	sta mos8(__rc6)		; lines left
	stx mos8(__rc7)		; bitmap page
	cmp #0
	bne .Lnext
	rts
.Lnext:
	ldy #0
	lda (__rc2),y
	sta mos8(__rc12)	; x0
	iny
	lda (__rc2),y
	sta mos8(__rc13)	; y0
	iny
	lda (__rc2),y
	sta mos8(__rc14)	; x1
	iny
	lda (__rc2),y
	sta mos8(__rc15)	; y1
	jsr .Lline
	clc
	lda mos8(__rc2)
	adc #4
	sta mos8(__rc2)
	bcc .Lsame_page
	inc mos8(__rc3)
.Lsame_page:
	dec mos8(__rc6)
	bne .Lnext
	rts

; One line. __rc9 = |x1 - x0|, __rc10 = |y1 - y0|.
.Lline:
	lda mos8(__rc14)
	sec
	sbc mos8(__rc12)
	bcs .Ldx
	eor #$ff
	adc #1			; carry clear: the negation
.Ldx:
	sta mos8(__rc9)
	lda mos8(__rc15)
	sec
	sbc mos8(__rc13)
	bcs .Ldy
	eor #$ff
	adc #1
.Ldy:
	sta mos8(__rc10)
	cmp mos8(__rc9)
	bcc .Lx_major		; dy < dx
	beq .Lx_major		; dy = dx: along x too
	jmp .Ly_major

; Along x: left to right. Starting from (x1, y1) instead when x1 < x0, it plots the
; first n of its n + 1 pixels, else the last n.
.Lx_major:
	lda mos8(__rc9)
	bne .Lx_some
	rts			; a single point: no pixels
.Lx_some:
	ldx #0			; advance first
	lda mos8(__rc14)
	cmp mos8(__rc12)
	bcs .Lx_ordered
	jsr .Lswap
	ldx #$80		; plot first
.Lx_ordered:
	stx mos8(__rc17)
	jsr .Lstart
	lda mos8(__rc9)
	lsr
	tax			; error: half the long side
	lda mos8(__rc9)
	bit mos8(__rc17)
	bmi .Lx_count
	clc
	adc #1			; 256 for a 255-pixel line: 0, which counts as 256
.Lx_count:
	sta mos8(__rc11)
	lda mos8(__rc15)
	cmp mos8(__rc13)
	bcc .Lx_up
	bit mos8(__rc17)
	bmi .Lxd_plot
	jmp .Lxd_adv
.Lx_up:
	bit mos8(__rc17)
	bpl .Lx_up_adv
	jmp .Lxu_plot
.Lx_up_adv:
	jmp .Lxu_adv

; Along x, y going down the screen.
.Lxd_plot:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lxd_adv:
	lsr mos8(__rc8)		; next pixel right
	bcc .Lxd_err
	ror mos8(__rc8)		; into the next cell: $80, carry clear
	lda mos8(__rc4)
	adc #8
	sta mos8(__rc4)
	bcc .Lxd_err
	inc mos8(__rc5)
.Lxd_err:
	txa
	sec
	sbc mos8(__rc10)
	tax
	bcs .Lxd_next
	adc mos8(__rc9)		; carry clear
	tax
	iny			; next row down
	cpy #8
	bne .Lxd_next
	ldy #0
	clc
	lda mos8(__rc4)
	adc #$40		; + 320: the next row of cells
	sta mos8(__rc4)
	lda mos8(__rc5)
	adc #$01
	sta mos8(__rc5)
.Lxd_next:
	dec mos8(__rc11)
	bne .Lxd_plot
	rts

; Along x, y going up.
.Lxu_plot:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lxu_adv:
	lsr mos8(__rc8)
	bcc .Lxu_err
	ror mos8(__rc8)
	lda mos8(__rc4)
	adc #8
	sta mos8(__rc4)
	bcc .Lxu_err
	inc mos8(__rc5)
.Lxu_err:
	txa
	sec
	sbc mos8(__rc10)
	tax
	bcs .Lxu_next
	adc mos8(__rc9)
	tax
	dey			; next row up
	bpl .Lxu_next
	ldy #7
	sec
	lda mos8(__rc4)
	sbc #$40
	sta mos8(__rc4)
	lda mos8(__rc5)
	sbc #$01
	sta mos8(__rc5)
.Lxu_next:
	dec mos8(__rc11)
	bne .Lxu_plot
	rts

; Along y: top to bottom, likewise. The long side becomes __rc9, the short __rc10.
.Ly_major:
	ldx mos8(__rc9)
	sta mos8(__rc9)
	stx mos8(__rc10)
	ldx #0
	lda mos8(__rc15)
	cmp mos8(__rc13)
	bcs .Ly_ordered
	jsr .Lswap
	ldx #$80
.Ly_ordered:
	stx mos8(__rc17)
	jsr .Lstart
	lda mos8(__rc9)
	lsr
	tax
	lda mos8(__rc9)
	bit mos8(__rc17)
	bmi .Ly_count
	clc
	adc #1
.Ly_count:
	sta mos8(__rc11)
	lda mos8(__rc14)
	cmp mos8(__rc12)
	bcc .Ly_left
	bit mos8(__rc17)
	bmi .Lyr_plot
	jmp .Lyr_adv
.Ly_left:
	bit mos8(__rc17)
	bpl .Ly_left_adv
	jmp .Lyl_plot
.Ly_left_adv:
	jmp .Lyl_adv

; Along y, x going right.
.Lyr_plot:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyr_adv:
	iny
	cpy #8
	bne .Lyr_err
	ldy #0
	clc
	lda mos8(__rc4)
	adc #$40
	sta mos8(__rc4)
	lda mos8(__rc5)
	adc #$01
	sta mos8(__rc5)
.Lyr_err:
	txa
	sec
	sbc mos8(__rc10)
	tax
	bcs .Lyr_next
	adc mos8(__rc9)
	tax
	lsr mos8(__rc8)
	bcc .Lyr_next
	ror mos8(__rc8)
	lda mos8(__rc4)
	adc #8
	sta mos8(__rc4)
	bcc .Lyr_next
	inc mos8(__rc5)
.Lyr_next:
	dec mos8(__rc11)
	bne .Lyr_plot
	rts

; Along y, x going left.
.Lyl_plot:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyl_adv:
	iny
	cpy #8
	bne .Lyl_err
	ldy #0
	clc
	lda mos8(__rc4)
	adc #$40
	sta mos8(__rc4)
	lda mos8(__rc5)
	adc #$01
	sta mos8(__rc5)
.Lyl_err:
	txa
	sec
	sbc mos8(__rc10)
	tax
	bcs .Lyl_next
	adc mos8(__rc9)
	tax
	asl mos8(__rc8)		; next pixel left
	bcc .Lyl_next
	rol mos8(__rc8)		; into the previous cell: $01, carry clear
	sec
	lda mos8(__rc4)
	sbc #8
	sta mos8(__rc4)
	bcs .Lyl_next
	dec mos8(__rc5)
.Lyl_next:
	dec mos8(__rc11)
	bne .Lyl_plot
	rts

; Exchange the ends: (x0, y0) is where drawing starts.
.Lswap:
	lda mos8(__rc12)
	ldy mos8(__rc14)
	sta mos8(__rc14)
	sty mos8(__rc12)
	lda mos8(__rc13)
	ldy mos8(__rc15)
	sta mos8(__rc15)
	sty mos8(__rc13)
	rts

; The pixel at (x0, y0): __rc4/5 its cell's row 0, Y its row in the cell, __rc8 its bit.
.Lstart:
	ldy mos8(__rc13)
	lda mos8(__rc12)
	and #$f8		; (x / 8) * 8: the cell's offset in its row of cells
	clc
	adc line_row_lo,y
	sta mos8(__rc4)
	lda line_row_hi,y
	adc mos8(__rc7)
	sta mos8(__rc5)
	lda mos8(__rc12)
	and #7
	tax
	lda .Lbits,x
	sta mos8(__rc8)
	lda mos8(__rc13)
	and #7
	tay
	rts

	.section .rodata.draw_lines,"a",@progbits
.Lbits:
	.byte $80, $40, $20, $10, $08, $04, $02, $01

; The offset of row y's first viewport cell: (y / 8) * 320 + 32.
	.section .text.draw_lines_init,"ax",@progbits
	.globl draw_lines_init
draw_lines_init:
	lda #32
	sta mos8(__rc2)
	lda #0
	sta mos8(__rc3)
	tax
.Lcell_row:
	ldy #8
.Lrow:
	lda mos8(__rc2)
	sta line_row_lo,x
	lda mos8(__rc3)
	sta line_row_hi,x
	inx
	dey
	bne .Lrow
	clc
	lda mos8(__rc2)
	adc #$40
	sta mos8(__rc2)
	lda mos8(__rc3)
	adc #$01
	sta mos8(__rc3)
	cpx #200
	bne .Lcell_row
	rts

	.section .bss.draw_lines,"aw",@nobits
line_row_lo:
	.zero 200
line_row_hi:
	.zero 200

; -- outline_lines ---------------------------------------------------------------------
; A vertex coordinate is the view's plus o * s / 512, rounded as the C++ does with
; (o * s + 256) >> 9 (an arithmetic shift: halves round up), clamped to the viewport.
; |o| * s is one quarter-square product (fm_mul8, in fast_fixed12_6502.s), s patched in
; once per outline. With h:l = |o| * s:  o >= 0: (h + 1) >> 1;  o < 0: -((h + (l != 0)) >> 1).

	.section .text.outline_lines,"ax",@progbits
	.globl outline_lines
outline_lines:
	ldy #0			; xy -> __rc8/9, edges -> __rc10/11, vertices __rc12, edges __rc13
	lda (__rc2),y
	sta mos8(__rc8)
	iny
	lda (__rc2),y
	sta mos8(__rc9)
	iny
	lda (__rc2),y
	sta mos8(__rc10)
	iny
	lda (__rc2),y
	sta mos8(__rc11)
	iny
	lda (__rc2),y
	sta mos8(__rc12)
	iny
	lda (__rc2),y
	sta mos8(__rc13)
	ldy #0
	lda (__rc4),y
	sta mos8(__rc14)	; view x
	iny
	lda (__rc4),y
	sta mos8(__rc15)	; view y
	iny
	lda (__rc4),y		; scale
	sta fm_sl+1
	sta fm_sh+1
	eor #$ff
	sta fm_nl+1
	sta fm_nh+1
	lda #0
	sta mos8(__rc16)	; vertex
	sta mos8(__rc17)	; its offset in xy
.Lvertex:
	ldy mos8(__rc17)
	lda (__rc8),y		; x offset
	jsr .Lscaled
	bcs .Lx_left
	adc mos8(__rc14)
	bcc .Lx_done
	lda #255
	bcs .Lx_done
.Lx_left:
	sta mos8(__rc18)
	lda mos8(__rc14)
	sec
	sbc mos8(__rc18)
	bcs .Lx_done
	lda #0
.Lx_done:
	ldx mos8(__rc16)
	sta outline_x,x
	inc mos8(__rc17)
	ldy mos8(__rc17)
	lda (__rc8),y		; y offset
	jsr .Lscaled
	bcs .Ly_up
	adc mos8(__rc15)
	bcs .Ly_bottom
	cmp #200
	bcc .Ly_done
.Ly_bottom:
	lda #199
	bne .Ly_done
.Ly_up:
	sta mos8(__rc18)
	lda mos8(__rc15)
	sec
	sbc mos8(__rc18)
	bcs .Ly_done
	lda #0
.Ly_done:
	ldx mos8(__rc16)
	sta outline_y,x
	inc mos8(__rc17)
	inx
	stx mos8(__rc16)
	cpx mos8(__rc12)
	bne .Lvertex
; the edges, as lines
	lda mos8(__rc13)
	sta mos8(__rc16)	; edges left
	lda #0
	sta mos8(__rc17)	; offset in edges
.Ledge:
	ldy mos8(__rc17)
	lda (__rc10),y
	tax			; from
	iny
	lda (__rc10),y
	sta mos8(__rc18)	; to
	iny
	sty mos8(__rc17)
	ldy #0
	lda outline_x,x
	sta (__rc6),y
	iny
	lda outline_y,x
	sta (__rc6),y
	iny
	ldx mos8(__rc18)
	lda outline_x,x
	sta (__rc6),y
	iny
	lda outline_y,x
	sta (__rc6),y
	clc
	lda mos8(__rc6)
	adc #4
	sta mos8(__rc6)
	bcc .Ledge_next
	inc mos8(__rc7)
.Ledge_next:
	dec mos8(__rc16)
	bne .Ledge
	lda mos8(__rc13)
	rts

; A = offset o. Returns carry clear and A = the scaled offset for o >= 0, or carry set
; and A = its magnitude for o < 0.
.Lscaled:
	bmi .Lscaled_neg
	tay
	jsr fm_mul8
	clc
	adc #1
	lsr
	clc
	rts
.Lscaled_neg:
	eor #$ff
	clc
	adc #1			; |o|: -128 gives 128
	tay
	jsr fm_mul8
	cpx #1			; carry: l != 0
	adc #0
	lsr
	sec
	rts

	.section .bss.outline_lines,"aw",@nobits
outline_x:
	.zero 16
outline_y:
	.zero 16
