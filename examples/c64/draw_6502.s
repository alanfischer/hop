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
; __rc6 lines left, __rc7 the bitmap's page, __rc12-15 the line's x0, y0, x1, y1,
; __rc16 scratch. In the pixel loops: __rc4/5 the byte at the current pixel's row 0
; of its cell, Y the row within the cell, X the pixels left, __rc9 the long side,
; __rc10 the short side, __rc11 the error, __rc8 the pixel's bit (along y only: along
; x the loops are unrolled by bit), __rc17/18 the loop's entry.
;
; Each line is drawn in one of four loops: along x going down or up the screen,
; along y going right or left. Along x the loop is unrolled eight times, one copy for
; each bit of a byte; along y, one for each row of a cell, so neither tests where it
; is but at a cell's edge. The carry is kept set through the loops, so the error's
; subtraction needs no sec: after the error's step back (adding the long side) it is
; set again, since the error stays in 0..long side.

	.section .text.draw_lines,"ax",@progbits
	.globl draw_lines
draw_lines:
	sta mos8(__rc6)		; lines left
	stx mos8(__rc7)		; bitmap page
	cmp #0
	beq .Lend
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
.Lend:
	rts

; Starts a loop at the pixel (sx, sy): __rc4/5 its cell's row 0, Y its row, and the
; loop's entry from a table indexed by its bit (along x) or its row (along y). The
; long side is in __rc9 and the short in __rc10. adv: 1 to enter at the step past the
; first pixel (which isn't drawn), with a count one more than the long side; 0 to
; start by drawing it, and stop before the last.
.macro START_X sx, sy, table, adv
	ldy mos8(\sy)
	lda mos8(\sx)
	and #$f8		; (x / 8) * 8: the cell's offset in its row of cells
	clc
	adc line_row_lo,y
	sta mos8(__rc4)
	lda line_row_hi,y
	adc mos8(__rc7)
	sta mos8(__rc5)
	tya
	and #7
	tay
	lda mos8(\sx)
	and #7
	asl
	tax
	lda \table,x
	sta mos8(__rc17)
	lda \table+1,x
	sta mos8(__rc18)
	lda mos8(__rc9)
	lsr
	sta mos8(__rc11)	; error: half the long side
	ldx mos8(__rc9)
	.if \adv
	inx			; 256 for a 255-pixel line: 0, which counts as 256
	.endif
	sec
	jmp (__rc17)
.endm

.macro START_Y sx, sy, table, adv
	ldy mos8(\sy)
	lda mos8(\sx)
	and #$f8
	clc
	adc line_row_lo,y
	sta mos8(__rc4)
	lda line_row_hi,y
	adc mos8(__rc7)
	sta mos8(__rc5)
	lda mos8(\sx)
	and #7
	tax
	lda .Lbits,x
	sta mos8(__rc8)
	tya
	and #7
	tay
	asl
	tax
	lda \table,x
	sta mos8(__rc17)
	lda \table+1,x
	sta mos8(__rc18)
	lda mos8(__rc9)
	lsr
	sta mos8(__rc11)
	ldx mos8(__rc9)
	.if \adv
	inx
	.endif
	sec
	jmp (__rc17)
.endm

; One line. Which end it's drawn from, and which loop, by the signs of x1 - x0 and
; y1 - y0: along x when |dx| >= |dy|, from the leftmost end (the topmost along y);
; from (x0, y0) it skips that first pixel, from (x1, y1) it stops short of (x0, y0).
.Lline:
	lda mos8(__rc14)
	sec
	sbc mos8(__rc12)
	bcs .Lx_pos
	jmp .Lx_neg
.Lx_pos:
	sta mos8(__rc16)	; dx = x1 - x0 >= 0
	lda mos8(__rc15)
	sec
	sbc mos8(__rc13)
	bcs .Lpp
	jmp .Lxp_yn
.Lpp:				; dx >= 0, dy >= 0
	cmp mos8(__rc16)
	beq .Lpp_x
	bcs .Lpp_y
.Lpp_x:				; along x, from (x0, y0), down
	sta mos8(__rc10)
	lda mos8(__rc16)
	bne .Lpp_some
	rts			; a single point: no pixels
.Lpp_some:
	sta mos8(__rc9)
	START_X __rc12, __rc13, .Lxd_adv, 1
.Lpp_y:				; along y, from (x0, y0), right
	sta mos8(__rc9)
	lda mos8(__rc16)
	sta mos8(__rc10)
	START_Y __rc12, __rc13, .Lyr_adv, 1

.Lxp_yn:			; dx >= 0, dy < 0
	eor #$ff
	adc #1			; carry clear: the negation
	cmp mos8(__rc16)
	beq .Lpn_x
	bcs .Lpn_y
.Lpn_x:				; along x, from (x0, y0), up
	sta mos8(__rc10)
	lda mos8(__rc16)
	sta mos8(__rc9)
	START_X __rc12, __rc13, .Lxu_adv, 1
.Lpn_y:				; along y, from (x1, y1), left
	sta mos8(__rc9)
	lda mos8(__rc16)
	sta mos8(__rc10)
	START_Y __rc14, __rc15, .Lyl_plot, 0

.Lx_neg:
	eor #$ff
	adc #1
	sta mos8(__rc16)	; dx = x0 - x1 > 0
	lda mos8(__rc15)
	sec
	sbc mos8(__rc13)
	bcs .Lnp
	jmp .Lxn_yn
.Lnp:				; dx < 0, dy >= 0
	cmp mos8(__rc16)
	beq .Lnp_x
	bcs .Lnp_y
.Lnp_x:				; along x, from (x1, y1), up
	sta mos8(__rc10)
	lda mos8(__rc16)
	sta mos8(__rc9)
	START_X __rc14, __rc15, .Lxu_plot, 0
.Lnp_y:				; along y, from (x0, y0), left
	sta mos8(__rc9)
	lda mos8(__rc16)
	sta mos8(__rc10)
	START_Y __rc12, __rc13, .Lyl_adv, 1

.Lxn_yn:			; dx < 0, dy < 0
	eor #$ff
	adc #1
	cmp mos8(__rc16)
	beq .Lnn_x
	bcs .Lnn_y
.Lnn_x:				; along x, from (x1, y1), down
	sta mos8(__rc10)
	lda mos8(__rc16)
	sta mos8(__rc9)
	START_X __rc14, __rc15, .Lxd_plot, 0
.Lnn_y:				; along y, from (x1, y1), right
	sta mos8(__rc9)
	lda mos8(__rc16)
	sta mos8(__rc10)
	START_Y __rc14, __rc15, .Lyr_plot, 0

; The error's step: carry set on entry, and again after; carry clear (the short side's
; step is due) falls through, with the error stepped back.
.macro ERROR_STEP
	lda mos8(__rc11)
	sbc mos8(__rc10)
	sta mos8(__rc11)
.endm
.macro ERROR_BACK
	adc mos8(__rc9)		; carry clear
	sta mos8(__rc11)	; carry set again
.endm

	.section .text.draw_lines_x,"ax",@progbits
; (The loops are in sections of their own, which the C64's linker script can place
; apart, in what room is left.)

; Along x, y going down the screen: copy b draws bit b of the byte, the next copy the
; pixel to its right.
.macro XD b, next, done
.Lxd_p\b:
	lda (__rc4),y
	eor #($80 >> \b)
	sta (__rc4),y
.Lxd_a\b:
	dex
	beq \done
	ERROR_STEP
	bcs \next
	ERROR_BACK
	iny			; next row down
	cpy #8
	bne 1f
	jsr .Lcell_down
1:	sec
.endm

.Lxd_done0:
	rts
	XD 0, .Lxd_p1, .Lxd_done0
	XD 1, .Lxd_p2, .Lxd_done0
	XD 2, .Lxd_p3, .Lxd_done0
	XD 3, .Lxd_p4, .Lxd_done0
	XD 4, .Lxd_p5, .Lxd_done1
	XD 5, .Lxd_p6, .Lxd_done1
	XD 6, .Lxd_p7, .Lxd_done1
	XD 7, .Lxd_right, .Lxd_done1
	bcs .Lxd_right		; (always: the branches out of copies 4-7 reach no further)
.Lxd_done1:
	rts
.Lxd_right:			; into the next cell: carry set, so this adds 8
	lda mos8(__rc4)
	adc #7
	sta mos8(__rc4)
	bcs 1f
	sec
	jmp .Lxd_p0
1:	inc mos8(__rc5)
	jmp .Lxd_p0

; Along x, y going up.
.macro XU b, next, done
.Lxu_p\b:
	lda (__rc4),y
	eor #($80 >> \b)
	sta (__rc4),y
.Lxu_a\b:
	dex
	beq \done
	ERROR_STEP
	bcs \next
	ERROR_BACK
	dey			; next row up
	bpl \next
	jsr .Lcell_up		; leaves the carry set
.endm

.Lxu_done0:
	rts
	XU 0, .Lxu_p1, .Lxu_done0
	XU 1, .Lxu_p2, .Lxu_done0
	XU 2, .Lxu_p3, .Lxu_done0
	XU 3, .Lxu_p4, .Lxu_done0
	XU 4, .Lxu_p5, .Lxu_done1
	XU 5, .Lxu_p6, .Lxu_done1
	XU 6, .Lxu_p7, .Lxu_done1
	XU 7, .Lxu_right, .Lxu_done1
	bcs .Lxu_right		; (always: the branches out of copies 4-7 reach no further)
.Lxu_done1:
	rts
.Lxu_right:
	lda mos8(__rc4)
	adc #7
	sta mos8(__rc4)
	bcs 1f
	sec
	jmp .Lxu_p0
1:	inc mos8(__rc5)
	jmp .Lxu_p0

	.section .text.draw_lines_y,"ax",@progbits
; Along y, x going right: copy r draws row r of the cell, the next copy the row below.
.macro YR r, next, done
.Lyr_p\r:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyr_a\r:
	dex
	beq \done
	iny
	ERROR_STEP
	bcs \next
	ERROR_BACK
	lsr mos8(__rc8)		; next pixel right
	bcc 1f
	jsr .Lcell_right
1:	sec
.endm

.Lyr_done0:
	rts
	YR 0, .Lyr_p1, .Lyr_done0
	YR 1, .Lyr_p2, .Lyr_done0
	YR 2, .Lyr_p3, .Lyr_done0
	YR 3, .Lyr_p4, .Lyr_done0
	YR 4, .Lyr_p5, .Lyr_done1
	YR 5, .Lyr_p6, .Lyr_done1
	YR 6, .Lyr_p7, .Lyr_done1
	bcs .Lyr_p7		; (always: the branches out of copies 4-6 reach no further)
.Lyr_done1:
	rts
.Lyr_p7:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyr_a7:
	dex
	beq .Lyr_done1
	jsr .Lcell_down		; next row down: row 0 of the next cell
	sec
	ERROR_STEP
	bcc 1f
	jmp .Lyr_p0
1:	ERROR_BACK
	lsr mos8(__rc8)
	bcc 2f
	jsr .Lcell_right
2:	sec
	jmp .Lyr_p0

; Along y, x going left.
.macro YL r, next, done
.Lyl_p\r:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyl_a\r:
	dex
	beq \done
	iny
	ERROR_STEP
	bcs \next
	ERROR_BACK
	asl mos8(__rc8)		; next pixel left
	bcc 1f
	jsr .Lcell_left
1:	sec
.endm

.Lyl_done0:
	rts
	YL 0, .Lyl_p1, .Lyl_done0
	YL 1, .Lyl_p2, .Lyl_done0
	YL 2, .Lyl_p3, .Lyl_done0
	YL 3, .Lyl_p4, .Lyl_done0
	YL 4, .Lyl_p5, .Lyl_done1
	YL 5, .Lyl_p6, .Lyl_done1
	YL 6, .Lyl_p7, .Lyl_done1
	bcs .Lyl_p7		; (always: the branches out of copies 4-6 reach no further)
.Lyl_done1:
	rts
.Lyl_p7:
	lda (__rc4),y
	eor mos8(__rc8)
	sta (__rc4),y
.Lyl_a7:
	dex
	beq .Lyl_done1
	jsr .Lcell_down
	sec
	ERROR_STEP
	bcc 1f
	jmp .Lyl_p0
1:	ERROR_BACK
	asl mos8(__rc8)
	bcc 2f
	jsr .Lcell_left
2:	sec
	jmp .Lyl_p0

	.section .text.draw_lines,"ax",@progbits
; Moves between cells: down and up a row of cells (Y to its first or last row), and
; right and left a cell (the bit to its first or last).
.Lcell_down:
	ldy #0
	clc
	lda mos8(__rc4)
	adc #$40		; + 320
	sta mos8(__rc4)
	lda mos8(__rc5)
	adc #$01
	sta mos8(__rc5)
	rts
.Lcell_up:
	ldy #7
	sec
	lda mos8(__rc4)
	sbc #$40		; - 320
	sta mos8(__rc4)
	lda mos8(__rc5)
	sbc #$01
	sta mos8(__rc5)
	sec
	rts
.Lcell_right:
	ror mos8(__rc8)		; $80, carry clear
	lda mos8(__rc4)
	adc #8
	sta mos8(__rc4)
	bcc 1f
	inc mos8(__rc5)
1:	rts
.Lcell_left:
	rol mos8(__rc8)		; $01, carry clear
	lda mos8(__rc4)
	sbc #7			; carry clear: - 8
	sta mos8(__rc4)
	bcs 1f
	dec mos8(__rc5)
1:	rts

	.section .rodata.draw_lines,"a",@progbits
.Lbits:
	.byte $80, $40, $20, $10, $08, $04, $02, $01
; The loops' entries, by the first pixel's bit (along x) or row (along y). plot: drawing
; the first pixel; adv: stepping past it.
.macro ENTRIES name, entry
.L\name:
	.irp k, 0, 1, 2, 3, 4, 5, 6, 7
	.short .L\entry\k
	.endr
.endm
	ENTRIES xd_plot, xd_p
	ENTRIES xd_adv, xd_a
	ENTRIES xu_plot, xu_p
	ENTRIES xu_adv, xu_a
	ENTRIES yr_plot, yr_p
	ENTRIES yr_adv, yr_a
	ENTRIES yl_plot, yl_p
	ENTRIES yl_adv, yl_a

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
