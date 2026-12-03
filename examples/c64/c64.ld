/* The bounce demo's C64 memory map (see README.md), for llvm-mos's lld with
 * --enable-non-contiguous-regions. Like the SDK's c64 link.ld, but the program is
 * split around the VIC's memory:
 *
 *   $0200-$07FF  noinit: llvm-mos's static stack (free once the KERNAL is out)
 *   $0801-$7FFF  program (main first, then code until it spills to $8400)
 *   $8000-$83E7  screen B: colours for bitmap B (VIC bank 2)
 *   $8400-$853F  bank 2's sprites 3-7 (the VIC can read them here, not at $9000-$9FFF)
 *   $8540-$9FFF  program: more code, read-only data, data
 *   $A000-$BF3F  bitmap B (bank 2; RAM under BASIC)
 *   $C000-$DF3F  bitmap A (bank 3; RAM under the I/O registers)
 *   $E000-$E3E7  screen A (bank 3; under the KERNAL)
 *   $E400-$FFF9  the multiply's tables (filled at startup), bss and the soft stack
 *                (under the KERNAL)
 *
 * The program runs with $01 = $34 (all RAM) and maps the I/O registers in only to
 * touch them; c64_start.s maps the BASIC and KERNAL ROMs out before bss is cleared.
 */

__basic_zp_start = 0x0002;
__basic_zp_end = 0x0090;

__rc0 = __basic_zp_start;
INCLUDE imag-regs.ld
__basic_zp_size = __basic_zp_end - __basic_zp_start;

MEMORY {
    zp : ORIGIN = __rc31 + 1, LENGTH = __basic_zp_end - (__rc31 + 1)
    lowram (rw) : ORIGIN = 0x0200, LENGTH = 0x0800 - 0x0200
    ram (rw) : ORIGIN = 0x0801, LENGTH = 0x8000 - 0x0801
    screen_b (rw) : ORIGIN = 0x8000, LENGTH = 0x400
    ram2 (rw) : ORIGIN = 0x8400, LENGTH = 0xA000 - 0x8400
    hiram (rw) : ORIGIN = 0xE400, LENGTH = 0xFFFA - 0xE400
}

INPUT(basic-header.o)
INPUT(unmap-basic.o)

REGION_ALIAS("c_readonly", ram2)
REGION_ALIAS("c_writeable", ram2)

SECTIONS {
    .basic_header : { *(.basic_header) } >ram
    .text : {
        *(.text.main) /* 20 KB: first, so the rest packs around it */
        *(.text.draw_lines_x .text.draw_lines_y) /* named, or lld spills them past the room left here */
        INCLUDE text-sections.ld
    } >ram
    .sprites_b (NOLOAD) : { *(.sprites_b) } >ram2 /* bank 2's sprites: first, so 64-byte aligned */
    .text.more : { *(.text .text.*) } >ram2
    INCLUDE zp.ld
    .rodata : { INCLUDE rodata-sections.ld } >ram2
    .data : { INCLUDE data-sections.ld } >ram2
    INCLUDE data-symbols.ld
    .fm_tables (NOLOAD) : { *(.noinit.fm_tables) } >hiram
    .bss (NOLOAD) : { INCLUDE bss-sections.ld } >hiram
    INCLUDE bss-symbols.ld
    .noinit (NOLOAD) : { INCLUDE noinit-sections.ld } >lowram
}

/* The soft stack grows down from the top of RAM, below the CPU's vectors. */
__stack = 0xFFFA;

OUTPUT_FORMAT {
    SHORT(ORIGIN(ram))
    FULL(ram)
    FULL(screen_b)
    TRIM(ram2)
}
