/* link.ld — one flat image, linked at BASE: build.sh links it at two addresses, and
   mkadf.py finds every longword holding an address by comparing them, for boot.s to
   relocate where the image is loaded. */
ENTRY(_start)
SECTIONS
{
	. = BASE;
	.text : { *(.text.start) *(.text .text.*) }
	.rodata : { *(.rodata .rodata.*) }
	.data : {
		. = ALIGN(4);
		__init_array_start = .;
		KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array))
		__init_array_end = .;
		*(.data .data.*)
	}
	. = ALIGN(4);
	__image_end = .;
	.bss (NOLOAD) : { __bss_start = .; *(.bss .bss.*) *(COMMON) . = ALIGN(4); }
	_end = .;
	/DISCARD/ : { *(.eh_frame*) *(.comment) *(.note*) *(.gcc_except_table*) *(.ctors) *(.dtors) *(.fini_array*) }
}
