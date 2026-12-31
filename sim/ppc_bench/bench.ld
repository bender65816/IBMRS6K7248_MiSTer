ENTRY(_start)

MEMORY
{
	RAM (rwx) : ORIGIN = 0x00010000, LENGTH = 0x000E0000
	ROM (rx)  : ORIGIN = 0xFFF00000, LENGTH = 0x00080000
}

SECTIONS
{
	.boot 0xFFF00100 : {
		KEEP(*(.boot))
	} > ROM

	.text 0xFFF01000 : {
		*(.text .text.*)
		*(.rodata .rodata.*)
		. = ALIGN(16);
		_etext = .;
	} > ROM

	.data 0x00010000 : AT(_etext) {
		_sdata = .;
		*(.data .data.*)
		*(.sdata .sdata.*)
		. = ALIGN(16);
		_edata = .;
	} > RAM
	_sidata = LOADADDR(.data);

	.bss (NOLOAD) : {
		. = ALIGN(16);
		_sbss = .;
		*(.bss .bss.*)
		*(.sbss .sbss.*)
		*(COMMON)
		. = ALIGN(16);
		_ebss = .;
	} > RAM

	_stack_top = 0x000E0000;
}
