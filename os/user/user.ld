ENTRY(_start)
SECTIONS
{
    . = 0x100000000;
    .text : { *(.text.start) *(.text*) }
    .rodata : { *(.rodata*) }
    . = ALIGN(4096);
    .data : { *(.data*) }
    .bss : { *(.bss*) *(COMMON) }
}
