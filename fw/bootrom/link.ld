/* Code and constants in IROM; zeroed data in IRAM after the BCT copy
 * (0x40000100 + 0x2800). No initialised data: a ROM cannot hold any. */
ENTRY(_start)
SECTIONS
{
    . = 0x00100000;
    .text : { *(.text.start) *(.text*) }
    .rodata : { *(.rodata*) }
    /DISCARD/ : { *(.data*) }
    . = 0x40003000;
    . = ALIGN(4);
    __bss_start = .;
    .bss : { *(.bss*) *(COMMON) }
    . = ALIGN(4);
    __bss_end = .;
    ASSERT(__bss_end <= 0x40007000, "bootrom bss runs into its stack")
}
