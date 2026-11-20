ENTRY(_start)
SECTIONS
{
    . = 0x80000000;
    .text : { *(.text.start) *(EXCLUDE_FILE(*bench-user.o) .text*) }
    .rodata : { *(EXCLUDE_FILE(*bench-user.o) .rodata*) }
    .data : { *(EXCLUDE_FILE(*bench-user.o) .data*) }
    /* EL0 code and constants: its own 4 KiB pages, read-only for both
     * levels and executable only at EL0. */
    . = ALIGN(4096);
    __user_start = .;
    .text.user : { *bench-user.o(.text*) *bench-user.o(.rodata*) }
    . = ALIGN(4096);
    __user_end = .;
    __bss_start = .;
    .bss : { *(.bss*) *(COMMON) }
    . = ALIGN(16);
    __bss_end = .;
}
