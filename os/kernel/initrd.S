    .section .rodata.initrd, "a"
    .balign 16
    .global initrd_start, initrd_end
initrd_start:
    .incbin INITRD
initrd_end:
