    .arm
    .section .text.start, "ax"
    .global _start
_start:
    ldr sp, =0x40010000      @ stack grows down below the payload
    ldr r0, =__bss_start
    ldr r1, =__bss_end
    mov r2, #0
1:  cmp r0, r1
    strlo r2, [r0], #4
    blo 1b
    bl main
2:  b 2b

    .section .rodata.a57, "a"
    .balign 16
    .global a57_blob, a57_blob_end
a57_blob:
    .incbin A57_BLOB
a57_blob_end:
