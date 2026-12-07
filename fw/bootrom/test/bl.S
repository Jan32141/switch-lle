    .arm
    .global _start
_start:
    adr r1, msg
1:  ldrb r0, [r1], #1
    cmp r0, #0
    beq 3f
    ldr r2, =0x70006000
2:  ldr r3, [r2, #0x14]
    tst r3, #0x20
    beq 2b
    str r0, [r2]
    b 1b
3:  b 3b
msg: .asciz "TEST BOOTLOADER RUNNING\n"
    .align 2
