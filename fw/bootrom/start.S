/* switch-lle's own BootROM: reset entry at IROM 0x100000 (see main.c). */
    .arm
    .section .text.start, "ax"
    .global _start
_start:
    ldr sp, =0x40008000      @ IRAM, below where the bootloader goes
    ldr r0, =__bss_start
    ldr r1, =__bss_end
    mov r2, #0
1:  cmp r0, r1
    strlo r2, [r0], #4
    blo 1b
    bl main
2:  b 2b

    @ Jump to the bootloader (ARM state) with a fresh stack.
    .global rom_jump
rom_jump:
    ldr sp, =0x40008000
    bx r0
