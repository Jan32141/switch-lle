/* Program entry (Linux AArch64): sp -> argc, argv..., 0, envp..., 0, auxv. */
    .section .text.start, "ax"
    .global _start
_start:
    ldr x0, [sp]
    add x1, sp, #8
    add x2, x1, x0, lsl #3
    add x2, x2, #8
    adrp x3, environ
    str x2, [x3, :lo12:environ]
    bl main
    bl exit
    b .

    .bss
    .balign 8
    .global environ
environ:
    .skip 8
