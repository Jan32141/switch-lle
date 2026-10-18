/* Cortex-A57 entry: all cores start here at EL3 (AArch64 reset vector). */
    .section .text.start, "ax"
    .global _start
_start:
    mrs x0, mpidr_el1
    and x0, x0, #3                  // core id (Aff0)
    ldr x1, =stacks_top
    lsl x2, x0, #14                 // 16 KiB per core
    sub sp, x1, x2
    adr x1, vectors
    msr vbar_el3, x1
    mov x1, #(3 << 20)              // CPACR_EL1.FPEN: no FP traps
    msr cpacr_el1, x1
    msr cptr_el3, xzr
    isb
    cbnz x0, 1f
    ldr x1, =__bss_start            // core 0 clears .bss
    ldr x2, =__bss_end
2:  cmp x1, x2
    b.hs 3f
    str xzr, [x1], #8
    b 2b
3:  bl a57_main
    b .
1:  bl a57_secondary
    b .

    .macro SAVE_AND_CALL handler
    stp x29, x30, [sp, #-16]!
    stp x0, x1, [sp, #-16]!
    stp x2, x3, [sp, #-16]!
    stp x4, x5, [sp, #-16]!
    stp x6, x7, [sp, #-16]!
    stp x8, x9, [sp, #-16]!
    stp x10, x11, [sp, #-16]!
    stp x12, x13, [sp, #-16]!
    stp x14, x15, [sp, #-16]!
    stp x16, x17, [sp, #-16]!
    stp x18, x19, [sp, #-16]!
    bl \handler
    ldp x18, x19, [sp], #16
    ldp x16, x17, [sp], #16
    ldp x14, x15, [sp], #16
    ldp x12, x13, [sp], #16
    ldp x10, x11, [sp], #16
    ldp x8, x9, [sp], #16
    ldp x6, x7, [sp], #16
    ldp x4, x5, [sp], #16
    ldp x2, x3, [sp], #16
    ldp x0, x1, [sp], #16
    ldp x29, x30, [sp], #16
    eret
    .endm

    .balign 0x800
vectors:
    .balign 0x80
    b .                             // current EL, SP0: sync
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80                    // current EL, SPx: sync
    SAVE_AND_CALL sync_handler
    .balign 0x80                    // current EL, SPx: IRQ
    SAVE_AND_CALL irq_handler
    .balign 0x80
    b .
    .balign 0x80
    b .

    .section .bss.stacks, "aw", %nobits
    .balign 16
    .skip 0x10000
stacks_top:
