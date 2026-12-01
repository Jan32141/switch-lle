/*
 * lleix kernel entry. Core 0 starts here at EL3 (AArch64 reset vector);
 * it drops to EL1 (Secure, AArch64) on the boot stack and calls kmain.
 * The vectors save a full frame (struct trapframe) on the current
 * process's kernel stack.
 */
    .section .text.start, "ax"
    .global _start
_start:
    mrs x0, mpidr_el1
    and x0, x0, #3
    cbnz x0, park
    ldr x1, =boot_stack_top
    mov sp, x1
    msr sp_el1, x1
    msr cptr_el3, xzr
    msr cpacr_el1, xzr              // no FP/SIMD anywhere (general registers only)
    mov x2, #(1 << 10)              // SCR_EL3.RW: EL1 is AArch64
    msr scr_el3, x2
    ldr x2, =0x30d00800             // SCTLR_EL1 RES1 bits, MMU off
    msr sctlr_el1, x2
    adr x2, vectors
    msr vbar_el1, x2
    adr x2, el1_entry
    msr elr_el3, x2
    mov x2, #0x3c5                  // EL1h, DAIF masked
    msr spsr_el3, x2
    isb
    eret

park:
    wfe
    b park

el1_entry:
    ldr x1, =__bss_start
    ldr x2, =__bss_end
1:  cmp x1, x2
    b.hs 2f
    str xzr, [x1], #8
    b 1b
2:  bl kmain
    b .

    /* swtch(struct context *old, struct context *new) */
    .global swtch
swtch:
    stp x19, x20, [x0, #0]
    stp x21, x22, [x0, #16]
    stp x23, x24, [x0, #32]
    stp x25, x26, [x0, #48]
    stp x27, x28, [x0, #64]
    stp x29, x30, [x0, #80]
    mov x9, sp
    str x9, [x0, #96]
    ldp x19, x20, [x1, #0]
    ldp x21, x22, [x1, #16]
    ldp x23, x24, [x1, #32]
    ldp x25, x26, [x1, #48]
    ldp x27, x28, [x1, #64]
    ldp x29, x30, [x1, #80]
    ldr x9, [x1, #96]
    mov sp, x9
    ret

    .macro SAVE
    sub sp, sp, #(34 * 8)
    stp x0, x1, [sp, #0]
    stp x2, x3, [sp, #16]
    stp x4, x5, [sp, #32]
    stp x6, x7, [sp, #48]
    stp x8, x9, [sp, #64]
    stp x10, x11, [sp, #80]
    stp x12, x13, [sp, #96]
    stp x14, x15, [sp, #112]
    stp x16, x17, [sp, #128]
    stp x18, x19, [sp, #144]
    stp x20, x21, [sp, #160]
    stp x22, x23, [sp, #176]
    stp x24, x25, [sp, #192]
    stp x26, x27, [sp, #208]
    stp x28, x29, [sp, #224]
    mrs x9, elr_el1
    stp x30, x9, [sp, #240]
    mrs x10, spsr_el1
    mrs x11, sp_el0
    stp x10, x11, [sp, #256]
    .endm

    /* Return from a trap: sp points at the frame. */
    .global trapret
trapret:
    ldp x10, x11, [sp, #256]
    msr spsr_el1, x10
    msr sp_el0, x11
    ldp x30, x9, [sp, #240]
    msr elr_el1, x9
    ldp x0, x1, [sp, #0]
    ldp x2, x3, [sp, #16]
    ldp x4, x5, [sp, #32]
    ldp x6, x7, [sp, #48]
    ldp x8, x9, [sp, #64]
    ldp x10, x11, [sp, #80]
    ldp x12, x13, [sp, #96]
    ldp x14, x15, [sp, #112]
    ldp x16, x17, [sp, #128]
    ldp x18, x19, [sp, #144]
    ldp x20, x21, [sp, #160]
    ldp x22, x23, [sp, #176]
    ldp x24, x25, [sp, #192]
    ldp x26, x27, [sp, #208]
    ldp x28, x29, [sp, #224]
    add sp, sp, #(34 * 8)
    eret

    .macro VECTOR handler
    SAVE
    mov x0, sp
    bl \handler
    b trapret
    .endm

    .balign 0x800
vectors:
    .balign 0x80                    // current EL, SP0
    b .
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80                    // current EL, SPx: sync
    b v_kfault
    .balign 0x80                    // current EL, SPx: IRQ
    b v_kirq
    .balign 0x80
    b .
    .balign 0x80                    // SError
    b v_kfault
    .balign 0x80                    // lower EL, AArch64: sync (SVC, faults)
    b v_usync
    .balign 0x80                    // lower EL, AArch64: IRQ
    b v_uirq
    .balign 0x80
    b .
    .balign 0x80
    b v_usync

v_kfault:
    VECTOR kernel_trap
v_kirq:
    VECTOR kernel_irq
v_usync:
    VECTOR user_trap
v_uirq:
    VECTOR user_irq

    .section .bss.stack, "aw", %nobits
    .balign 16
    .skip 0x4000
boot_stack_top:
