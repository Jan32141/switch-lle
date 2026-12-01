/*
 * lleix kernel entry. Core 0 starts here at EL3 (AArch64 reset vector);
 * it drops to EL1 (Secure, AArch64) on the boot stack and calls kmain.
 * The vectors save a full frame (struct trapframe) on the current
 * process's kernel stack.
 */
    .arch armv8-a+fp+simd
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
    mov x2, #(3 << 20)              // FP/SIMD for user space (the kernel uses none)
    msr cpacr_el1, x2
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

    /* fp_save(struct fpstate *) / fp_load(const struct fpstate *) */
    .global fp_save, fp_load
fp_save:
    stp q0, q1, [x0, #0]
    stp q2, q3, [x0, #32]
    stp q4, q5, [x0, #64]
    stp q6, q7, [x0, #96]
    stp q8, q9, [x0, #128]
    stp q10, q11, [x0, #160]
    stp q12, q13, [x0, #192]
    stp q14, q15, [x0, #224]
    stp q16, q17, [x0, #256]
    stp q18, q19, [x0, #288]
    stp q20, q21, [x0, #320]
    stp q22, q23, [x0, #352]
    stp q24, q25, [x0, #384]
    stp q26, q27, [x0, #416]
    stp q28, q29, [x0, #448]
    stp q30, q31, [x0, #480]
    mrs x1, fpcr
    mrs x2, fpsr
    add x0, x0, #512
    stp x1, x2, [x0]
    ret
fp_load:
    ldp q0, q1, [x0, #0]
    ldp q2, q3, [x0, #32]
    ldp q4, q5, [x0, #64]
    ldp q6, q7, [x0, #96]
    ldp q8, q9, [x0, #128]
    ldp q10, q11, [x0, #160]
    ldp q12, q13, [x0, #192]
    ldp q14, q15, [x0, #224]
    ldp q16, q17, [x0, #256]
    ldp q18, q19, [x0, #288]
    ldp q20, q21, [x0, #320]
    ldp q22, q23, [x0, #352]
    ldp q24, q25, [x0, #384]
    ldp q26, q27, [x0, #416]
    ldp q28, q29, [x0, #448]
    ldp q30, q31, [x0, #480]
    add x0, x0, #512
    ldp x1, x2, [x0]
    msr fpcr, x1
    msr fpsr, x2
    ret

    .macro SAVE
    sub sp, sp, #(36 * 8)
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
    mrs x12, tpidr_el0
    str x12, [sp, #272]
    .endm

    /* Return from a trap: sp points at the frame. */
    .global trapret
trapret:
    ldr x12, [sp, #272]
    msr tpidr_el0, x12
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
    add sp, sp, #(36 * 8)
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
