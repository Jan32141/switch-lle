/*
 * Benchmark firmware entry (Cortex-A57, all cores start here at EL3).
 * Each core drops to EL1 (Secure, AArch64) and runs bench_kernel(core);
 * the kernel then runs the workload at EL0. The EL1 vectors save the full
 * register frame on every exception, as Horizon's kernel does.
 */
    .section .text.start, "ax"
    .global _start
_start:
    mrs x0, mpidr_el1
    and x0, x0, #3
    ldr x1, =stacks_top
    lsl x2, x0, #14                 // 16 KiB per core
    sub x1, x1, x2
    mov sp, x1
    msr sp_el1, x1
    msr cptr_el3, xzr
    mov x2, #(3 << 20)              // FP/SIMD at EL0/EL1
    msr cpacr_el1, x2
    mov x2, #(1 << 10)              // SCR_EL3.RW: EL1 is AArch64 (Secure)
    msr scr_el3, x2
    ldr x2, =0x30d00800             // SCTLR_EL1 RES1 bits, MMU off
    msr sctlr_el1, x2
    adr x2, el1_vectors
    msr vbar_el1, x2
    adr x2, el1_entry
    msr elr_el3, x2
    mov x2, #0x3c5                  // EL1h, DAIF masked
    msr spsr_el3, x2
    isb
    eret

el1_entry:
    cbnz x0, 1f
    ldr x1, =__bss_start            // core 0 clears .bss
    ldr x2, =__bss_end
2:  cmp x1, x2
    b.hs 1f
    str xzr, [x1], #8
    b 2b
1:  bl bench_kernel
    b .

    /* Enter EL0 at x0 with stack x1 and argument x2; never returns. */
    .global enter_user
enter_user:
    msr elr_el1, x0
    msr sp_el0, x1
    msr spsr_el1, xzr               // EL0t, interrupts unmasked
    mov x0, x2
    isb
    eret

    /* Full frame: x0-x30, elr, spsr (34 words). */
    .macro ENTRY handler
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
    mrs x10, spsr_el1
    stp x30, x9, [sp, #240]
    str x10, [sp, #256]
    mov x0, sp
    bl \handler
    ldr x10, [sp, #256]
    ldp x30, x9, [sp, #240]
    msr elr_el1, x9
    msr spsr_el1, x10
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
    .endm

    .balign 0x800
el1_vectors:
    .balign 0x80                    // current EL, SP0
    b .
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80                    // current EL, SPx: sync
    b v_fault
    .balign 0x80                    // current EL, SPx: IRQ
    b v_irq
    .balign 0x80
    b .
    .balign 0x80
    b .
    .balign 0x80                    // lower EL, AArch64: sync (SVC)
    b v_sync_lower
    .balign 0x80                    // lower EL, AArch64: IRQ
    b v_irq
    .balign 0x80
    b .
    .balign 0x80
    b .

v_fault:
    ENTRY kernel_fault
v_irq:
    ENTRY irq_handler
v_sync_lower:
    ENTRY sync_lower

    .section .bss.stacks, "aw", %nobits
    .balign 16
    .skip 0x10000
stacks_top:
