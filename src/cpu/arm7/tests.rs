//! BPMP core tests: real ARM/Thumb code assembled with the host toolchain,
//! executed on a full machine. Programs finish by halting the BPMP through
//! the flow controller, like real firmware does.

use crate::machine::{Machine, StopReason};
use crate::testutil::{assemble, have_toolchain};

const BASE: u64 = 0x4001_0000;

const PRELUDE: &str = "
    .syntax unified
    .arm
    .global _start
    .macro HALT
        ldr r12, =0x60007004
        mov r11, #0x40000000
        str r11, [r12]
    1:  b 1b
    .endm
";

/// Runs the program with the interpreter and with the JIT and checks both
/// end in the same state.
fn run(src: &str) -> Machine {
    let bin = assemble("armv4t-none-eabi", &format!("{}\n{}", PRELUDE, src), BASE);
    let a = run_bin(&bin, false);
    let b = run_bin(&bin, true);
    assert_eq!(a.bpmp.r, b.bpmp.r, "JIT register state differs");
    assert_eq!(a.bpmp.cpsr, b.bpmp.cpsr, "JIT CPSR differs");
    assert_eq!(a.bpmp.instructions, b.bpmp.instructions, "JIT instruction count differs");
    assert_eq!(a.bus.clock.ticks, b.bus.clock.ticks, "JIT clock differs");
    b
}

fn run_bin(bin: &[u8], jit: bool) -> Machine {
    let mut m = Machine::new(false, 64 << 20);
    if jit {
        m.enable_jit();
    }
    m.bus.load(BASE, bin);
    m.start_bpmp(BASE as u32);
    m.bpmp.r[13] = 0x4000_f000;
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    let r = m.run(Some(2_000_000));
    assert_eq!(r, StopReason::Idle, "program did not halt; pc={:#x}", m.bpmp.pc());
    m
}

macro_rules! need_toolchain {
    () => {
        if !have_toolchain() {
            eprintln!("skipping: clang/lld not available");
            return;
        }
    };
}

#[test]
fn data_processing_and_flags() {
    need_toolchain!();
    let m = run("
    _start:
        mov r0, #5
        add r1, r0, r0, lsl #2      @ 25
        subs r2, r0, #5             @ 0, Z C
        mrs r3, cpsr
        mvn r4, #0                  @ 0xffffffff
        adds r5, r4, #1             @ 0, C Z
        adc r6, r0, #0              @ 5 + C = 6
        mov r7, #0x80000000
        movs r7, r7, asr #4         @ 0xf8000000, N
        rsb r8, r0, #100            @ 95
        mov r9, #3
        mul r10, r9, r1             @ 75
        HALT
    ");
    let r = &m.bpmp.r;
    assert_eq!(r[1], 25);
    assert_eq!(r[2], 0);
    assert_eq!(r[3] >> 28, 0b0110); // Z and C
    assert_eq!(r[5], 0);
    assert_eq!(r[6], 6);
    assert_eq!(r[7], 0xf800_0000);
    assert_eq!(r[8], 95);
    assert_eq!(r[10], 75);
}

#[test]
fn long_multiply_and_shifts() {
    need_toolchain!();
    let m = run("
    _start:
        ldr r0, =0xfffffffe          @ -2
        ldr r1, =0x12345678
        umull r2, r3, r0, r1
        smull r4, r5, r0, r1
        mov r6, #1
        mov r7, #33
        mov r8, r6, lsl r7          @ 0 (shift >= 32)
        movs r9, r1, ror #8         @ 0x78123456
        mov r10, #0
        mov r10, r1, rrx            @ C from previous movs (0) -> 0x091a2b3c
        HALT
    ");
    let r = &m.bpmp.r;
    let u = 0xffff_fffeu64 * 0x1234_5678u64;
    assert_eq!(((r[3] as u64) << 32) | r[2] as u64, u);
    let s = (-2i64 * 0x1234_5678i64) as u64;
    assert_eq!(((r[5] as u64) << 32) | r[4] as u64, s);
    assert_eq!(r[8], 0);
    assert_eq!(r[9], 0x7812_3456);
    assert_eq!(r[10], 0x091a_2b3c);
}

#[test]
fn loads_stores_and_block_transfers() {
    need_toolchain!();
    let m = run("
    _start:
        ldr r0, =0x40020000
        ldr r1, =0x11223344
        str r1, [r0]
        ldrb r2, [r0, #1]            @ 0x33
        ldrh r3, [r0, #2]            @ 0x1122
        mov r4, #0x80
        strb r4, [r0, #4]
        ldrsb r5, [r0, #4]           @ 0xffffff80
        ldr r6, [r0, #1]             @ rotated: 0x44112233
        mov r1, #1
        mov r2, #2
        mov r3, #3
        stmia r0!, {r1-r3}
        ldmdb r0, {r7-r9}            @ 1,2,3
        mov r1, #0xaa
        swp r10, r1, [r0]            @ old value
        ldr r2, [r0]
        HALT
    ");
    let r = &m.bpmp.r;
    assert_eq!(r[0], 0x4002_000c);
    assert_eq!(r[5], 0xffff_ff80);
    assert_eq!(r[6], 0x4411_2233);
    assert_eq!((r[7], r[8], r[9]), (1, 2, 3));
    assert_eq!(r[2], 0xaa);
    assert_eq!(r[10], 0);
}

#[test]
fn thumb_interworking() {
    need_toolchain!();
    let m = run("
    _start:
        adr r0, thumb_code + 1
        bx r0
    back:
        mov r8, #0x55
        HALT

        .thumb
        .thumb_func
    thumb_code:
        movs r1, #10
        movs r2, #0
    loop:
        adds r2, r2, r1
        subs r1, #1
        bne loop                     @ r2 = 55
        push {r2, lr}
        bl func
        pop {r2, r3}
        lsls r4, r2, #3              @ 440
        ldr r5, =0x40020100
        str r4, [r5, #4]
        ldr r6, [r5, #4]
        mov r9, sp
        adr r7, armback
        bx r7
    func:
        movs r3, #7
        mov r10, r3
        bx lr
        .align 2
        .arm
    armback:
        b back
    ");
    let r = &m.bpmp.r;
    assert_eq!(r[2], 55);
    assert_eq!(r[6], 440);
    assert_eq!(r[10], 7);
    assert_eq!(r[8], 0x55);
    assert_eq!(r[9], 0x4000_f000);
    assert!(!m.bpmp.thumb());
}

#[test]
fn swi_through_evp_and_mode_switch() {
    need_toolchain!();
    let m = run("
    _start:
        ldr r0, =0x6000f208          @ EVP_COP_SWI_VECTOR
        adr r1, swi_handler
        str r1, [r0]
        msr cpsr_c, #0xd3            @ SVC, IRQ/FIQ masked
        mov sp, #0x40000000
        add sp, sp, #0xe000
        msr cpsr_c, #0xdf            @ SYS mode (user bank)
        mov sp, #0x40000000
        add sp, sp, #0xd000
        mov r4, #1
        swi #0x42
        mov r6, sp                   @ SYS sp preserved
        mrs r7, cpsr
        HALT
    swi_handler:
        mrs r5, cpsr                 @ SVC mode
        mov r4, #2
        movs pc, lr
    ");
    let r = &m.bpmp.r;
    assert_eq!(r[4], 2);
    assert_eq!(r[5] & 0x1f, 0x13);
    assert_eq!(r[6], 0x4000_d000);
    assert_eq!(r[7] & 0x1f, 0x1f);
}

#[test]
fn uart_and_timer() {
    need_toolchain!();
    let m = run("
    _start:
        ldr r0, =0x70006000          @ UART-A
        adr r1, msg
    1:  ldrb r2, [r1], #1
        cmp r2, #0
        beq 2f
    3:  ldr r3, [r0, #0x14]          @ LSR
        tst r3, #0x20                @ THRE
        beq 3b
        strb r2, [r0]
        b 1b
    2:  ldr r4, =0x60005010          @ TIMERUS
        ldr r5, [r4]
        add r6, r5, #50              @ wait 50 us
    4:  ldr r7, [r4]
        cmp r7, r6
        blo 4b
        HALT
    msg: .asciz \"hello from the BPMP\\n\"
    ");
    assert_eq!(m.uart_output(0), "hello from the BPMP\n");
    assert!(m.bpmp.r[7] >= m.bpmp.r[6]);
}
