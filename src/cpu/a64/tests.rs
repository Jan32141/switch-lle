//! AArch64 core tests: assembled programs run on CCPLEX core 0 starting at
//! EL3. Programs end with `hlt #0`.

use crate::machine::{Machine, StopReason};
use crate::testutil::{assemble, have_toolchain};

const BASE: u64 = 0x8000_0000;
const DATA: u64 = 0x8010_0000;

macro_rules! need_toolchain {
    () => {
        if !have_toolchain() {
            eprintln!("skipping: clang/lld not available");
            return;
        }
    };
}

fn machine_with(src: &str) -> Machine {
    let bin = assemble("aarch64-none-elf", &format!(".global _start\n{}", src), BASE);
    let mut m = Machine::new(false, 64 << 20);
    m.bus.load(BASE, &bin);
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    m.start_core(0, BASE);
    if std::env::var("A64_TRACE").is_ok() {
        m.cores[0].trace = true;
    }
    m
}

fn run(src: &str) -> Machine {
    let mut m = machine_with(src);
    if std::env::var("A64_JIT").is_ok() {
        m.enable_jit();
    }
    let r = m.run(Some(5_000_000));
    assert_eq!(r, StopReason::CoreStopped(0), "program did not reach HLT; pc={:#x}", m.cores[0].pc);
    m
}

fn x(m: &Machine, n: usize) -> u64 {
    m.cores[0].x[n]
}

#[test]
fn integer_alu() {
    need_toolchain!();
    let m = run("
    _start:
        mov x0, #0x1234
        movk x0, #0xabcd, lsl #48       // 0xabcd000000001234
        mov x1, #-1
        and x2, x1, #0x00ff00ff00ff00ff
        add w3, w1, #1                  // 0 (32-bit wrap)
        ubfx x4, x0, #48, #16           // 0xabcd
        sbfx x5, x0, #48, #16           // sign-extended 0xffffffffffffabcd
        mov x6, #0
        bfi x6, x0, #8, #8              // 0x3400
        extr x7, x0, x1, #16            // low 48 bits of x1, x0 low 16: 0x1234ffffffffffff
        mov x8, #10
        mov x9, #3
        udiv x10, x8, x9                // 3
        msub x11, x10, x9, x8           // 1
        sdiv x12, x1, x9                // 0 (-1/3)
        umulh x13, x1, x1               // 0xfffffffffffffffe
        smulh x14, x1, x1               // 0
        cmp x8, x9
        cset x15, gt                    // 1
        csinv x16, x8, x9, lt           // ~3
        ccmp x8, #10, #0, ne            // x8 == 10 -> Z
        cset x17, eq                    // 1
        clz x18, x4                     // 48
        rbit w19, w8                    // 0x50000000
        rev x20, x0
        adds x21, x1, #1                // 0, C Z
        mrs x22, nzcv
        lsl x23, x8, #60
        asr x24, x23, #62               // -2 (0xa0.. >> 62 sign = 0b10 -> -2)
        adr x25, _start
        adrp x26, _start
        mov w27, #0x80000000
        sxtw x28, w27
        hlt #0
    ");
    assert_eq!(x(&m, 0), 0xabcd_0000_0000_1234);
    assert_eq!(x(&m, 2), 0x00ff_00ff_00ff_00ff);
    assert_eq!(x(&m, 3), 0);
    assert_eq!(x(&m, 4), 0xabcd);
    assert_eq!(x(&m, 5), 0xffff_ffff_ffff_abcd);
    assert_eq!(x(&m, 6), 0x3400);
    assert_eq!(x(&m, 7), 0x1234_ffff_ffff_ffff);
    assert_eq!(x(&m, 10), 3);
    assert_eq!(x(&m, 11), 1);
    assert_eq!(x(&m, 12), 0);
    assert_eq!(x(&m, 13), 0xffff_ffff_ffff_fffe);
    assert_eq!(x(&m, 14), 0);
    assert_eq!(x(&m, 15), 1);
    assert_eq!(x(&m, 16), !3u64);
    assert_eq!(x(&m, 17), 1);
    assert_eq!(x(&m, 18), 48);
    assert_eq!(x(&m, 19), 0x5000_0000);
    assert_eq!(x(&m, 20), 0x3412_0000_0000_cdab);
    assert_eq!(x(&m, 21), 0);
    assert_eq!(x(&m, 22) >> 28, 0b0110);
    assert_eq!(x(&m, 24) as i64, -2);
    assert_eq!(x(&m, 25), BASE);
    assert_eq!(x(&m, 26), BASE);
    assert_eq!(x(&m, 28), 0xffff_ffff_8000_0000);
}

#[test]
fn loads_stores_and_exclusives() {
    need_toolchain!();
    let m = run(&format!(
        "
    _start:
        ldr x0, ={DATA:#x}
        mov sp, x0
        ldr x1, =0x1122334455667788
        str x1, [x0]
        ldrb w2, [x0, #1]               // 0x77
        ldrsh x3, [x0, #6]              // 0x1122
        ldrsw x4, [x0, #4]              // 0x11223344
        mov x5, #-2
        stp x1, x5, [sp, #-16]!
        ldp x6, x7, [sp], #16           // x6 = x1, x7 = -2
        mov x8, #2
        ldr x9, [x0, x8, lsl #3]        // DATA + 16 (zero)
        str w5, [x0, #16]
        ldr x10, [x0, #16]              // 0xfffffffe
        ldr x11, lit
        mov x12, #5
    retry:
        ldxr x13, [x0]
        add x13, x13, x12
        stxr w14, x13, [x0]
        cbnz w14, retry
        ldr x15, [x0]
        mov x16, sp
        ldur x17, [x0, #-8]
        hlt #0
        .align 3
    lit: .quad 0xcafebabedeadbeef
    "
    ));
    assert_eq!(x(&m, 2), 0x77);
    assert_eq!(x(&m, 3), 0x1122);
    assert_eq!(x(&m, 4), 0x1122_3344);
    assert_eq!(x(&m, 6), 0x1122_3344_5566_7788);
    assert_eq!(x(&m, 7) as i64, -2);
    assert_eq!(x(&m, 9), 0);
    assert_eq!(x(&m, 10), 0xffff_fffe);
    assert_eq!(x(&m, 11), 0xcafe_babe_dead_beef);
    assert_eq!(x(&m, 14), 0);
    assert_eq!(x(&m, 15), 0x1122_3344_5566_778d);
    assert_eq!(x(&m, 16), DATA);
    assert_eq!(x(&m, 17) as i64, -2); // written by the pre-indexed STP
}

#[test]
fn exception_levels_and_vectors() {
    need_toolchain!();
    // EL3 sets up vectors, drops to EL1, EL1 issues SVC (to EL1) and SMC (to EL3).
    let m = run("
    _start:
        adr x0, el3_vectors
        msr vbar_el3, x0
        mov x0, #(1 << 10) | 1          // SCR_EL3: RW (EL1 is AArch64), NS
        msr scr_el3, x0
        adr x0, el1_entry
        msr elr_el3, x0
        mov x0, #0x3c5                  // EL1h, DAIF masked
        msr spsr_el3, x0
        ldr x0, =0x80200000
        msr sp_el1, x0
        eret

    el1_entry:
        mrs x20, CurrentEL
        adr x0, el1_vectors
        msr vbar_el1, x0
        svc #0x1234
        mov x22, x21                    // value set by the SVC handler
        smc #0x55
        hlt #0                          // never reached: EL3 handler halts

        .balign 0x800
    el1_vectors:
        .balign 0x200
        .skip 0x200                     // current EL with SP0
        // current EL with SPx: sync
        mrs x21, esr_el1
        mrs x23, elr_el1
        eret

        .balign 0x800
    el3_vectors:
        .skip 0x400
        // lower EL AArch64: sync
        mrs x24, esr_el3
        mrs x25, CurrentEL
        mrs x26, spsr_el3
        hlt #0
    ");
    assert_eq!(x(&m, 20), 1 << 2);
    assert_eq!(x(&m, 21), (0x15 << 26) | (1 << 25) | 0x1234);
    assert_eq!(x(&m, 22), x(&m, 21));
    assert_eq!(x(&m, 24), (0x17 << 26) | (1 << 25) | 0x55);
    assert_eq!(x(&m, 25), 3 << 2);
    assert_eq!(x(&m, 26) & 0xf, 0b0101); // came from EL1h
}

#[test]
fn mmu_translation_and_faults() {
    need_toolchain!();
    // EL3 regime, 39-bit VA, 4K granule. Level 1 table at 0x80300000:
    //   entry 2 (VA 0x80000000-0xbfffffff) -> table L2 at 0x80301000
    //   L2 entry 0 (VA 0x80000000) = 2MB block identity (code)
    //   L2 entry 1 (VA 0x80200000) -> L3 at 0x80302000
    //   L3 entry 0: VA 0x80200000 -> PA 0x80400000 (page)
    // VA 0x80200000 + 0x1000 (L3 entry 1) is invalid -> data abort.
    let m = run("
    _start:
        adr x0, vectors
        msr vbar_el3, x0
        ldr x1, =0x80300000
        ldr x2, =0x80301000 | 3
        str x2, [x1, #16]               // L1[2] table
        ldr x3, =0x80301000
        ldr x4, =0x80000000 | (1 << 10) | 1
        str x4, [x3]                    // L2[0] block, AF
        ldr x5, =0x80302000 | 3
        str x5, [x3, #8]                // L2[1] table
        ldr x6, =0x80302000
        ldr x7, =0x80400000 | (1 << 10) | 3
        str x7, [x6]                    // L3[0] page
        msr ttbr0_el3, x1
        mov x8, #25                     // T0SZ = 25 (39-bit)
        msr tcr_el3, x8
        mov x8, #0xff
        msr mair_el3, x8
        isb
        mrs x9, sctlr_el3
        orr x9, x9, #1
        msr sctlr_el3, x9               // MMU on
        isb
        ldr x10, =0x80200010
        ldr x11, =0xfeedf00d
        str x11, [x10]                  // goes to PA 0x80400010
        ldr x12, =0x80201000
        ldr x13, [x12]                  // translation fault
        hlt #0
        .balign 0x800
    vectors:
        .skip 0x200
        mrs x20, esr_el3
        mrs x21, far_el3
        mrs x22, elr_el3
        bic x9, x9, #1
        msr sctlr_el3, x9               // MMU off
        isb
        ldr x23, =0x80400010
        ldr x24, [x23]
        hlt #0
    ");
    assert_eq!(x(&m, 20) >> 26, 0x25); // data abort, same EL
    assert_eq!(x(&m, 20) & 0x3f, 0b000111); // translation fault, level 3
    assert_eq!(x(&m, 21), 0x8020_1000);
    assert_eq!(x(&m, 24), 0xfeed_f00d);
}

#[test]
fn simd_basics_and_fp() {
    need_toolchain!();
    let m = run(&format!(
        "
    _start:
        ldr x0, ={DATA:#x}
        movi v0.16b, #3
        movi v1.4s, #0x10
        add v2.16b, v0.16b, v0.16b      // all 6
        addv b3, v2.16b                 // 96
        umov w4, v3.b[0]
        dup v5.4s, w4
        add v6.4s, v5.4s, v1.4s         // 112 each
        st1 {{v6.4s}}, [x0]
        ldr w7, [x0, #12]
        mov x8, #0xff
        fmov d9, x8
        cnt v10.8b, v9.8b               // popcount 8 in byte 0
        umov w11, v10.b[0]
        mov w12, #7
        scvtf d13, w12
        fmov d14, #0.5
        fmul d15, d13, d14              // 3.5
        fcvtzs w16, d15                 // 3
        fmov s29, #0.5
        fadd s17, s29, s29
        fmov w18, s17                   // 1.0f = 0x3f800000
        fcmp d15, d13
        cset x19, lt
        ins v20.d[1], x8
        mov x21, v20.d[1]
        ext v22.16b, v20.16b, v20.16b, #8
        mov x23, v22.d[0]
        ldr q24, [x0]
        mov w25, v24.s[3]
        zip1 v26.16b, v0.16b, v2.16b
        umov w27, v26.h[0]              // 0x0603
        movi v28.2d, #0xff00ff00ff00ff00
        mov x28, v28.d[1]
        hlt #0
    "
    ));
    assert_eq!(x(&m, 4), 96);
    assert_eq!(x(&m, 7), 112);
    assert_eq!(x(&m, 11), 8);
    assert_eq!(x(&m, 16), 3);
    assert_eq!(x(&m, 18), 0x3f80_0000);
    assert_eq!(x(&m, 19), 1); // 3.5 < 7.0
    assert_eq!(x(&m, 21), 0xff);
    assert_eq!(x(&m, 23), 0xff);
    assert_eq!(x(&m, 25), 112);
    assert_eq!(x(&m, 27), 0x0603);
    assert_eq!(x(&m, 28), 0xff00_ff00_ff00_ff00);
}

#[test]
fn aes_instructions_fips197() {
    need_toolchain!();
    use crate::crypto::aes::Aes;
    let key: Vec<u8> = (0u8..16).collect();
    let pt: Vec<u8> = (0u8..16).map(|i| i * 0x11).collect();
    let aes = Aes::new(&key);
    let mut rk = Vec::new();
    for r in 0..=10 {
        rk.extend_from_slice(&aes.round_key(r));
    }
    let mut m = machine_with(&format!(
        "
    _start:
        ldr x0, ={DATA:#x}
        add x1, x0, #0x100
        ld1 {{v0.16b}}, [x0]
        ld1 {{v1.16b, v2.16b, v3.16b, v4.16b}}, [x1], #64
        ld1 {{v5.16b, v6.16b, v7.16b, v8.16b}}, [x1], #64
        ld1 {{v9.16b, v10.16b, v11.16b}}, [x1]
        aese v0.16b, v1.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v2.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v3.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v4.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v5.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v6.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v7.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v8.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v9.16b
        aesmc v0.16b, v0.16b
        aese v0.16b, v10.16b
        eor v0.16b, v0.16b, v11.16b
        st1 {{v0.16b}}, [x0]
        // decrypt back with AESD/AESIMC using inverse-mixed round keys
        mov v12.16b, v0.16b
        eor v12.16b, v12.16b, v11.16b
        aesd v12.16b, v10.16b
        aesimc v12.16b, v12.16b
        hlt #0
    "
    ));
    m.bus.load(DATA, &pt);
    m.bus.load(DATA + 0x100, &rk);
    assert_eq!(m.run(Some(100_000)), StopReason::CoreStopped(0));
    let mut out = [0u8; 16];
    m.bus.read_bytes(DATA, &mut out);
    let expect = [0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a];
    assert_eq!(out, expect);
}

#[test]
fn sha256_instructions() {
    need_toolchain!();
    use crate::crypto::sha::sha256;
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98,
        0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8,
        0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
        0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let h0: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let mut src = format!(
        "
    _start:
        ldr x0, ={DATA:#x}
        add x1, x0, #0x100
        add x2, x0, #0x200
        ld1 {{v0.4s, v1.4s}}, [x0]
        ld1 {{v4.16b, v5.16b, v6.16b, v7.16b}}, [x1]
        rev32 v4.16b, v4.16b
        rev32 v5.16b, v5.16b
        rev32 v6.16b, v6.16b
        rev32 v7.16b, v7.16b
        mov v2.16b, v0.16b
        mov v3.16b, v1.16b
"
    );
    for i in 0..16 {
        let w = 4 + i % 4;
        src += &format!(
            "        ld1 {{v16.4s}}, [x2], #16
        add v16.4s, v16.4s, v{w}.4s
        mov v18.16b, v0.16b
        sha256h q0, q1, v16.4s
        sha256h2 q1, q18, v16.4s
"
        );
        if i < 12 {
            src += &format!(
                "        sha256su0 v{w}.4s, v{}.4s
        sha256su1 v{w}.4s, v{}.4s, v{}.4s
",
                4 + (i + 1) % 4,
                4 + (i + 2) % 4,
                4 + (i + 3) % 4
            );
        }
    }
    src += "        add v0.4s, v0.4s, v2.4s
        add v1.4s, v1.4s, v3.4s
        st1 {v0.4s, v1.4s}, [x0]
        hlt #0
";
    let mut m = machine_with(&src);
    let state: Vec<u8> = h0.iter().flat_map(|w| w.to_le_bytes()).collect();
    let mut block = b"abc".to_vec();
    block.push(0x80);
    block.resize(56, 0);
    block.extend_from_slice(&24u64.to_be_bytes());
    let k: Vec<u8> = K.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.bus.load(DATA, &state);
    m.bus.load(DATA + 0x100, &block);
    m.bus.load(DATA + 0x200, &k);
    assert_eq!(m.run(Some(100_000)), StopReason::CoreStopped(0));
    let mut out = [0u8; 32];
    m.bus.read_bytes(DATA, &mut out);
    let got: Vec<u8> = out.chunks(4).flat_map(|c| u32::from_le_bytes(c.try_into().unwrap()).to_be_bytes()).collect();
    assert_eq!(got, sha256(b"abc").to_vec());
}

#[test]
fn timer_interrupt_via_gic() {
    need_toolchain!();
    // EL3 with SCR_EL3.IRQ routes IRQs to EL3. Program the GIC for PPI 30,
    // arm the EL1 physical timer, WFI until the handler has run.
    let m = run("
    _start:
        adr x0, vectors
        msr vbar_el3, x0
        mov x0, #(1 << 1)               // SCR_EL3.IRQ
        msr scr_el3, x0
        ldr x1, =0x50041000             // GICD
        mov w2, #1
        str w2, [x1]                    // GICD_CTLR enable
        mov w2, #(1 << 30)
        str w2, [x1, #0x100]            // ISENABLER0: PPI 30
        ldr x3, =0x50042000             // GICC
        mov w2, #0xff
        str w2, [x3, #4]                // PMR
        mov w2, #1
        str w2, [x3]                    // GICC_CTLR enable
        mov x4, #1000
        msr cntp_tval_el0, x4           // fire in 1000 ticks of 19.2 MHz
        mov x4, #1
        msr cntp_ctl_el0, x4
        mov x20, #0
        msr daifclr, #2                 // unmask IRQ
    wait:
        wfi
        cbz x20, wait
        hlt #0
        .balign 0x800
    vectors:
        .skip 0x280                     // current EL, SPx, IRQ
        ldr w21, [x3, #0xc]             // IAR
        mov x5, #0
        msr cntp_ctl_el0, x5            // stop the timer
        str w21, [x3, #0x10]            // EOIR
        mov x20, #1
        eret
    ");
    assert_eq!(x(&m, 21), 30);
    assert_eq!(x(&m, 20), 1);
    assert!(m.bus.clock.cntpct() >= 1000);
}

#[test]
fn bpmp_starts_ccplex() {
    need_toolchain!();
    // The real boot flow in miniature: the BPMP programs the AArch64 reset
    // vector, releases CPU0 from reset through CAR and halts itself; the
    // A57 then prints over UART-A.
    let a64 = assemble(
        "aarch64-none-elf",
        "
        .global _start
    _start:
        ldr x0, =0x70006000
        adr x1, msg
    1:  ldrb w2, [x1], #1
        cbz w2, 2f
        strb w2, [x0]
        b 1b
    2:  mrs x3, mpidr_el1
        mrs x4, CurrentEL
        hlt #0
    msg: .asciz \"hello from Cortex-A57\\n\"
    ",
        0x8000_0000,
    );
    let bpmp = assemble(
        "armv4t-none-eabi",
        "
        .arm
        .global _start
    _start:
        ldr r0, =0x6000c230             @ SB_AA64_RESET_LOW
        ldr r1, =0x80000001             @ entry | AArch64
        str r1, [r0]
        mov r1, #0
        str r1, [r0, #4]                @ SB_AA64_RESET_HIGH
        ldr r0, =0x60006454             @ RST_CPUG_CMPLX_CLR
        ldr r1, =0x20010001             @ nonCPU, CORERESET0, CPURESET0
        str r1, [r0]
        ldr r0, =0x60007004             @ FLOW HALT_COP_EVENTS: stop
        mov r1, #0x40000000
        str r1, [r0]
    1:  b 1b
    ",
        0x4001_0000,
    );
    let mut m = Machine::new(false, 64 << 20);
    m.bus.load(0x8000_0000, &a64);
    m.bus.load(0x4001_0000, &bpmp);
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    m.start_bpmp(0x4001_0000);
    assert_eq!(m.run(Some(1_000_000)), StopReason::CoreStopped(0));
    assert_eq!(m.uart_output(0), "hello from Cortex-A57\n");
    assert_eq!(x(&m, 3), 0x8000_0000);
    assert_eq!(x(&m, 4), 3 << 2);
    assert!(m.bpmp.halted);
}

#[test]
fn simd_shift_right_narrow() {
    need_toolchain!();
    // strlen-style NUL search: CMEQ + SHRN #4 gives a nibble mask.
    let m = run("
    _start:
        mov x0, #0x4100
        movk x0, #0x4342, lsl #16
        mov x1, #-1
        fmov d1, x0
        mov v1.d[1], x1
        cmeq v1.16b, v1.16b, #0
        shrn v2.8b, v1.8h, #4
        fmov x2, d2
        mov x3, #0x1234
        fmov d4, x3
        mov v4.d[1], x3
        mvn v5.16b, v4.16b
        shrn2 v5.16b, v4.8h, #8
        mov x4, v5.d[0]
        mov x5, v5.d[1]
        hlt #0
    ");
    // Byte 0 is zero; bytes 4..7 of the low half are zero.
    assert_eq!(x(&m, 2), 0x0000_0000_ffff_000f);
    assert_eq!(x(&m, 4), !0x1234u64);
    assert_eq!(x(&m, 5), 0x0000_0012_0000_0012);
}

#[test]
fn simd_saturating_narrow_and_scalar_by_element() {
    need_toolchain!();
    let m = run("
    _start:
        // v1.2d = { 0x7fff_ffff_ffff (saturates), -0x300 }
        mov x0, #0x7fffffffffff
        mov x1, #-0x300
        fmov d1, x0
        mov v1.d[1], x1
        sqrshrn v2.2s, v1.2d, #8
        mov x2, v2.d[0]
        // unsigned saturation of a negative input is 0
        sqshrun v3.2s, v1.2d, #8
        mov x3, v3.d[0]
        // rounding: 0x180 >> 8 rounds to 2
        mov x4, #0x180
        fmov d4, x4
        uqrshrn s5, d4, #8
        fmov w5, s5
        // fmla s3, s1, v0.s[2]: 1 + 2 * 3
        fmov s6, #2.0
        fmov s7, #1.0
        movi v8.4s, #0
        fmov s9, #3.0
        mov v8.s[2], v9.s[0]
        fmla s7, s6, v8.s[2]
        fmov w6, s7
        hlt #0
    ");
    assert_eq!(x(&m, 2), 0xffff_fffd_7fff_ffff);
    assert_eq!(x(&m, 3), 0x0000_0000_ffff_ffff);
    assert_eq!(x(&m, 5), 2);
    assert_eq!(x(&m, 6), 7.0f32.to_bits() as u64);
}

#[test]
fn simd_scalar_fp_to_int() {
    need_toolchain!();
    let m = run("
    _start:
        fmov s1, #2.5
        fcvtzu s2, s1
        fmov w0, s2
        fmov s3, #-2.5
        fcvtzs s4, s3
        fmov w1, s4
        fcvtms s5, s3
        fmov w2, s5
        fcvtas s6, s1
        fmov w3, s6
        fcvtzu s7, s3
        fmov w4, s7
        fmov d8, #2.5
        fcvtpu d9, d8
        fmov x5, d9
        hlt #0
    ");
    assert_eq!(x(&m, 0), 2);
    assert_eq!(x(&m, 1), (-2i32) as u32 as u64);
    assert_eq!(x(&m, 2), (-3i32) as u32 as u64);
    assert_eq!(x(&m, 3), 3);
    assert_eq!(x(&m, 4), 0); // negative saturates to 0
    assert_eq!(x(&m, 5), 3);
}

#[test]
fn halfword_and_bitfield_ops_keep_16_bits() {
    need_toolchain!();
    let m = run(&format!("
    _start:
        ldr x0, ={DATA:#x}
        mov sp, x0
        mov w1, #0x2d0
        movk w1, #0x500, lsl #16
        // bitfield insert / extract of 16-bit fields
        mov w2, #0
        bfi w2, w1, #0, #16
        ubfx w3, w1, #16, #16
        sbfx w4, w1, #0, #12
        mov w5, #0xffff0000
        bfxil w5, w1, #0, #16
        uxth w6, w1
        lsr w7, w1, #16
        and w8, w7, #0xffff
        // halfword memory round trip
        mov x9, sp
        sub x9, x9, #64
        strh w1, [x9]
        ldrh w10, [x9]
        strh w7, [x9, #2]
        ldr w11, [x9]
        ldurh w12, [x9, #2]
        ldrsh w13, [x9]
        // SIMD halfword lanes
        dup v0.8h, w1
        umov w14, v0.h[3]
        ins v1.h[2], w7
        umov w15, v1.h[2]
        fmov s2, w1
        mov h3, v2.h[0]
        fmov w16, s3
        // halfword pair via stp/ldp
        stp w1, w7, [x9, #8]
        ldrh w17, [x9, #12]
        hlt #0
    "));
    assert_eq!(x(&m, 2), 0x2d0, "bfi");
    assert_eq!(x(&m, 3), 0x500, "ubfx");
    assert_eq!(x(&m, 4), 0x2d0, "sbfx");
    assert_eq!(x(&m, 5), 0xffff_02d0, "bfxil");
    assert_eq!(x(&m, 6), 0x2d0, "uxth");
    assert_eq!(x(&m, 8), 0x500, "and");
    assert_eq!(x(&m, 10), 0x2d0, "ldrh");
    assert_eq!(x(&m, 11), 0x0500_02d0, "strh pair");
    assert_eq!(x(&m, 12), 0x500, "ldurh");
    assert_eq!(x(&m, 13), 0x2d0, "ldrsh");
    assert_eq!(x(&m, 14), 0x2d0, "dup/umov h");
    assert_eq!(x(&m, 15), 0x500, "ins/umov h");
    assert_eq!(x(&m, 16), 0x2d0, "mov h");
    assert_eq!(x(&m, 17), 0x500, "ldrh after stp");
}

#[test]
fn fp_to_int_conversions_keep_full_width() {
    need_toolchain!();
    let m = run("
    _start:
        mov w0, #1280
        ucvtf s0, w0
        fcvtzu w1, s0
        mov w0, #720
        scvtf s1, w0
        fcvtzs w2, s1
        fcvtzu x3, s0
        fmov d2, #2.5
        ldr x4, =0x4093880000000000   // 1250.0
        fmov d3, x4
        fcvtzu w5, d3
        fcvtzs x6, d3
        hlt #0
    ");
    assert_eq!(x(&m, 1), 1280, "fcvtzu w, s");
    assert_eq!(x(&m, 2), 720, "fcvtzs w, s");
    assert_eq!(x(&m, 3), 1280, "fcvtzu x, s");
    assert_eq!(x(&m, 5), 1250, "fcvtzu w, d");
    assert_eq!(x(&m, 6), 1250, "fcvtzs x, d");
}

#[test]
fn simd_scalar_int_to_fp() {
    need_toolchain!();
    let m = run("
    _start:
        mov w0, #1280
        fmov s0, w0
        ucvtf s1, s0
        fcvtzu w1, s1
        mov w0, #720
        fmov s2, w0
        scvtf s3, s2
        fcvtzs w2, s3
        mov x0, #1250
        fmov d4, x0
        ucvtf d5, d4
        fcvtzu x3, d5
        hlt #0
    ");
    assert_eq!(x(&m, 1), 1280, "ucvtf s, s");
    assert_eq!(x(&m, 2), 720, "scvtf s, s");
    assert_eq!(x(&m, 3), 1250, "ucvtf d, d");
}

#[test]
fn jit_simd_matches_interpreter() {
    need_toolchain!();
    let src = format!(
        "
    _start:
        mov x0, #(3 << 20)
        msr cpacr_el1, x0
        ldr x0, ={DATA:#x}
        ld1 {{v0.16b, v1.16b, v2.16b, v3.16b}}, [x0]
        and v4.16b, v0.16b, v1.16b
        bic v5.16b, v0.16b, v1.16b
        orr v6.16b, v0.16b, v1.16b
        orn v7.16b, v0.16b, v1.16b
        eor v8.16b, v0.16b, v1.16b
        mov v9.16b, v2.16b
        orr v10.8b, v0.8b, v1.8b
        eor v11.8b, v2.8b, v3.8b
        add v12.16b, v0.16b, v1.16b
        add v13.8h, v0.8h, v1.8h
        add v14.4s, v0.4s, v1.4s
        add v15.2d, v0.2d, v1.2d
        sub v16.4s, v0.4s, v1.4s
        add v17.2s, v2.2s, v3.2s
        mov v18.16b, v0.16b
        aese v18.16b, v1.16b
        aesmc v19.16b, v18.16b
        mov v20.16b, v2.16b
        aesd v20.16b, v3.16b
        aesimc v21.16b, v20.16b
        mov v22.16b, v0.16b
        sha256h q22, q1, v2.4s
        mov v23.16b, v1.16b
        sha256h2 q23, q0, v3.4s
        mov v24.16b, v2.16b
        sha256su0 v24.4s, v3.4s
        mov v25.16b, v3.16b
        sha256su1 v25.4s, v0.4s, v1.4s
        mov v26.16b, v0.16b
        sha1c q26, s1, v2.4s
        sha1h s27, s3
        rev32 v28.16b, v0.16b
        ldr x1, =0x1122334455667788
        ins v29.d[1], x1
        ins v29.s[1], w1
        ins v29.h[5], w1
        ins v29.b[15], w1
        umov w2, v0.b[9]
        umov w3, v0.h[3]
        umov w4, v0.s[2]
        mov x5, v0.d[1]
        mov v30.d[0], x2
        mov v30.d[1], x3
        mov v31.d[0], x4
        mov v31.d[1], x5
        add x6, x0, #0x40
        stp q0, q1, [x6]
        stp d2, d3, [x6, #32]!
        str s4, [x6, #16]
        stur q5, [x6, #-8]
        str q6, [x6], #48
        ldp q7, q8, [x0, #0x40]
        ldr d9, [x0, #0x60]
        ldp s10, s11, [x0, #0x44]
        ldur q12, [x0, #0x63]
        ldr q13, [x0], #16
        ldr q14, [x0, #0x10]!
        mov v15.d[0], x0
        mov v15.d[1], x6
        hlt #0
    "
    );
    let data: Vec<u8> = (0..64u32).map(|i| (i.wrapping_mul(0x9d) ^ 0x5a) as u8).collect();
    let mut results = Vec::new();
    for jit in [false, true] {
        let mut m = machine_with(&src);
        m.bus.load(DATA, &data);
        if jit {
            m.enable_jit();
        }
        let r = m.run(Some(1_000_000));
        assert_eq!(r, StopReason::CoreStopped(0));
        results.push(m.cores[0].vreg);
    }
    for k in 0..32 {
        assert_eq!(results[0][k], results[1][k], "v{} differs between interpreter and JIT", k);
    }
}

#[test]
fn jit_integer_extras_match_interpreter() {
    need_toolchain!();
    let src = "
    _start:
        ldr x0, =0x8123456789abcdef
        ldr x1, =0x00f0ff00ff0f00f1
        mov x2, #13
        mov x3, #77
        lsl x4, x0, x2
        lsr x5, x0, x3
        asr x6, x0, x2
        ror x7, x0, x3
        lsl w8, w0, w2
        asr w9, w0, w3
        rev x10, x0
        rev w11, w0
        rev32 x12, x0
        clz x13, x1
        clz w14, w1
        mov x15, #0
        clz x15, x15
        umull x16, w0, w1
        smull x17, w0, w1
        umaddl x18, w0, w1, x2
        smsubl x19, w0, w1, x3
        umulh x20, x0, x1
        smulh x21, x0, x1
        msr tpidr_el0, x0
        mrs x22, tpidr_el0
        nop
        yield
        dmb ish
        dsb sy
        hlt #0
    ";
    let mut results = Vec::new();
    for jit in [false, true] {
        let mut m = machine_with(src);
        if jit {
            m.enable_jit();
        }
        let r = m.run(Some(1_000_000));
        assert_eq!(r, StopReason::CoreStopped(0));
        results.push(m.cores[0].x);
    }
    for k in 0..31 {
        assert_eq!(results[0][k], results[1][k], "x{} differs between interpreter and JIT", k);
    }
}

#[test]
fn simd_fp_pairwise() {
    need_toolchain!();
    let m = run(&format!(
        "
    _start:
        mov x0, #(3 << 20)
        msr cpacr_el1, x0
        ldr x0, ={DATA:#x}
        ldr x1, =0x4000000040a00000 // [5.0, 2.0]
        ldr x2, =0x4080000040400000 // [3.0, 4.0]
        mov v1.d[0], x1
        mov v1.d[1], x2
        ldr x1, =0x3f8000003f000000 // [0.5, 1.0]
        ldr x2, =0x41200000c0000000 // [-2.0, 10.0]
        mov v2.d[0], x1
        mov v2.d[1], x2
        faddp v3.4s, v1.4s, v2.4s
        faddp v4.2s, v1.2s, v2.2s
        fmaxp v5.4s, v1.4s, v2.4s
        fminp v6.4s, v1.4s, v2.4s
        frsqrte v7.4s, v1.4s
        frecpe v8.4s, v1.4s
        frsqrts v9.4s, v1.4s, v2.4s
        frecps v10.4s, v1.4s, v2.4s
        fcmgt v11.4s, v2.4s, #0.0
        facge v12.4s, v1.4s, v2.4s
        hlt #0
    "
    ));
    let f = |r: usize, e: usize| f32::from_bits((m.cores[0].vreg[r] >> (32 * e)) as u32);
    assert_eq!([f(3, 0), f(3, 1), f(3, 2), f(3, 3)], [7.0, 7.0, 1.5, 8.0]);
    assert_eq!([f(4, 0), f(4, 1)], [7.0, 1.5]);
    assert_eq!(m.cores[0].vreg[4] >> 64, 0);
    assert_eq!([f(5, 0), f(5, 1), f(5, 2), f(5, 3)], [5.0, 4.0, 1.0, 10.0]);
    assert_eq!([f(6, 0), f(6, 1), f(6, 2), f(6, 3)], [2.0, 3.0, 0.5, -2.0]);
    assert!((f(7, 1) - 1.0 / 2f32.sqrt()).abs() < 1e-6);
    assert_eq!(f(8, 0), 0.2);
    assert_eq!(f(9, 1), (3.0 - 2.0) / 2.0); // (3 - 2*1)/2
    assert_eq!(f(10, 0), 2.0 - 5.0 * 0.5);
    assert_eq!(m.cores[0].vreg[11] as u32, u32::MAX);
    assert_eq!((m.cores[0].vreg[11] >> 64) as u32, 0);
    assert_eq!((m.cores[0].vreg[12] >> 64) as u32, u32::MAX); // |3| >= |-2|
    assert_eq!((m.cores[0].vreg[12] >> 96) as u32, 0); // |4| < |10|
}

#[test]
fn simd_rounding_shift_right() {
    need_toolchain!();
    // 0x4f1e2610 = srshr v16.8h, v16.8h, #2 (seen in the system setup).
    let m = run("
    _start:
        mov x0, #0x0005
        movk x0, #0xfffb, lsl #16
        movk x0, #0x0006, lsl #32
        movk x0, #0x7fff, lsl #48
        fmov d16, x0
        .inst 0x4f1e2610
        fmov x1, d16
        // ursra: d += round(a >> 2), unsigned
        mov x2, #0x0007
        fmov d3, x2
        mov x4, #0x0100
        fmov d5, x4
        ursra v5.4h, v3.4h, #2
        fmov x5, d5
        hlt #0
    ");
    // 5 -> 1, -5 -> -1, 6 -> 2, 0x7fff -> 0x2000 (rounded, no overflow)
    assert_eq!(x(&m, 1), 0x2000_0002_ffff_0001);
    assert_eq!(x(&m, 5), 0x0102);
}

#[test]
fn simd_signed_saturating_narrow() {
    need_toolchain!();
    // 0x0e2149f0 = sqxtn v16.8b, v15.8h (seen after confirming the user in setup).
    let m = run("
    _start:
        mov x0, #0x0005
        movk x0, #0xff80, lsl #16
        movk x0, #0x0100, lsl #32
        movk x0, #0xfe00, lsl #48
        fmov d15, x0
        mov v15.d[1], x0
        .inst 0x0e2149f0
        fmov x1, d16
        mov x2, v16.d[1]
        hlt #0
    ");
    // 5 -> 5, -128 -> -128, 256 -> 127, -512 -> -128 (twice); high half cleared
    assert_eq!(x(&m, 1), 0x807f_8005_807f_8005);
    assert_eq!(x(&m, 2), 0);
}

#[test]
fn lse_atomics() {
    need_toolchain!();
    let m = run("
        .arch armv8.2-a+lse+rcpc
    _start:
        ldr x9, =0x80100000
        mov x0, #10
        str x0, [x9]
        mov x1, #5
        ldaddal x1, x2, [x9]            // x2 = 10, mem = 15
        mov x1, #3
        ldclr x1, x3, [x9]              // x3 = 15, mem = 12
        mov x1, #7
        swpal x1, x4, [x9]              // x4 = 12, mem = 7
        mov x5, #7
        mov x6, #99
        casal x5, x6, [x9]              // equal: x5 = 7, mem = 99
        mov x7, #1
        mov x8, #2
        cas x7, x8, [x9]                // differs: x7 = 99, mem stays 99
        mov w10, #-1
        add x23, x9, #8
        str w10, [x23]
        mov w11, #1
        ldsmax w11, w12, [x23]          // w12 = -1, mem = 1
        mov w11, #0x80
        stsetb w11, [x23]               // mem byte 0x81
        ldr w13, [x23]
        ldapr x14, [x9]                 // 99
        add x15, x9, #16
        stp xzr, xzr, [x15]
        mov x16, #0
        mov x17, #0
        mov x18, #0x11
        mov x19, #0x22
        caspal x16, x17, x18, x19, [x15] // equal: mem = 0x11, 0x22
        ldp x20, x21, [x15]
        ldr x22, [x9]
        hlt #0
    ");
    assert_eq!(x(&m, 2), 10);
    assert_eq!(x(&m, 3), 15);
    assert_eq!(x(&m, 4), 12);
    assert_eq!(x(&m, 5), 7);
    assert_eq!(x(&m, 7), 99);
    assert_eq!(x(&m, 12), 0xffff_ffff);
    assert_eq!(x(&m, 13), 0x81);
    assert_eq!(x(&m, 14), 99);
    assert_eq!((x(&m, 16), x(&m, 17)), (0, 0));
    assert_eq!((x(&m, 20), x(&m, 21)), (0x11, 0x22));
    assert_eq!(x(&m, 22), 99);
}
