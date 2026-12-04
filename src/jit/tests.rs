//! Differential tests: random instruction sequences must leave exactly the
//! same state whether interpreted or translated.

use crate::cpu::arm7::FLAG_T;
use crate::machine::{Machine, StopReason};

const BASE: u32 = 0x4001_0000;
const SCRATCH_IRAM: u32 = 0x4002_0000;
const SCRATCH_DRAM: u32 = 0x8010_0000;

/// Odd seeds use DRAM for data, even seeds IRAM.
fn scratch_base(seed: u64) -> u32 {
    if seed & 1 != 0 {
        SCRATCH_DRAM
    } else {
        SCRATCH_IRAM
    }
}

/// Halt through the flow controller (ARM code).
const HALT: [u32; 6] = [
    0xe3a0_c206, // mov r12, #0x60000000
    0xe38c_ca07, // orr r12, r12, #0x7000
    0xe38c_c004, // orr r12, r12, #4
    0xe3a0_b101, // mov r11, #0x40000000
    0xe58c_b000, // str r11, [r12]
    0xeaff_fffe, // b .
];

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }

    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
}

fn random_arm(rng: &mut Rng, remaining: u32) -> u32 {
    let cond = if rng.below(3) == 0 { rng.below(15) } else { 0xe } << 28;
    let rd = rng.below(11) << 12;
    let rn = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15][rng.below(12) as usize] << 16;
    let rm = rng.below(11);
    match rng.below(10) {
        0..=2 => {
            // data processing, immediate
            let opcode = rng.below(16);
            let s = if (8..12).contains(&opcode) { 1 } else { rng.below(2) };
            cond | 0x0200_0000 | (opcode << 21) | (s << 20) | rn | rd | rng.below(0x1000)
        }
        3..=5 => {
            // data processing, register shifted by immediate
            let opcode = rng.below(16);
            let s = if (8..12).contains(&opcode) { 1 } else { rng.below(2) };
            cond | (opcode << 21) | (s << 20) | rn | rd | (rng.below(32) << 7) | (rng.below(4) << 5) | rm
        }
        6 => {
            // MUL / MLA
            cond | 0x90 | (rng.below(4) << 20) | (rng.below(11) << 16) | rd | (rng.below(11) << 8) | rm
        }
        7 => {
            // LDR / STR [sp, #imm] with random P/U/B/W/L
            let p = rng.below(2);
            let w = if p == 1 { rng.below(2) } else { 0 };
            cond | 0x0400_0000
                | (p << 24)
                | (rng.below(2) << 23)
                | (rng.below(2) << 22)
                | (w << 21)
                | (rng.below(2) << 20)
                | (13 << 16)
                | rd
                | rng.below(0x40)
        }
        8 => {
            // halfword / signed transfers [sp, #imm]
            let load = rng.below(2);
            let sh = if load == 1 { 1 + rng.below(3) } else { 1 };
            let p = rng.below(2);
            let w = if p == 1 { rng.below(2) } else { 0 };
            let imm = rng.below(0x40);
            cond | (p << 24)
                | (rng.below(2) << 23)
                | (1 << 22)
                | (w << 21)
                | (load << 20)
                | (13 << 16)
                | rd
                | ((imm & 0xf0) << 4)
                | 0x90
                | (sh << 5)
                | (imm & 0xf)
        }
        _ => {
            // forward branch within the program
            let skip = rng.below(remaining.min(4));
            cond | 0x0a00_0000 | (rng.below(2) << 24) | (skip.wrapping_sub(1) & 0x00ff_ffff)
        }
    }
}

fn random_thumb(rng: &mut Rng, remaining: u32) -> u16 {
    // r6 = scratch base, r7 = half of it (for [r7, r7]); never destinations.
    let lo = |rng: &mut Rng| rng.below(6) as u16;
    let r = match rng.below(13) {
        0 => (rng.below(3) << 11) as u16 | ((rng.below(32) as u16) << 6) | (lo(rng) << 3) | lo(rng),
        1 => 0x1800 | ((rng.below(4) as u16) << 9) | (lo(rng) << 6) | (lo(rng) << 3) | lo(rng),
        2 | 3 => 0x2000 | ((rng.below(4) as u16) << 11) | (lo(rng) << 8) | rng.below(256) as u16,
        4 | 5 => 0x4000 | ((rng.below(16) as u16) << 6) | (lo(rng) << 3) | lo(rng),
        6 => {
            // hi register ADD / CMP / MOV (destination never sp/lr/pc)
            let op = rng.below(3) as u16;
            let rd = [0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12][rng.below(11) as usize] as u16;
            let rs = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 15][rng.below(11) as usize] as u16;
            0x4400 | (op << 8) | ((rd & 8) << 4) | (rs << 3) | (rd & 7)
        }
        7 => 0x4800 | (lo(rng) << 8) | rng.below(256) as u16,
        8 => 0x9000 | ((rng.below(2) as u16) << 11) | (lo(rng) << 8) | rng.below(16) as u16,
        9 => 0xa000 | ((rng.below(2) as u16) << 11) | (lo(rng) << 8) | rng.below(256) as u16,
        10 => {
            // [r6 + imm] word/byte/halfword
            if rng.below(2) == 0 {
                0x6000 | ((rng.below(4) as u16) << 11) | ((rng.below(8) as u16) << 6) | (6 << 3) | lo(rng)
            } else {
                0x8000 | ((rng.below(2) as u16) << 11) | ((rng.below(8) as u16) << 6) | (6 << 3) | lo(rng)
            }
        }
        11 => {
            let skip = rng.below(remaining.min(4)) as u16;
            0xd000 | ((rng.below(14) as u16) << 8) | (skip.wrapping_sub(1) & 0xff)
        }
        _ => {
            // register offset load/store with r7 base and r7 offset (even)
            0x5000 | ((rng.below(8) as u16) << 9) | (7 << 6) | (7 << 3) | lo(rng)
        }
    };
    r
}

fn setup(code: &[u8], thumb: bool, seed: u64, jit: bool) -> Machine {
    let mut m = Machine::new(false, 64 << 20);
    if jit {
        m.enable_jit();
    }
    m.bus.load(BASE as u64, code);
    let mut scratch = vec![0u8; 0x400];
    let mut rng = Rng(seed ^ 0x9e37_79b9_7f4a_7c15);
    for b in scratch.iter_mut() {
        *b = rng.next() as u8;
    }
    let base = scratch_base(seed);
    m.bus.load((base - 0x200) as u64, &scratch);
    m.start_bpmp(BASE);
    for i in 0..13 {
        m.bpmp.r[i] = rng.next();
    }
    m.bpmp.r[13] = base;
    // A small even value so [r7 + r7] stays in the scratch area.
    m.bpmp.r[6] = base + rng.below(0x40);
    m.bpmp.r[7] = base / 2 + (rng.below(0x40) & !1);
    if thumb {
        m.bpmp.cpsr |= FLAG_T;
    }
    m.bpmp.cpsr = (m.bpmp.cpsr & 0x0fff_ffff) | (rng.next() & 0xf000_0000);
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    m
}

fn compare(code: &[u8], thumb: bool, seed: u64) {
    let mut a = setup(code, thumb, seed, false);
    let mut b = setup(code, thumb, seed, true);
    assert_eq!(a.run(Some(100_000)), StopReason::Idle, "seed {seed}: interpreter did not halt");
    assert_eq!(b.run(Some(100_000)), StopReason::Idle, "seed {seed}: JIT did not halt");
    let mut ma = vec![0u8; 0x400];
    let mut mb = vec![0u8; 0x400];
    a.bus.read_bytes((scratch_base(seed) - 0x200) as u64, &mut ma);
    b.bus.read_bytes((scratch_base(seed) - 0x200) as u64, &mut mb);
    let ctx = format!("seed {seed} thumb {thumb}");
    assert_eq!(a.bpmp.r, b.bpmp.r, "{ctx}: registers");
    assert_eq!(a.bpmp.cpsr, b.bpmp.cpsr, "{ctx}: cpsr");
    assert_eq!(a.bpmp.instructions, b.bpmp.instructions, "{ctx}: instruction count");
    assert_eq!(a.bus.clock.ticks, b.bus.clock.ticks, "{ctx}: clock");
    assert!(ma == mb, "{ctx}: memory");
    assert!(b.jit.as_ref().unwrap().blocks_compiled > 0, "{ctx}: nothing was translated");
}

#[test]
fn random_arm_blocks_match_interpreter() {
    for seed in 1..400u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d));
        let n = 8 + rng.below(80);
        let mut code = Vec::new();
        for i in 0..n {
            code.extend_from_slice(&random_arm(&mut rng, n - i).to_le_bytes());
        }
        for w in HALT {
            code.extend_from_slice(&w.to_le_bytes());
        }
        compare(&code, false, seed);
    }
}

#[test]
fn random_thumb_blocks_match_interpreter() {
    for seed in 1..400u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(7));
        let n = 8 + rng.below(80);
        let mut code = Vec::new();
        for i in 0..n {
            code.extend_from_slice(&random_thumb(&mut rng, n - i).to_le_bytes());
        }
        if code.len() % 4 != 0 {
            code.extend_from_slice(&0x46c0u16.to_le_bytes()); // nop
        }
        code.extend_from_slice(&0x4778u16.to_le_bytes()); // bx pc
        code.extend_from_slice(&0x46c0u16.to_le_bytes());
        for w in HALT {
            code.extend_from_slice(&w.to_le_bytes());
        }
        compare(&code, true, seed);
    }
}

#[test]
fn self_modifying_code() {
    let mut code = Vec::new();
    for w in [
        0xe59f_0020, // ldr r0, [pc, #32]   (the literal after HALT)
        0xe58f_0000, // str r0, [pc]        (overwrites the instruction at +12)
        0xe3a0_1001, // mov r1, #1
        0xe3a0_1002, // mov r1, #2          -> becomes mov r1, #7
    ] {
        code.extend_from_slice(&u32::to_le_bytes(w));
    }
    for w in HALT {
        code.extend_from_slice(&w.to_le_bytes());
    }
    code.extend_from_slice(&0xe3a0_1007u32.to_le_bytes());
    compare(&code, false, 2);
    let mut m = setup(&code, false, 2, true);
    m.run(Some(1000));
    assert_eq!(m.bpmp.r[1], 7);
}

// --- A64 -------------------------------------------------------------------

const A64_BASE: u64 = 0x8000_0000;
const A64_HLT: u32 = 0xd440_0000;

const A64_DATA: u64 = 0x8010_8000;

/// Random load/store on bases x0..x3 / SP (all pointing into the data
/// area) with index registers x4..x7 (small values); data registers x8..x30.
fn random_a64_mem(rng: &mut Rng) -> u32 {
    let rn = [0, 1, 2, 3, 31][rng.below(5) as usize];
    let rt = 8 + rng.below(23);
    let rt2 = 8 + rng.below(23);
    let size = rng.below(4);
    let opc = match rng.below(4) {
        3 if size >= 2 => 1, // no sign-extending load of words/doublewords to 32 bits
        o => o,
    };
    match rng.below(4) {
        0 => size << 30 | 0x3900_0000 | opc << 22 | rng.below(64) << 10 | rn << 5 | rt,
        1 => size << 30 | 0x3800_0000 | opc << 22 | rng.below(512) << 12 | [0, 1, 3][rng.below(3) as usize] << 10
            | rn << 5 | rt,
        2 => size << 30 | 0x3820_0800 | opc << 22 | (4 + rng.below(4)) << 16 | [2, 3, 6, 7][rng.below(4) as usize] << 13
            | rng.below(2) << 12 | rn << 5 | rt,
        _ => [0, 2][rng.below(2) as usize] << 30 | 0x2800_0000 | rng.below(4) << 23 | rng.below(2) << 22
            | rng.below(128) << 15 | rt2 << 10 | rn << 5 | rt,
    }
}

fn random_a64(rng: &mut Rng, remaining: u32, mem: bool) -> u32 {
    let sf = rng.below(2) << 31;
    let r = |rng: &mut Rng| if mem { 8 + rng.below(23) } else { rng.below(32) };
    loop {
        if mem && rng.below(3) == 0 {
            return random_a64_mem(rng);
        }
        let i = match rng.below(17) {
            0 => sf | rng.below(8) << 29 & 0x6000_0000 | 0x1100_0000 | rng.below(2) << 22 | rng.below(0x1000) << 10
                | r(rng) << 5 | r(rng),
            1 => {
                let amount = if sf != 0 { rng.below(64) } else { rng.below(32) };
                sf | rng.below(4) << 29 | 0x0b00_0000 | rng.below(3) << 22 | r(rng) << 16 | amount << 10 | r(rng) << 5
                    | r(rng)
            }
            2 | 3 => {
                let amount = if sf != 0 { rng.below(64) } else { rng.below(32) };
                sf | rng.below(4) << 29 | 0x0a00_0000 | rng.below(4) << 22 | rng.below(2) << 21 | r(rng) << 16
                    | amount << 10 | r(rng) << 5 | r(rng)
            }
            4 => {
                let n = if sf != 0 { rng.below(2) } else { 0 };
                let (immr, imms) = (rng.below(64), rng.below(64));
                let ds = if sf != 0 { 64 } else { 32 };
                if crate::cpu::a64::decode_bit_masks(n, imms, immr, true, ds).is_none() {
                    continue;
                }
                sf | rng.below(4) << 29 | 0x1200_0000 | n << 22 | immr << 16 | imms << 10 | r(rng) << 5 | r(rng)
            }
            5 => {
                let opc = [0, 2, 3][rng.below(3) as usize];
                let hw = if sf != 0 { rng.below(4) } else { rng.below(2) };
                sf | opc << 29 | 0x1280_0000 | hw << 21 | rng.below(0x10000) << 5 | r(rng)
            }
            6 => rng.below(2) << 31 | rng.below(4) << 29 | 0x1000_0000 | rng.below(0x80000) << 5 | r(rng),
            7 => {
                let ds = if sf != 0 { 64 } else { 32 };
                sf | [0, 2][rng.below(2) as usize] << 29 | 0x1300_0000 | (sf >> 31) << 22 | rng.below(ds) << 16
                    | rng.below(ds) << 10 | r(rng) << 5 | r(rng)
            }
            8 => sf | rng.below(2) << 30 | 0x1a80_0000 | r(rng) << 16 | rng.below(16) << 12 | rng.below(2) << 10
                | r(rng) << 5 | r(rng),
            // UDIV / SDIV
            14 => sf | 0x1ac0_0800 | r(rng) << 16 | rng.below(2) << 10 | r(rng) << 5 | r(rng),
            // ADD / SUB (extended register)
            15 => sf | rng.below(4) << 29 | 0x0b20_0000 | r(rng) << 16 | rng.below(8) << 13 | rng.below(5) << 10
                | r(rng) << 5 | r(rng),
            // CCMP / CCMN (register / immediate)
            16 => sf | rng.below(2) << 30 | 0x3a40_0000 | r(rng) << 16 | rng.below(16) << 12 | rng.below(2) << 11
                | r(rng) << 5 | rng.below(16),
            // MADD/MSUB, ADC/SBC
            9 => sf | 0x1b00_0000 | r(rng) << 16 | rng.below(2) << 15 | r(rng) << 10 | r(rng) << 5 | r(rng),
            10 => sf | rng.below(4) << 29 | 0x1a00_0000 | r(rng) << 16 | r(rng) << 5 | r(rng),
            // forward branches that stay inside the sequence
            11 => 0x5400_0000 | (1 + rng.below(remaining)) << 5 | rng.below(15),
            12 => {
                let off = 1 + rng.below(remaining);
                if rng.below(2) == 0 {
                    sf | 0x3400_0000 | rng.below(2) << 24 | off << 5 | r(rng)
                } else {
                    let b = rng.below(64);
                    (b >> 5) << 31 | 0x3600_0000 | rng.below(2) << 24 | (b & 31) << 19 | off << 5 | r(rng)
                }
            }
            _ => 0x1400_0000 | (1 + rng.below(remaining)),
        };
        return i;
    }
}

fn a64_setup(code: &[u32], seed: u64, jit: bool, mem: bool) -> Machine {
    let mut m = Machine::new(false, 64 << 20);
    let bytes: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.bus.load(A64_BASE, &bytes);
    m.start_core(0, A64_BASE);
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(3));
    let c = &mut m.cores[0];
    for x in c.x.iter_mut() {
        *x = ((rng.next() as u64) << 32) | rng.next() as u64;
        if rng.below(4) == 0 {
            *x &= 0xff;
        }
    }
    c.sp_el[3] = ((rng.next() as u64) << 32) | rng.next() as u64;
    c.set_nzcv((rng.next() as u64) << 28);
    // Vector registers: random, with some small and some special floats.
    for v in c.vreg.iter_mut() {
        let w = |r: &mut Rng| -> u32 {
            match r.below(8) {
                0 => f32::NAN.to_bits(),
                1 => 0x8000_0000,
                2 => (r.below(200) as f32 - 100.0).to_bits(),
                _ => r.next(),
            }
        };
        *v = (0..4).fold(0u128, |a, k| a | (w(&mut rng) as u128) << (32 * k));
    }
    // FP/SIMD enabled at every EL (CPACR_EL1.FPEN = 3, no CPTR traps).
    c.cpacr_el1 = 3 << 20;
    if mem {
        for n in 0..4 {
            c.x[n] = A64_DATA + (rng.below(0x400) as u64) * 8 + n as u64 * 0x1ff8;
        }
        c.sp_el[3] = A64_DATA + 0x6000 + (rng.below(0x100) as u64) * 16;
        for n in 4..8 {
            c.x[n] = rng.below(0x200) as u64;
        }
        let data: Vec<u8> = (0..0x10000).map(|_| rng.next() as u8).collect();
        m.bus.load(A64_DATA - 0x8000, &data);
    }
    if jit {
        m.enable_jit();
    }
    m
}

fn a64_compare(code: &[u32], seed: u64, mem: bool) {
    let mut a = a64_setup(code, seed, false, mem);
    let mut b = a64_setup(code, seed, true, mem);
    assert_eq!(a.run(Some(100_000)), StopReason::CoreStopped(0), "seed {}: pc {:#x} code {:08x?}", seed, a.cores[0].pc, code);
    assert_eq!(b.run(Some(100_000)), StopReason::CoreStopped(0), "seed {} (jit)", seed);
    let (ca, cb) = (&a.cores[0], &b.cores[0]);
    for n in 0..31 {
        assert_eq!(ca.x[n], cb.x[n], "seed {}: x{} differs\ncode {:08x?}", seed, n, code);
    }
    assert_eq!(ca.sp_el, cb.sp_el, "seed {}: sp differs", seed);
    assert_eq!(ca.nzcv(), cb.nzcv(), "seed {}: nzcv differs\ncode {:08x?}", seed, code);
    for n in 0..32 {
        assert_eq!(ca.vreg[n], cb.vreg[n], "seed {}: v{} differs\ncode {:08x?}", seed, n, code);
    }
    assert_eq!(ca.pc, cb.pc, "seed {}: pc differs", seed);
    assert_eq!(ca.instructions, cb.instructions, "seed {}: instruction count differs", seed);
    assert!(b.a64_jit.as_ref().unwrap().blocks_compiled > 0, "seed {}: nothing was translated", seed);
    if mem {
        let (mut da, mut db) = (vec![0u8; 0x10000], vec![0u8; 0x10000]);
        a.bus.mem.read_bytes(A64_DATA - 0x8000, &mut da);
        b.bus.mem.read_bytes(A64_DATA - 0x8000, &mut db);
        assert!(da == db, "seed {}: memory differs\ncode {:08x?}", seed, code);
    }
}

#[test]
fn random_a64_blocks_match_interpreter() {
    for seed in 1..2000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(11));
        let n = 4 + rng.below(90);
        let mut code: Vec<u32> = (0..n).map(|i| random_a64(&mut rng, n - i, false)).collect();
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

#[test]
fn random_a64_memory_blocks_match_interpreter() {
    for seed in 1..2000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(13));
        let n = 4 + rng.below(90);
        let mut code: Vec<u32> = (0..n).map(|i| random_a64(&mut rng, n - i, true)).collect();
        code.push(A64_HLT);
        a64_compare(&code, seed, true);
    }
}

#[test]
fn a64_load_acquire_store_release() {
    // ldarb w5, [x1]; stlr w6, [x2]; ldar x7, [x3]; ldarh w8, [x0]; hlt #0
    let code = [0x08df_fc25, 0x889f_fc46, 0xc8df_fc67, 0x48df_fc08, 0xd440_0000];
    for seed in 0..8 {
        a64_compare(&code, seed, true);
    }
    if std::env::var_os("SL_JIT_HIST").is_some() {
        eprint!("{}", super::a64::hist_report());
    }
}

#[test]
fn a64_dc_zva_and_mrs_in_block() {
    // dc zva, x1; dc zva, x2; ldr x5, [x1]; mrs x9, nzcv;
    // adds x10, x5, x6; mrs x11, nzcv; hlt #0
    let code = [0xd50b_7421, 0xd50b_7422, 0xf940_0025, 0xd53b_4209, 0xab06_00aa, 0xd53b_420b, 0xd440_0000];
    for seed in 0..16 {
        a64_compare(&code, seed, true);
    }
}

#[test]
fn a64_calls_and_returns_through_the_jump_table() {
    // mov x9, #50; loop: bl f; subs x9, x9, #1; b.ne loop; hlt #0
    // f: add x10, x10, #3; ret
    let code = [0xd280_0649, 0x9400_0004, 0xf100_0529, 0x54ff_ffc1, 0xd440_0000, 0x9100_114a, 0xd65f_03c0];
    for seed in 0..8 {
        a64_compare(&code, seed, false);
    }
}

#[test]
fn a64_breakpoint_stops_translated_code() {
    // mov x9, #50; loop: bl f; subs x9, x9, #1; b.ne loop; hlt #0;
    // 200 nops; f: add x10, x10, #3; ret  (the breakpoint is on f, out
    // of reach of the loop's blocks, which get translated)
    let mut code = vec![0xd280_0649, 0x9400_00cc, 0xf100_0529, 0x54ff_ffc1, 0xd440_0000];
    code.extend(std::iter::repeat_n(0xd503_201f, 200));
    code.extend([0x9100_114a, 0xd65f_03c0]);
    let f = A64_BASE + 205 * 4;
    for jit in [false, true] {
        let mut m = a64_setup(&code, 1, jit, false);
        m.cores[0].breakpoints = vec![f];
        let r = m.run(Some(100_000));
        assert!(matches!(r, StopReason::Breakpoint(_)), "jit {}: {:?}", jit, r);
        assert_eq!(m.cores[0].pc, f, "jit {}", jit);
        assert_eq!(m.cores[0].x[9], 50, "jit {}: stopped on the first call", jit);
        if jit {
            assert!(m.a64_jit.as_ref().unwrap().blocks_compiled > 0, "nothing was translated");
        }
    }
}

#[test]
fn a64_stores_with_a_reservation_armed() {
    // ldxr x5, [x1]; str x6, [x2] (other granule: fast path);
    // stxr w7, x8, [x1] (succeeds); ldxr x9, [x1]; str x10, [x1] (the
    // reserved granule); stxr w11, x12, [x1]; hlt #0
    let code = [0xc85f_7c25, 0xf900_0046, 0xc807_7c28, 0xc85f_7c29, 0xf900_002a, 0xc80b_7c2c, 0xd440_0000];
    for seed in 0..16 {
        a64_compare(&code, seed, true);
    }
}

/// A store group over a granule another core has reserved (one host TLB
/// check for the whole group) must still clear that reservation; a load
/// group leaves it. A first part fills the host TLB for the page (so the
/// group's check hits), then the reservation is armed and the group runs.
#[test]
fn a64_store_group_with_a_reservation_armed() {
    // str x9, [x1]; ldr x10, [x1]; hlt #0, then the group and hlt #0:
    // stp x6, x7, [x1, #-16]; str x8, [x1]; str x9, [x1, #24]
    let stores = [0xf900_0029, 0xf940_002a, A64_HLT, 0xa93f_1c26, 0xf900_0028, 0xf900_0c29, A64_HLT];
    // ldp x14, x15, [x1]; ldr x16, [x1, #16]
    let loads = [0xf900_0029, 0xf940_002a, A64_HLT, 0xa940_3c2e, 0xf940_0830, A64_HLT];
    for (code, cleared) in [(&stores[..], true), (&loads[..], false)] {
        for seed in 0..16 {
            let mut regs = Vec::new();
            for jit in [false, true] {
                let mut m = a64_setup(code, seed, jit, true);
                assert_eq!(m.run(Some(1000)), StopReason::CoreStopped(0));
                let granule = m.cores[0].x[1] & !63;
                m.bus.set_exclusive(2, granule);
                m.cores[0].stopped = false;
                m.cores[0].pc = A64_BASE + 12;
                assert_eq!(m.run(Some(1000)), StopReason::CoreStopped(0));
                assert_eq!(m.bus.exclusive[2] != granule, cleared, "seed {} jit {}", seed, jit);
                regs.push(m.cores[0].x);
            }
            assert_eq!(regs[0], regs[1], "seed {}", seed);
        }
    }
}

/// Instructions the JIT compiles natively since the HOME-menu profile
/// (vector constants, scalar FP, FCMP, long multiply by element, BFM,
/// plain system registers, PRFM), with random registers and fields.
fn random_new_native(rng: &mut Rng) -> u32 {
    let r = |rng: &mut Rng| rng.below(31);
    let v = |rng: &mut Rng| rng.below(32);
    match rng.below(13) {
        // MOVI / MVNI / FMOV (vector, immediate)
        0 => loop {
            let i = 0x0f00_0400 | rng.below(2) << 30 | rng.below(2) << 29 | rng.below(8) << 16 | rng.below(16) << 12 | rng.below(32) << 5 | v(rng);
            // Only defined encodings (MOVI/MVNI/FMOV and the ORR/BIC forms).
            let (q, op, cmode) = (i >> 30 & 1, i >> 29 & 1, i >> 12 & 15);
            if !(cmode == 15 && op == 1 && q == 0) {
                break i;
            }
        },
        // FMUL / FDIV / FADD / FSUB / FMOV (scalar, S or D)
        1 => {
            let op = [0x0800, 0x1800, 0x2800, 0x3800, 0x4000][rng.below(5) as usize];
            let rm = if op == 0x4000 { 0 } else { v(rng) };
            0x1e20_0000 | rng.below(2) << 22 | rm << 16 | op | v(rng) << 5 | v(rng)
        }
        // FCMP / FCMPE (register or #0.0)
        2 => {
            let zero = rng.below(2);
            0x1e20_2000 | rng.below(2) << 22 | if zero == 1 { 0 } else { v(rng) << 16 } | v(rng) << 5 | (zero << 3 | rng.below(2) << 4)
        }
        // SMULL / UMULL (2) by element, 32-bit elements
        3 => 0x0f80_a000 | rng.below(2) << 30 | rng.below(2) << 29 | rng.below(2) << 21 | v(rng) << 16 | rng.below(2) << 11 | v(rng) << 5 | v(rng),
        // BFM, 32 or 64 bits
        4 => {
            let sf = rng.below(2);
            let lim = if sf == 1 { 64 } else { 32 };
            (sf << 31) | 0x3300_0000 | (sf << 22) | rng.below(lim) << 16 | rng.below(lim) << 10 | r(rng) << 5 | r(rng)
        }
        // MRS / MSR NZCV
        5 => if rng.below(2) == 0 { 0xd53b_4200 | r(rng) } else { 0xd51b_4200 | r(rng) },
        // MRS / MSR ELR_EL1, SPSR_EL1, ELR_EL3, SPSR_EL3 (the tests run at EL3)
        6 => {
            let reg = [0x4020, 0x4000, 0x6_4020 , 0x6_4000][rng.below(4) as usize];
            (if rng.below(2) == 0 { 0xd538_0000 } else { 0xd518_0000 }) | reg << 0 | r(rng)
        }
        // PRFM (immediate)
        7 => 0xf980_0000 | rng.below(4096) << 10 | r(rng) << 5 | rng.below(32),
        // EXTR / ROR (immediate), 32 or 64 bits
        8 => {
            let sf = rng.below(2);
            let rn = r(rng);
            let rm = if rng.below(2) == 0 { rn } else { r(rng) };
            (sf << 31) | 0x1380_0000 | (sf << 22) | rm << 16 | rng.below(if sf == 1 { 64 } else { 32 }) << 10 | rn << 5 | r(rng)
        }
        // FMADD / FMSUB / FNMADD / FNMSUB (S or D)
        9 => 0x1f00_0000 | rng.below(2) << 22 | rng.below(2) << 21 | v(rng) << 16 | rng.below(2) << 15 | v(rng) << 10 | v(rng) << 5 | v(rng),
        // FCSEL (S or D)
        10 => 0x1e20_0c00 | rng.below(2) << 22 | v(rng) << 16 | rng.below(16) << 12 | v(rng) << 5 | v(rng),
        // [SU]ADDL / [SU]SUBL / [SU]ADDW / [SU]SUBW and their "2" forms
        11 => 0x0e20_0000 | rng.below(2) << 30 | rng.below(2) << 29 | rng.below(3) << 22 | v(rng) << 16 | rng.below(4) << 12 | v(rng) << 5 | v(rng),
        // plain ALU filler so the block is more than the new instructions
        _ => 0x8b00_0000 | r(rng) << 16 | r(rng) << 5 | r(rng),
    }
}

#[test]
fn a64_new_native_instructions_match_interpreter() {
    for seed in 1..3000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(17));
        let n = 2 + rng.below(30);
        let mut code: Vec<u32> = (0..n).map(|_| random_new_native(&mut rng)).collect();
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

/// Runs of loads / stores on one base register with immediate offsets
/// (translated as a group with one host TLB check when their bytes share
/// a page), the last possibly loading the base register itself.
fn random_a64_group(rng: &mut Rng, out: &mut Vec<u32>, last: bool) {
    let rn = [0, 1, 2, 3, 31][rng.below(5) as usize];
    let n = 2 + rng.below(8);
    for k in 0..n {
        let rt = 8 + rng.below(23);
        let rt2 = 8 + rng.below(23);
        let w = match rng.below(4) {
            // LDR / STR (unsigned offset), any size; sign-extending loads too
            0 => {
                let size = rng.below(4);
                let opc = if size >= 2 { rng.below(3) } else { rng.below(4) };
                let opc = if size == 3 && opc == 2 { 1 } else { opc };
                size << 30 | 0x3900_0000 | opc << 22 | rng.below(48) << 10 | rn << 5 | rt
            }
            // LDUR / STUR, negative offsets too
            1 => {
                let size = rng.below(4);
                size << 30 | 0x3800_0000 | rng.below(2) << 22 | (rng.below(160).wrapping_sub(64) & 0x1ff) << 12 | rn << 5 | rt
            }
            // LDP / STP (signed offset), W or X
            _ => [0, 2][rng.below(2) as usize] << 30 | 0x2900_0000 | rng.below(2) << 22
                | (rng.below(40).wrapping_sub(8) & 0x7f) << 15 | rt2 << 10 | rn << 5 | rt,
        };
        // The very last access may load the base register itself.
        // (LDR Xn, [Xn, #imm])
        let w = if last && k == n - 1 && rn != 31 && rng.below(2) == 0 { 0xf940_0000 | rng.below(6) << 10 | rn << 5 | rn } else { w };
        out.push(w);
    }
}

#[test]
fn a64_load_store_groups_match_interpreter() {
    for seed in 1..3000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(31));
        let mut code = Vec::new();
        let runs = 1 + rng.below(4);
        for r in 0..runs {
            random_a64_group(&mut rng, &mut code, r == runs - 1);
            if rng.below(2) == 0 && r != runs - 1 {
                code.push(random_a64_mem(&mut rng));
            }
        }
        code.push(A64_HLT);
        a64_compare(&code, seed, true);
    }
}

/// A flag-setting instruction directly followed by one that reads the
/// flags (the JIT then reads the x86 flags), every kind and condition.
fn random_flag_pair(rng: &mut Rng, out: &mut Vec<u32>) {
    let r = |rng: &mut Rng| rng.below(31);
    let sf = rng.below(2) << 31;
    // Equal operands now and then, so EQ / HS / LS etc. hold too.
    let (rn, rm) = { let a = r(rng); (a, if rng.below(3) == 0 { a } else { r(rng) }) };
    let d = r(rng);
    let setter = match rng.below(6) {
        0 => sf | 0x6b00_0000 | rm << 16 | rn << 5 | d,             // SUBS (register)
        1 => sf | 0x2b00_0000 | rm << 16 | rn << 5 | d,             // ADDS (register)
        2 => sf | 0x7100_0000 | rng.below(4096) << 10 | rn << 5 | 31, // CMP (immediate)
        3 => sf | 0x3a00_0000 | rm << 16 | rn << 5 | d,             // ADCS
        4 => sf | 0x7a00_0000 | rm << 16 | rn << 5 | d,             // SBCS
        _ => sf | 0x6a00_0000 | rm << 16 | rn << 5 | d,             // ANDS (register)
    };
    out.push(setter);
    let cond = rng.below(16);
    match rng.below(4) {
        // B.cond over the next instruction
        0 => {
            out.push(0x5400_0040 | cond);
            out.push(0x9100_0400 | r(rng) << 5 | r(rng)); // add xd, xn, #1 (skipped or not)
        }
        // CSEL / CSINC / CSINV / CSNEG
        1 => out.push(rng.below(2) << 31 | rng.below(2) << 30 | 0x1a80_0000 | r(rng) << 16 | cond << 12 | rng.below(2) << 10 | r(rng) << 5 | r(rng)),
        // CCMP / CCMN (register)
        2 => out.push(rng.below(2) << 31 | rng.below(2) << 30 | 0x3a40_0000 | r(rng) << 16 | cond << 12 | r(rng) << 5 | rng.below(16)),
        // FCSEL (S or D): the first FP instruction of the block checks
        // FP access, which changes the x86 flags
        3 if rng.below(2) == 0 => out.push(0x1e20_0c00 | rng.below(2) << 22 | rng.below(32) << 16 | cond << 12 | rng.below(32) << 5 | rng.below(32)),
        // CSET (CSINC xd, xzr, xzr, invert(cond))
        _ => out.push(sf | 0x1a9f_07e0 | (cond ^ 1) << 12 | r(rng)),
    }
}

#[test]
fn a64_flag_setter_then_reader_match_interpreter() {
    for seed in 1..4000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(23));
        let mut code = Vec::new();
        for _ in 0..1 + rng.below(8) {
            random_flag_pair(&mut rng, &mut code);
        }
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

#[test]
fn a64_byte_and_halfword_exclusives_compiled() {
    // ldaxrh w5, [x1]; add w5, w5, #1; stlxrh w7, w5, [x1];
    // ldxrb w9, [x2]; stxrb w11, w9, [x2]; hlt #0
    let code = [0x485f_fc25, 0x1100_04a5, 0x4807_fc25, 0x085f_7c49, 0x080b_7c49, 0xd440_0000];
    for seed in 0..16 {
        a64_compare(&code, seed, true);
    }
}

#[test]
fn a64_exclusive_pairs_compiled() {
    // ldaxr w5, [x1]; add w5, w5, #1; stlxr w7, w5, [x1];
    // ldxr x9, [x2]; stxr w11, x9, [x3] (other granule: fails);
    // add x4, x1, #2; ldxr w6, [x4] (misaligned: interpreter); hlt #0
    let code = [0x885f_fc25, 0x1100_04a5, 0x8807_fc25, 0xc85f_7c49, 0xc80b_7c69, 0x9100_0824, 0x885f_7c86, 0xd440_0000];
    for seed in 0..16 {
        a64_compare(&code, seed, true);
    }
}

/// AES rounds (AESE + AESMC, AESD + AESIMC on the same register, which
/// the JIT translates as one aesenc / aesdec), unpaired ones, and pairs
/// whose second instruction names another register.
#[test]
fn a64_fused_aes_rounds_match_interpreter() {
    for seed in 1..400u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(5));
        let mut code = Vec::new();
        for _ in 0..2 + rng.below(12) {
            let (d, n) = (rng.below(32), rng.below(32));
            let k = rng.below(2);
            code.push(0x4e28_4800 | (k << 12) | (n << 5) | d);
            match rng.below(4) {
                0 => {}
                1 => code.push(0x4e28_6800 | (k << 12) | (rng.below(32) << 5) | rng.below(32)),
                _ => code.push(0x4e28_6800 | (k << 12) | (d << 5) | d),
            }
        }
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

/// SQRSHRN / SQRSHRN2 (64 -> 32 bits, every shift; saturating cases go
/// to the interpreter) and RBIT (32 and 64 bit).
#[test]
fn a64_sqrshrn_and_rbit_match_interpreter() {
    for seed in 1..600u64 {
        let mut rng = Rng(seed.wrapping_mul(0xd134_2543_de82_ef95).wrapping_add(11));
        let mut code = Vec::new();
        for _ in 0..2 + rng.below(10) {
            let (d, n) = (rng.below(32), rng.below(32));
            if rng.below(3) == 0 {
                // MOVI Vn.2D, #imm (bytes 00 / ff): small values that do not
                // saturate when narrowed.
                let imm = rng.below(256);
                code.push(0x6f00_e400 | (imm >> 5) << 16 | (imm & 31) << 5 | n);
            }
            if rng.below(3) == 0 {
                code.push(0x5ac0_0000 | (rng.below(2) << 31) | (n << 5) | d);
            } else {
                let imm7 = 32 + rng.below(32);
                code.push(0x0f00_9c00 | (rng.below(2) << 30) | (imm7 << 16) | (n << 5) | d);
            }
        }
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

/// FMOV between general and FP registers (all four forms).
#[test]
fn a64_fmov_general_match_interpreter() {
    let forms = [0x1e26_0000u32, 0x1e27_0000, 0x9e66_0000, 0x9e67_0000];
    for seed in 1..300u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(3));
        let mut code: Vec<u32> = (0..2 + rng.below(12)).map(|_| forms[rng.below(4) as usize] | rng.below(32) << 5 | rng.below(31)).collect();
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}

/// SL_DUMP_WORDS=<hex words,...>: translate that block and write the x86
/// code to SL_DUMP_OUT (for `objdump -D -b binary -mi386:x86-64`).
#[test]
#[ignore]
fn a64_dump_block() {
    let words: Vec<u32> = std::env::var("SL_DUMP_WORDS").unwrap().split(',').map(|w| u32::from_str_radix(w.trim().trim_start_matches("0x"), 16).unwrap()).collect();
    let mut m = a64_setup(&words, 1, false, false);
    m.cores[0].el = 0;
    let mut cells = crate::jit::a64::LinkCells::new(64);
    let c = crate::jit::a64::compile(&m.cores[0], &mut m.bus, A64_BASE, A64_BASE, &mut cells);
    std::fs::write(std::env::var("SL_DUMP_OUT").unwrap(), &c.code).unwrap();
    eprintln!("{} guest instructions -> {} bytes", c.len, c.code.len());
}

/// SEVL; WFE (passes), MSR DAIFSet, MRS DAIF, translated without leaving
/// the block.
#[test]
fn a64_spinlock_hints_and_daif_match_interpreter() {
    for seed in 1..200u64 {
        let mut rng = Rng(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(9));
        let mut code = Vec::new();
        for _ in 0..1 + rng.below(8) {
            match rng.below(3) {
                0 => code.extend([0xd503_20bf, 0xd503_205f]),
                1 => code.push(0xd503_40df | rng.below(16) << 8),
                _ => code.push(0xd53b_4220 | rng.below(31)),
            }
        }
        code.push(A64_HLT);
        a64_compare(&code, seed, false);
    }
}


/// A tracepoint placed while translated, chained code already runs (as
/// SL_LOG_MOD places them) still fires.
#[test]
fn a_tracepoint_placed_later_fires_in_translated_code() {
    use crate::machine::Machine;
    // loop: add x0, x0, #1; add x1, x1, #1; b loop
    let prog: [u32; 3] = [0x9100_0400, 0x9100_0421, 0x17ff_fffe];
    // Away from the other tests' code: the tracepoint list is shared by
    // every machine in the process.
    let base = 0x8370_0000u64;
    let mut m = Machine::new(false, 64 << 20);
    let bytes: Vec<u8> = prog.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.bus.load(base, &bytes);
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    m.start_core(0, base);
    m.enable_jit();
    m.run(Some(2_000_000));
    assert!(m.a64_jit.as_ref().unwrap().blocks_compiled > 0);
    assert_eq!(m.cores[0].tracepoint_hits, 0);
    crate::cpu::a64::svcstate::add_tracepoint(base + 4);
    m.run(Some(4_000_000));
    crate::cpu::a64::svcstate::remove_tracepoint(base + 4);
    assert!(m.cores[0].tracepoint_hits > 0, "the tracepoint never fired");
}

/// SIMD instructions translated since the lleix/BusyBox profile: vector
/// compares (registers and zero), DUP, BSL/BIT/BIF, LD1/ST1 (multiple).
fn random_simd_more(rng: &mut Rng) -> u32 {
    let v = |rng: &mut Rng| rng.below(32);
    let q = rng.below(2);
    let size = if q == 1 { rng.below(4) } else { rng.below(3) };
    match rng.below(7) {
        // CMGT / CMGE / CMHI / CMHS / CMEQ / CMTST (register)
        0 => {
            let (u, op) = [(0, 0b00110), (0, 0b00111), (1, 0b00110), (1, 0b00111), (1, 0b10001), (0, 0b10001)][rng.below(6) as usize];
            0x0e20_0400 | q << 30 | u << 29 | size << 22 | v(rng) << 16 | op << 11 | v(rng) << 5 | v(rng)
        }
        // CMGT / CMGE / CMEQ / CMLE / CMLT #0
        1 => {
            let (u, op) = [(0, 0b01000), (1, 0b01000), (0, 0b01001), (1, 0b01001), (0, 0b01010)][rng.below(5) as usize];
            0x0e20_0800 | q << 30 | u << 29 | size << 22 | op << 12 | v(rng) << 5 | v(rng)
        }
        // DUP (general) / DUP (element)
        2 | 3 => {
            let sz = if q == 1 { rng.below(4) } else { rng.below(3) };
            let imm5 = (1 << sz) | (rng.below(16 >> sz) << (sz + 1)) & 0x1f;
            let base = if rng.below(2) == 0 { 0x0e00_0c00 } else { 0x0e00_0400 };
            base | q << 30 | imm5 << 16 | rng.below(31) << 5 | v(rng)
        }
        // BSL / BIT / BIF
        4 => 0x2e20_1c00 | q << 30 | (1 + rng.below(3)) << 22 | v(rng) << 16 | v(rng) << 5 | v(rng),
        // LD1 / ST1 {1-4 registers}, no offset or post-index (immediate / register)
        5 => {
            let op = [0b0111, 0b1010, 0b0110, 0b0010][rng.below(4) as usize];
            let rn = [0, 1, 2, 3, 31][rng.below(5) as usize];
            let (post, rm) = match rng.below(3) {
                0 => (0, 0),
                1 => (1, 31),
                _ => (1, 4 + rng.below(4)),
            };
            0x0c00_0000 | q << 30 | post << 23 | rng.below(2) << 22 | rm << 16 | op << 12 | rng.below(4) << 10 | rn << 5 | v(rng)
        }
        // SHRN / SHRN2
        6 if rng.below(3) != 0 => {
            let immh = [1, 2 | rng.below(2), 4 | rng.below(4)][rng.below(3) as usize];
            0x0f00_8400 | q << 30 | immh << 19 | rng.below(8) << 16 | v(rng) << 5 | v(rng)
        }
        // FABS / FNEG (scalar)
        6 if rng.below(2) == 0 => [0x1e20_c000, 0x1e21_4000][rng.below(2) as usize] | rng.below(2) << 22 | v(rng) << 5 | v(rng),
        _ => 0x8b00_0000 | rng.below(31) << 16 | rng.below(31) << 5 | (8 + rng.below(23)),
    }
}

#[test]
fn a64_more_simd_matches_interpreter() {
    for seed in 1..3000u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(29));
        let n = 2 + rng.below(24);
        let mut code: Vec<u32> = (0..n).map(|_| random_simd_more(&mut rng)).collect();
        code.push(A64_HLT);
        a64_compare(&code, seed, true);
    }
}
