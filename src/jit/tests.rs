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
