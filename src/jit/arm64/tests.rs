//! The ARM64 A64 JIT against the interpreter: random programs run on both,
//! registers, flags and pc must match.

use crate::machine::{Machine, StopReason};

const BASE: u64 = 0x8000_0000;
const HLT: u32 = 0xd440_0000;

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

/// A random register number, sometimes 31.
fn reg(r: &mut Rng) -> u32 {
    if r.below(8) == 0 {
        31
    } else {
        r.below(31)
    }
}

/// One random instruction of a class the JIT copies, translates natively
/// or hands to the interpreter (anything that runs without faulting).
fn instr(r: &mut Rng) -> u32 {
    let sf = r.below(2) << 31;
    let (d, n, m) = (reg(r), reg(r), reg(r));
    let rdnm = d | n << 5 | m << 16;
    match r.below(16) {
        // ADD/ADDS/SUB/SUBS (shifted register).
        0 => sf | r.below(4) << 29 | 0x0b00_0000 | r.below(3) << 22 | rdnm | r.below(if sf != 0 { 64 } else { 32 }) << 10,
        // Logical (shifted register), all opc and N.
        1 => sf | r.below(4) << 29 | 0x0a00_0000 | r.below(4) << 22 | r.below(2) << 21 | rdnm | r.below(if sf != 0 { 64 } else { 32 }) << 10,
        // ADC/ADCS/SBC/SBCS.
        2 => sf | r.below(4) << 29 | 0x1a00_0000 | rdnm,
        // Add/subtract (immediate).
        3 => sf | r.below(4) << 29 | 0x1100_0000 | r.below(2) << 22 | r.below(4096) << 10 | d | n << 5,
        // Move wide (MOVN, MOVZ, MOVK).
        4 => sf | [0, 2, 3][r.below(3) as usize] << 29 | 0x1280_0000 | r.below(if sf != 0 { 4 } else { 2 }) << 21 | r.below(65536) << 5 | d,
        // Bitfield (SBFM, BFM, UBFM).
        5 => {
            let w = if sf != 0 { 64 } else { 32 };
            sf | r.below(3) << 29 | 0x1300_0000 | (sf >> 9) | r.below(w) << 16 | r.below(w) << 10 | d | n << 5
        }
        // Conditional select (CSEL, CSINC, CSINV, CSNEG).
        6 => sf | r.below(2) << 30 | 0x1a80_0000 | r.below(16) << 12 | r.below(2) << 10 | rdnm,
        // CCMN / CCMP (register and immediate).
        7 => sf | r.below(2) << 30 | 0x3a40_0000 | m << 16 | r.below(16) << 12 | r.below(2) << 11 | n << 5 | r.below(16),
        // UDIV, SDIV, LSLV, LSRV, ASRV, RORV.
        8 => sf | 0x1ac0_0000 | [2, 3, 8, 9, 10, 11][r.below(6) as usize] << 10 | rdnm,
        // RBIT, REV16, REV32/REV, CLZ, CLS.
        9 => {
            let op = if sf != 0 { r.below(6) } else { [0, 1, 2, 4, 5][r.below(5) as usize] };
            sf | 0x5ac0_0000 | op << 10 | d | n << 5
        }
        // MADD / MSUB (and the 64-bit long and high forms).
        10 => {
            let op = if sf != 0 { [0, 1, 2, 3, 4, 10, 11, 12][r.below(8) as usize] } else { r.below(2) };
            let ra = if matches!(op, 4 | 12) { 31 } else { reg(r) };
            sf | 0x1b00_0000 | (op >> 1) << 21 | (op & 1) << 15 | rdnm | ra << 10
        }
        // Extract.
        11 => sf | 0x1380_0000 | (sf >> 9) | m << 16 | r.below(if sf != 0 { 64 } else { 32 }) << 10 | d | n << 5,
        // ADR / ADRP.
        12 => r.below(2) << 31 | r.below(4) << 29 | 0x1000_0000 | r.below(1 << 19) << 5 | d,
        // Add/subtract (extended register).
        13 => sf | r.below(4) << 29 | 0x0b20_0000 | m << 16 | r.below(8) << 13 | r.below(5) << 10 | d | n << 5,
        // Logical (immediate): a valid pattern (32-bit element, rotated).
        14 => sf | r.below(4) << 29 | 0x1200_0000 | r.below(32) << 16 | r.below(31) << 10 | d | n << 5,
        // Interpreted: MRS NZCV / MSR NZCV, NOP.
        _ => [0xd53b_4200 | d, 0xd51b_4200 | n, 0xd503_201f][r.below(3) as usize],
    }
}

/// A program of `len` random instructions with forward branches mixed in,
/// ending in HLT.
fn program(r: &mut Rng, len: usize) -> Vec<u32> {
    let mut p: Vec<u32> = Vec::new();
    for k in 0..len {
        let left = (len - k) as u32;
        let i = if left > 2 && r.below(6) == 0 {
            // A forward branch (B.cond, CBZ/CBNZ, TBZ/TBNZ, B).
            let off = 1 + r.below(left - 1);
            match r.below(4) {
                0 => 0x5400_0000 | off << 5 | r.below(16),
                1 => r.below(2) << 31 | 0x3400_0000 | r.below(2) << 24 | off << 5 | r.below(31),
                2 => {
                    let b = r.below(64);
                    (b >> 5) << 31 | 0x3600_0000 | r.below(2) << 24 | (b & 31) << 19 | off << 5 | r.below(31)
                }
                _ => 0x1400_0000 | off,
            }
        } else {
            instr(r)
        };
        p.push(i);
    }
    p.push(HLT);
    p
}

fn run(prog: &[u32], seed: u64, jit: bool) -> Machine {
    let mut m = Machine::new(false, 64 << 20);
    let bytes: Vec<u8> = prog.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.bus.load(BASE, &bytes);
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    m.start_core(0, BASE);
    // Random starting registers and flags.
    let mut r = Rng(seed | 1);
    for x in m.cores[0].x.iter_mut() {
        *x = (r.next() as u64) << 32 | r.next() as u64;
        if r.below(4) == 0 {
            *x &= 0xff;
        }
    }
    let f = r.next();
    let c = &mut m.cores[0];
    (c.n, c.z, c.c, c.v) = (f & 1 != 0, f & 2 != 0, f & 4 != 0, f & 8 != 0);
    if jit {
        m.enable_jit();
        assert!(m.a64_jit.is_some(), "no executable memory for the JIT");
    }
    let stop = m.run(Some(100_000));
    assert_eq!(stop, StopReason::CoreStopped(0), "did not reach HLT (jit {})", jit);
    m
}

fn state(m: &Machine) -> (Vec<u64>, [bool; 4], u64) {
    let c = &m.cores[0];
    (c.x.to_vec(), [c.n, c.z, c.c, c.v], c.pc)
}

#[test]
fn random_programs_match_the_interpreter() {
    let mut r = Rng(0x5eed_1234_abcd_0001);
    for case in 0..3000 {
        let len = 1 + r.below(80) as usize;
        let prog = program(&mut r, len);
        let seed = r.next() as u64;
        let a = run(&prog, seed, false);
        let b = run(&prog, seed, true);
        assert!(b.a64_jit.as_ref().unwrap().blocks_compiled > 0, "case {}: nothing was translated", case);
        if state(&a) != state(&b) {
            let (xa, fa, pa) = state(&a);
            let (xb, fb, pb) = state(&b);
            let diff: Vec<String> = (0..31).filter(|&k| xa[k] != xb[k]).map(|k| format!("x{} {:#x} vs {:#x}", k, xa[k], xb[k])).collect();
            panic!(
                "case {}: interpreter and JIT differ: {} flags {:?} vs {:?} pc {:#x} vs {:#x}\nprogram: {:08x?}",
                case,
                diff.join(", "),
                fa,
                fb,
                pa,
                pb,
                prog
            );
        }
    }
}

#[test]
fn the_jit_translates_and_runs_blocks() {
    // A loop: x0 counts down from 1000, x1 sums.
    let prog = [
        0xd2807d00u32, // mov x0, #1000
        0xd2800001,    // mov x1, #0
        0x8b000021,    // add x1, x1, x0
        0xf1000400,    // subs x0, x0, #1
        0x54ffffc1,    // b.ne -2
        HLT,
    ];
    let m = run(&prog, 7, true);
    assert_eq!(m.cores[0].x[1], 500_500);
    assert!(m.a64_jit.as_ref().unwrap().blocks_compiled >= 2);
}
