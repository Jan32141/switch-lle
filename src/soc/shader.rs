//! Maxwell shader interpreter: runs one thread (a vertex or a pixel) of a
//! program at a time. Instruction encodings follow yuzu / Eden's shader
//! recompiler (GPL-2.0-or-later, Copyright 2021 yuzu Emulator Project).
//!
//! Only what the system applets' UI shaders use is implemented; anything
//! else is reported once and skipped.

use super::maxwell_ops::opcode;
use std::collections::HashSet;

pub const RZ: usize = 255;
const PT: usize = 7;

/// Where a thread reads its inputs and writes its outputs.
pub trait Io {
    /// Attribute read (byte address, e.g. 0x80 = generic 0 x).
    fn attr(&mut self, addr: u32) -> f32;
    fn set_attr(&mut self, addr: u32, v: f32);
    /// Interpolated pixel input (IPA): the attribute at `addr` divided by
    /// w, interpolated linearly in screen space.
    fn ipa(&mut self, addr: u32) -> f32;
    /// Constant buffer word (slot, byte offset).
    fn cbuf(&mut self, slot: u32, offset: u32) -> u32;
    /// Sample texture `handle` (constant-buffer offset of its handle) at
    /// (u, v), returning RGBA.
    fn sample(&mut self, handle: u32, u: f32, v: f32) -> [f32; 4];
    /// Global memory read (LDG) at GPU virtual address `addr`.
    fn global(&mut self, _addr: u64, out: &mut [u8]) {
        out.fill(0);
    }
    /// Global memory write (STG, atomics).
    fn set_global(&mut self, _addr: u64, _data: &[u8]) {}
    /// A system register (S2R): thread and block IDs, lane masks, clock.
    fn sreg(&mut self, _n: u32) -> u32 {
        0
    }
    /// Shared memory of the thread's block (LDS / STS / ATOMS).
    fn shared(&mut self, _addr: u32, out: &mut [u8]) {
        out.fill(0);
    }
    fn set_shared(&mut self, _addr: u32, _data: &[u8]) {}
    /// The thread's local memory (LDL / STL).
    fn local(&mut self, _addr: u32, out: &mut [u8]) {
        out.fill(0);
    }
    fn set_local(&mut self, _addr: u32, _data: &[u8]) {}
}

/// Bytes moved by a load/store size field (U8, S8, U16, S16, 32, 64, 128).
fn ls_bytes(size: u64) -> usize {
    match size {
        0 | 1 => 1,
        2 | 3 => 2,
        4 => 4,
        5 => 8,
        _ => 16,
    }
}

/// Registers from `d` as the bytes a store of `size` writes.
fn store_bytes(t: &Thread, d: u64, size: u64) -> ([u8; 16], usize) {
    let n = ls_bytes(size);
    let mut buf = [0u8; 16];
    for k in 0..n.div_ceil(4) {
        buf[4 * k..4 * k + 4].copy_from_slice(&t.x(d + k as u64).to_le_bytes());
    }
    (buf, n)
}

/// Loaded bytes into registers from `d`, sign- or zero-extending small sizes.
fn load_regs(t: &mut Thread, d: u64, size: u64, buf: &[u8; 16]) {
    let w = |k: usize| u32::from_le_bytes(buf[4 * k..4 * k + 4].try_into().unwrap());
    match size {
        0 => t.set(d, buf[0] as u32),
        1 => t.set(d, buf[0] as i8 as i32 as u32),
        2 => t.set(d, u16::from_le_bytes([buf[0], buf[1]]) as u32),
        3 => t.set(d, i16::from_le_bytes([buf[0], buf[1]]) as i32 as u32),
        4 => t.set(d, w(0)),
        _ => {
            for k in 0..ls_bytes(size) / 4 {
                t.set(d + k as u64, w(k));
            }
        }
    }
}

/// An atomic operation's result (the new memory value) for `op` (ADD, MIN,
/// MAX, INC, DEC, AND, OR, XOR, EXCH, SAFEADD) on 32-bit `old` and `b`.
fn atom32(op: u64, signed: bool, old: u32, b: u32) -> u32 {
    match op {
        0 | 9 => old.wrapping_add(b),
        1 => if signed { (old as i32).min(b as i32) as u32 } else { old.min(b) },
        2 => if signed { (old as i32).max(b as i32) as u32 } else { old.max(b) },
        3 => if old >= b { 0 } else { old + 1 },
        4 => if old == 0 || old > b { b } else { old - 1 },
        5 => old & b,
        6 => old | b,
        7 => old ^ b,
        _ => b, // EXCH
    }
}

// repr(C): compiled shaders address the fields directly.
#[repr(C)]
pub struct Thread {
    pub r: [u32; 256],
    pub p: [bool; 8],
    /// The pixel was killed (KIL).
    pub killed: bool,
    /// Log each executed instruction and its result (debugging).
    pub trace: bool,
}

impl Default for Thread {
    fn default() -> Self {
        let mut p = [false; 8];
        p[PT] = true;
        Thread { r: [0; 256], p, killed: false, trace: false }
    }
}

fn bits(i: u64, lo: u32, n: u32) -> u64 {
    (i >> lo) & ((1u64 << n) - 1)
}

fn bit(i: u64, n: u32) -> bool {
    (i >> n) & 1 != 0
}

fn f(v: u32) -> f32 {
    f32::from_bits(v)
}

fn sat(v: f32) -> f32 {
    if v.is_nan() { 0.0 } else { v.clamp(0.0, 1.0) }
}

fn abs_neg(v: f32, abs: bool, neg: bool) -> f32 {
    let v = if abs { v.abs() } else { v };
    if neg { -v } else { v }
}

/// Opcodes not implemented yet (reported once each).
static MISSING: std::sync::Mutex<Option<HashSet<&'static str>>> = std::sync::Mutex::new(None);

fn missing(name: &'static str, insn: u64) {
    let mut m = MISSING.lock().unwrap();
    if m.get_or_insert_with(HashSet::new).insert(name) {
        crate::warn!("GPU shader: {} not implemented ({:#018x})", name, insn);
    }
}

impl Thread {
    // Register numbers are 8 bits wide: `as u8` keeps the index in range
    // of `r` without a bounds check.
    fn x(&self, n: u64) -> u32 {
        if n as usize == RZ { 0 } else { self.r[n as u8 as usize] }
    }

    fn set(&mut self, n: u64, v: u32) {
        if n as usize != RZ {
            self.r[n as u8 as usize] = v;
        }
    }

    fn setf(&mut self, n: u64, v: f32) {
        self.set(n, v.to_bits());
    }

    fn reg8(&self, i: u64) -> u32 {
        self.x(bits(i, 8, 8))
    }
    fn reg20(&self, i: u64) -> u32 {
        self.x(bits(i, 20, 8))
    }
    fn reg39(&self, i: u64) -> u32 {
        self.x(bits(i, 39, 8))
    }

    fn pred(&self, idx: u64, neg: bool) -> bool {
        self.p[idx as usize & 7] != neg
    }

    fn set_pred(&mut self, idx: u64, v: bool) {
        if idx as usize != PT {
            self.p[idx as usize & 7] = v;
        }
    }
}

fn cbuf<I: Io + ?Sized>(io: &mut I, i: u64) -> u32 {
    io.cbuf(bits(i, 34, 5) as u32, bits(i, 20, 14) as u32 * 4)
}

fn imm20(i: u64) -> u32 {
    let v = bits(i, 20, 19) as u32;
    if bit(i, 56) { v.wrapping_sub(1 << 19) } else { v }
}

fn fimm20(i: u64) -> u32 {
    (bits(i, 20, 19) as u32) << 12 | (bit(i, 56) as u32) << 31
}

fn imm32(i: u64) -> u32 {
    bits(i, 20, 32) as u32
}

/// Float comparison (FSETP/FSET/FCMP), Eden's FPCompareOp numbering.
fn fcmp(op: u64, a: f32, b: f32) -> bool {
    let unordered = a.is_nan() || b.is_nan();
    match op {
        0 => false,
        1 => a < b,
        2 => a == b,
        3 => a <= b,
        4 => a > b,
        5 => a != b && !unordered,
        6 => a >= b,
        7 => !unordered,
        8 => unordered,
        9 => a < b || unordered,
        10 => a == b || unordered,
        11 => a <= b || unordered,
        12 => a > b || unordered,
        13 => a != b || unordered,
        14 => a >= b || unordered,
        _ => true,
    }
}

/// Integer comparison (ISETP/ISET): 0 F, 1 LT, 2 EQ, 3 LE, 4 GT, 5 NE, 6 GE, 7 T.
fn icmp(op: u64, a: u32, b: u32, signed: bool) -> bool {
    let ord = if signed { (a as i32).cmp(&(b as i32)) } else { a.cmp(&b) };
    use std::cmp::Ordering::*;
    match op {
        0 => false,
        1 => ord == Less,
        2 => ord == Equal,
        3 => ord != Greater,
        4 => ord == Greater,
        5 => ord != Equal,
        6 => ord != Less,
        _ => true,
    }
}

/// Predicate combination (AND, OR, XOR).
fn bop(op: u64, a: bool, b: bool) -> bool {
    match op {
        0 => a && b,
        1 => a || b,
        _ => a != b,
    }
}

/// The instructions `run` implements, matched by enum rather than by
/// name so dispatch is a jump table.
macro_rules! ops {
    ($($n:ident),*) => {
        #[allow(non_camel_case_types)]
        #[derive(Clone, Copy, PartialEq, Eq, Debug)]
        enum Op { $($n,)* Other }
        fn op_of(name: &str) -> Op {
            match name {
                $(stringify!($n) => Op::$n,)*
                _ => Op::Other,
            }
        }
    };
}
ops!(BFI_reg, BFI_rc, BFI_cr, BFI_imm, LEA_hi_reg, LEA_hi_cbuf, LEA_lo_reg, LEA_lo_cbuf, LEA_lo_imm, LOP3_reg, LOP3_cbuf, LOP3_imm, LDG, ALD, AST, BAR, BFE_cbuf, BFE_imm, BFE_reg, BRA, BRK, BRX, DEPBAR, EXIT, F2F_cbuf, F2F_imm, F2F_reg, F2I_cbuf, F2I_imm, F2I_reg, FADD32I, FADD_cbuf, FADD_imm, FADD_reg, FFMA32I, FFMA_cr, FFMA_imm, FFMA_rc, FFMA_reg, FMNMX_cbuf, FMNMX_imm, FMNMX_reg, FMUL32I, FMUL_cbuf, FMUL_imm, FMUL_reg, FSETP_cbuf, FSETP_imm, FSETP_reg, FSET_cbuf, FSET_imm, FSET_reg, I2F_cbuf, I2F_imm, I2F_reg, IADD32I, IADD3_cbuf, IADD3_imm, IADD3_reg, IADD_cbuf, IADD_imm, IADD_reg, ICMP_cr, ICMP_imm, ICMP_rc, ICMP_reg, IMNMX_cbuf, IMNMX_imm, IMNMX_reg, IPA, ISCADD_cbuf, ISCADD_imm, ISCADD_reg, ISETP_cbuf, ISETP_imm, ISETP_reg, ISET_cbuf, ISET_imm, ISET_reg, KIL, LDC, LOP32I, LOP_cbuf, LOP_imm, LOP_reg, MEMBAR, MOV32I, MOV_cbuf, MOV_imm, MOV_reg, MUFU, NOP, PBK, R2P_cbuf, R2P_imm, R2P_reg, RRO_cbuf, RRO_reg, SEL_cbuf, SEL_imm, SEL_reg, SHL_cbuf, SHL_imm, SHL_reg, SHR_cbuf, SHR_imm, SHR_reg, SSY, SYNC, TEX, TEXS, S2R, STG, LDS, STS, LDL, STL, ATOM, ATOMS, RED, XMAD_reg, XMAD_rc, XMAD_cr, XMAD_imm);

/// A program decoded once: its code words (instructions after the program
/// header, with control words) and each word's opcode name.
pub struct Program {
    pub code: Vec<u64>,
    ops: Vec<Option<&'static str>>,
    kinds: Vec<Op>,
    /// Each word's guard predicate (index | negate << 3), or ALWAYS.
    guards: Vec<u8>,
    tex_handles: std::sync::OnceLock<Vec<u32>>,
    /// Native code for it, compiled on first use (None: not compilable).
    #[cfg(all(target_arch = "x86_64", unix))]
    jit: std::sync::OnceLock<Option<jit::Code>>,
}

#[cfg(all(target_arch = "x86_64", unix))]
mod jit;
pub mod glsl;

/// SL_SHADER_HIST=1: count the instructions the JIT hands to the
/// interpreter, by opcode (see `hist_report`).
fn hist_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SL_SHADER_HIST").is_some())
}

static HIST: std::sync::Mutex<Option<std::collections::HashMap<&'static str, u64>>> = std::sync::Mutex::new(None);

fn hist_count(op: &'static str) {
    *HIST.lock().unwrap().get_or_insert_with(Default::default).entry(op).or_default() += 1;
}

/// The most frequent interpreted instructions so far (SL_SHADER_HIST).
pub fn hist_report() -> Vec<(&'static str, u64)> {
    let mut v: Vec<_> = HIST.lock().unwrap().as_ref().map(|h| h.iter().map(|(k, v)| (*k, *v)).collect()).unwrap_or_default();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    v
}

/// Run `prog` as native code where possible, else interpret it.
pub fn run_fast<I: Io>(t: &mut Thread, prog: &Program, io: &mut I) -> bool {
    #[cfg(all(target_arch = "x86_64", unix))]
    if !t.trace {
        if let Some(r) = jit::run(t, prog, io) {
            return r;
        }
    }
    run(t, prog, io)
}

/// A guard that always passes (PT, not negated), and SSY / PBK, which are
/// never predicated.
const ALWAYS: u8 = 0xff;

impl Program {
    pub fn new(code: Vec<u64>) -> Program {
        let ops: Vec<Option<&'static str>> = code.iter().map(|&i| opcode(i)).collect();
        let kinds: Vec<Op> = ops.iter().map(|o| o.map_or(Op::Other, op_of)).collect();
        let guards: Vec<u8> = code
            .iter()
            .zip(&kinds)
            .map(|(&i, &op)| {
                let g = bits(i, 16, 4) as u8;
                if matches!(op, Op::SSY | Op::PBK) || g == PT as u8 { ALWAYS } else { g }
            })
            .collect();
        Program {
            code,
            ops,
            kinds,
            guards,
            tex_handles: std::sync::OnceLock::new(),
            #[cfg(all(target_arch = "x86_64", unix))]
            jit: std::sync::OnceLock::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.code.is_empty()
    }

    /// The texture handles (constant-buffer offsets) its TEX / TEXS
    /// instructions sample, in order of first use (found once).
    pub fn texture_handles(&self) -> &[u32] {
        self.tex_handles.get_or_init(|| {
            let mut v: Vec<u32> = Vec::new();
            for (i, name) in self.insns() {
                if matches!(name, Some("TEXS") | Some("TEX")) {
                    let h = ((i >> 36) & 0x1fff) as u32 * 4;
                    if !v.contains(&h) {
                        v.push(h);
                    }
                }
            }
            v
        })
    }

    /// Instructions with their opcode names.
    pub fn insns(&self) -> impl Iterator<Item = (u64, Option<&'static str>)> + '_ {
        self.code.iter().copied().zip(self.ops.iter().copied())
    }
}

/// A branch-target stack (SSY/PBK) without heap allocation.
#[derive(Default)]
struct Stack {
    v: [usize; 16],
    n: usize,
}

impl Stack {
    #[inline]
    fn push(&mut self, t: usize) {
        if self.n < self.v.len() {
            self.v[self.n] = t;
            self.n += 1;
        }
    }

    #[inline]
    fn pop(&mut self) -> Option<usize> {
        self.n = self.n.checked_sub(1)?;
        Some(self.v[self.n])
    }
}

/// Run `prog` until EXIT. Returns false if the step limit was hit.
pub fn run<I: Io + ?Sized>(t: &mut Thread, prog: &Program, io: &mut I) -> bool {
    run_steps(t, prog, io, 100_000)
}

/// `run` for at most `steps` instructions.
fn run_steps<I: Io + ?Sized>(t: &mut Thread, prog: &Program, io: &mut I, steps: usize) -> bool {
    let code = &prog.code[..];
    let mut pc = 0usize; // index into code (64-bit words)
    // Branch targets saved by SSY / PBK.
    let mut ssy = Stack::default();
    let mut pbk = Stack::default();
    for _ in 0..steps {
        if pc % 4 == 0 {
            pc += 1; // scheduling word
        }
        let Some(&i) = code.get(pc) else { return true };
        let here = pc;
        pc += 1;
        let op = prog.kinds[here];
        if op == Op::Other {
            missing(prog.ops[here].unwrap_or("?"), i);
            continue;
        }
        let target = || {
            let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
            ((here as i64 + 1) * 8 + off as i64) as usize / 8
        };
        // SSY and PBK only record targets and are never predicated (their
        // predicate field reads as P0); everything else obeys its guard.
        let g = prog.guards[here];
        if g != ALWAYS && !t.pred(g as u64 & 7, g & 8 != 0) {
            continue;
        }
        match op {
            Op::EXIT => return true,
            Op::KIL => {
                t.killed = true;
                return true;
            }
            Op::NOP | Op::DEPBAR | Op::BAR | Op::MEMBAR => {}
            Op::BRA => pc = target(),
            Op::SSY => ssy.push(target()),
            Op::PBK => pbk.push(target()),
            Op::SYNC => match ssy.pop() {
                Some(t) => pc = t,
                None => return true,
            },
            Op::BRK => match pbk.pop() {
                Some(t) => pc = t,
                None => return true,
            },
            Op::BRX => {
                // Indirect: next instruction + Ra + offset (bytes).
                let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
                let tgt = (here as i64 + 1) * 8 + off as i64 + t.reg8(i) as i32 as i64;
                pc = (tgt / 8) as usize;
            }
            _ => exec(t, prog, io, here, i, op),
        }
        if t.trace {
            let d = bits(i, 0, 8);
            crate::info!(
                "trace: {:4} {:016x} {:12} d r{} = {:#010x} ({}) p {:?}",
                here, i, prog.ops[here].unwrap_or("?"), d, t.x(d), f32::from_bits(t.x(d)), t.p
            );
        }
    }
    false
}

/// Where a compute thread is: its next instruction and branch stacks.
#[derive(Default)]
pub struct Cursor {
    pc: usize,
    ssy: Stack,
    pbk: Stack,
}

/// Why `run_to_barrier` returned.
#[derive(Debug, PartialEq, Eq)]
pub enum Stop {
    Exit,
    Barrier,
    /// The step limit was hit.
    Limit,
}

/// Run a compute thread from `cur` until it exits or reaches a barrier
/// (BAR), so a block's threads can be stepped past each barrier together.
pub fn run_to_barrier<I: Io + ?Sized>(t: &mut Thread, prog: &Program, io: &mut I, cur: &mut Cursor, steps: usize) -> Stop {
    let code = &prog.code[..];
    for _ in 0..steps {
        if cur.pc % 4 == 0 {
            cur.pc += 1;
        }
        let Some(&i) = code.get(cur.pc) else { return Stop::Exit };
        let here = cur.pc;
        cur.pc += 1;
        let op = prog.kinds[here];
        if op == Op::Other {
            missing(prog.ops[here].unwrap_or("?"), i);
            continue;
        }
        let target = || {
            let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
            ((here as i64 + 1) * 8 + off as i64) as usize / 8
        };
        let g = prog.guards[here];
        if g != ALWAYS && !t.pred(g as u64 & 7, g & 8 != 0) {
            continue;
        }
        match op {
            Op::EXIT | Op::KIL => return Stop::Exit,
            Op::BAR => return Stop::Barrier,
            Op::NOP | Op::DEPBAR | Op::MEMBAR => {}
            Op::BRA => cur.pc = target(),
            Op::SSY => cur.ssy.push(target()),
            Op::PBK => cur.pbk.push(target()),
            Op::SYNC => match cur.ssy.pop() {
                Some(t) => cur.pc = t,
                None => return Stop::Exit,
            },
            Op::BRK => match cur.pbk.pop() {
                Some(t) => cur.pc = t,
                None => return Stop::Exit,
            },
            Op::BRX => {
                let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
                let tgt = (here as i64 + 1) * 8 + off as i64 + t.reg8(i) as i32 as i64;
                cur.pc = (tgt / 8) as usize;
            }
            _ => exec(t, prog, io, here, i, op),
        }
    }
    Stop::Limit
}

/// One instruction without control flow, for one thread.
#[inline(always)]
fn exec<I: Io + ?Sized>(t: &mut Thread, prog: &Program, io: &mut I, here: usize, i: u64, op: Op) {
    let d = bits(i, 0, 8);
    match op {
            Op::MOV_reg => t.set(d, t.reg20(i)),
            Op::MOV_cbuf => {
                let v = cbuf(io, i);
                t.set(d, v)
            }
            Op::MOV_imm => t.set(d, imm20(i)),
            Op::MOV32I => t.set(d, imm32(i)),
            Op::FADD_reg | Op::FADD_cbuf | Op::FADD_imm | Op::FADD32I => {
                let (b, abs_a, neg_a, abs_b, neg_b, sat_) = match op {
                    Op::FADD32I => (imm32(i), bit(i, 54), bit(i, 56), bit(i, 57), bit(i, 53), false),
                    _ => {
                        let b = match op {
                            Op::FADD_reg => t.reg20(i),
                            Op::FADD_cbuf => cbuf(io, i),
                            _ => fimm20(i),
                        };
                        (b, bit(i, 46), bit(i, 48), bit(i, 49), bit(i, 45), bit(i, 50))
                    }
                };
                let v = abs_neg(f(t.reg8(i)), abs_a, neg_a) + abs_neg(f(b), abs_b, neg_b);
                t.setf(d, if sat_ { sat(v) } else { v });
            }
            Op::FMUL_reg | Op::FMUL_cbuf | Op::FMUL_imm | Op::FMUL32I => {
                let (b, neg_b, sat_, scale) = match op {
                    Op::FMUL32I => (imm32(i), false, bit(i, 55), 0),
                    _ => {
                        let b = match op {
                            Op::FMUL_reg => t.reg20(i),
                            Op::FMUL_cbuf => cbuf(io, i),
                            _ => fimm20(i),
                        };
                        (b, bit(i, 48), bit(i, 50), bits(i, 41, 3))
                    }
                };
                let mut v = f(t.reg8(i)) * abs_neg(f(b), false, neg_b);
                v *= match scale {
                    1 => 0.5,
                    2 => 0.25,
                    3 => 0.125,
                    4 => 8.0,
                    5 => 4.0,
                    6 => 2.0,
                    _ => 1.0,
                };
                t.setf(d, if sat_ { sat(v) } else { v });
            }
            Op::FFMA_reg | Op::FFMA_rc | Op::FFMA_cr | Op::FFMA_imm | Op::FFMA32I => {
                let (b, c, neg_a, neg_b, neg_c, sat_) = match op {
                    Op::FFMA32I => (imm32(i), t.x(d), bit(i, 56), false, bit(i, 57), bit(i, 55)),
                    _ => {
                        let (b, c) = match op {
                            Op::FFMA_reg => (t.reg20(i), t.reg39(i)),
                            Op::FFMA_rc => (t.reg39(i), cbuf(io, i)),
                            Op::FFMA_cr => (cbuf(io, i), t.reg39(i)),
                            _ => (fimm20(i), t.reg39(i)),
                        };
                        (b, c, false, bit(i, 48), bit(i, 49), bit(i, 50))
                    }
                };
                let a = abs_neg(f(t.reg8(i)), false, neg_a);
                let v = a.mul_add(abs_neg(f(b), false, neg_b), abs_neg(f(c), false, neg_c));
                t.setf(d, if sat_ { sat(v) } else { v });
            }
            Op::MUFU => {
                let a = abs_neg(f(t.reg8(i)), bit(i, 46), bit(i, 48));
                let v = match bits(i, 20, 4) {
                    0 => a.cos(),
                    1 => a.sin(),
                    2 => a.exp2(),
                    3 => a.log2(),
                    4 => 1.0 / a,
                    5 => 1.0 / a.sqrt(),
                    8 => a.sqrt(),
                    _ => a,
                };
                t.setf(d, if bit(i, 50) { sat(v) } else { v });
            }
            Op::IPA => {
                let attr = bits(i, 30, 8) as u32 * 4;
                let mut v = io.ipa(attr);
                // Interpolation mode 1 multiplies by a register.
                if bits(i, 54, 2) == 1 {
                    v *= f(t.reg20(i));
                }
                t.setf(d, if bit(i, 51) { sat(v) } else { v });
            }
            Op::ALD => {
                let n = bits(i, 47, 2) + 1;
                let base = bits(i, 20, 10) as u32 + if bits(i, 8, 8) as usize == RZ { 0 } else { t.reg8(i) };
                for k in 0..n {
                    let v = io.attr(base + 4 * k as u32);
                    t.setf(d + k, v);
                }
            }
            Op::AST => {
                let n = bits(i, 47, 2) + 1;
                let base = bits(i, 20, 10) as u32 + if bits(i, 8, 8) as usize == RZ { 0 } else { t.reg8(i) };
                for k in 0..n {
                    io.set_attr(base + 4 * k as u32, f(t.x(d + k)));
                }
            }
            Op::TEXS => {
                let (ra, rb) = (bits(i, 8, 8), bits(i, 20, 8));
                // Coordinates per encoding (Eden's TEXS): 1D, 2D (a, b),
                // 2D with LOD/depth compare (a, a+1), 2D arrays (layer in
                // a, coordinates a+1 and b; layer 0 is what is decoded),
                // 3D/cube (a, a+1, b; sampled as 2D).
                let (u, v) = match bits(i, 53, 4) {
                    0 => (f(t.x(ra)), 0.0),
                    1 | 2 => (f(t.x(ra)), f(t.x(rb))),
                    7..=9 => (f(t.x(ra + 1)), f(t.x(rb))),
                    _ => (f(t.x(ra)), f(t.x(ra + 1))),
                };
                let s = io.sample(bits(i, 36, 13) as u32 * 4, u, v);
                let (da, db) = (d, bits(i, 28, 8));
                let mask: u32 = if db as usize == RZ {
                    [1, 2, 4, 8, 3, 9, 10, 12][bits(i, 50, 3) as usize]
                } else {
                    [7, 11, 13, 14, 15, 15, 15, 15][bits(i, 50, 3) as usize]
                };
                // The components the mask selects, in order (no heap: this
                // runs for every pixel).
                let mut picked_buf = [0.0f32; 4];
                let mut n = 0;
                for c in 0..4 {
                    if mask >> c & 1 != 0 {
                        picked_buf[n] = s[c];
                        n += 1;
                    }
                }
                let picked = &picked_buf[..n];
                let dests = [da, da + 1, db, db + 1];
                if bit(i, 59) {
                    for (k, &v) in picked.iter().enumerate() {
                        if dests[k] as usize != RZ && !(k >= 2 && db as usize == RZ) {
                            t.setf(dests[k], v);
                        }
                    }
                } else {
                    // F16 results, packed in pairs.
                    let h = |x: f32| super::maxwell3d::f32_to_f16(x) as u32;
                    let get = |k: usize| picked.get(k).copied().unwrap_or(0.0);
                    t.set(da, h(get(0)) | h(get(1)) << 16);
                    if picked.len() > 2 {
                        t.set(db, h(get(2)) | h(get(3)) << 16);
                    }
                }
            }
            Op::TEX => {
                // Coordinates from ra, ra+1; components (mask) to d, d+1...
                let ra = bits(i, 8, 8);
                let s = io.sample(bits(i, 36, 13) as u32 * 4, f(t.x(ra)), f(t.x(ra + 1)));
                let mask = bits(i, 31, 4);
                let mut k = 0;
                for c in 0..4 {
                    if mask >> c & 1 != 0 {
                        t.setf(d + k, s[c]);
                        k += 1;
                    }
                }
            }
            Op::FSETP_reg | Op::FSETP_cbuf | Op::FSETP_imm => {
                let b = match op {
                    Op::FSETP_reg => t.reg20(i),
                    Op::FSETP_cbuf => cbuf(io, i),
                    _ => fimm20(i),
                };
                let a = abs_neg(f(t.reg8(i)), bit(i, 7), bit(i, 43));
                let b = abs_neg(f(b), bit(i, 44), bit(i, 6));
                let r = fcmp(bits(i, 48, 4), a, b);
                let p = t.pred(bits(i, 39, 3), bit(i, 42));
                let op = bits(i, 45, 2);
                t.set_pred(bits(i, 3, 3), bop(op, r, p));
                t.set_pred(bits(i, 0, 3), bop(op, !r, p));
            }
            Op::ISETP_reg | Op::ISETP_cbuf | Op::ISETP_imm => {
                let b = match op {
                    Op::ISETP_reg => t.reg20(i),
                    Op::ISETP_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let r = icmp(bits(i, 49, 3), t.reg8(i), b, bit(i, 48));
                let p = t.pred(bits(i, 39, 3), bit(i, 42));
                let op = bits(i, 45, 2);
                t.set_pred(bits(i, 3, 3), bop(op, r, p));
                t.set_pred(bits(i, 0, 3), bop(op, !r, p));
            }
            Op::FMNMX_reg | Op::FMNMX_cbuf | Op::FMNMX_imm => {
                let b = match op {
                    Op::FMNMX_reg => t.reg20(i),
                    Op::FMNMX_cbuf => cbuf(io, i),
                    _ => fimm20(i),
                };
                let a = abs_neg(f(t.reg8(i)), bit(i, 46), bit(i, 48));
                let b = abs_neg(f(b), bit(i, 49), bit(i, 45));
                let min = t.pred(bits(i, 39, 3), bit(i, 42));
                t.setf(d, if min { a.min(b) } else { a.max(b) });
            }
            Op::SEL_reg | Op::SEL_cbuf | Op::SEL_imm => {
                let b = match op {
                    Op::SEL_reg => t.reg20(i),
                    Op::SEL_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let p = t.pred(bits(i, 39, 3), bit(i, 42));
                t.set(d, if p { t.reg8(i) } else { b });
            }
            Op::IADD32I => {
                let a = t.reg8(i);
                let a = if bit(i, 56) { a.wrapping_neg() } else { a };
                t.set(d, a.wrapping_add(imm32(i)));
            }
            Op::IADD_reg | Op::IADD_cbuf | Op::IADD_imm => {
                let b = match op {
                    Op::IADD_reg => t.reg20(i),
                    Op::IADD_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let a = if bit(i, 49) { a.wrapping_neg() } else { a };
                let b = if bit(i, 48) { b.wrapping_neg() } else { b };
                t.set(d, a.wrapping_add(b));
            }
            Op::SHL_reg | Op::SHL_cbuf | Op::SHL_imm => {
                let b = match op {
                    Op::SHL_reg => t.reg20(i),
                    Op::SHL_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                t.set(d, if b >= 32 { 0 } else { t.reg8(i) << b });
            }
            Op::SHR_reg | Op::SHR_cbuf | Op::SHR_imm => {
                let b = match op {
                    Op::SHR_reg => t.reg20(i),
                    Op::SHR_cbuf => cbuf(io, i),
                    _ => imm20(i),
                } .min(31);
                let a = t.reg8(i);
                t.set(d, if bit(i, 48) { ((a as i32) >> b) as u32 } else { a >> b });
            }
            Op::LOP32I => {
                let a = t.reg8(i);
                let a = if bit(i, 55) { !a } else { a };
                let b = if bit(i, 56) { !imm32(i) } else { imm32(i) };
                t.set(d, match bits(i, 53, 2) {
                    0 => a & b,
                    1 => a | b,
                    2 => a ^ b,
                    _ => b,
                });
            }
            Op::LOP_reg | Op::LOP_cbuf | Op::LOP_imm => {
                let b = match op {
                    Op::LOP_reg => t.reg20(i),
                    Op::LOP_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let a = if bit(i, 39) { !a } else { a };
                let b = if bit(i, 40) { !b } else { b };
                t.set(d, match bits(i, 41, 2) {
                    0 => a & b,
                    1 => a | b,
                    2 => a ^ b,
                    _ => b,
                });
            }
            Op::I2F_reg | Op::I2F_cbuf | Op::I2F_imm => {
                let b = match op {
                    Op::I2F_reg => t.reg20(i),
                    Op::I2F_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                // Source: a byte (selector 0-3) or halfword (0 or 2) of the
                // register, or all of it; then abs/neg (Eden's I2F).
                let signed = bit(i, 13);
                let sel = bits(i, 41, 2) as u32 * 8;
                let width = match bits(i, 10, 2) {
                    0 => 8,
                    1 => 16,
                    _ => 32,
                };
                let raw = if width == 32 { b } else { (b >> sel) & ((1u32 << width) - 1) };
                let mut v = if signed {
                    (((raw as i64) << (64 - width)) >> (64 - width)) as f64
                } else {
                    raw as f64
                };
                if bit(i, 49) {
                    v = v.abs();
                }
                if bit(i, 45) {
                    v = -v;
                }
                t.setf(d, v as f32);
            }
            Op::F2I_reg | Op::F2I_cbuf | Op::F2I_imm => {
                let b = match op {
                    Op::F2I_reg => t.reg20(i),
                    Op::F2I_cbuf => cbuf(io, i),
                    _ => fimm20(i),
                };
                let v = f(b).trunc();
                t.set(d, if bit(i, 12) { v as i32 as u32 } else { v as u32 });
            }
            Op::F2F_reg | Op::F2F_cbuf | Op::F2F_imm => {
                let b = match op {
                    Op::F2F_reg => t.reg20(i),
                    Op::F2F_cbuf => cbuf(io, i),
                    _ => fimm20(i),
                };
                let mut v = abs_neg(f(b), bit(i, 49), bit(i, 45));
                v = match bits(i, 39, 4) {
                    // Round modes with integer rounding: RN, RM, RP, RZ.
                    8 => v.round_ties_even(),
                    9 => v.floor(),
                    10 => v.ceil(),
                    11 => v.trunc(),
                    _ => v,
                };
                t.setf(d, if bit(i, 50) { sat(v) } else { v });
            }
            Op::ISCADD_reg | Op::ISCADD_cbuf | Op::ISCADD_imm => {
                let b = match op {
                    Op::ISCADD_reg => t.reg20(i),
                    Op::ISCADD_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let a = if bit(i, 49) { a.wrapping_neg() } else { a };
                let b = if bit(i, 48) { b.wrapping_neg() } else { b };
                t.set(d, (a << bits(i, 39, 5)).wrapping_add(b));
            }
            Op::LDC => {
                let off = (bits(i, 20, 16) as u16 as i16) as i32;
                let addr = t.reg8(i).wrapping_add(off as u32);
                let (slot, offset) = match bits(i, 44, 2) {
                    2 => (bits(i, 36, 5) as u32 + (addr >> 16), addr & 0xffff),
                    _ => (bits(i, 36, 5) as u32, addr),
                };
                let word = io.cbuf(slot, offset & !3);
                let sh = (offset & 3) * 8;
                match bits(i, 48, 3) {
                    0 => t.set(d, (word >> sh) & 0xff),
                    1 => t.set(d, ((word >> sh) as u8 as i8) as i32 as u32),
                    2 => t.set(d, (word >> sh) & 0xffff),
                    3 => t.set(d, ((word >> sh) as u16 as i16) as i32 as u32),
                    5 => {
                        t.set(d, word);
                        let hi = io.cbuf(slot, (offset & !3) + 4);
                        t.set(d + 1, hi);
                    }
                    _ => t.set(d, word),
                }
            }
            Op::R2P_imm | Op::R2P_reg | Op::R2P_cbuf => {
                let mask = match op {
                    Op::R2P_reg => t.reg20(i),
                    Op::R2P_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let src = t.reg8(i);
                let base = bits(i, 41, 2) * 8;
                if !bit(i, 40) {
                    for k in 0..7 {
                        if mask >> k & 1 != 0 {
                            t.set_pred(k, src >> (base + k) & 1 != 0);
                        }
                    }
                }
            }
            Op::BFE_reg | Op::BFE_cbuf | Op::BFE_imm => {
                let b = match op {
                    Op::BFE_reg => t.reg20(i),
                    Op::BFE_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let mut a = t.reg8(i);
                if bit(i, 40) {
                    a = a.reverse_bits();
                }
                let (off, cnt) = (b & 0xff, (b >> 8) & 0xff);
                let v = if cnt == 0 || off >= 32 {
                    0
                } else {
                    let cnt = cnt.min(32 - off);
                    let raw = (a >> off) & if cnt >= 32 { u32::MAX } else { (1 << cnt) - 1 };
                    if bit(i, 48) && cnt < 32 && raw >> (cnt - 1) & 1 != 0 { raw | (u32::MAX << cnt) } else { raw }
                };
                t.set(d, v);
            }
            Op::BFI_reg | Op::BFI_rc | Op::BFI_cr | Op::BFI_imm => {
                // Insert the low `count` bits of Ra into `base` at `offset`
                // (offset and count are bytes 0 and 1 of the first source).
                let (spec, base) = match op {
                    Op::BFI_reg => (t.reg20(i), t.reg39(i)),
                    Op::BFI_rc => (t.reg39(i), cbuf(io, i)),
                    Op::BFI_cr => (cbuf(io, i), t.reg39(i)),
                    _ => (imm20(i), t.reg39(i)),
                };
                let (off, count) = (spec & 0xff, (spec >> 8) & 0xff);
                let v = if off >= 32 {
                    base
                } else {
                    let count = count.min(32 - off);
                    let mask = if count >= 32 { u32::MAX } else { ((1u32 << count) - 1) << off };
                    (base & !mask) | ((t.reg8(i) << off) & mask)
                };
                t.set(d, v);
            }
            Op::LEA_lo_reg | Op::LEA_lo_cbuf | Op::LEA_lo_imm => {
                let base = match op {
                    Op::LEA_lo_reg => t.reg20(i),
                    Op::LEA_lo_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let off = t.reg8(i);
                let off = if bit(i, 45) { off.wrapping_neg() } else { off };
                t.set(d, base.wrapping_add(off << bits(i, 39, 5)));
            }
            Op::LEA_hi_reg | Op::LEA_hi_cbuf => {
                let (base, hi, scale, neg) = if op == Op::LEA_hi_reg {
                    (t.reg20(i), t.reg39(i), bits(i, 28, 5), bit(i, 37))
                } else {
                    (cbuf(io, i), t.reg39(i), bits(i, 51, 5), bit(i, 56))
                };
                let packed = t.reg8(i) as u64 | (hi as u64) << 32;
                let packed = if neg { packed.wrapping_neg() } else { packed };
                t.set(d, base.wrapping_add((packed >> (32 - scale)) as u32));
            }
            Op::LOP3_reg | Op::LOP3_cbuf | Op::LOP3_imm => {
                let (b, c, lut) = match op {
                    Op::LOP3_reg => (t.reg20(i), t.reg39(i), bits(i, 28, 8)),
                    Op::LOP3_cbuf => (cbuf(io, i), t.reg39(i), bits(i, 48, 8)),
                    _ => (imm20(i), t.reg39(i), bits(i, 48, 8)),
                };
                let a = t.reg8(i);
                // Truth table indexed by (a, b, c) bits as a<<2 | b<<1 | c.
                let mut r = 0u32;
                for k in 0..8 {
                    if lut >> k & 1 != 0 {
                        let pa = if k & 4 != 0 { a } else { !a };
                        let pb = if k & 2 != 0 { b } else { !b };
                        let pc = if k & 1 != 0 { c } else { !c };
                        r |= pa & pb & pc;
                    }
                }
                t.set(d, r);
                if op == Op::LOP3_reg {
                    let p = match bits(i, 36, 2) {
                        0 => false,
                        1 => true,
                        2 => r == 0,
                        _ => r != 0,
                    };
                    t.set_pred(bits(i, 48, 3), p);
                }
            }
            Op::LDG => {
                // Address: Ra (Ra:Ra+1 with .E) + signed 24-bit offset.
                let ra = bits(i, 8, 8);
                let base = if ra as usize == RZ {
                    0
                } else if bit(i, 45) {
                    t.x(ra) as u64 | (t.x(ra + 1) as u64) << 32
                } else {
                    t.x(ra) as u64
                };
                let off = if ra as usize == RZ { bits(i, 20, 24) } else { ((bits(i, 20, 24) << 40) as i64 >> 40) as u64 };
                let addr = base.wrapping_add(off);
                let size = bits(i, 48, 3);
                let n = match size {
                    0 | 1 => 1,
                    2 | 3 => 2,
                    4 => 4,
                    5 => 8,
                    _ => 16,
                };
                let mut buf = [0u8; 16];
                io.global(addr, &mut buf[..n]);
                let w = |k: usize| u32::from_le_bytes(buf[4 * k..4 * k + 4].try_into().unwrap());
                match size {
                    0 => t.set(d, buf[0] as u32),
                    1 => t.set(d, buf[0] as i8 as i32 as u32),
                    2 => t.set(d, u16::from_le_bytes([buf[0], buf[1]]) as u32),
                    3 => t.set(d, i16::from_le_bytes([buf[0], buf[1]]) as i32 as u32),
                    4 => t.set(d, w(0)),
                    _ => {
                        for k in 0..n / 4 {
                            t.set(d + k as u64, w(k));
                        }
                    }
                }
            }
            Op::S2R => {
                let v = io.sreg(bits(i, 20, 8) as u32);
                t.set(d, v);
            }
            Op::STG => {
                // As LDG: Ra (Ra:Ra+1 with .E) + signed 24-bit offset; data from Rd.
                let ra = bits(i, 8, 8);
                let base = if ra as usize == RZ {
                    0
                } else if bit(i, 45) {
                    t.x(ra) as u64 | (t.x(ra + 1) as u64) << 32
                } else {
                    t.x(ra) as u64
                };
                let off = if ra as usize == RZ { bits(i, 20, 24) } else { ((bits(i, 20, 24) << 40) as i64 >> 40) as u64 };
                let (buf, n) = store_bytes(t, d, bits(i, 48, 3));
                io.set_global(base.wrapping_add(off), &buf[..n]);
            }
            Op::LDS | Op::STS | Op::LDL | Op::STL => {
                // Ra + signed 24-bit offset into shared / local memory.
                let off = ((bits(i, 20, 24) << 40) as i64 >> 40) as i32;
                let addr = t.reg8(i).wrapping_add(off as u32);
                let size = bits(i, 48, 3);
                match op {
                    Op::STS | Op::STL => {
                        let (buf, n) = store_bytes(t, d, size);
                        if op == Op::STS { io.set_shared(addr, &buf[..n]) } else { io.set_local(addr, &buf[..n]) }
                    }
                    _ => {
                        let mut buf = [0u8; 16];
                        let n = ls_bytes(size);
                        if op == Op::LDS { io.shared(addr, &mut buf[..n]) } else { io.local(addr, &mut buf[..n]) }
                        load_regs(t, d, size, &buf);
                    }
                }
            }
            Op::ATOM | Op::RED => {
                // Global atomics: [Ra (.E: Ra:Ra+1) + signed 20-bit offset]
                // op= Rb; ATOM returns the old value in Rd. 32-bit sizes only.
                let (ra, b, e, size, aop, off) = if op == Op::ATOM {
                    (bits(i, 8, 8), t.x(bits(i, 20, 8)), bit(i, 48), bits(i, 49, 3), bits(i, 52, 4), bits(i, 28, 20))
                } else {
                    (bits(i, 8, 8), t.x(d), bit(i, 48), bits(i, 20, 3), bits(i, 23, 3), bits(i, 28, 20))
                };
                let base = if ra as usize == RZ {
                    0
                } else if e {
                    t.x(ra) as u64 | (t.x(ra + 1) as u64) << 32
                } else {
                    t.x(ra) as u64
                };
                let addr = base.wrapping_add(((off << 44) as i64 >> 44) as u64);
                let mut w = [0u8; 4];
                io.global(addr, &mut w);
                let old = u32::from_le_bytes(w);
                let new = match size {
                    3 => {
                        // F32 add (other float ops do not exist).
                        (f32::from_bits(old) + f32::from_bits(b)).to_bits()
                    }
                    _ => atom32(aop, size == 1, old, b),
                };
                io.set_global(addr, &new.to_le_bytes());
                if op == Op::ATOM {
                    t.set(d, old);
                }
            }
            Op::ATOMS => {
                // Shared atomics: [Ra + (signed 22-bit offset << 2)] op= Rb.
                let off = (((bits(i, 30, 22) << 42) as i64 >> 42) << 2) as i32;
                let addr = t.reg8(i).wrapping_add(off as u32);
                let mut w = [0u8; 4];
                io.shared(addr, &mut w);
                let old = u32::from_le_bytes(w);
                let new = atom32(bits(i, 52, 4), bits(i, 28, 2) == 1, old, t.x(bits(i, 20, 8)));
                io.set_shared(addr, &new.to_le_bytes());
                t.set(d, old);
            }
            Op::XMAD_reg | Op::XMAD_rc | Op::XMAD_cr | Op::XMAD_imm => {
                // 16x16-bit multiply-add: Rd = (half(a) * half(b) [<< 16])
                // + c (selected), optionally merging b's low half into the
                // result's high half.
                let a = t.reg8(i);
                let (b, c, half_b, psl, mrg, mode) = match op {
                    Op::XMAD_reg => (t.reg20(i), t.reg39(i), bit(i, 35), bit(i, 36), bit(i, 37), bits(i, 50, 3)),
                    Op::XMAD_imm => (bits(i, 20, 16) as u32, t.reg39(i), false, bit(i, 36), bit(i, 37), bits(i, 50, 3)),
                    Op::XMAD_rc => (t.reg39(i), cbuf(io, i), bit(i, 52), false, false, bits(i, 50, 2)),
                    _ => (cbuf(io, i), t.reg39(i), bit(i, 52), bit(i, 55), bit(i, 56), bits(i, 50, 2)),
                };
                let half = |v: u32, hi: bool, signed: bool| -> u32 {
                    let h = if hi { v >> 16 } else { v & 0xffff };
                    if signed { h as u16 as i16 as i32 as u32 } else { h }
                };
                let ha = half(a, bit(i, 53), bit(i, 48));
                let hb = half(b, half_b, bit(i, 49));
                let mut product = ha.wrapping_mul(hb);
                if psl {
                    product <<= 16;
                }
                let c = match mode {
                    1 => c & 0xffff,                    // CLO
                    2 => c >> 16,                       // CHI
                    4 => (b << 16).wrapping_add(c),     // CBCC
                    _ => c,                             // plain (CSFU: as plain)
                };
                let mut r = product.wrapping_add(c);
                if mrg {
                    r = (r & 0xffff) | (b << 16);
                }
                t.set(d, r);
            }
            Op::FSET_reg | Op::FSET_cbuf | Op::FSET_imm => {
                let b = match op {
                    Op::FSET_reg => t.reg20(i),
                    Op::FSET_cbuf => cbuf(io, i),
                    _ => fimm20(i),
                };
                let a = abs_neg(f(t.reg8(i)), bit(i, 54), bit(i, 43));
                let b = abs_neg(f(b), bit(i, 44), bit(i, 53));
                let r = bop(bits(i, 45, 2), fcmp(bits(i, 48, 4), a, b), t.pred(bits(i, 39, 3), bit(i, 42)));
                // BF: 1.0 for true, else an all-ones mask.
                t.set(d, if !r { 0 } else if bit(i, 52) { 0x3f80_0000 } else { u32::MAX });
            }
            Op::ISET_reg | Op::ISET_cbuf | Op::ISET_imm => {
                let b = match op {
                    Op::ISET_reg => t.reg20(i),
                    Op::ISET_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let r = bop(bits(i, 45, 2), icmp(bits(i, 49, 3), t.reg8(i), b, bit(i, 48)), t.pred(bits(i, 39, 3), bit(i, 42)));
                t.set(d, if !r { 0 } else if bit(i, 44) { 0x3f80_0000 } else { u32::MAX });
            }
            Op::ICMP_reg | Op::ICMP_rc | Op::ICMP_cr | Op::ICMP_imm => {
                // d = (operand cmp 0) ? Ra : b.
                let (b, operand) = match op {
                    Op::ICMP_reg => (t.reg20(i), t.reg39(i)),
                    Op::ICMP_rc => (t.reg39(i), cbuf(io, i)),
                    Op::ICMP_cr => (cbuf(io, i), t.reg39(i)),
                    _ => (imm20(i), t.reg39(i)),
                };
                let r = icmp(bits(i, 49, 3), operand, 0, bit(i, 48));
                t.set(d, if r { t.reg8(i) } else { b });
            }
            Op::IADD3_reg | Op::IADD3_cbuf | Op::IADD3_imm => {
                let half = |v: u32, h: u64| match h {
                    1 => v & 0xffff,
                    2 => v >> 16,
                    _ => v,
                };
                let (mut a, mut b, mut c) = match op {
                    Op::IADD3_reg => (half(t.reg8(i), bits(i, 35, 2)), half(t.reg20(i), bits(i, 33, 2)), half(t.reg39(i), bits(i, 31, 2))),
                    Op::IADD3_cbuf => (t.reg8(i), cbuf(io, i), t.reg39(i)),
                    _ => (t.reg8(i), imm20(i), t.reg39(i)),
                };
                if bit(i, 51) {
                    a = a.wrapping_neg();
                }
                if bit(i, 50) {
                    b = b.wrapping_neg();
                }
                if bit(i, 49) {
                    c = c.wrapping_neg();
                }
                let (mut ab, carry) = a.overflowing_add(b);
                if op == Op::IADD3_reg {
                    ab = match bits(i, 37, 2) {
                        1 => (ab >> 16) + if carry { 0x10000 } else { 0 },
                        2 => ab << 16,
                        _ => ab,
                    };
                }
                t.set(d, ab.wrapping_add(c));
            }
            Op::RRO_reg | Op::RRO_cbuf => {
                // Range reduction is a no-op for MUFU here.
                let b = if op == Op::RRO_reg { t.reg20(i) } else { cbuf(io, i) };
                t.setf(d, abs_neg(f(b), bit(i, 49), bit(i, 45)));
            }
            Op::IMNMX_reg | Op::IMNMX_cbuf | Op::IMNMX_imm => {
                let b = match op {
                    Op::IMNMX_reg => t.reg20(i),
                    Op::IMNMX_cbuf => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let min = t.pred(bits(i, 39, 3), bit(i, 42));
                let v = if bit(i, 48) {
                    let (a, b) = (a as i32, b as i32);
                    (if min { a.min(b) } else { a.max(b) }) as u32
                } else if min {
                    a.min(b)
                } else {
                    a.max(b)
                };
                t.set(d, v);
            }
            _ => missing(prog.ops[here].unwrap_or("?"), i),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct NoIo;
    impl Io for NoIo {
        fn attr(&mut self, _: u32) -> f32 {
            0.0
        }
        fn set_attr(&mut self, _: u32, _: f32) {}
        fn ipa(&mut self, _: u32) -> f32 {
            0.0
        }
        fn cbuf(&mut self, _: u32, _: u32) -> u32 {
            0
        }
        fn sample(&mut self, _: u32, _: f32, _: f32) -> [f32; 4] {
            [0.0; 4]
        }
    }

    /// Pixel-shader speed: SL_BENCH_SHADERS=<dir of shader_*_s5.bin from
    /// SL_SHADER_DUMP> cargo test --release bench_pixel_shaders -- --ignored --nocapture
    #[test]
    #[ignore]
    fn bench_pixel_shaders() {
        std::env::set_var("SL_SHADER_JIT", "1");
        struct PixIo(f32);
        impl Io for PixIo {
            fn attr(&mut self, a: u32) -> f32 {
                self.ipa(a)
            }
            fn set_attr(&mut self, _: u32, _: f32) {}
            fn ipa(&mut self, a: u32) -> f32 {
                if a == 0x7c { 1.0 } else { (a as f32 * 0.001 + self.0).fract() }
            }
            fn cbuf(&mut self, _: u32, o: u32) -> u32 {
                (0.5 + o as f32 * 0.01).to_bits()
            }
            fn sample(&mut self, _: u32, u: f32, v: f32) -> [f32; 4] {
                [u, v, 0.5, 1.0]
            }
        }
        let Ok(dir) = std::env::var("SL_BENCH_SHADERS") else { return };
        let mut files: Vec<_> = std::fs::read_dir(dir).unwrap().flatten().map(|e| e.path()).collect();
        files.sort();
        for path in files.iter().filter(|p| p.to_string_lossy().ends_with("_s5.bin")) {
            let raw = std::fs::read(path).unwrap();
            let words: Vec<u64> =
                raw[super::super::gpu3d::SPH_SIZE..].chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
            let prog = Program::new(words);
            let mut t = Thread::default();
            let fresh = t.p;
            let n = 300_000;
            let start = std::time::Instant::now();
            let mut acc = 0u32;
            for k in 0..n {
                t.p = fresh;
                t.killed = false;
                run(&mut t, &prog, &mut PixIo(k as f32 * 0.37));
                acc ^= t.r[0];
            }
            let ns = start.elapsed().as_nanos() as f64 / n as f64;
            println!("{:>8.1} ns/px  {} insns  {}  ({:x})", ns, prog.code.len(), path.file_name().unwrap().to_string_lossy(), acc);
            // Compiled: bit-identical registers, predicates and kill flag.
            for k in (0..n).step_by(97) {
                let (mut a, mut b) = (Thread::default(), Thread::default());
                let ra = run(&mut a, &prog, &mut PixIo(k as f32 * 0.37));
                let rb = run_fast(&mut b, &prog, &mut PixIo(k as f32 * 0.37));
                assert!(ra == rb && a.r == b.r && a.p == b.p && a.killed == b.killed, "compiled results differ at pixel {}", k);
            }
            let start = std::time::Instant::now();
            for k in 0..n {
                t.p = fresh;
                t.killed = false;
                run_fast(&mut t, &prog, &mut PixIo(k as f32 * 0.37));
            }
            println!("{:>8.1} ns/px  compiled", start.elapsed().as_nanos() as f64 / n as f64);
        }
    }

    /// SHL, IMNMX and LDC compiled give what the interpreter gives.
    #[test]
    fn compiled_integer_ops_match_the_interpreter() {
        std::env::set_var("SL_SHADER_JIT", "1");
        struct Cb;
        impl Io for Cb {
            fn attr(&mut self, _: u32) -> f32 {
                0.0
            }
            fn set_attr(&mut self, _: u32, _: f32) {}
            fn ipa(&mut self, _: u32) -> f32 {
                0.0
            }
            fn cbuf(&mut self, slot: u32, offset: u32) -> u32 {
                slot.wrapping_mul(0x1_0000).wrapping_add(offset).wrapping_mul(2_654_435_761)
            }
            fn sample(&mut self, _: u32, _: f32, _: f32) -> [f32; 4] {
                [0.0; 4]
            }
        }
        // Guarded by PT (bits 16-19 = 7).
        let op = |hi: u64, d: u64, ra: u64, rest: u64| hi << 48 | rest | 7 << 16 | ra << 8 | d;
        let imm = |v: i32| ((v as u32 as u64) & 0x7_ffff) << 20 | if v < 0 { 1 << 56 } else { 0 };
        for &x in &[0u32, 1, 7, 0x7fff_ffff, 0x8000_0000, 0xffff_fff0, 300, 12345] {
            for &k in &[0i32, 3, 31, 32, 40, -5, 100] {
                // [ctrl, MOV32I R1 = x, SHL R2 = R1 << k, IMNMX R3 = min(R1, k) (PT),
                //  ctrl, IMNMX.S32 max R4, LDC R5 = c[3][R1 + 8], LDC R6 = c[2][R1 - 4],
                //  ctrl, IMNMX unsigned max R7 (!PT), EXIT, NOP]
                let code = vec![
                    0,
                    0x0100_0000_0007_f001 | (x as u64) << 20,
                    op(0x3848, 2, 1, imm(k)),
                    op(0x3820, 3, 1, imm(k) | 7 << 39),
                    0,
                    op(0x3821, 4, 1, imm(k) | 7 << 39 | 1 << 42),
                    op(0xef94, 5, 1, 3 << 36 | 8 << 20),
                    op(0xef94, 6, 1, 2 << 36 | (0xfffc << 20)),
                    0,
                    op(0x3820, 7, 1, imm(k) | 7 << 39 | 1 << 42),
                    0xe300_0000_0007_000f,
                    0,
                ];
                let prog = Program::new(code);
                let (mut a, mut b) = (Thread::default(), Thread::default());
                run(&mut a, &prog, &mut Cb);
                run_fast(&mut b, &prog, &mut Cb);
                assert_eq!(a.r[1], x, "the program ran");
                assert_ne!(a.r[5], 0, "LDC loaded");
                assert_eq!(a.r[..8], b.r[..8], "x {:#x} k {}", x, k);
                #[cfg(all(target_arch = "x86_64", unix))]
                assert!(prog.jit.get().is_some_and(|c| c.is_some()), "compiled");
            }
        }
    }

    #[test]
    fn mov32i_and_fmul32i() {
        std::env::set_var("SL_SHADER_JIT", "1");
        // [ctrl, MOV32I R0 = 2.0, FMUL32I R1 = R0 * 3.0, EXIT]
        let code = [
            0,
            0x0100_0000_0007_f000 | (2.0f32.to_bits() as u64) << 20,
            0x1e00_0000_0007_0001 | (3.0f32.to_bits() as u64) << 20,
            0xe300_0000_0007_000f,
        ];
        let mut t = Thread::default();
        assert!(run(&mut t, &Program::new(code.to_vec()), &mut NoIo));
        assert_eq!(f32::from_bits(t.r[1]), 6.0);
        let mut t = Thread::default();
        assert!(run_fast(&mut t, &Program::new(code.to_vec()), &mut NoIo));
        assert_eq!(f32::from_bits(t.r[1]), 6.0);
    }
}
