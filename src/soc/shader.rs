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
}

pub struct Thread {
    pub r: [u32; 256],
    pub p: [bool; 8],
    /// The pixel was killed (KIL).
    pub killed: bool,
}

impl Default for Thread {
    fn default() -> Self {
        let mut p = [false; 8];
        p[PT] = true;
        Thread { r: [0; 256], p, killed: false }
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
    fn x(&self, n: u64) -> u32 {
        if n as usize == RZ { 0 } else { self.r[n as usize] }
    }

    fn set(&mut self, n: u64, v: u32) {
        if n as usize != RZ {
            self.r[n as usize] = v;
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

fn cbuf(io: &mut dyn Io, i: u64) -> u32 {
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

/// A program decoded once: its code words (instructions after the program
/// header, with control words) and each word's opcode name.
pub struct Program {
    pub code: Vec<u64>,
    ops: Vec<Option<&'static str>>,
}

impl Program {
    pub fn new(code: Vec<u64>) -> Program {
        let ops = code.iter().map(|&i| opcode(i)).collect();
        Program { code, ops }
    }

    pub fn is_empty(&self) -> bool {
        self.code.is_empty()
    }

    /// Instructions with their opcode names.
    pub fn insns(&self) -> impl Iterator<Item = (u64, Option<&'static str>)> + '_ {
        self.code.iter().copied().zip(self.ops.iter().copied())
    }
}

/// Run `prog` until EXIT. Returns false if the step limit was hit.
pub fn run(t: &mut Thread, prog: &Program, io: &mut dyn Io) -> bool {
    let code = &prog.code[..];
    let mut pc = 0usize; // index into code (64-bit words)
    // Branch targets saved by SSY / PBK.
    let mut ssy = Vec::new();
    let mut pbk = Vec::new();
    for _ in 0..100_000 {
        if pc % 4 == 0 {
            pc += 1; // scheduling word
        }
        let Some(&i) = code.get(pc) else { return true };
        let here = pc;
        pc += 1;
        let Some(name) = prog.ops[here] else {
            missing("?", i);
            continue;
        };
        let target = || {
            let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
            ((here as i64 + 1) * 8 + off as i64) as usize / 8
        };
        // Flow control decides on its own predicate handling below.
        if !t.pred(bits(i, 16, 3), bit(i, 19)) {
            continue;
        }
        let d = bits(i, 0, 8);
        match name {
            "EXIT" => return true,
            "KIL" => {
                t.killed = true;
                return true;
            }
            "NOP" | "DEPBAR" | "BAR" | "MEMBAR" => {}
            "BRA" => pc = target(),
            "SSY" => ssy.push(target()),
            "PBK" => pbk.push(target()),
            "SYNC" => match ssy.pop() {
                Some(t) => pc = t,
                None => return true,
            },
            "BRK" => match pbk.pop() {
                Some(t) => pc = t,
                None => return true,
            },
            "MOV_reg" => t.set(d, t.reg20(i)),
            "MOV_cbuf" => {
                let v = cbuf(io, i);
                t.set(d, v)
            }
            "MOV_imm" => t.set(d, imm20(i)),
            "MOV32I" => t.set(d, imm32(i)),
            "FADD_reg" | "FADD_cbuf" | "FADD_imm" | "FADD32I" => {
                let (b, abs_a, neg_a, abs_b, neg_b, sat_) = match name {
                    "FADD32I" => (imm32(i), bit(i, 54), bit(i, 56), bit(i, 57), bit(i, 53), false),
                    _ => {
                        let b = match name {
                            "FADD_reg" => t.reg20(i),
                            "FADD_cbuf" => cbuf(io, i),
                            _ => fimm20(i),
                        };
                        (b, bit(i, 46), bit(i, 48), bit(i, 49), bit(i, 45), bit(i, 50))
                    }
                };
                let v = abs_neg(f(t.reg8(i)), abs_a, neg_a) + abs_neg(f(b), abs_b, neg_b);
                t.setf(d, if sat_ { sat(v) } else { v });
            }
            "FMUL_reg" | "FMUL_cbuf" | "FMUL_imm" | "FMUL32I" => {
                let (b, neg_b, sat_, scale) = match name {
                    "FMUL32I" => (imm32(i), false, bit(i, 55), 0),
                    _ => {
                        let b = match name {
                            "FMUL_reg" => t.reg20(i),
                            "FMUL_cbuf" => cbuf(io, i),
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
            "FFMA_reg" | "FFMA_rc" | "FFMA_cr" | "FFMA_imm" | "FFMA32I" => {
                let (b, c, neg_a, neg_b, neg_c, sat_) = match name {
                    "FFMA32I" => (imm32(i), t.x(d), bit(i, 56), false, bit(i, 57), bit(i, 55)),
                    _ => {
                        let (b, c) = match name {
                            "FFMA_reg" => (t.reg20(i), t.reg39(i)),
                            "FFMA_rc" => (t.reg39(i), cbuf(io, i)),
                            "FFMA_cr" => (cbuf(io, i), t.reg39(i)),
                            _ => (fimm20(i), t.reg39(i)),
                        };
                        (b, c, false, bit(i, 48), bit(i, 49), bit(i, 50))
                    }
                };
                let a = abs_neg(f(t.reg8(i)), false, neg_a);
                let v = a.mul_add(abs_neg(f(b), false, neg_b), abs_neg(f(c), false, neg_c));
                t.setf(d, if sat_ { sat(v) } else { v });
            }
            "MUFU" => {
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
            "IPA" => {
                let attr = bits(i, 30, 8) as u32 * 4;
                let mut v = io.ipa(attr);
                // Interpolation mode 1 multiplies by a register.
                if bits(i, 54, 2) == 1 {
                    v *= f(t.reg20(i));
                }
                t.setf(d, if bit(i, 51) { sat(v) } else { v });
            }
            "ALD" => {
                let n = bits(i, 47, 2) + 1;
                let base = bits(i, 20, 10) as u32 + if bits(i, 8, 8) as usize == RZ { 0 } else { t.reg8(i) };
                for k in 0..n {
                    let v = io.attr(base + 4 * k as u32);
                    t.setf(d + k, v);
                }
            }
            "AST" => {
                let n = bits(i, 47, 2) + 1;
                let base = bits(i, 20, 10) as u32 + if bits(i, 8, 8) as usize == RZ { 0 } else { t.reg8(i) };
                for k in 0..n {
                    io.set_attr(base + 4 * k as u32, f(t.x(d + k)));
                }
            }
            "TEXS" => {
                let (ra, rb) = (bits(i, 8, 8), bits(i, 20, 8));
                let (u, v) = match bits(i, 53, 4) {
                    0 => (f(t.x(ra)), 0.0),
                    1 | 2 => (f(t.x(ra)), f(t.x(rb))),
                    _ => (f(t.x(ra)), f(t.x(ra + 1))),
                };
                let s = io.sample(bits(i, 36, 13) as u32 * 4, u, v);
                let (da, db) = (d, bits(i, 28, 8));
                let mask: u32 = if db as usize == RZ {
                    [1, 2, 4, 8, 3, 9, 10, 12][bits(i, 50, 3) as usize]
                } else {
                    [7, 11, 13, 14, 15, 15, 15, 15][bits(i, 50, 3) as usize]
                };
                let picked: Vec<f32> = (0..4).filter(|c| mask >> c & 1 != 0).map(|c| s[c]).collect();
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
            "TEX" => {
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
            "FSETP_reg" | "FSETP_cbuf" | "FSETP_imm" => {
                let b = match name {
                    "FSETP_reg" => t.reg20(i),
                    "FSETP_cbuf" => cbuf(io, i),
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
            "ISETP_reg" | "ISETP_cbuf" | "ISETP_imm" => {
                let b = match name {
                    "ISETP_reg" => t.reg20(i),
                    "ISETP_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                let r = icmp(bits(i, 49, 3), t.reg8(i), b, bit(i, 48));
                let p = t.pred(bits(i, 39, 3), bit(i, 42));
                let op = bits(i, 45, 2);
                t.set_pred(bits(i, 3, 3), bop(op, r, p));
                t.set_pred(bits(i, 0, 3), bop(op, !r, p));
            }
            "FMNMX_reg" | "FMNMX_cbuf" | "FMNMX_imm" => {
                let b = match name {
                    "FMNMX_reg" => t.reg20(i),
                    "FMNMX_cbuf" => cbuf(io, i),
                    _ => fimm20(i),
                };
                let a = abs_neg(f(t.reg8(i)), bit(i, 46), bit(i, 48));
                let b = abs_neg(f(b), bit(i, 49), bit(i, 45));
                let min = t.pred(bits(i, 39, 3), bit(i, 42));
                t.setf(d, if min { a.min(b) } else { a.max(b) });
            }
            "SEL_reg" | "SEL_cbuf" | "SEL_imm" => {
                let b = match name {
                    "SEL_reg" => t.reg20(i),
                    "SEL_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                let p = t.pred(bits(i, 39, 3), bit(i, 42));
                t.set(d, if p { t.reg8(i) } else { b });
            }
            "IADD32I" => {
                let a = t.reg8(i);
                let a = if bit(i, 56) { a.wrapping_neg() } else { a };
                t.set(d, a.wrapping_add(imm32(i)));
            }
            "IADD_reg" | "IADD_cbuf" | "IADD_imm" => {
                let b = match name {
                    "IADD_reg" => t.reg20(i),
                    "IADD_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let a = if bit(i, 49) { a.wrapping_neg() } else { a };
                let b = if bit(i, 48) { b.wrapping_neg() } else { b };
                t.set(d, a.wrapping_add(b));
            }
            "SHL_reg" | "SHL_cbuf" | "SHL_imm" => {
                let b = match name {
                    "SHL_reg" => t.reg20(i),
                    "SHL_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                t.set(d, if b >= 32 { 0 } else { t.reg8(i) << b });
            }
            "SHR_reg" | "SHR_cbuf" | "SHR_imm" => {
                let b = match name {
                    "SHR_reg" => t.reg20(i),
                    "SHR_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                } .min(31);
                let a = t.reg8(i);
                t.set(d, if bit(i, 48) { ((a as i32) >> b) as u32 } else { a >> b });
            }
            "LOP32I" => {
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
            "LOP_reg" | "LOP_cbuf" | "LOP_imm" => {
                let b = match name {
                    "LOP_reg" => t.reg20(i),
                    "LOP_cbuf" => cbuf(io, i),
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
            "I2F_reg" | "I2F_cbuf" | "I2F_imm" => {
                let b = match name {
                    "I2F_reg" => t.reg20(i),
                    "I2F_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                let signed = bit(i, 13);
                t.setf(d, if signed { b as i32 as f32 } else { b as f32 });
            }
            "F2I_reg" | "F2I_cbuf" | "F2I_imm" => {
                let b = match name {
                    "F2I_reg" => t.reg20(i),
                    "F2I_cbuf" => cbuf(io, i),
                    _ => fimm20(i),
                };
                let v = f(b).trunc();
                t.set(d, if bit(i, 12) { v as i32 as u32 } else { v as u32 });
            }
            "F2F_reg" | "F2F_cbuf" | "F2F_imm" => {
                let b = match name {
                    "F2F_reg" => t.reg20(i),
                    "F2F_cbuf" => cbuf(io, i),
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
            "BRX" => {
                // Indirect: next instruction + Ra + offset (bytes).
                let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
                let tgt = (here as i64 + 1) * 8 + off as i64 + t.reg8(i) as i32 as i64;
                pc = (tgt / 8) as usize;
            }
            "ISCADD_reg" | "ISCADD_cbuf" | "ISCADD_imm" => {
                let b = match name {
                    "ISCADD_reg" => t.reg20(i),
                    "ISCADD_cbuf" => cbuf(io, i),
                    _ => imm20(i),
                };
                let a = t.reg8(i);
                let a = if bit(i, 49) { a.wrapping_neg() } else { a };
                let b = if bit(i, 48) { b.wrapping_neg() } else { b };
                t.set(d, (a << bits(i, 39, 5)).wrapping_add(b));
            }
            "LDC" => {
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
            "R2P_imm" | "R2P_reg" | "R2P_cbuf" => {
                let mask = match name {
                    "R2P_reg" => t.reg20(i),
                    "R2P_cbuf" => cbuf(io, i),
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
            "BFE_reg" | "BFE_cbuf" | "BFE_imm" => {
                let b = match name {
                    "BFE_reg" => t.reg20(i),
                    "BFE_cbuf" => cbuf(io, i),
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
            "IMNMX_reg" | "IMNMX_cbuf" | "IMNMX_imm" => {
                let b = match name {
                    "IMNMX_reg" => t.reg20(i),
                    "IMNMX_cbuf" => cbuf(io, i),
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
            _ => missing(name, i),
        }
    }
    false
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

    #[test]
    fn mov32i_and_fmul32i() {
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
    }
}
