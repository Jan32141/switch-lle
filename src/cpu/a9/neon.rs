//! Advanced SIMD (NEON), following the ARMv7-A encoding tables (A7.4 data
//! processing, A7.7 element and structure loads/stores). Instructions are
//! in ARM form: Thumb encodings are converted by the caller.
//!
//! Vectors are handled as `u128` (a Q register, or a D register in the low
//! 64 bits) split into lanes. Floating point uses the "standard FPSCR"
//! (flush-to-zero, default NaN, round to nearest) as the architecture
//! requires; integer saturation sets FPSCR.QC.

use super::fp;
use super::*;

/// The fixed FPSCR controls of Advanced SIMD floating point.
const STD: fp::Ctl = fp::Ctl { dn: true, fz: true, rmode: 0 };

fn mask(es: u32) -> u128 {
    if es >= 128 {
        u128::MAX
    } else {
        (1u128 << es) - 1
    }
}

fn lane(v: u128, i: usize, es: u32) -> u64 {
    (v >> (i as u32 * es) & mask(es)) as u64
}

fn put(v: &mut u128, i: usize, es: u32, x: u64) {
    let sh = i as u32 * es;
    *v = (*v & !(mask(es) << sh)) | ((x as u128 & mask(es)) << sh);
}

fn sext(x: u64, es: u32) -> i64 {
    if es >= 64 {
        x as i64
    } else {
        ((x << (64 - es)) as i64) >> (64 - es)
    }
}

/// A lane as a signed or unsigned integer.
fn val(x: u64, es: u32, unsigned: bool) -> i128 {
    if unsigned {
        (x as u128 & mask(es)) as i128
    } else {
        sext(x, es) as i128
    }
}

fn all_ones(c: bool) -> u64 {
    if c {
        u64::MAX
    } else {
        0
    }
}

/// Shift by a signed amount (positive left, negative right), optionally
/// rounding the right shifts. Results beyond +-2^100 are clamped there,
/// which keeps saturation and truncation to any lane size correct.
fn shift_signed(x: i128, shift: i64, round: bool) -> i128 {
    const LIM: i128 = 1 << 100;
    if shift >= 0 {
        if x == 0 {
            0
        } else if shift >= 100 || x.unsigned_abs() > (LIM >> shift) as u128 {
            if x < 0 {
                -LIM
            } else {
                LIM
            }
        } else {
            x << shift
        }
    } else {
        let s = (-shift).min(100) as u32;
        let r = if round { x + (1i128 << (s - 1)) } else { x };
        r >> s
    }
}

impl A9 {
    fn vreg(&self, n: usize, q: bool) -> u128 {
        let lo = self.vfp.d[n & 31] as u128;
        if q {
            lo | (self.vfp.d[(n + 1) & 31] as u128) << 64
        } else {
            lo
        }
    }

    fn set_vreg(&mut self, n: usize, q: bool, v: u128) {
        self.vfp.d[n & 31] = v as u64;
        if q {
            self.vfp.d[(n + 1) & 31] = (v >> 64) as u64;
        }
    }

    /// Saturate to `es` bits, setting FPSCR.QC on saturation.
    fn qsat(&mut self, v: i128, es: u32, unsigned: bool) -> u64 {
        let (lo, hi) = if unsigned { (0, (1i128 << es) - 1) } else { (-(1i128 << (es - 1)), (1i128 << (es - 1)) - 1) };
        if v < lo || v > hi {
            self.vfp.fpscr |= 1 << 27;
        }
        (v.clamp(lo, hi) as u128 & mask(es)) as u64
    }

    /// Advanced SIMD data processing (ARM 1111 001U ...).
    pub(super) fn neon_dp(&mut self, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        let u = op & (1 << 24) != 0;
        let a = op >> 19 & 0x1f;
        let b = op >> 8 & 0xf;
        let c = op >> 4 & 0xf;
        if a & 0x10 == 0 {
            self.neon_3same(op);
        } else if a & 0x17 == 0x10 && c & 0x9 == 0x1 {
            self.neon_imm(op);
        } else if c & 1 != 0 {
            self.neon_shift(op);
        } else if a & 0x16 != 0x16 {
            if c & 0x5 == 0 {
                self.neon_3diff(op);
            } else if c & 0x5 == 4 {
                self.neon_scalar(op);
            } else {
                self.undefined(op);
            }
        } else if !u {
            self.neon_vext(op);
        } else if b & 8 == 0 {
            self.neon_misc(op);
        } else if b & 0xc == 8 {
            self.neon_vtbl(op);
        } else if b == 0xc && c & 8 == 0 {
            self.neon_vdup_scalar(op);
        } else {
            self.undefined(op);
        }
    }

    fn neon_regs(op: u32) -> (usize, usize, usize) {
        (
            ((op >> 18 & 0x10) | (op >> 12 & 0xf)) as usize,
            ((op >> 3 & 0x10) | (op >> 16 & 0xf)) as usize,
            ((op >> 1 & 0x10) | (op & 0xf)) as usize,
        )
    }

    /// Three registers of the same length.
    fn neon_3same(&mut self, op: u32) {
        let (d, n, m) = Self::neon_regs(op);
        let q = op & (1 << 6) != 0;
        let u = op & (1 << 24) != 0;
        let a = op >> 8 & 0xf;
        let bit = op & 0x10 != 0;
        let size = op >> 20 & 3;
        if q && (d | n | m) & 1 != 0 {
            return self.undefined(op);
        }
        let (vn, vm, vd) = (self.vreg(n, q), self.vreg(m, q), self.vreg(d, q));
        // Bitwise operations work on the whole register.
        if a == 1 && bit {
            let r = match (u, size) {
                (false, 0) => vn & vm,
                (false, 1) => vn & !vm,
                (false, 2) => vn | vm,
                (false, 3) => vn | !vm,
                (true, 0) => vn ^ vm,
                (true, 1) => (vd & vn) | (!vd & vm), // VBSL
                (true, 2) => (vd & !vm) | (vn & vm), // VBIT
                _ => (vd & vm) | (vn & !vm),         // VBIF
            };
            return self.set_vreg(d, q, if q { r } else { r & mask(64) });
        }
        if a >= 0xc {
            return self.neon_3same_float(op, d, q, u, vn, vm, vd);
        }
        let es = 8u32 << size;
        let elems = if q { 128 } else { 64 } / es as usize;
        let pairwise = matches!((a, bit), (0xa, _) | (0xb, true));
        if pairwise && q {
            return self.undefined(op);
        }
        if matches!(a, 0xb) && (size == 0 || size == 3) && !(a == 0xb && bit) {
            return self.undefined(op); // VQDMULH/VQRDMULH need 16 or 32-bit lanes
        }
        if a == 0xb && bit && u {
            return self.undefined(op);
        }
        if a == 9 && bit && u && size != 0 {
            return self.undefined(op); // polynomial multiply is 8-bit only
        }
        if a == 9 && !bit && size == 3 || a == 9 && bit && !u && size == 3 {
            return self.undefined(op);
        }
        let mut r = 0u128;
        for i in 0..elems {
            let x = lane(vn, i, es);
            let y = lane(vm, i, es);
            let acc = lane(vd, i, es);
            let (sx, sy) = (val(x, es, u), val(y, es, u));
            let v: u64 = match (a, bit) {
                (0x0, false) => ((sx + sy) >> 1) as u64,
                (0x0, true) => self.qsat(sx + sy, es, u),
                (0x1, false) => ((sx + sy + 1) >> 1) as u64,
                (0x2, false) => ((sx - sy) >> 1) as u64,
                (0x2, true) => self.qsat(sx - sy, es, u),
                (0x3, false) => all_ones(sx > sy),
                (0x3, true) => all_ones(sx >= sy),
                (0x4 | 0x5, _) => {
                    // VSHL/VQSHL/VRSHL/VQRSHL (register): Vm shifted by Vn
                    let shift = sext(x, 8);
                    let src = val(y, es, u);
                    let round = a == 5;
                    if bit {
                        self.qsat(shift_signed(src, shift, round), es, u)
                    } else if shift >= 0 {
                        // Non-saturating left shifts keep the low bits.
                        if shift >= es as i64 {
                            0
                        } else {
                            y << shift
                        }
                    } else {
                        shift_signed(src, shift, round) as u64
                    }
                }
                (0x6, false) => if sx >= sy { x } else { y },
                (0x6, true) => if sx >= sy { y } else { x },
                (0x7, false) => (sx - sy).unsigned_abs() as u64,
                (0x7, true) => (acc as u128).wrapping_add((sx - sy).unsigned_abs()) as u64,
                (0x8, false) => {
                    if u {
                        x.wrapping_sub(y)
                    } else {
                        x.wrapping_add(y)
                    }
                }
                (0x8, true) => {
                    if u {
                        all_ones(x == y)
                    } else {
                        all_ones(x & y != 0)
                    }
                }
                (0x9, false) => {
                    let p = x.wrapping_mul(y);
                    if u {
                        acc.wrapping_sub(p)
                    } else {
                        acc.wrapping_add(p)
                    }
                }
                (0x9, true) => {
                    if u {
                        poly_mul(x, y, 8) as u64
                    } else {
                        x.wrapping_mul(y)
                    }
                }
                (0xb, false) => {
                    // VQDMULH / VQRDMULH
                    let (sx, sy) = (val(x, es, false), val(y, es, false));
                    let p = 2 * sx * sy + if u { 1i128 << (es - 1) } else { 0 };
                    self.qsat(p >> es, es, false)
                }
                _ => 0, // pairwise ops below
            };
            put(&mut r, i, es, v);
        }
        if pairwise {
            // VPMAX/VPMIN (a = 0xa) and VPADD (a = 0xb, bit): pairs of Vn, then of Vm
            let half = elems / 2;
            r = 0;
            for i in 0..elems {
                let src = if i < half { vn } else { vm };
                let j = (i % half) * 2;
                let (x, y) = (lane(src, j, es), lane(src, j + 1, es));
                let (sx, sy) = (val(x, es, u), val(y, es, u));
                let v = match (a, bit) {
                    (0xa, false) => if sx >= sy { x } else { y },
                    (0xa, true) => if sx <= sy { x } else { y },
                    _ => x.wrapping_add(y),
                };
                put(&mut r, i, es, v);
            }
        }
        self.set_vreg(d, q, r);
    }

    #[allow(clippy::too_many_arguments)]
    fn neon_3same_float(&mut self, op: u32, d: usize, q: bool, u: bool, vn: u128, vm: u128, vd: u128) {
        let a = op >> 8 & 0xf;
        let bit = op & 0x10 != 0;
        let hi = op & (1 << 21) != 0; // size<1>
        if op & (1 << 20) != 0 || a == 0xc {
            return self.undefined(op); // only single precision; no VFMA on the A9
        }
        let pairwise = u && (a == 0xd && !bit && !hi || a == 0xf && !bit);
        if pairwise && q {
            return self.undefined(op);
        }
        let elems = if q { 4 } else { 2 };
        let mut r = 0u128;
        let fx = |v: u128, i: usize| lane(v, i, 32);
        for i in 0..elems {
            let (x, y, acc) = (fx(vn, i), fx(vm, i), fx(vd, i));
            let v = match (a, bit, u, hi) {
                (0xd, false, false, false) => fp::add(STD, false, x, y),
                (0xd, false, false, true) => fp::sub(STD, false, x, y),
                (0xd, false, true, true) => fp::abs(false, fp::sub(STD, false, x, y)),
                (0xd, true, false, false) => fp::add(STD, false, acc, fp::mul(STD, false, x, y)),
                (0xd, true, false, true) => fp::sub(STD, false, acc, fp::mul(STD, false, x, y)),
                (0xd, true, true, false) => fp::mul(STD, false, x, y),
                (0xe, false, false, false) => all_ones(fp::compare(STD, false, x, y) >> 28 == 0x6) & 0xffff_ffff,
                (0xe, false, true, false) => all_ones(matches!(fp::compare(STD, false, x, y) >> 28, 0x6 | 0x2)) & 0xffff_ffff,
                (0xe, false, true, true) => all_ones(fp::compare(STD, false, x, y) >> 28 == 0x2) & 0xffff_ffff,
                (0xe, true, true, false) => {
                    all_ones(matches!(fp::compare(STD, false, fp::abs(false, x), fp::abs(false, y)) >> 28, 0x6 | 0x2)) & 0xffff_ffff
                }
                (0xe, true, true, true) => {
                    all_ones(fp::compare(STD, false, fp::abs(false, x), fp::abs(false, y)) >> 28 == 0x2) & 0xffff_ffff
                }
                (0xf, false, false, hi) => fp_maxmin(x, y, !hi),
                (0xf, true, false, false) => recip_step(x, y),
                (0xf, true, false, true) => rsqrt_step(x, y),
                _ if pairwise => 0,
                _ => return self.undefined(op),
            };
            put(&mut r, i, 32, v);
        }
        if pairwise {
            r = 0;
            for i in 0..elems {
                let src = if i < elems / 2 { vn } else { vm };
                let j = (i % (elems / 2)) * 2;
                let (x, y) = (fx(src, j), fx(src, j + 1));
                let v = if a == 0xd { fp::add(STD, false, x, y) } else { fp_maxmin(x, y, !hi) };
                put(&mut r, i, 32, v);
            }
        }
        self.set_vreg(d, q, r);
    }

    /// One register and a modified immediate.
    fn neon_imm(&mut self, op: u32) {
        let (d, _, _) = Self::neon_regs(op);
        let q = op & (1 << 6) != 0;
        if q && d & 1 != 0 {
            return self.undefined(op);
        }
        let cmode = op >> 8 & 0xf;
        let opbit = op >> 5 & 1;
        let imm8 = (op >> 17 & 0x80) | (op >> 12 & 0x70) | (op & 0xf);
        if cmode == 0xf && opbit == 1 {
            return self.undefined(op);
        }
        let imm = adv_simd_expand_imm(cmode, opbit, imm8) as u128;
        let imm = if q { imm | imm << 64 } else { imm };
        let cur = self.vreg(d, q);
        let r = if cmode & 1 != 0 && cmode < 0xc {
            if opbit == 1 {
                cur & !imm // VBIC
            } else {
                cur | imm // VORR
            }
        } else if opbit == 1 && cmode != 0xe {
            !imm & if q { u128::MAX } else { mask(64) } // VMVN
        } else {
            imm
        };
        self.set_vreg(d, q, r);
    }

    /// Two registers and a shift amount.
    fn neon_shift(&mut self, op: u32) {
        let (d, _, m) = Self::neon_regs(op);
        let u = op & (1 << 24) != 0;
        let a = op >> 8 & 0xf;
        let l = op & (1 << 7) != 0;
        let b = op & (1 << 6) != 0;
        let imm6 = op >> 16 & 0x3f;
        let es: u32 = if l {
            64
        } else if imm6 & 0x20 != 0 {
            32
        } else if imm6 & 0x10 != 0 {
            16
        } else if imm6 & 0x08 != 0 {
            8
        } else {
            return self.undefined(op);
        };
        let right = if es == 64 { 64 - imm6 } else { 2 * es - imm6 };
        let left = if es == 64 { imm6 } else { imm6 - es };
        let narrow = matches!(a, 8 | 9);
        if narrow || a == 0xa {
            if l {
                return self.undefined(op);
            }
            return self.neon_shift_long_narrow(op, d, m, u, a, b, es, right, left);
        }
        if a >= 0xe {
            return self.neon_cvt_fixed(op, d, m, u, b, imm6);
        }
        let q = b;
        if q && (d | m) & 1 != 0 {
            return self.undefined(op);
        }
        let elems = if q { 128 } else { 64 } / es as usize;
        let (vm, vd) = (self.vreg(m, q), self.vreg(d, q));
        let mut r = 0u128;
        for i in 0..elems {
            let x = lane(vm, i, es);
            let acc = lane(vd, i, es);
            let v = match a {
                0 | 1 | 2 | 3 => {
                    let round = a & 2 != 0;
                    let s = shift_signed(val(x, es, u), -(right as i64), round) as u64;
                    if a & 1 != 0 {
                        acc.wrapping_add(s)
                    } else {
                        s
                    }
                }
                4 if u => {
                    // VSRI
                    let keep = if right >= es { mask(es) as u64 } else { !((mask(es) as u64) >> right) & mask(es) as u64 };
                    let s = if right >= es { 0 } else { x >> right };
                    (acc & keep) | s
                }
                5 if !u => x.wrapping_shl(left),
                5 => {
                    // VSLI
                    let keep = if left == 0 { 0 } else { (mask(es) as u64) >> (es - left) };
                    (acc & keep) | x.wrapping_shl(left)
                }
                6 | 7 => {
                    // VQSHLU (6, U=1: signed in, unsigned out) / VQSHL (7)
                    if a == 6 && !u {
                        return self.undefined(op);
                    }
                    let src = val(x, es, u && a == 7);
                    let unsigned_out = u;
                    self.qsat(shift_signed(src, left as i64, false), es, unsigned_out)
                }
                _ => return self.undefined(op),
            };
            put(&mut r, i, es, v);
        }
        self.set_vreg(d, q, r);
    }

    /// VSHRN, VRSHRN, VQSHRN, VQRSHRN, VQSHRUN, VQRSHRUN, VSHLL/VMOVL.
    #[allow(clippy::too_many_arguments)]
    fn neon_shift_long_narrow(&mut self, op: u32, d: usize, m: usize, u: bool, a: u32, b: bool, es: u32, right: u32, left: u32) {
        if a == 0xa {
            // VSHLL/VMOVL: Qd = Dm widened, shifted left
            if b || d & 1 != 0 {
                return self.undefined(op);
            }
            let vm = self.vreg(m, false);
            let mut r = 0u128;
            for i in 0..64 / es as usize {
                let x = val(lane(vm, i, es), es, u);
                put(&mut r, i, 2 * es, (x << left) as u64);
            }
            return self.set_vreg(d, true, r);
        }
        // Narrowing: Dd (es-bit lanes) from Qm (2*es-bit lanes)
        if m & 1 != 0 {
            return self.undefined(op);
        }
        let vm = self.vreg(m, true);
        let round = b;
        let mut r = 0u128;
        for i in 0..64 / es as usize {
            let x = lane(vm, i, 2 * es);
            let v = match (a, u) {
                (8, false) => shift_signed(val(x, 2 * es, true), -(right as i64), round) as u64, // VSHRN/VRSHRN
                (8, true) => {
                    // VQSHRUN/VQRSHRUN: signed source, unsigned result
                    let s = shift_signed(val(x, 2 * es, false), -(right as i64), round);
                    self.qsat(s, es, true)
                }
                _ => {
                    // VQSHRN/VQRSHRN
                    let s = shift_signed(val(x, 2 * es, u), -(right as i64), round);
                    self.qsat(s, es, u)
                }
            };
            put(&mut r, i, es, v);
        }
        self.set_vreg(d, false, r);
    }

    /// VCVT between single precision and fixed point (two registers and a shift).
    fn neon_cvt_fixed(&mut self, op: u32, d: usize, m: usize, u: bool, q: bool, imm6: u32) {
        if imm6 & 0x20 == 0 || op & (1 << 7) != 0 || q && (d | m) & 1 != 0 {
            return self.undefined(op);
        }
        let frac = 64 - imm6;
        let to_fixed = op & (1 << 8) != 0;
        let vm = self.vreg(m, q);
        let mut r = 0u128;
        for i in 0..if q { 4 } else { 2 } {
            let x = lane(vm, i, 32);
            let v = if to_fixed {
                fp::to_fixed(STD, false, x, 32, frac, u) & 0xffff_ffff
            } else {
                fp::from_fixed(STD, false, x, 32, frac, u)
            };
            put(&mut r, i, 32, v);
        }
        self.set_vreg(d, q, r);
    }

    /// Three registers of different lengths.
    fn neon_3diff(&mut self, op: u32) {
        let (d, n, m) = Self::neon_regs(op);
        let u = op & (1 << 24) != 0;
        let a = op >> 8 & 0xf;
        let size = op >> 20 & 3;
        let es = 8u32 << size; // the narrow lane size
        let wide_n = matches!(a, 1 | 3);
        let narrow = matches!(a, 4 | 6);
        if (narrow && (n | m) & 1 != 0) || (!narrow && d & 1 != 0) || (wide_n && n & 1 != 0) {
            return self.undefined(op);
        }
        if matches!(a, 9 | 0xb | 0xd) && (u || size == 0) || a == 0xe && (u || size != 0) || a == 0xf {
            return self.undefined(op);
        }
        let vd = self.vreg(d, !narrow);
        let vn = self.vreg(n, wide_n || narrow);
        let vm = self.vreg(m, narrow);
        let mut r = 0u128;
        for i in 0..64 / es as usize {
            if narrow {
                // VADDHN/VRADDHN/VSUBHN/VRSUBHN: high half of the wide sum
                let (x, y) = (lane(vn, i, 2 * es) as u128, lane(vm, i, 2 * es) as u128);
                let mut s = if a == 4 { x.wrapping_add(y) } else { x.wrapping_sub(y) };
                if u {
                    s = s.wrapping_add(1 << (es - 1));
                }
                put(&mut r, i, es, (s >> es) as u64);
                continue;
            }
            let x = if wide_n { val(lane(vn, i, 2 * es), 2 * es, u) } else { val(lane(vn, i, es), es, u) };
            let y = val(lane(vm, i, es), es, u);
            let acc = lane(vd, i, 2 * es) as u128;
            let we = 2 * es;
            let v: u64 = match a {
                0 | 1 => (x + y) as u64,
                2 | 3 => (x - y) as u64,
                5 => (acc as i128 + (x - y).abs()) as u64,
                7 => (x - y).abs() as u64,
                8 => (acc as i128 + x * y) as u64,
                0xa => (acc as i128 - x * y) as u64,
                0xc => (x * y) as u64,
                9 | 0xb | 0xd => {
                    // VQDMLAL/VQDMLSL/VQDMULL
                    let p = self.qsat(2 * x * y, we, false);
                    match a {
                        0xd => p,
                        9 => self.qsat(sext(acc as u64, we) as i128 + sext(p, we) as i128, we, false),
                        _ => self.qsat(sext(acc as u64, we) as i128 - sext(p, we) as i128, we, false),
                    }
                }
                _ => poly_mul(lane(vn, i, 8), lane(vm, i, 8), 8) as u64, // VMULL.P8
            };
            put(&mut r, i, we, v);
        }
        self.set_vreg(d, !narrow, r);
    }

    /// Two registers and a scalar.
    fn neon_scalar(&mut self, op: u32) {
        let (d, n, _) = Self::neon_regs(op);
        let u = op & (1 << 24) != 0;
        let a = op >> 8 & 0xf;
        let size = op >> 20 & 3;
        if size == 0 || size == 3 {
            return self.undefined(op);
        }
        let es = 8u32 << size;
        let (m, index) = if size == 1 { ((op & 7) as usize, ((op >> 4 & 2) | (op >> 3 & 1)) as usize) } else { ((op & 0xf) as usize, (op >> 5 & 1) as usize) };
        let scalar = lane(self.vfp.d[m] as u128, index, es);
        let long = matches!(a, 2 | 3 | 6 | 7 | 0xa | 0xb);
        let float = matches!(a, 1 | 5 | 9);
        let q = if long { false } else { u };
        if long && d & 1 != 0 || !long && q && (d | n) & 1 != 0 || float && size != 2 || matches!(a, 3 | 7 | 0xb) && u || a >= 0xe {
            return self.undefined(op);
        }
        let vn = self.vreg(n, q);
        let vd = self.vreg(d, long || q);
        let elems = if q { 128 } else { 64 } / es as usize;
        let mut r = 0u128;
        for i in 0..elems {
            let x = lane(vn, i, es);
            if long {
                let unsigned = u;
                let (sx, sy) = (val(x, es, unsigned), val(scalar, es, unsigned));
                let we = 2 * es;
                let acc = lane(vd, i, we);
                let v = match a {
                    2 => (acc as i128 + sx * sy) as u64,
                    6 => (acc as i128 - sx * sy) as u64,
                    0xa => (sx * sy) as u64,
                    _ => {
                        let p = self.qsat(2 * sx * sy, we, false);
                        match a {
                            0xb => p,
                            3 => self.qsat(sext(acc, we) as i128 + sext(p, we) as i128, we, false),
                            _ => self.qsat(sext(acc, we) as i128 - sext(p, we) as i128, we, false),
                        }
                    }
                };
                put(&mut r, i, we, v);
                continue;
            }
            let acc = lane(vd, i, es);
            let v = match a {
                0 => acc.wrapping_add(x.wrapping_mul(scalar)),
                4 => acc.wrapping_sub(x.wrapping_mul(scalar)),
                8 => x.wrapping_mul(scalar),
                1 => fp::add(STD, false, acc, fp::mul(STD, false, x, scalar)),
                5 => fp::sub(STD, false, acc, fp::mul(STD, false, x, scalar)),
                9 => fp::mul(STD, false, x, scalar),
                0xc | 0xd => {
                    let p = 2 * val(x, es, false) * val(scalar, es, false) + if a == 0xd { 1i128 << (es - 1) } else { 0 };
                    self.qsat(p >> es, es, false)
                }
                _ => return self.undefined(op),
            };
            put(&mut r, i, es, v);
        }
        self.set_vreg(d, long || q, r);
    }

    /// VEXT: bytes from Vm:Vn starting at imm4.
    fn neon_vext(&mut self, op: u32) {
        let (d, n, m) = Self::neon_regs(op);
        let q = op & (1 << 6) != 0;
        let imm4 = op >> 8 & 0xf;
        if q && (d | n | m) & 1 != 0 || !q && imm4 > 7 {
            return self.undefined(op);
        }
        let bytes = if q { 16 } else { 8 };
        let (vn, vm) = (self.vreg(n, q), self.vreg(m, q));
        let mut r = 0u128;
        for i in 0..bytes {
            let k = i + imm4 as usize;
            let b = if k < bytes { lane(vn, k, 8) } else { lane(vm, k - bytes, 8) };
            put(&mut r, i, 8, b);
        }
        self.set_vreg(d, q, r);
    }

    /// VTBL / VTBX: byte table lookup in a list of D registers.
    fn neon_vtbl(&mut self, op: u32) {
        let (d, n, m) = Self::neon_regs(op);
        let len = (op >> 8 & 3) as usize + 1;
        let extension = op & (1 << 6) != 0;
        if n + len > 32 {
            return self.undefined(op);
        }
        let table: Vec<u64> = (0..len).map(|i| self.vfp.d[n + i]).collect();
        let idx = self.vfp.d[m];
        let cur = self.vfp.d[d];
        let mut r = 0u64;
        for i in 0..8 {
            let k = (idx >> (8 * i) & 0xff) as usize;
            let b = if k < 8 * len { table[k / 8] >> (8 * (k % 8)) & 0xff } else if extension { cur >> (8 * i) & 0xff } else { 0 };
            r |= b << (8 * i);
        }
        self.vfp.d[d] = r;
    }

    /// VDUP (scalar).
    fn neon_vdup_scalar(&mut self, op: u32) {
        let (d, _, m) = Self::neon_regs(op);
        let q = op & (1 << 6) != 0;
        let imm4 = op >> 16 & 0xf;
        let (es, index) = if imm4 & 1 != 0 {
            (8, imm4 >> 1)
        } else if imm4 & 2 != 0 {
            (16, imm4 >> 2)
        } else if imm4 & 4 != 0 {
            (32, imm4 >> 3)
        } else {
            return self.undefined(op);
        };
        if q && d & 1 != 0 {
            return self.undefined(op);
        }
        let x = lane(self.vfp.d[m] as u128, index as usize, es);
        let mut r = 0u128;
        for i in 0..if q { 128 } else { 64 } / es as usize {
            put(&mut r, i, es, x);
        }
        self.set_vreg(d, q, r);
    }

    /// Two registers, miscellaneous.
    fn neon_misc(&mut self, op: u32) {
        let (d, _, m) = Self::neon_regs(op);
        let q = op & (1 << 6) != 0;
        let size = op >> 18 & 3;
        let a = op >> 16 & 3;
        let b = op >> 6 & 0x1f;
        let es = 8u32 << size;
        match a {
            2 if matches!(b >> 1, 4 | 5) || b == 0xc || b & 0x1b == 0x18 => return self.neon_misc_narrow(op, d, m, size, b),
            _ => {}
        }
        if q && (d | m) & 1 != 0 {
            return self.undefined(op);
        }
        let vm = self.vreg(m, q);
        let vd = self.vreg(d, q);
        let elems = if q { 128 } else { 64 } / es as usize;
        let full = if q { u128::MAX } else { mask(64) };
        let mut r = 0u128;
        match (a, b >> 1) {
            (0, 0..=2) => {
                // VREV64 / VREV32 / VREV16: reverse lanes within groups
                let group = 64 >> (b >> 1);
                if es >= group {
                    return self.undefined(op);
                }
                let per = (group / es) as usize;
                for i in 0..elems {
                    let base = i / per * per;
                    put(&mut r, i, es, lane(vm, base + per - 1 - (i - base), es));
                }
            }
            (0, 4 | 5 | 0xc | 0xd) => {
                // VPADDL / VPADAL: pairwise add long
                if size == 3 {
                    return self.undefined(op);
                }
                let unsigned = b & 2 != 0;
                let accumulate = b >> 1 >= 0xc;
                for i in 0..elems / 2 {
                    let s = val(lane(vm, 2 * i, es), es, unsigned) + val(lane(vm, 2 * i + 1, es), es, unsigned);
                    let acc = if accumulate { lane(vd, i, 2 * es) as i128 } else { 0 };
                    put(&mut r, i, 2 * es, (s + acc) as u64);
                }
            }
            (0, 8) => {
                // VCLS
                for i in 0..elems {
                    let x = sext(lane(vm, i, es), es);
                    let lead = if x < 0 { (!x).leading_zeros() } else { x.leading_zeros() };
                    put(&mut r, i, es, (lead - (64 - es) - 1) as u64);
                }
            }
            (0, 9) => {
                for i in 0..elems {
                    put(&mut r, i, es, (lane(vm, i, es).leading_zeros() - (64 - es)) as u64);
                }
            }
            (0, 0xa) if size == 0 => {
                for i in 0..elems {
                    put(&mut r, i, 8, lane(vm, i, 8).count_ones() as u64);
                }
            }
            (0, 0xb) if size == 0 => r = !vm & full,
            (0, 0xe | 0xf) => {
                // VQABS / VQNEG
                for i in 0..elems {
                    let x = sext(lane(vm, i, es), es) as i128;
                    let v = if b >> 1 == 0xe { x.abs() } else { -x };
                    let s = self.qsat(v, es, false);
                    put(&mut r, i, es, s);
                }
            }
            (1, k) => {
                // Compare with zero, VABS, VNEG. k<3> (bit 10) selects float.
                let float = k & 8 != 0;
                let opc = k & 7;
                if float && size != 2 || size == 3 || opc == 5 {
                    return self.undefined(op);
                }
                for i in 0..elems {
                    let x = lane(vm, i, es);
                    let v = if float {
                        let cmp = fp::compare(STD, false, x, 0) >> 28;
                        match opc {
                            0 => all_ones(cmp == 0x2) & 0xffff_ffff,                 // VCGT #0
                            1 => all_ones(matches!(cmp, 0x2 | 0x6)) & 0xffff_ffff,   // VCGE #0
                            2 => all_ones(cmp == 0x6) & 0xffff_ffff,                 // VCEQ #0
                            3 => all_ones(matches!(cmp, 0x8 | 0x6)) & 0xffff_ffff,   // VCLE #0
                            4 => all_ones(cmp == 0x8) & 0xffff_ffff,                 // VCLT #0
                            6 => fp::abs(false, x),
                            _ => fp::neg(false, x),
                        }
                    } else {
                        let s = sext(x, es);
                        match opc {
                            0 => all_ones(s > 0),
                            1 => all_ones(s >= 0),
                            2 => all_ones(s == 0),
                            3 => all_ones(s <= 0),
                            4 => all_ones(s < 0),
                            6 => s.unsigned_abs(),
                            _ => s.wrapping_neg() as u64,
                        }
                    };
                    put(&mut r, i, es, v);
                }
            }
            (2, 0) => {
                // VSWP
                self.set_vreg(d, q, vm);
                self.set_vreg(m, q, vd);
                return;
            }
            (2, 1..=3) => {
                // VTRN / VUZP / VZIP
                if size == 3 || !q && size == 2 && b >> 1 != 1 {
                    return self.undefined(op);
                }
                let (mut nd, mut nm) = (0u128, 0u128);
                match b >> 1 {
                    1 => {
                        for i in (0..elems).step_by(2) {
                            put(&mut nd, i, es, lane(vd, i, es));
                            put(&mut nd, i + 1, es, lane(vm, i, es));
                            put(&mut nm, i, es, lane(vd, i + 1, es));
                            put(&mut nm, i + 1, es, lane(vm, i + 1, es));
                        }
                    }
                    2 => {
                        // VUZP: even lanes of Vd:Vm to Vd, odd lanes to Vm
                        let get = |k: usize| if k < elems { lane(vd, k, es) } else { lane(vm, k - elems, es) };
                        for i in 0..elems {
                            put(&mut nd, i, es, get(2 * i));
                            put(&mut nm, i, es, get(2 * i + 1));
                        }
                    }
                    _ => {
                        // VZIP: interleave Vd and Vm
                        for i in 0..elems {
                            let k = i / 2;
                            let src = if i % 2 == 0 { vd } else { vm };
                            put(&mut nd, i, es, lane(src, k, es));
                            let src2 = if i % 2 == 0 { vd } else { vm };
                            put(&mut nm, i, es, lane(src2, k + elems / 2, es));
                        }
                    }
                }
                self.set_vreg(d, q, nd);
                self.set_vreg(m, q, nm);
                return;
            }
            (3, 8..=0xb) => {
                // VRECPE / VRSQRTE: bit 8 selects float, bit 7 the square root
                if size != 2 {
                    return self.undefined(op);
                }
                let float = b & 4 != 0;
                let sqrt = b & 2 != 0;
                for i in 0..elems {
                    let x = lane(vm, i, 32) as u32;
                    let v = match (float, sqrt) {
                        (false, false) => recip_estimate_u32(x),
                        (false, true) => rsqrt_estimate_u32(x),
                        (true, false) => recip_estimate_f32(x),
                        (true, true) => rsqrt_estimate_f32(x),
                    };
                    put(&mut r, i, 32, v as u64);
                }
            }
            (3, 0xc..=0xf) => {
                // VCVT between single precision and 32-bit integers
                if size != 2 {
                    return self.undefined(op);
                }
                let opc = b >> 1 & 3; // 0 s32->f32, 1 u32->f32, 2 f32->s32, 3 f32->u32
                for i in 0..elems {
                    let x = lane(vm, i, 32);
                    let v = match opc {
                        0 => fp::from_int(STD, false, x as u32, false),
                        1 => fp::from_int(STD, false, x as u32, true),
                        2 => fp::to_int(STD, false, x, false, true) as u64,
                        _ => fp::to_int(STD, false, x, true, true) as u64,
                    };
                    put(&mut r, i, 32, v);
                }
            }
            _ => return self.undefined(op),
        }
        self.set_vreg(d, q, r);
    }

    /// VMOVN, VQMOVUN, VQMOVN, VSHLL (maximum shift), VCVT half <-> single.
    fn neon_misc_narrow(&mut self, op: u32, d: usize, m: usize, size: u32, b: u32) {
        let es = 8u32 << size; // narrow lane size
        match b {
            0x08..=0x0b => {
                if m & 1 != 0 || size == 3 {
                    return self.undefined(op);
                }
                let vm = self.vreg(m, true);
                let mut r = 0u128;
                for i in 0..64 / es as usize {
                    let x = lane(vm, i, 2 * es);
                    let v = match b {
                        0x08 => x,                                                        // VMOVN
                        0x09 => self.qsat(sext(x, 2 * es) as i128, es, true),             // VQMOVUN
                        0x0a => self.qsat(sext(x, 2 * es) as i128, es, false),            // VQMOVN.S
                        _ => self.qsat(x as i128, es, true),                              // VQMOVN.U
                    };
                    put(&mut r, i, es, v);
                }
                self.set_vreg(d, false, r);
            }
            0x0c => {
                // VSHLL with shift = lane size
                if d & 1 != 0 || size == 3 {
                    return self.undefined(op);
                }
                let vm = self.vreg(m, false);
                let mut r = 0u128;
                for i in 0..64 / es as usize {
                    put(&mut r, i, 2 * es, lane(vm, i, es) << es);
                }
                self.set_vreg(d, true, r);
            }
            0x18 => {
                // VCVT.F16.F32 Dd, Qm
                if size != 1 || m & 1 != 0 {
                    return self.undefined(op);
                }
                let vm = self.vreg(m, true);
                let mut r = 0u128;
                for i in 0..4 {
                    put(&mut r, i, 16, fp::f32_to_f16(STD, lane(vm, i, 32) as u32) as u64);
                }
                self.set_vreg(d, false, r);
            }
            _ => {
                // 0x1c: VCVT.F32.F16 Qd, Dm
                if size != 1 || d & 1 != 0 {
                    return self.undefined(op);
                }
                let vm = self.vreg(m, false);
                let mut r = 0u128;
                for i in 0..4 {
                    put(&mut r, i, 32, fp::f16_to_f32(STD, lane(vm, i, 16) as u16) as u64);
                }
                self.set_vreg(d, true, r);
            }
        }
    }

    /// Advanced SIMD element and structure loads/stores (ARM 1111 0100 ...).
    pub(super) fn neon_ldst(&mut self, mem: &mut impl A9Mem, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        let rn = (op >> 16 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let d = ((op >> 18 & 0x10) | (op >> 12 & 0xf)) as usize;
        let load = op & (1 << 21) != 0;
        let base = self.r[rn];
        let transferred = if op & (1 << 23) == 0 {
            self.neon_ldst_multiple(mem, op, d, base, load)
        } else {
            self.neon_ldst_single(mem, op, d, base, load)
        };
        let Some(bytes) = transferred else { return };
        if rm == 13 {
            self.r[rn] = base.wrapping_add(bytes);
        } else if rm != 15 {
            self.r[rn] = base.wrapping_add(self.r[rm]);
        }
    }

    /// VLDn/VSTn (multiple n-element structures). Returns the bytes moved.
    fn neon_ldst_multiple(&mut self, mem: &mut impl A9Mem, op: u32, d: usize, base: u32, load: bool) -> Option<u32> {
        let typ = op >> 8 & 0xf;
        let size = op >> 6 & 3;
        let es = 8u32 << size;
        let ebytes = es / 8;
        // (structure size n, registers, spacing)
        let (n, regs, inc) = match typ {
            0x7 => (1, 1, 1),
            0xa => (1, 2, 1),
            0x6 => (1, 3, 1),
            0x2 => (1, 4, 1),
            0x8 => (2, 2, 1),
            0x9 => (2, 2, 2),
            0x3 => (2, 4, 2),
            0x4 => (3, 3, 1),
            0x5 => (3, 3, 2),
            0x0 => (4, 4, 1),
            0x1 => (4, 4, 2),
            _ => {
                self.undefined(op);
                return None;
            }
        };
        if n > 1 && size == 3 || d + if n == 1 { regs } else { (n - 1) * inc + 1 + if typ == 3 { 1 } else { 0 } } > 32 {
            self.undefined(op);
            return None;
        }
        let elems = (64 / es) as usize;
        let mut addr = base;
        if n == 1 {
            for r in 0..regs {
                for e in 0..elems {
                    if !self.neon_elem(mem, addr, ebytes, d + r, e, es, load) {
                        return None;
                    }
                    addr = addr.wrapping_add(ebytes);
                }
            }
        } else {
            // VLD2 type 3 is two pairs: (d, d+2) and (d+1, d+3)
            let groups: Vec<usize> = if typ == 3 { vec![d, d + 1] } else { vec![d] };
            for g in groups {
                for e in 0..elems {
                    for s in 0..n {
                        if !self.neon_elem(mem, addr, ebytes, g + s * inc, e, es, load) {
                            return None;
                        }
                        addr = addr.wrapping_add(ebytes);
                    }
                }
            }
        }
        Some(addr.wrapping_sub(base))
    }

    fn neon_elem(&mut self, mem: &mut impl A9Mem, addr: u32, ebytes: u32, reg: usize, e: usize, es: u32, load: bool) -> bool {
        let mut done = 0u64;
        if load {
            for k in 0..ebytes {
                let Ok(b) = self.read_mem(mem, addr.wrapping_add(k), 1) else { return false };
                done |= (b as u64) << (8 * k);
            }
            let mut v = self.vfp.d[reg & 31] as u128;
            put(&mut v, e, es, done);
            self.vfp.d[reg & 31] = v as u64;
        } else {
            let x = lane(self.vfp.d[reg & 31] as u128, e, es);
            for k in 0..ebytes {
                if self.write_mem(mem, addr.wrapping_add(k), 1, (x >> (8 * k) & 0xff) as u32).is_err() {
                    return false;
                }
            }
        }
        true
    }

    /// VLDn/VSTn to or from one lane, and VLDn to all lanes.
    fn neon_ldst_single(&mut self, mem: &mut impl A9Mem, op: u32, d: usize, base: u32, load: bool) -> Option<u32> {
        let size = op >> 10 & 3;
        let n = (op >> 8 & 3) as usize + 1;
        if size == 3 {
            // To all lanes
            if !load {
                self.undefined(op);
                return None;
            }
            let size = op >> 6 & 3;
            let t = op & (1 << 5) != 0;
            if size == 3 && n != 4 {
                self.undefined(op);
                return None;
            }
            let size = if size == 3 { 2 } else { size };
            let es = 8u32 << size;
            let ebytes = es / 8;
            let inc = if n == 1 { 1 } else if t { 2 } else { 1 };
            let regs_one = if n == 1 && t { 2 } else { 1 };
            let mut addr = base;
            for s in 0..n {
                let mut x = 0u64;
                for k in 0..ebytes {
                    let Ok(b) = self.read_mem(mem, addr.wrapping_add(k), 1) else { return None };
                    x |= (b as u64) << (8 * k);
                }
                addr = addr.wrapping_add(ebytes);
                let mut v = 0u128;
                for i in 0..(64 / es) as usize {
                    put(&mut v, i, es, x);
                }
                for r in 0..regs_one {
                    self.vfp.d[(d + s * inc + r) & 31] = v as u64;
                }
            }
            return Some(addr.wrapping_sub(base));
        }
        let es = 8u32 << size;
        let ebytes = es / 8;
        let ia = op >> 4 & 0xf;
        let (index, inc) = match size {
            0 => (ia >> 1, 1),
            1 => (ia >> 2, if ia & 2 != 0 && n > 1 { 2 } else { 1 }),
            _ => (ia >> 3, if ia & 4 != 0 && n > 1 { 2 } else { 1 }),
        };
        let mut addr = base;
        for s in 0..n {
            if !self.neon_elem(mem, addr, ebytes, d + s * inc, index as usize, es, load) {
                return None;
            }
            addr = addr.wrapping_add(ebytes);
        }
        Some(addr.wrapping_sub(base))
    }
}

/// Polynomial (carry-less) multiplication of two `es`-bit values.
fn poly_mul(x: u64, y: u64, es: u32) -> u128 {
    let mut r = 0u128;
    for i in 0..es {
        if y >> i & 1 != 0 {
            r ^= (x as u128) << i;
        }
    }
    r
}

/// FPMax / FPMin on single precision lanes (standard FPSCR).
fn fp_maxmin(x: u64, y: u64, max: bool) -> u64 {
    let (fx, fy) = (flush32(x), flush32(y));
    if is_nan32(fx) || is_nan32(fy) {
        return fp::DEFAULT_NAN32;
    }
    let (a, b) = (f32::from_bits(fx as u32), f32::from_bits(fy as u32));
    if a == 0.0 && b == 0.0 {
        // +0 is larger than -0
        let neg_a = fx >> 31 != 0;
        let neg_b = fy >> 31 != 0;
        return if max == (neg_a && !neg_b) { fy } else { fx };
    }
    if (a > b) == max {
        fx
    } else {
        fy
    }
}

fn is_nan32(x: u64) -> bool {
    x & 0x7f80_0000 == 0x7f80_0000 && x & 0x007f_ffff != 0
}

fn flush32(x: u64) -> u64 {
    if x & 0x7f80_0000 == 0 && x & 0x007f_ffff != 0 {
        x & 0x8000_0000
    } else {
        x & 0xffff_ffff
    }
}

fn is_inf32(x: u64) -> bool {
    x & 0x7fff_ffff == 0x7f80_0000
}

fn is_zero32(x: u64) -> bool {
    x & 0x7fff_ffff == 0
}

/// VRECPS: 2 - a * b (inf * 0 gives 2).
fn recip_step(x: u64, y: u64) -> u64 {
    let (fx, fy) = (flush32(x), flush32(y));
    if is_nan32(fx) || is_nan32(fy) {
        return fp::DEFAULT_NAN32;
    }
    if is_inf32(fx) && is_zero32(fy) || is_zero32(fx) && is_inf32(fy) {
        return 2.0f32.to_bits() as u64;
    }
    let p = fp::mul(STD, false, fp::neg(false, fx), fy);
    fp::add(STD, false, 2.0f32.to_bits() as u64, p)
}

/// VRSQRTS: (3 - a * b) / 2 (inf * 0 gives 1.5).
fn rsqrt_step(x: u64, y: u64) -> u64 {
    let (fx, fy) = (flush32(x), flush32(y));
    if is_nan32(fx) || is_nan32(fy) {
        return fp::DEFAULT_NAN32;
    }
    if is_inf32(fx) && is_zero32(fy) || is_zero32(fx) && is_inf32(fy) {
        return 1.5f32.to_bits() as u64;
    }
    let p = fp::mul(STD, false, fp::neg(false, fx), fy);
    let s = fp::add(STD, false, 3.0f32.to_bits() as u64, p);
    fp::mul(STD, false, s, 0.5f32.to_bits() as u64)
}

/// RecipEstimate (ARM pseudocode, in double precision): `q` is the input
/// in [0.5, 1.0) in units of 1/512 (256..511); the result is the estimate
/// in [1.0, 2.0) in units of 1/256.
fn recip_estimate(q: u32) -> u32 {
    let r = 1.0 / ((q as f64 + 0.5) / 512.0);
    (256.0 * r + 0.5) as u32
}

/// RecipSqrtEstimate: `q` is the input in [0.25, 0.5) in units of 1/512
/// (`low` set) or in [0.5, 1.0) in units of 1/256, 128..255 either way.
fn rsqrt_estimate(q: u32, low: bool) -> u32 {
    let a = (q as f64 + 0.5) / if low { 512.0 } else { 256.0 };
    let r = 1.0 / a.sqrt();
    (256.0 * r + 0.5) as u32
}

fn recip_estimate_u32(x: u32) -> u32 {
    if x >> 31 == 0 {
        return 0xffff_ffff;
    }
    recip_estimate(x >> 23) << 23
}

fn rsqrt_estimate_u32(x: u32) -> u32 {
    if x >> 30 == 0 {
        return 0xffff_ffff;
    }
    let est = if x >> 31 != 0 { rsqrt_estimate(x >> 24, false) } else { rsqrt_estimate(x >> 23, true) };
    est << 23
}

fn recip_estimate_f32(x: u32) -> u32 {
    let x = flush32(x as u64) as u32;
    let sign = x & 0x8000_0000;
    if is_nan32(x as u64) {
        return fp::DEFAULT_NAN32 as u32;
    }
    if is_inf32(x as u64) {
        return sign;
    }
    if is_zero32(x as u64) {
        return sign | 0x7f80_0000;
    }
    let exp = (x >> 23 & 0xff) as i32;
    if exp >= 253 {
        return sign; // result underflows to zero (flush-to-zero)
    }
    // scaled = 0.1 fraction<22:15>, in [256, 511]
    let scaled = 256 | (x >> 15 & 0xff);
    let est = recip_estimate(scaled);
    let rexp = 253 - exp;
    sign | (rexp as u32) << 23 | (est & 0xff) << 15
}

fn rsqrt_estimate_f32(x: u32) -> u32 {
    let x = flush32(x as u64) as u32;
    if is_nan32(x as u64) || x >> 31 != 0 && !is_zero32(x as u64) {
        return fp::DEFAULT_NAN32 as u32;
    }
    if is_zero32(x as u64) {
        return (x & 0x8000_0000) | 0x7f80_0000;
    }
    if is_inf32(x as u64) {
        return 0;
    }
    let exp = (x >> 23 & 0xff) as i32;
    // An even exponent maps the input to [0.5, 1.0), an odd one to [0.25, 0.5).
    let est = rsqrt_estimate(128 + (x >> 16 & 0x7f), exp & 1 != 0);
    let rexp = (380 - exp) / 2;
    (rexp as u32) << 23 | (est & 0xff) << 15
}

/// AdvSIMDExpandImm for one 64-bit doubleword.
pub(super) fn adv_simd_expand_imm(cmode: u32, op: u32, imm8: u32) -> u64 {
    let b = imm8 as u64;
    let rep32 = |v: u64| v << 32 | v;
    match cmode {
        0x0 | 0x1 => rep32(b),
        0x2 | 0x3 => rep32(b << 8),
        0x4 | 0x5 => rep32(b << 16),
        0x6 | 0x7 => rep32(b << 24),
        0x8 | 0x9 => rep32(b << 16 | b),
        0xa | 0xb => rep32(b << 24 | b << 8),
        0xc => rep32(b << 8 | 0xff),
        0xd => rep32(b << 16 | 0xffff),
        0xe if op == 0 => (0..8).fold(0u64, |a, i| a | b << (8 * i)),
        0xe => (0..8).fold(0u64, |a, i| a | if imm8 >> i & 1 != 0 { 0xffu64 << (8 * i) } else { 0 }),
        _ => {
            // cmode 0xf: single precision float
            let f = super::vfp::vfp_expand_imm(imm8, false);
            f << 32 | f
        }
    }
}
