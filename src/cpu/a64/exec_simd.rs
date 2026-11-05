//! AdvSIMD, scalar floating point and the cryptographic extension.
//!
//! Covered: crypto (AES, SHA-1, SHA-256, PMULL), copy (DUP/INS/UMOV/SMOV),
//! modified immediate (MOVI/MVNI/ORR/BIC/FMOV), three-same integer and
//! logical ops, common FP vector arithmetic, two-register misc, across-lane
//! reductions, shifts by immediate, permutes, EXT, TBL/TBX, widening ops,
//! scalar integer forms and the scalar FP instruction set. Floating point
//! uses host IEEE arithmetic with round-to-nearest-even unless the
//! instruction encodes its own rounding mode.

use super::*;
use crate::crypto::aes;

#[inline]
fn emask(ebytes: usize) -> u64 {
    if ebytes >= 8 {
        u64::MAX
    } else {
        (1u64 << (ebytes * 8)) - 1
    }
}

#[inline]
fn sx(v: u64, ebytes: usize) -> i64 {
    sext(v & emask(ebytes), (ebytes * 8) as u32) as i64
}

/// Saturate `v` to a signed or unsigned `bits`-bit element.
fn sat(v: i128, signed: bool, bits: u32) -> u64 {
    let (lo, hi) = if signed { (-(1i128 << (bits - 1)), (1i128 << (bits - 1)) - 1) } else { (0, (1i128 << bits) - 1) };
    (v.clamp(lo, hi) as u64) & emask(bits as usize / 8)
}

/// `v` shifted left by `sh` (right if negative, optionally rounding),
/// for elements of `bits` bits; large shifts saturate the magnitude.
fn shift_by(v: i128, sh: i32, round: bool, bits: u32) -> i128 {
    if sh >= 0 {
        if v == 0 {
            0
        } else if sh as u32 >= bits {
            // Beyond any element: saturating forms clamp, others see 0
            // after masking.
            v.signum() << (bits + 1)
        } else {
            v << sh
        }
    } else {
        let s = (-sh).min(bits as i32 + 1) as u32;
        if round {
            (v + (1i128 << (s - 1))) >> s
        } else {
            v >> s
        }
    }
}

/// FMULX: like a multiply, but infinity times zero gives +-2.
fn fmulx(a: f64, b: f64) -> f64 {
    if (a.is_infinite() && b == 0.0) || (a == 0.0 && b.is_infinite()) {
        if a.is_sign_negative() != b.is_sign_negative() {
            -2.0
        } else {
            2.0
        }
    } else {
        a * b
    }
}

fn clmul64(a: u64, b: u64) -> u128 {
    let mut r = 0u128;
    for i in 0..64 {
        if (b >> i) & 1 != 0 {
            r ^= (a as u128) << i;
        }
    }
    r
}

/// Expand the AdvSIMD modified immediate (AdvSIMDExpandImm).
/// The register value a vector MOVI / MVNI / FMOV (vector, immediate) of
/// single or double precision writes, or None for the forms that read the
/// register (ORR / BIC) and the half-precision FMOV (for the JIT, which
/// stores the constant).
pub fn movi_value(i: u32) -> Option<u128> {
    if i & 0x9ff8_0400 != 0x0f00_0400 {
        return None;
    }
    let (q, op, cmode, o2) = (bit(i, 30), bit(i, 29), bits(i, 15, 12), bit(i, 11));
    if o2 || (cmode == 0xf && op && !q) || ((cmode & 1 == 1) && cmode < 0b1100) {
        return None;
    }
    let imm8 = ((bits(i, 18, 16) << 5) | bits(i, 9, 5)) as u64;
    let imm = expand_imm(op, cmode, imm8)?;
    let v = (imm as u128) | if q { (imm as u128) << 64 } else { 0 };
    let v = if op && cmode < 0b1110 { !v } else { v };
    Some(if q { v } else { v & u64::MAX as u128 })
}

fn expand_imm(op: bool, cmode: u32, imm8: u64) -> Option<u64> {
    let rep32 = |v: u64| v | (v << 32);
    let rep16 = |v: u64| v | (v << 16) | (v << 32) | (v << 48);
    Some(match cmode >> 1 {
        0 => rep32(imm8),
        1 => rep32(imm8 << 8),
        2 => rep32(imm8 << 16),
        3 => rep32(imm8 << 24),
        4 => rep16(imm8),
        5 => rep16(imm8 << 8),
        6 => {
            if cmode & 1 == 0 {
                rep32((imm8 << 8) | 0xff)
            } else {
                rep32((imm8 << 16) | 0xffff)
            }
        }
        _ => {
            if cmode & 1 == 0 && !op {
                let b = imm8 & 0xff;
                let mut r = 0;
                for k in 0..8 {
                    r |= b << (8 * k);
                }
                r
            } else if cmode & 1 == 0 && op {
                let mut r = 0u64;
                for k in 0..8 {
                    if (imm8 >> k) & 1 != 0 {
                        r |= 0xff << (8 * k);
                    }
                }
                r
            } else if !op {
                // FMOV single-precision
                rep32(vfp_expand_imm32(imm8 as u32) as u64)
            } else {
                vfp_expand_imm64(imm8 as u32)
            }
        }
    })
}

fn vfp_expand_imm32(imm8: u32) -> u32 {
    let a = (imm8 >> 7) & 1;
    let b = (imm8 >> 6) & 1;
    let cdefgh = imm8 & 0x3f;
    let exp = ((b ^ 1) << 7) | (if b != 0 { 0x7c } else { 0 }) | ((cdefgh >> 4) & 3);
    (a << 31) | (exp << 23) | ((cdefgh & 0xf) << 19)
}

fn vfp_expand_imm64(imm8: u32) -> u64 {
    let a = ((imm8 >> 7) & 1) as u64;
    let b = ((imm8 >> 6) & 1) as u64;
    let cdefgh = (imm8 & 0x3f) as u64;
    let exp = ((b ^ 1) << 10) | (if b != 0 { 0x3fc } else { 0 }) | ((cdefgh >> 4) & 3);
    (a << 63) | (exp << 52) | ((cdefgh & 0xf) << 48)
}

fn vfp_expand_imm16(imm8: u32) -> u16 {
    let a = (imm8 >> 7) & 1;
    let b = (imm8 >> 6) & 1;
    let cdefgh = imm8 & 0x3f;
    let exp = ((b ^ 1) << 4) | (if b != 0 { 0xc } else { 0 }) | ((cdefgh >> 4) & 3);
    ((a << 15) | (exp << 10) | ((cdefgh & 0xf) << 6)) as u16
}

// --- half precision conversion ----------------------------------------------

fn f16_to_f32(h: u16) -> f32 {
    let s = ((h >> 15) & 1) as u32;
    let e = ((h >> 10) & 0x1f) as i32;
    let m = (h & 0x3ff) as u32;
    let bits = if e == 0 {
        if m == 0 {
            s << 31
        } else {
            // subnormal
            let mut e2 = -14i32;
            let mut m2 = m;
            while m2 & 0x400 == 0 {
                m2 <<= 1;
                e2 -= 1;
            }
            (s << 31) | (((e2 + 127) as u32) << 23) | ((m2 & 0x3ff) << 13)
        }
    } else if e == 31 {
        (s << 31) | (0xff << 23) | (m << 13)
    } else {
        (s << 31) | (((e - 15 + 127) as u32) << 23) | (m << 13)
    };
    f32::from_bits(bits)
}

fn f32_to_f16(f: f32) -> u16 {
    let b = f.to_bits();
    let s = ((b >> 31) & 1) as u16;
    let e = ((b >> 23) & 0xff) as i32;
    let m = b & 0x7f_ffff;
    if e == 0xff {
        return (s << 15) | 0x7c00 | if m != 0 { 0x200 } else { 0 };
    }
    let e2 = e - 127 + 15;
    if e2 >= 31 {
        return (s << 15) | 0x7c00;
    }
    if e2 <= 0 {
        if e2 < -10 {
            return s << 15;
        }
        let mm = m | 0x80_0000;
        let shift = (14 - e2) as u32;
        let half = 1u32 << (shift - 1);
        let mut r = mm >> shift;
        let rem = mm & ((1 << shift) - 1);
        if rem > half || (rem == half && r & 1 != 0) {
            r += 1;
        }
        return (s << 15) | r as u16;
    }
    let mut r = ((e2 as u32) << 10) | (m >> 13);
    let rem = m & 0x1fff;
    if rem > 0x1000 || (rem == 0x1000 && r & 1 != 0) {
        r += 1;
    }
    (s << 15) | r as u16
}

/// Rounding modes for FRINT / FCVT*.
#[derive(Clone, Copy)]
enum Round {
    Nearest,
    PlusInf,
    MinusInf,
    Zero,
    TiesAway,
}

fn round_f64(v: f64, r: Round) -> f64 {
    match r {
        Round::Nearest => {
            let t = v.trunc();
            let diff = v - t;
            if diff.abs() == 0.5 {
                if (t as i64) % 2 == 0 {
                    t
                } else {
                    t + v.signum()
                }
            } else {
                v.round()
            }
        }
        Round::PlusInf => v.ceil(),
        Round::MinusInf => v.floor(),
        Round::Zero => v.trunc(),
        Round::TiesAway => v.round(),
    }
}

fn fp_to_int(v: f64, r: Round, signed: bool, bits64: bool) -> u64 {
    if v.is_nan() {
        return 0;
    }
    let rv = round_f64(v, r);
    if signed {
        if bits64 {
            (rv as i64) as u64 // saturating cast in Rust
        } else {
            (rv as i32) as u32 as u64
        }
    } else if bits64 {
        rv as u64
    } else {
        (rv as u32) as u64
    }
}

impl Core {
    fn rmode(&self) -> Round {
        match (self.fpcr >> 22) & 3 {
            0 => Round::Nearest,
            1 => Round::PlusInf,
            2 => Round::MinusInf,
            _ => Round::Zero,
        }
    }

    /// Finish a vector write: clear the upper 64 bits for 64-bit forms.
    #[inline]
    fn vfinish(&mut self, rd: u32, q: bool) {
        if !q {
            self.vreg[rd as usize] &= u64::MAX as u128;
        }
    }

    /// Generic element-wise binary op over a vector.
    fn vmap2(&mut self, rd: u32, rn: u32, rm: u32, q: bool, ebytes: usize, f: impl Fn(u64, u64, u64) -> u64) {
        let lanes = if q { 16 } else { 8 } / ebytes;
        let mut out: u128 = 0;
        let mask = emask(ebytes);
        for e in 0..lanes {
            let a = self.velem(rn, e, ebytes);
            let b = self.velem(rm, e, ebytes);
            let d = self.velem(rd, e, ebytes);
            out |= ((f(a, b, d) & mask) as u128) << (e * ebytes * 8);
        }
        self.vreg[rd as usize] = out;
    }

    fn vmap1(&mut self, rd: u32, rn: u32, q: bool, ebytes: usize, f: impl Fn(u64) -> u64) {
        let lanes = if q { 16 } else { 8 } / ebytes;
        let mut out: u128 = 0;
        let mask = emask(ebytes);
        for e in 0..lanes {
            out |= ((f(self.velem(rn, e, ebytes)) & mask) as u128) << (e * ebytes * 8);
        }
        self.vreg[rd as usize] = out;
    }

    pub(super) fn exec_simd_fp(&mut self, i: u32) -> Exec {
        self.check_fp_enabled()?;
        // Cryptographic extension
        if i & 0xff3e_0c00 == 0x4e28_0800 {
            return self.crypto_aes(i);
        }
        if i & 0xff20_8c00 == 0x5e00_0000 {
            return self.crypto_sha3(i);
        }
        if i & 0xff3e_0c00 == 0x5e28_0800 {
            return self.crypto_sha2(i);
        }
        // Scalar floating point
        if i & 0x5f20_fc00 == 0x1e20_0000 {
            return self.fp_int_conv(i);
        }
        if i & 0x5f20_0000 == 0x1e00_0000 {
            return self.fp_fixed_conv(i);
        }
        if i & 0x5f20_7c00 == 0x1e20_4000 {
            return self.fp_1src(i);
        }
        if i & 0x5f20_3c00 == 0x1e20_2000 {
            return self.fp_compare(i);
        }
        if i & 0x5f20_1c00 == 0x1e20_1000 {
            return self.fp_imm(i);
        }
        if i & 0x5f20_0c00 == 0x1e20_0400 {
            return self.fp_ccmp(i);
        }
        if i & 0x5f20_0c00 == 0x1e20_0800 {
            return self.fp_2src(i);
        }
        if i & 0x5f20_0c00 == 0x1e20_0c00 {
            return self.fp_csel(i);
        }
        if i & 0x5f00_0000 == 0x1f00_0000 {
            return self.fp_3src(i);
        }
        // AdvSIMD vector
        if i & 0x9f20_0400 == 0x0e20_0400 {
            return self.simd_three_same(i);
        }
        if i & 0x9f3e_0c00 == 0x0e20_0800 {
            return self.simd_two_misc(i, false);
        }
        if i & 0x9f3e_0c00 == 0x0e30_0800 {
            return self.simd_across(i);
        }
        if i & 0x9f20_0c00 == 0x0e20_0000 {
            return self.simd_three_diff(i);
        }
        if i & 0x9fe0_8400 == 0x0e00_0400 {
            return self.simd_copy(i);
        }
        if i & 0x9ff8_0400 == 0x0f00_0400 {
            return self.simd_mod_imm(i);
        }
        if i & 0x9f80_0400 == 0x0f00_0400 {
            return self.simd_shift_imm(i, false);
        }
        if i & 0xbf20_8c00 == 0x0e00_0800 {
            return self.simd_permute(i);
        }
        if i & 0xbfe0_8400 == 0x2e00_0000 {
            return self.simd_ext(i);
        }
        if i & 0xbfe0_8c00 == 0x0e00_0000 {
            return self.simd_tbl(i);
        }
        if i & 0x9f00_0400 == 0x0f00_0000 {
            return self.simd_by_element(i);
        }
        // AdvSIMD scalar
        if i & 0xdf20_0400 == 0x5e20_0400 {
            return self.scalar_three_same(i);
        }
        if i & 0xdfe0_8400 == 0x5e00_0400 {
            // DUP (element, scalar) a.k.a. MOV Vd, Vn.T[i]
            let imm5 = bits(i, 20, 16);
            let size = imm5.trailing_zeros();
            if size > 3 {
                return Err(self.undefined());
            }
            let eb = 1usize << size;
            let idx = (imm5 >> (size + 1)) as usize;
            let v = self.velem(bits(i, 9, 5), idx, eb);
            self.set_vscalar(bits(i, 4, 0), eb, v as u128);
            return Ok(());
        }
        if i & 0xdf3e_0c00 == 0x5e30_0800 {
            return self.scalar_pairwise(i);
        }
        if i & 0xdf80_0400 == 0x5f00_0400 {
            return self.simd_shift_imm(i, true);
        }
        if i & 0xdf3e_0c00 == 0x5e20_0800 {
            return self.simd_two_misc(i, true);
        }
        if i & 0xdf00_0400 == 0x5f00_0000 {
            return self.scalar_by_element(i);
        }
        Err(self.undefined())
    }

    // --- crypto -----------------------------------------------------------

    fn crypto_aes(&mut self, i: u32) -> Exec {
        let rd = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        #[cfg(target_arch = "x86_64")]
        if host_aes() {
            let op = bits(i, 16, 12);
            if (0b00100..=0b00111).contains(&op) {
                // SAFETY: the CPU supports AES-NI (checked above).
                let r = unsafe { aes_ni(op, self.vreg[rd as usize], self.vreg[rn as usize]) };
                self.vreg[rd as usize] = r;
                return Ok(());
            }
        }
        let mut s: [u8; 16] = self.vreg[rd as usize].to_le_bytes();
        let key: [u8; 16] = self.vreg[rn as usize].to_le_bytes();
        match bits(i, 16, 12) {
            0b00100 => {
                // AESE
                aes::add_round_key(&mut s, &key);
                aes::shift_rows(&mut s);
                aes::sub_bytes(&mut s);
            }
            0b00101 => {
                // AESD
                aes::add_round_key(&mut s, &key);
                aes::inv_shift_rows(&mut s);
                aes::inv_sub_bytes(&mut s);
            }
            0b00110 => {
                let mut t = key;
                aes::mix_columns(&mut t);
                s = t;
            }
            0b00111 => {
                let mut t = key;
                aes::inv_mix_columns(&mut t);
                s = t;
            }
            _ => return Err(self.undefined()),
        }
        self.vreg[rd as usize] = u128::from_le_bytes(s);
        Ok(())
    }

    fn w32(&self, r: u32, k: usize) -> u32 {
        (self.vreg[r as usize] >> (32 * k)) as u32
    }

    /// SHA1/SHA256 instructions for translated code (FP access already
    /// checked): 3-register (`three`) or 2-register forms.
    pub fn jit_sha(&mut self, i: u32, three: bool) {
        let _ = if three { self.crypto_sha3(i) } else { self.crypto_sha2(i) };
    }

    fn crypto_sha3(&mut self, i: u32) -> Exec {
        let rd = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 14, 12);
        let d: [u32; 4] = std::array::from_fn(|k| self.w32(rd, k));
        let n: [u32; 4] = std::array::from_fn(|k| self.w32(rn, k));
        let m: [u32; 4] = std::array::from_fn(|k| self.w32(rm, k));
        let pack = |a: [u32; 4]| a.iter().enumerate().fold(0u128, |acc, (k, w)| acc | ((*w as u128) << (32 * k)));
        let out = match opcode {
            0..=2 => {
                // SHA1C / SHA1P / SHA1M
                let mut x = d;
                let mut y = n[0];
                for e in 0..4 {
                    let t = match opcode {
                        0 => (x[1] & x[2]) | (!x[1] & x[3]),
                        1 => x[1] ^ x[2] ^ x[3],
                        _ => (x[1] & x[2]) | (x[1] & x[3]) | (x[2] & x[3]),
                    };
                    y = y.wrapping_add(x[0].rotate_left(5)).wrapping_add(t).wrapping_add(m[e]);
                    x[1] = x[1].rotate_left(30);
                    let ny = x[3];
                    x = [y, x[0], x[1], x[2]];
                    y = ny;
                }
                // Result: X in Vd (128 bits); Y is consumed
                pack(x)
            }
            3 => {
                // SHA1SU0
                let t = [d[2], d[3], n[0], n[1]];
                pack([t[0] ^ d[0] ^ m[0], t[1] ^ d[1] ^ m[1], t[2] ^ d[2] ^ m[2], t[3] ^ d[3] ^ m[3]])
            }
            4 | 5 => {
                // SHA256H / SHA256H2
                let (mut x, mut y) = if opcode == 4 { (d, n) } else { (n, d) };
                for e in 0..4 {
                    let ch = (y[0] & y[1]) ^ (!y[0] & y[2]);
                    let maj = (x[0] & x[1]) ^ (x[0] & x[2]) ^ (x[1] & x[2]);
                    let s1 = y[0].rotate_right(6) ^ y[0].rotate_right(11) ^ y[0].rotate_right(25);
                    let s0 = x[0].rotate_right(2) ^ x[0].rotate_right(13) ^ x[0].rotate_right(22);
                    let t = y[3].wrapping_add(s1).wrapping_add(ch).wrapping_add(m[e]);
                    let new_x3 = t.wrapping_add(x[3]);
                    let new_y = t.wrapping_add(s0).wrapping_add(maj);
                    // ROL the 256-bit Y:X by 32
                    y = [new_x3, y[0], y[1], y[2]];
                    x = [new_y, x[0], x[1], x[2]];
                }
                if opcode == 4 {
                    pack(x)
                } else {
                    pack(y)
                }
            }
            6 => {
                // SHA256SU1
                let t2 = [n[1], n[2], n[3], m[0]];
                let t0 = [m[2], m[3]];
                let mut res = [0u32; 4];
                for e in 0..2 {
                    let el = t0[e];
                    let s1 = el.rotate_right(17) ^ el.rotate_right(19) ^ (el >> 10);
                    res[e] = s1.wrapping_add(d[e]).wrapping_add(t2[e]);
                }
                for e in 2..4 {
                    let el = res[e - 2];
                    let s1 = el.rotate_right(17) ^ el.rotate_right(19) ^ (el >> 10);
                    res[e] = s1.wrapping_add(d[e]).wrapping_add(t2[e]);
                }
                pack(res)
            }
            _ => return Err(self.undefined()),
        };
        self.vreg[rd as usize] = out;
        Ok(())
    }

    fn crypto_sha2(&mut self, i: u32) -> Exec {
        let rd = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        let d: [u32; 4] = std::array::from_fn(|k| self.w32(rd, k));
        let n: [u32; 4] = std::array::from_fn(|k| self.w32(rn, k));
        let pack = |a: [u32; 4]| a.iter().enumerate().fold(0u128, |acc, (k, w)| acc | ((*w as u128) << (32 * k)));
        let out = match bits(i, 16, 12) {
            0 => (n[0].rotate_left(30)) as u128, // SHA1H
            1 => {
                // SHA1SU1
                let t = [d[0] ^ n[1], d[1] ^ n[2], d[2] ^ n[3], d[3]];
                let mut r = [0u32; 4];
                r[0] = t[0].rotate_left(1);
                r[1] = t[1].rotate_left(1);
                r[2] = t[2].rotate_left(1);
                r[3] = (t[3] ^ r[0]).rotate_left(1);
                pack(r)
            }
            2 => {
                // SHA256SU0
                let t = [d[1], d[2], d[3], n[0]];
                let mut r = [0u32; 4];
                for e in 0..4 {
                    let el = t[e];
                    r[e] = (el.rotate_right(7) ^ el.rotate_right(18) ^ (el >> 3)).wrapping_add(d[e]);
                }
                pack(r)
            }
            _ => return Err(self.undefined()),
        };
        self.vreg[rd as usize] = out;
        Ok(())
    }

    // --- copy / immediate -------------------------------------------------

    fn simd_copy(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let op = bit(i, 29);
        let imm5 = bits(i, 20, 16);
        let imm4 = bits(i, 14, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let size = imm5.trailing_zeros();
        if size > 3 {
            return Err(self.undefined());
        }
        let eb = 1usize << size;
        let idx = (imm5 >> (size + 1)) as usize;
        if op {
            // INS (element)
            if !q {
                return Err(self.undefined());
            }
            let src_idx = (imm4 >> size) as usize;
            let v = self.velem(rn, src_idx, eb);
            self.set_velem(rd, idx, eb, v);
            return Ok(());
        }
        match imm4 {
            0b0000 => {
                // DUP (element)
                let v = self.velem(rn, idx, eb);
                self.vmap1(rd, rd, q, eb, |_| v);
                self.vfinish(rd, q);
            }
            0b0001 => {
                // DUP (general)
                let v = self.xr(rn);
                self.vmap1(rd, rd, q, eb, |_| v);
                self.vfinish(rd, q);
            }
            0b0011 => {
                // INS (general)
                let v = self.xr(rn);
                self.set_velem(rd, idx, eb, v);
            }
            0b0101 => {
                // SMOV
                let v = sx(self.velem(rn, idx, eb), eb) as u64;
                self.set_reg(q, rd, v);
            }
            0b0111 => {
                // UMOV
                let v = self.velem(rn, idx, eb);
                self.set_xr(rd, v);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn simd_mod_imm(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let op = bit(i, 29);
        let cmode = bits(i, 15, 12);
        let o2 = bit(i, 11);
        let rd = bits(i, 4, 0);
        let imm8 = ((bits(i, 18, 16) << 5) | bits(i, 9, 5)) as u64;
        if o2 {
            if cmode == 0xf && !op {
                // FMOV (vector, half precision)
                let h = vfp_expand_imm16(imm8 as u32) as u64;
                let v = h | (h << 16) | (h << 32) | (h << 48);
                self.vreg[rd as usize] = (v as u128) | if q { (v as u128) << 64 } else { 0 };
                return Ok(());
            }
            return Err(self.undefined());
        }
        if cmode == 0xf && op && !q {
            return Err(self.undefined());
        }
        let Some(imm) = expand_imm(op, cmode, imm8) else {
            return Err(self.undefined());
        };
        let imm128 = (imm as u128) | if q { (imm as u128) << 64 } else { 0 };
        let cur = self.vreg[rd as usize];
        // ORR/BIC forms: cmode 0xx1 / 10x1
        let is_orr_bic = (cmode & 1 == 1) && cmode < 0b1100;
        let res = if is_orr_bic {
            if op {
                cur & !imm128
            } else {
                cur | imm128
            }
        } else if op && cmode < 0b1110 {
            !imm128 // MVNI
        } else {
            imm128
        };
        self.vreg[rd as usize] = res;
        self.vfinish(rd, q);
        Ok(())
    }

    // --- three same -------------------------------------------------------

    fn simd_three_same(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let eb = 1usize << size;
        if opcode == 0b00011 {
            let n = self.vreg[rn as usize];
            let m = self.vreg[rm as usize];
            let d = self.vreg[rd as usize];
            self.vreg[rd as usize] = match (u, size) {
                (false, 0) => n & m,
                (false, 1) => n & !m,
                (false, 2) => n | m,
                (false, _) => n | !m,
                (true, 0) => n ^ m,
                (true, 1) => (d & n) | (!d & m), // BSL
                (true, 2) => (d & !m) | (n & m), // BIT
                (true, _) => (d & m) | (n & !m), // BIF
            };
            self.vfinish(rd, q);
            return Ok(());
        }
        if opcode >= 0b11000 {
            return self.simd_fp_three_same(i);
        }
        if size == 3 && !q && opcode != 0b10000 {
            return Err(self.undefined());
        }
        let bits_e = (eb * 8) as u32;
        let m = emask(eb);
        match (opcode, u) {
            (0b10000, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.wrapping_add(b)),
            (0b10000, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.wrapping_sub(b)),
            (0b10001, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if a == b { u64::MAX } else { 0 }),
            (0b10001, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if a & b != 0 { u64::MAX } else { 0 }),
            (0b00110, false) => {
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| if sx(a, eb) > sx(b, eb) { u64::MAX } else { 0 })
            }
            (0b00110, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if a > b { u64::MAX } else { 0 }),
            (0b00111, false) => {
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| if sx(a, eb) >= sx(b, eb) { u64::MAX } else { 0 })
            }
            (0b00111, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if a >= b { u64::MAX } else { 0 }),
            (0b01100, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if sx(a, eb) > sx(b, eb) { a } else { b }),
            (0b01100, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.max(b)),
            (0b01101, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| if sx(a, eb) < sx(b, eb) { a } else { b }),
            (0b01101, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.min(b)),
            (0b10011, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.wrapping_mul(b)),
            (0b10011, true) if size == 0 => {
                // PMUL (bytes)
                self.vmap2(rd, rn, rm, q, 1, |a, b, _| (clmul64(a & 0xff, b & 0xff) & 0xff) as u64)
            }
            (0b10010, false) => self.vmap2(rd, rn, rm, q, eb, |a, b, d| d.wrapping_add(a.wrapping_mul(b))),
            (0b10010, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, d| d.wrapping_sub(a.wrapping_mul(b))),
            (0b00001, false) => {
                // SQADD
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| {
                    let r = (sx(a, eb) as i128 + sx(b, eb) as i128)
                        .clamp(-(1i128 << (bits_e - 1)), (1i128 << (bits_e - 1)) - 1);
                    r as u64 & m
                })
            }
            (0b00001, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| (a as u128 + b as u128).min(m as u128) as u64),
            (0b00101, true) => self.vmap2(rd, rn, rm, q, eb, |a, b, _| a.saturating_sub(b)),
            (0b00101, false) => {
                // SQSUB
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| sat(sx(a, eb) as i128 - sx(b, eb) as i128, true, bits_e))
            }
            (0b00000, _) | (0b00010, _) | (0b00100, _) => {
                // SHADD/UHADD, SRHADD/URHADD, SHSUB/UHSUB
                let val = move |a: u64| if u { a as i128 } else { sx(a, eb) as i128 };
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| {
                    let r = match opcode {
                        0b00000 => (val(a) + val(b)) >> 1,
                        0b00010 => (val(a) + val(b) + 1) >> 1,
                        _ => (val(a) - val(b)) >> 1,
                    };
                    r as u64 & m
                })
            }
            (0b01001, _) | (0b01010, _) | (0b01011, _) => {
                // SQSHL/UQSHL, SRSHL/URSHL, SQRSHL/UQRSHL (register)
                let saturate = opcode != 0b01010;
                let round = opcode != 0b01001;
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| {
                    let v = if u { a as i128 } else { sx(a, eb) as i128 };
                    let r = shift_by(v, (b & 0xff) as u8 as i8 as i32, round, bits_e);
                    if saturate {
                        sat(r, !u, bits_e)
                    } else {
                        r as u64 & m
                    }
                })
            }
            (0b01110, _) | (0b01111, _) => {
                // SABD/UABD, SABA/UABA
                let acc = opcode == 0b01111;
                self.vmap2(rd, rn, rm, q, eb, |a, b, d| {
                    let diff = if u { (a as i128 - b as i128).abs() } else { (sx(a, eb) as i128 - sx(b, eb) as i128).abs() };
                    let r = diff as u64 & m;
                    if acc {
                        d.wrapping_add(r) & m
                    } else {
                        r
                    }
                })
            }
            (0b10110, _) if size == 1 || size == 2 => {
                // SQDMULH / SQRDMULH
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| {
                    let p = 2 * sx(a, eb) as i128 * sx(b, eb) as i128;
                    let p = if u { p + (1i128 << (bits_e - 1)) } else { p };
                    sat(p >> bits_e, true, bits_e)
                })
            }
            (0b01000, _) => {
                // SSHL / USHL by signed byte in Vm
                self.vmap2(rd, rn, rm, q, eb, |a, b, _| {
                    let sh = (b & 0xff) as u8 as i8 as i32;
                    if sh >= 0 {
                        if sh as u32 >= bits_e {
                            0
                        } else {
                            a << sh
                        }
                    } else {
                        let r = (-sh) as u32;
                        if u {
                            if r >= bits_e {
                                0
                            } else {
                                (a & m) >> r
                            }
                        } else {
                            let s = sx(a, eb);
                            (if r >= bits_e { s >> (bits_e - 1) } else { s >> r }) as u64
                        }
                    }
                })
            }
            (0b10111, false) => {
                // ADDP (vector)
                let lanes = if q { 16 } else { 8 } / eb;
                let mut out = 0u128;
                for e in 0..lanes {
                    let (src, k) = if e < lanes / 2 { (rn, 2 * e) } else { (rm, 2 * (e - lanes / 2)) };
                    let v = self.velem(src, k, eb).wrapping_add(self.velem(src, k + 1, eb)) & m;
                    out |= (v as u128) << (e * eb * 8);
                }
                self.vreg[rd as usize] = out;
            }
            (0b10100, _) | (0b10101, _) => {
                // UMAXP/UMINP/SMAXP/SMINP
                let lanes = if q { 16 } else { 8 } / eb;
                let max = opcode == 0b10100;
                let mut out = 0u128;
                for e in 0..lanes {
                    let (src, k) = if e < lanes / 2 { (rn, 2 * e) } else { (rm, 2 * (e - lanes / 2)) };
                    let a = self.velem(src, k, eb);
                    let b = self.velem(src, k + 1, eb);
                    let v = if u {
                        if max {
                            a.max(b)
                        } else {
                            a.min(b)
                        }
                    } else if (sx(a, eb) > sx(b, eb)) == max {
                        a
                    } else {
                        b
                    };
                    out |= ((v & m) as u128) << (e * eb * 8);
                }
                self.vreg[rd as usize] = out;
            }
            _ => return Err(self.undefined()),
        }
        self.vfinish(rd, q);
        Ok(())
    }

    fn simd_fp_three_same(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let sz = bit(i, 22);
        let a_bit = bit(i, 23);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        if sz && !q {
            return Err(self.undefined());
        }
        let eb = if sz { 8 } else { 4 };
        let to = |v: u64| if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 };
        let from = |f: f64| if sz { f.to_bits() } else { (f as f32).to_bits() as u64 };
        // Pairwise: FADDP, FMAXNMP/FMINNMP, FMAXP/FMINP. Element i of the
        // result combines elements 2i, 2i+1 of the concatenation Vm:Vn.
        let pairwise: Option<fn(f64, f64) -> f64> = match (u, a_bit, opcode) {
            (true, false, 0b11010) => Some(|a, b| a + b),
            (true, false, 0b11000) | (true, false, 0b11110) => Some(f64::max),
            (true, true, 0b11000) | (true, true, 0b11110) => Some(f64::min),
            _ => None,
        };
        if let Some(op) = pairwise {
            let n = (if q { 16 } else { 8 }) / eb;
            let src: Vec<u64> = (0..n).map(|e| self.velem(rn, e, eb)).chain((0..n).map(|e| self.velem(rm, e, eb))).collect();
            let out: Vec<u64> = (0..n).map(|e| from(op(to(src[2 * e]), to(src[2 * e + 1])))).collect();
            for (e, v) in out.into_iter().enumerate() {
                self.set_velem(rd, e, eb, v);
            }
            self.vfinish(rd, q);
            return Ok(());
        }
        let op: Box<dyn Fn(f64, f64, f64) -> f64> = match (u, a_bit, opcode) {
            (false, false, 0b11010) => Box::new(|a, b, _| a + b),
            (false, true, 0b11010) => Box::new(|a, b, _| a - b),
            (true, false, 0b11011) => Box::new(|a, b, _| a * b),
            (true, false, 0b11111) => Box::new(|a, b, _| a / b),
            (false, false, 0b11001) => Box::new(|a, b, d| d + a * b), // FMLA
            (false, true, 0b11001) => Box::new(|a, b, d| d - a * b),  // FMLS
            (false, false, 0b11110) => Box::new(|a, b, _| a.max(b)),
            (false, true, 0b11110) => Box::new(|a, b, _| a.min(b)),
            (false, false, 0b11000) => Box::new(|a, b, _| a.max(b)), // FMAXNM
            (false, true, 0b11000) => Box::new(|a, b, _| a.min(b)),
            (true, true, 0b11010) => Box::new(|a, b, _| (a - b).abs()), // FABD
            (false, false, 0b11100) => Box::new(|a, b, _| if a == b { f64::from_bits(u64::MAX) } else { 0.0 }),
            (true, false, 0b11100) => Box::new(|a, b, _| if a >= b { f64::from_bits(u64::MAX) } else { 0.0 }),
            (true, true, 0b11100) => Box::new(|a, b, _| if a > b { f64::from_bits(u64::MAX) } else { 0.0 }),
            (false, false, 0b11111) => Box::new(|a, b, _| 2.0 - a * b), // FRECPS
            (false, true, 0b11111) => Box::new(|a, b, _| (3.0 - a * b) / 2.0), // FRSQRTS
            (false, false, 0b11011) => Box::new(|a, b, _| {
                // FMULX: 0 * inf is 2 with the product's sign.
                if a.is_infinite() && b == 0.0 || a == 0.0 && b.is_infinite() {
                    if a.is_sign_negative() != b.is_sign_negative() { -2.0 } else { 2.0 }
                } else {
                    a * b
                }
            }),
            (true, false, 0b11101) => Box::new(|a, b, _| if a.abs() >= b.abs() { f64::from_bits(u64::MAX) } else { 0.0 }),
            (true, true, 0b11101) => Box::new(|a, b, _| if a.abs() > b.abs() { f64::from_bits(u64::MAX) } else { 0.0 }),
            _ => return Err(self.undefined()),
        };
        let is_cmp = opcode == 0b11100 || opcode == 0b11101;
        self.vmap2(rd, rn, rm, q, eb, |a, b, d| {
            let r = op(to(a), to(b), to(d));
            if is_cmp {
                if r.to_bits() == u64::MAX {
                    u64::MAX
                } else {
                    0
                }
            } else {
                from(r)
            }
        });
        self.vfinish(rd, q);
        Ok(())
    }

    // --- three different (widening) --------------------------------------

    fn simd_three_diff(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let part = if q { 1 } else { 0 };
        if opcode == 0b1110 && !u {
            // PMULL / PMULL2
            match size {
                0 => {
                    let mut out = 0u128;
                    for e in 0..8 {
                        let a = self.velem(rn, part * 8 + e, 1);
                        let b = self.velem(rm, part * 8 + e, 1);
                        out |= (clmul64(a, b) & 0xffff) << (16 * e);
                    }
                    self.vreg[rd as usize] = out;
                }
                3 => {
                    let a = self.velem(rn, part, 8);
                    let b = self.velem(rm, part, 8);
                    self.vreg[rd as usize] = clmul64(a, b);
                }
                _ => return Err(self.undefined()),
            }
            return Ok(());
        }
        if size == 3 {
            return Err(self.undefined());
        }
        let eb = 1usize << size;
        let lanes = 8 / eb;
        let ext = |v: u64| if u { v } else { sx(v, eb) as u64 };
        let wm = emask(eb * 2);
        let wbits = (eb * 16) as u32;
        if matches!(opcode, 0b0100 | 0b0110) {
            // ADDHN / RADDHN / SUBHN / RSUBHN: high halves of wide sums,
            // into the lower (or with Q the upper) half of Vd.
            let mut v = if part == 0 { 0 } else { self.vreg[rd as usize] };
            for e in 0..lanes {
                let a = self.velem(rn, e, eb * 2);
                let b = self.velem(rm, e, eb * 2);
                let mut r = if opcode == 0b0100 { a.wrapping_add(b) } else { a.wrapping_sub(b) } & wm;
                if u {
                    r = r.wrapping_add(1 << (wbits / 2 - 1)) & wm;
                }
                let r = (r >> (wbits / 2)) & emask(eb);
                let sh = (part * lanes + e) * eb * 8;
                v = (v & !((emask(eb) as u128) << sh)) | ((r as u128) << sh);
            }
            self.vreg[rd as usize] = v;
            if part == 0 {
                self.vfinish(rd, false);
            }
            return Ok(());
        }
        let mut out = 0u128;
        for e in 0..lanes {
            let a = ext(self.velem(rn, part * lanes + e, eb));
            let b = ext(self.velem(rm, part * lanes + e, eb));
            let d = self.velem(rd, e, eb * 2);
            // Wide forms take the first operand at full width.
            let aw = {
                let w = self.velem(rn, e, eb * 2);
                if u {
                    w
                } else {
                    sx(w, eb * 2) as u64
                }
            };
            let sq = |v: i128| sat(v, true, wbits);
            let dbl = || 2 * (sx(a, eb) as i128) * (sx(b, eb) as i128);
            let r = match opcode {
                0b0000 => a.wrapping_add(b),                 // [SU]ADDL
                0b0010 => a.wrapping_sub(b),                 // [SU]SUBL
                0b0001 => aw.wrapping_add(b),                // [SU]ADDW
                0b0011 => aw.wrapping_sub(b),                // [SU]SUBW
                0b1100 => a.wrapping_mul(b),                 // [SU]MULL
                0b1000 => d.wrapping_add(a.wrapping_mul(b)), // [SU]MLAL
                0b1010 => d.wrapping_sub(a.wrapping_mul(b)), // [SU]MLSL
                0b1101 if !u && eb >= 2 => sq(dbl()),        // SQDMULL
                0b1001 if !u && eb >= 2 => sq(sx(d, eb * 2) as i128 + sx(sq(dbl()), eb * 2) as i128), // SQDMLAL
                0b1011 if !u && eb >= 2 => {
                    // SQDMLSL
                    let p = sx(sq(dbl()), eb * 2) as i128;
                    sq(sx(d, eb * 2) as i128 - p)
                }
                0b0111 | 0b0101 => {
                    // [SU]ABDL / [SU]ABAL
                    let diff = if u { a.abs_diff(b) } else { (a as i64).abs_diff(b as i64) };
                    if opcode == 0b0101 {
                        d.wrapping_add(diff)
                    } else {
                        diff
                    }
                }
                _ => return Err(self.undefined()),
            };
            out |= ((r & wm) as u128) << (e * eb * 16);
        }
        self.vreg[rd as usize] = out;
        Ok(())
    }

    // --- two register misc -----------------------------------------------

    fn simd_two_misc(&mut self, i: u32, scalar: bool) -> Exec {
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let opcode = bits(i, 16, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let eb = 1usize << size;
        if scalar {
            if matches!(opcode, 0b11010 | 0b11011 | 0b11100) || (size >= 2 && matches!(opcode, 0b11101 | 0b01100 | 0b01101 | 0b01110)) {
                return self.simd_fp_two_misc(i, true);
            }
            // Scalar forms operate on a single element of size `eb`.
            let a = self.velem(rn, 0, eb);
            let r = match (u, opcode) {
                (false, 0b01001) => {
                    if a == 0 {
                        u64::MAX
                    } else {
                        0
                    }
                }
                (false, 0b01000) => {
                    if sx(a, eb) > 0 {
                        u64::MAX
                    } else {
                        0
                    }
                }
                (true, 0b01000) => {
                    if sx(a, eb) >= 0 {
                        u64::MAX
                    } else {
                        0
                    }
                }
                (true, 0b01001) => {
                    if sx(a, eb) <= 0 {
                        u64::MAX
                    } else {
                        0
                    }
                }
                (false, 0b01010) => {
                    if sx(a, eb) < 0 {
                        u64::MAX
                    } else {
                        0
                    }
                }
                (false, 0b01011) => sx(a, eb).unsigned_abs(),
                (true, 0b01011) => (sx(a, eb) as u64).wrapping_neg(),
                (false, 0b11101) if size >> 1 == 0 => {
                    // SCVTF scalar ([22] = double; the operand is a whole
                    // 32/64-bit element, not `eb` bytes)
                    if size & 1 == 0 {
                        ((self.velem(rn, 0, 4) as u32 as i32 as f32).to_bits()) as u64
                    } else {
                        (self.velem(rn, 0, 8) as i64 as f64).to_bits()
                    }
                }
                (true, 0b11101) if size >> 1 == 0 => {
                    // UCVTF scalar
                    if size & 1 == 0 {
                        ((self.velem(rn, 0, 4) as u32 as f32).to_bits()) as u64
                    } else {
                        (self.velem(rn, 0, 8) as f64).to_bits()
                    }
                }
                _ => return Err(self.undefined()),
            };
            let eb_out = if opcode == 0b11101 {
                if size & 1 == 0 {
                    4
                } else {
                    8
                }
            } else {
                eb
            };
            self.set_vscalar(rd, eb_out, (r & emask(eb_out)) as u128);
            return Ok(());
        }
        let q = bit(i, 30);
        let m = emask(eb);
        match (u, opcode) {
            (false, 0b00000) | (true, 0b00000) | (false, 0b00001) => {
                // REV64 / REV32 / REV16
                let container = match (u, opcode) {
                    (false, 0b00000) => 8,
                    (true, 0b00000) => 4,
                    _ => 2,
                };
                if eb >= container {
                    return Err(self.undefined());
                }
                let bytes: [u8; 16] = self.vreg[rn as usize].to_le_bytes();
                let mut out = [0u8; 16];
                let per = container / eb;
                for c in 0..16 / container {
                    for e in 0..per {
                        let src = c * container + e * eb;
                        let dst = c * container + (per - 1 - e) * eb;
                        out[dst..dst + eb].copy_from_slice(&bytes[src..src + eb]);
                    }
                }
                self.vreg[rd as usize] = u128::from_le_bytes(out);
            }
            (false, 0b00101) if size == 0 => self.vmap1(rd, rn, q, 1, |a| (a & 0xff).count_ones() as u64),
            (true, 0b00101) if size == 0 => self.vmap1(rd, rn, q, 1, |a| !a),
            (true, 0b00101) if size == 1 => self.vmap1(rd, rn, q, 1, |a| ((a as u8).reverse_bits()) as u64),
            (false, 0b00100) => self.vmap1(rd, rn, q, eb, |a| {
                // CLS
                let s = sx(a, eb);
                let x = (s ^ (s << 1)) as u64 & m;
                ((x | 1).leading_zeros() - (64 - eb as u32 * 8)) as u64
            }),
            (true, 0b00100) => self.vmap1(rd, rn, q, eb, |a| ((a & m).leading_zeros() - (64 - eb as u32 * 8)) as u64),
            (false, 0b01001) => self.vmap1(rd, rn, q, eb, |a| if a & m == 0 { u64::MAX } else { 0 }),
            (false, 0b01000) => self.vmap1(rd, rn, q, eb, |a| if sx(a, eb) > 0 { u64::MAX } else { 0 }),
            (true, 0b01000) => self.vmap1(rd, rn, q, eb, |a| if sx(a, eb) >= 0 { u64::MAX } else { 0 }),
            (true, 0b01001) => self.vmap1(rd, rn, q, eb, |a| if sx(a, eb) <= 0 { u64::MAX } else { 0 }),
            (false, 0b01010) => self.vmap1(rd, rn, q, eb, |a| if sx(a, eb) < 0 { u64::MAX } else { 0 }),
            (false, 0b01011) => self.vmap1(rd, rn, q, eb, |a| sx(a, eb).unsigned_abs()),
            (true, 0b01011) => self.vmap1(rd, rn, q, eb, |a| a.wrapping_neg()),
            (false, 0b00010) | (true, 0b00010) | (false, 0b00110) | (true, 0b00110) => {
                // [SU]ADDLP / [SU]ADALP
                if size == 3 {
                    return Err(self.undefined());
                }
                let acc = opcode == 0b00110;
                let lanes = if q { 16 } else { 8 } / (eb * 2);
                let mut out = 0u128;
                for e in 0..lanes {
                    let a = self.velem(rn, 2 * e, eb);
                    let b = self.velem(rn, 2 * e + 1, eb);
                    let s = if u { a.wrapping_add(b) } else { (sx(a, eb) + sx(b, eb)) as u64 };
                    let d = if acc { self.velem(rd, e, eb * 2) } else { 0 };
                    out |= ((s.wrapping_add(d) & emask(eb * 2)) as u128) << (e * eb * 16);
                }
                self.vreg[rd as usize] = out;
            }
            (false, 0b10010) | (true, 0b10010) | (true, 0b10011) => {
                // XTN/XTN2 (u=0), SQXTUN (u=1, 10010), UQXTN (u=1,10100) – XTN only + SQXTUN approx
                if size == 3 {
                    return Err(self.undefined());
                }
                let src_eb = eb * 2;
                let lanes = 8 / eb;
                let part = if bit(i, 30) { 1 } else { 0 };
                let mut v = self.vreg[rd as usize];
                if part == 0 {
                    v = 0;
                }
                for e in 0..lanes {
                    let a = self.velem(rn, e, src_eb);
                    let r = if u && opcode == 0b10010 {
                        let s = sx(a, src_eb);
                        s.clamp(0, m as i64) as u64
                    } else {
                        a & m
                    };
                    let sh = (part * lanes + e) * eb * 8;
                    v = (v & !((m as u128) << sh)) | ((r as u128) << sh);
                }
                self.vreg[rd as usize] = v;
                return Ok(());
            }
            (false, 0b10100) => {
                // SQXTN: signed saturating narrow
                if size == 3 {
                    return Err(self.undefined());
                }
                let src_eb = eb * 2;
                let lanes = 8 / eb;
                let part = if bit(i, 30) { 1 } else { 0 };
                let (lo, hi) = (-(1i64 << (eb * 8 - 1)), (1i64 << (eb * 8 - 1)) - 1);
                let mut v = if part == 0 { 0 } else { self.vreg[rd as usize] };
                for e in 0..lanes {
                    let a = sx(self.velem(rn, e, src_eb), src_eb).clamp(lo, hi) as u64 & m;
                    let sh = (part * lanes + e) * eb * 8;
                    v = (v & !((m as u128) << sh)) | ((a as u128) << sh);
                }
                self.vreg[rd as usize] = v;
                return Ok(());
            }
            (true, 0b10100) => {
                // UQXTN
                let src_eb = eb * 2;
                let lanes = 8 / eb;
                let part = if bit(i, 30) { 1 } else { 0 };
                let mut v = if part == 0 { 0 } else { self.vreg[rd as usize] };
                for e in 0..lanes {
                    let a = self.velem(rn, e, src_eb).min(m);
                    let sh = (part * lanes + e) * eb * 8;
                    v = (v & !((m as u128) << sh)) | ((a as u128) << sh);
                }
                self.vreg[rd as usize] = v;
                return Ok(());
            }
            (_, 0b01100) | (_, 0b01101) | (_, 0b01110) if size >= 2 => {
                return self.simd_fp_two_misc(i, false);
            }
            (_, 0b11101)
            | (_, 0b11011)
            | (_, 0b11010)
            | (_, 0b01111)
            | (_, 0b11000)
            | (_, 0b11001)
            | (_, 0b11100)
            | (_, 0b11111) => {
                return self.simd_fp_two_misc(i, false);
            }
            _ => return Err(self.undefined()),
        }
        self.vfinish(rd, q);
        Ok(())
    }

    /// Floating point two-register misc; `scalar` operates on element 0 only.
    fn simd_fp_two_misc(&mut self, i: u32, scalar: bool) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let sz = bit(i, 22);
        let a_bit = bit(i, 23);
        let opcode = bits(i, 16, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let eb = if sz { 8 } else { 4 };
        let to = |v: u64| if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 };
        let from = |f: f64| if sz { f.to_bits() } else { (f as f32).to_bits() as u64 };
        let bits64 = sz;
        let r = self.rmode();
        let f: Box<dyn Fn(u64) -> u64> = match (u, a_bit, opcode) {
            (false, false, 0b11101) => {
                Box::new(move |v| from(if bits64 { v as i64 as f64 } else { v as u32 as i32 as f64 }))
            } // SCVTF
            (true, false, 0b11101) => Box::new(move |v| from(if bits64 { v as f64 } else { v as u32 as f64 })), // UCVTF
            (false, true, 0b11011) => Box::new(move |v| fp_to_int(to(v), Round::Zero, true, bits64)), // FCVTZS
            (true, true, 0b11011) => Box::new(move |v| fp_to_int(to(v), Round::Zero, false, bits64)), // FCVTZU
            (false, false, 0b11010) => Box::new(move |v| fp_to_int(to(v), Round::Nearest, true, bits64)), // FCVTNS
            (true, false, 0b11010) => Box::new(move |v| fp_to_int(to(v), Round::Nearest, false, bits64)),
            (false, true, 0b11010) => Box::new(move |v| fp_to_int(to(v), Round::PlusInf, true, bits64)), // FCVTPS
            (true, true, 0b11010) => Box::new(move |v| fp_to_int(to(v), Round::PlusInf, false, bits64)),
            (false, false, 0b11011) => Box::new(move |v| fp_to_int(to(v), Round::MinusInf, true, bits64)), // FCVTMS
            (true, false, 0b11011) => Box::new(move |v| fp_to_int(to(v), Round::MinusInf, false, bits64)),
            (false, false, 0b11100) => Box::new(move |v| fp_to_int(to(v), Round::TiesAway, true, bits64)), // FCVTAS
            (true, false, 0b11100) => Box::new(move |v| fp_to_int(to(v), Round::TiesAway, false, bits64)),
            (false, true, 0b01111) => Box::new(move |v| from(to(v).abs())), // FABS
            (true, true, 0b01111) => Box::new(move |v| from(-to(v))),       // FNEG
            (true, true, 0b11111) => Box::new(move |v| from(to(v).sqrt())), // FSQRT
            (false, false, 0b11000) => Box::new(move |v| from(round_f64(to(v), Round::Nearest))), // FRINTN
            (false, true, 0b11000) => Box::new(move |v| from(round_f64(to(v), Round::PlusInf))),
            (false, false, 0b11001) => Box::new(move |v| from(round_f64(to(v), Round::MinusInf))),
            (false, true, 0b11001) => Box::new(move |v| from(round_f64(to(v), Round::Zero))),
            (true, false, 0b11000) => Box::new(move |v| from(round_f64(to(v), Round::TiesAway))),
            (true, true, 0b11001) => Box::new(move |v| from(round_f64(to(v), r))), // FRINTI
            // FRECPE / FRSQRTE: exact values (the hardware's 8-bit estimates
            // are refined by FRECPS / FRSQRTS steps anyway).
            (false, true, 0b11101) => Box::new(move |v| from(1.0 / to(v))),
            (true, true, 0b11101) => Box::new(move |v| from(1.0 / to(v).sqrt())),
            // FCMGT / FCMGE / FCMEQ / FCMLE / FCMLT against zero.
            (false, true, 0b01100) | (true, true, 0b01100) | (false, true, 0b01101) | (true, true, 0b01101) | (false, true, 0b01110) => {
                let m = emask(eb);
                let cond = match (u, opcode) {
                    (false, 0b01100) => |x: f64| x > 0.0,
                    (true, 0b01100) => |x: f64| x >= 0.0,
                    (false, 0b01101) => |x: f64| x == 0.0,
                    (true, 0b01101) => |x: f64| x <= 0.0,
                    _ => |x: f64| x < 0.0,
                };
                Box::new(move |v| if cond(to(v)) { m } else { 0 })
            }
            _ => return Err(self.undefined()),
        };
        if scalar {
            let v = f(self.velem(rn, 0, eb));
            self.set_vscalar(rd, eb, (v & emask(eb)) as u128);
            return Ok(());
        }
        self.vmap1(rd, rn, q, eb, f);
        self.vfinish(rd, q);
        Ok(())
    }

    // --- across lanes / pairwise ------------------------------------------

    fn simd_across(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let opcode = bits(i, 16, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let eb = 1usize << size;
        let lanes = if q { 16 } else { 8 } / eb;
        if size == 3 {
            return Err(self.undefined());
        }
        let vals: Vec<u64> = (0..lanes).map(|e| self.velem(rn, e, eb)).collect();
        let (r, out_eb) = match (u, opcode) {
            (_, 0b11011) => (vals.iter().fold(0u64, |a, &b| a.wrapping_add(b)) & emask(eb), eb), // ADDV
            (true, 0b01010) => (*vals.iter().max().unwrap(), eb),
            (true, 0b11010) => (*vals.iter().min().unwrap(), eb),
            (false, 0b01010) => (vals.iter().copied().max_by_key(|&v| sx(v, eb)).unwrap(), eb),
            (false, 0b11010) => (vals.iter().copied().min_by_key(|&v| sx(v, eb)).unwrap(), eb),
            (true, 0b00011) => (vals.iter().fold(0u64, |a, &b| a.wrapping_add(b)), eb * 2), // UADDLV
            (false, 0b00011) => (vals.iter().fold(0i64, |a, &b| a.wrapping_add(sx(b, eb))) as u64, eb * 2),
            _ => return Err(self.undefined()),
        };
        self.set_vscalar(rd, out_eb, (r & emask(out_eb)) as u128);
        Ok(())
    }

    fn scalar_pairwise(&mut self, i: u32) -> Exec {
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let opcode = bits(i, 16, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        match (u, opcode, size) {
            (false, 0b11011, 3) => {
                // ADDP (scalar)
                let r = self.velem(rn, 0, 8).wrapping_add(self.velem(rn, 1, 8));
                self.set_vscalar(rd, 8, r as u128);
            }
            (true, 0b01101, _) => {
                // FADDP scalar
                if size & 1 == 0 {
                    let a = f32::from_bits(self.velem(rn, 0, 4) as u32);
                    let b = f32::from_bits(self.velem(rn, 1, 4) as u32);
                    self.set_vscalar(rd, 4, (a + b).to_bits() as u128);
                } else {
                    let a = f64::from_bits(self.velem(rn, 0, 8));
                    let b = f64::from_bits(self.velem(rn, 1, 8));
                    self.set_vscalar(rd, 8, (a + b).to_bits() as u128);
                }
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn scalar_three_same(&mut self, i: u32) -> Exec {
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        if opcode >= 0b11000 {
            return self.scalar_fp_three_same(i);
        }
        let a = self.velem(rn, 0, 8);
        let b = self.velem(rm, 0, 8);
        if size != 3 {
            return Err(self.undefined());
        }
        let r = match (u, opcode) {
            (false, 0b10000) => a.wrapping_add(b),
            (true, 0b10000) => a.wrapping_sub(b),
            (true, 0b10001) => {
                if a == b {
                    u64::MAX
                } else {
                    0
                }
            }
            (false, 0b10001) => {
                if a & b != 0 {
                    u64::MAX
                } else {
                    0
                }
            }
            (false, 0b00110) => {
                if (a as i64) > (b as i64) {
                    u64::MAX
                } else {
                    0
                }
            }
            (true, 0b00110) => {
                if a > b {
                    u64::MAX
                } else {
                    0
                }
            }
            (false, 0b00111) => {
                if (a as i64) >= (b as i64) {
                    u64::MAX
                } else {
                    0
                }
            }
            (true, 0b00111) => {
                if a >= b {
                    u64::MAX
                } else {
                    0
                }
            }
            (true, 0b01000) => {
                let sh = (b & 0xff) as u8 as i8 as i32;
                if sh >= 0 {
                    if sh >= 64 {
                        0
                    } else {
                        a << sh
                    }
                } else if -sh >= 64 {
                    0
                } else {
                    a >> (-sh)
                }
            }
            _ => return Err(self.undefined()),
        };
        self.set_vscalar(rd, 8, r as u128);
        Ok(())
    }

    /// Scalar FP three-same: FABD, FMULX, FCMEQ/GE/GT, FACGE/GT, FRECPS,
    /// FRSQRTS on S or D registers.
    fn scalar_fp_three_same(&mut self, i: u32) -> Exec {
        let u = bit(i, 29);
        let a_bit = bit(i, 23);
        let sz = bit(i, 22);
        let opcode = bits(i, 15, 11);
        let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
        let eb = if sz { 8 } else { 4 };
        let to = |v: u64| if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 };
        let (a, b) = (to(self.velem(rn, 0, eb)), to(self.velem(rm, 0, eb)));
        let mask = if sz { u64::MAX } else { u32::MAX as u64 };
        let cmp = |c: bool| if c { mask } else { 0 };
        let r = match (u, a_bit, opcode) {
            (true, true, 0b11010) => Some((a - b).abs()),
            (false, false, 0b11011) if a.is_infinite() && b == 0.0 || a == 0.0 && b.is_infinite() => {
                // FMULX: 0 * inf is 2 with the product's sign.
                Some(if a.is_sign_negative() != b.is_sign_negative() { -2.0 } else { 2.0 })
            }
            (false, false, 0b11011) => Some(a * b),
            (false, false, 0b11111) => Some(2.0 - a * b),
            (false, true, 0b11111) => Some((3.0 - a * b) / 2.0),
            _ => None,
        };
        let r = match r {
            Some(f) if sz => f.to_bits(),
            Some(f) => (f as f32).to_bits() as u64,
            None => match (u, a_bit, opcode) {
                (false, false, 0b11100) => cmp(a == b),
                (true, false, 0b11100) => cmp(a >= b),
                (true, true, 0b11100) => cmp(a > b),
                (true, false, 0b11101) => cmp(a.abs() >= b.abs()),
                (true, true, 0b11101) => cmp(a.abs() > b.abs()),
                _ => return Err(self.undefined()),
            },
        };
        self.set_vscalar(rd, eb, r as u128);
        Ok(())
    }

    // --- shifts by immediate ----------------------------------------------

    fn simd_shift_imm(&mut self, i: u32, scalar: bool) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let immh = bits(i, 22, 19);
        let immb = bits(i, 18, 16);
        let opcode = bits(i, 15, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        if immh == 0 {
            return Err(self.undefined());
        }
        let esize_log = 31 - immh.leading_zeros(); // 0..3
        let eb = 1usize << esize_log;
        let ebits = (eb * 8) as u32;
        let imm = (immh << 3) | immb;
        let shr = 2 * ebits - imm; // right shift amount
        let shl = imm - ebits; // left shift amount
        let m = emask(eb);
        let lanes_q = !scalar && q;
        let do_vec = |core: &mut Core, f: &dyn Fn(u64, u64) -> u64| {
            if scalar {
                let a = core.velem(rn, 0, eb);
                let d = core.velem(rd, 0, eb);
                core.set_vscalar(rd, eb, (f(a, d) & m) as u128);
            } else {
                core.vmap2(rd, rn, rd, lanes_q, eb, |a, _, d| f(a, d));
                core.vfinish(rd, lanes_q);
            }
        };
        match (u, opcode) {
            (false, 0b00000) => do_vec(self, &|a, _| (sx(a, eb) >> shr.min(ebits - 1)) as u64), // SSHR
            (true, 0b00000) => do_vec(self, &|a, _| if shr >= ebits { 0 } else { (a & m) >> shr }), // USHR
            (false, 0b00010) => do_vec(self, &|a, d| d.wrapping_add((sx(a, eb) >> shr.min(ebits - 1)) as u64)), // SSRA
            (true, 0b00010) => do_vec(self, &|a, d| d.wrapping_add(if shr >= ebits { 0 } else { (a & m) >> shr })), // USRA
            (_, 0b00100) | (_, 0b00110) => {
                // SRSHR / URSHR, and SRSRA / URSRA (accumulate): rounding
                // shifts, computed wide so the rounding bit cannot overflow.
                let acc = opcode == 0b00110;
                let round = move |a: u64| -> u64 {
                    let v: i128 = if u { (a & m) as i128 } else { sx(a, eb) as i128 };
                    ((v + (1i128 << (shr - 1))) >> shr) as u64
                };
                do_vec(self, &|a, d| if acc { d.wrapping_add(round(a)) } else { round(a) })
            }
            (false, 0b01010) => do_vec(self, &|a, _| a << shl), // SHL
            (true, 0b01010) => {
                // SLI
                let keep = if shl == 0 { 0 } else { (1u64 << shl) - 1 };
                do_vec(self, &|a, d| (d & keep) | (a << shl))
            }
            (true, 0b01000) => {
                // SRI
                let keep = if shr >= ebits { m } else { !(m >> shr) & m };
                do_vec(self, &|a, d| (d & keep) | if shr >= ebits { 0 } else { (a & m) >> shr })
            }
            (_, 0b10100) if !scalar => {
                // SSHLL / USHLL (incl. SXTL/UXTL)
                if esize_log == 3 {
                    return Err(self.undefined());
                }
                let part = if bit(i, 30) { 1 } else { 0 };
                let lanes = 8 / eb;
                let mut out = 0u128;
                for e in 0..lanes {
                    let a = self.velem(rn, part * lanes + e, eb);
                    let w = if u { a } else { sx(a, eb) as u64 };
                    out |= (((w << shl) & emask(eb * 2)) as u128) << (e * eb * 16);
                }
                self.vreg[rd as usize] = out;
            }
            (_, 0b10000..=0b10011) => {
                // Narrowing shifts (immh selects the destination size):
                // SHRN / RSHRN, SQSHRUN / SQRSHRUN (U=1, opcode 1000x),
                // SQSHRN / SQRSHRN / UQSHRN / UQRSHRN (opcode 1001x); the
                // low opcode bit rounds. Scalar forms write one element.
                if esize_log == 3 || (scalar && !u && opcode & 0b10 == 0) {
                    return Err(self.undefined());
                }
                let src_eb = eb * 2;
                let round = if opcode & 1 != 0 { 1i128 << (shr - 1) } else { 0 };
                let (smin, smax) = (-(1i128 << (ebits - 1)), (1i128 << (ebits - 1)) - 1);
                let narrow = |a: u64| -> u64 {
                    match (u, opcode >> 1 & 1) {
                        // SHRN / RSHRN: truncate.
                        (false, 0) => (((a as i128 + round) >> shr) as u64) & m,
                        // SQSHRUN / SQRSHRUN: signed in, unsigned saturated out.
                        (true, 0) => ((sx(a, src_eb) as i128 + round) >> shr).clamp(0, m as i128) as u64,
                        (false, _) => (((sx(a, src_eb) as i128 + round) >> shr).clamp(smin, smax) as u64) & m,
                        (true, _) => ((a as i128 + round) >> shr).min(m as i128) as u64,
                    }
                };
                if scalar {
                    let r = narrow(self.velem(rn, 0, src_eb));
                    self.set_vscalar(rd, eb, r as u128);
                    return Ok(());
                }
                let part = if bit(i, 30) { 1 } else { 0 };
                let lanes = 8 / eb;
                let mut v = if part == 0 { 0 } else { self.vreg[rd as usize] };
                for e in 0..lanes {
                    let r = narrow(self.velem(rn, e, src_eb));
                    let sh = (part * lanes + e) * eb * 8;
                    v = (v & !((m as u128) << sh)) | ((r as u128) << sh);
                }
                self.vreg[rd as usize] = v;
            }
            (_, 0b11111) => {
                // FCVTZS/FCVTZU fixed-point (vector and scalar): scale by
                // 2^fbits, round toward zero, saturate (NaN gives 0).
                let fb = shr;
                let sz = esize_log == 3;
                if esize_log < 2 {
                    return Err(self.undefined());
                }
                let to = move |v: u64| -> u64 {
                    let x = if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 } * (2f64).powi(fb as i32);
                    match (u, sz) {
                        (false, true) => x as i64 as u64,
                        (true, true) => x as u64,
                        (false, false) => x as i32 as u32 as u64,
                        (true, false) => x as u32 as u64,
                    }
                };
                if scalar {
                    let a = self.velem(rn, 0, eb);
                    self.set_vscalar(rd, eb, (to(a) & m) as u128);
                } else {
                    self.vmap1(rd, rn, lanes_q, eb, to);
                    self.vfinish(rd, lanes_q);
                }
            }
            (_, 0b11100) if scalar => {
                // SCVTF/UCVTF fixed-point (scalar)
                let fb = shr;
                let sz = esize_log == 3;
                if esize_log < 2 {
                    return Err(self.undefined());
                }
                let a = self.velem(rn, 0, eb);
                let x = match (u, sz) {
                    (false, true) => a as i64 as f64,
                    (true, true) => a as f64,
                    (false, false) => a as u32 as i32 as f64,
                    (true, false) => a as u32 as f64,
                } / (2f64).powi(fb as i32);
                let r = if sz { x.to_bits() } else { (x as f32).to_bits() as u64 };
                self.set_vscalar(rd, eb, r as u128);
            }
            (_, 0b11100) if !scalar => {
                // SCVTF/UCVTF fixed-point (vector)
                let fb = shr;
                let sz = esize_log == 3;
                let to = move |v: u64| -> u64 {
                    let x = if u {
                        if sz {
                            v as f64
                        } else {
                            v as u32 as f64
                        }
                    } else if sz {
                        v as i64 as f64
                    } else {
                        v as u32 as i32 as f64
                    };
                    let x = x / (2f64).powi(fb as i32);
                    if sz {
                        x.to_bits()
                    } else {
                        (x as f32).to_bits() as u64
                    }
                };
                self.vmap1(rd, rn, lanes_q, eb, to);
                self.vfinish(rd, lanes_q);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    // --- permute / ext / tbl ------------------------------------------------

    fn simd_permute(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let size = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 14, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let eb = 1usize << size;
        if size == 3 && !q {
            return Err(self.undefined());
        }
        let lanes = if q { 16 } else { 8 } / eb;
        let half = lanes / 2;
        let n: Vec<u64> = (0..lanes).map(|e| self.velem(rn, e, eb)).collect();
        let m: Vec<u64> = (0..lanes).map(|e| self.velem(rm, e, eb)).collect();
        let mut out = vec![0u64; lanes];
        let part = (opcode >> 2) as usize; // 0 = *1, 1 = *2
        match opcode & 3 {
            1 => {
                // UZP
                let cat: Vec<u64> = n.iter().chain(m.iter()).copied().collect();
                for e in 0..lanes {
                    out[e] = cat[2 * e + part];
                }
            }
            2 => {
                // TRN
                for p in 0..half {
                    out[2 * p] = n[2 * p + part];
                    out[2 * p + 1] = m[2 * p + part];
                }
            }
            3 => {
                // ZIP
                let base = part * half;
                for p in 0..half {
                    out[2 * p] = n[base + p];
                    out[2 * p + 1] = m[base + p];
                }
            }
            _ => return Err(self.undefined()),
        }
        let mut v = 0u128;
        for (e, x) in out.iter().enumerate() {
            v |= ((*x & emask(eb)) as u128) << (e * eb * 8);
        }
        self.vreg[rd as usize] = v;
        Ok(())
    }

    fn simd_ext(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let rm = bits(i, 20, 16);
        let imm4 = bits(i, 14, 11) as usize;
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let n: [u8; 16] = self.vreg[rn as usize].to_le_bytes();
        let m: [u8; 16] = self.vreg[rm as usize].to_le_bytes();
        let len = if q { 16 } else { 8 };
        if !q && imm4 >= 8 {
            return Err(self.undefined());
        }
        let mut cat = Vec::with_capacity(32);
        cat.extend_from_slice(&n[..len]);
        cat.extend_from_slice(&m[..len]);
        let mut out = [0u8; 16];
        out[..len].copy_from_slice(&cat[imm4..imm4 + len]);
        self.vreg[rd as usize] = u128::from_le_bytes(out);
        Ok(())
    }

    fn simd_tbl(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let rm = bits(i, 20, 16);
        let len = bits(i, 14, 13) as usize + 1;
        let tbx = bit(i, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let mut table = Vec::with_capacity(64);
        for k in 0..len {
            table.extend_from_slice(&self.vreg[((rn as usize) + k) % 32].to_le_bytes());
        }
        let idx: [u8; 16] = self.vreg[rm as usize].to_le_bytes();
        let old: [u8; 16] = self.vreg[rd as usize].to_le_bytes();
        let mut out = [0u8; 16];
        let n = if q { 16 } else { 8 };
        for e in 0..n {
            let x = idx[e] as usize;
            out[e] = if x < table.len() {
                table[x]
            } else if tbx {
                old[e]
            } else {
                0
            };
        }
        self.vreg[rd as usize] = u128::from_le_bytes(out);
        Ok(())
    }

    fn simd_by_element(&mut self, i: u32) -> Exec {
        let q = bit(i, 30);
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let l = bits(i, 21, 21);
        let mbit = bits(i, 20, 20);
        let rm_lo = bits(i, 19, 16);
        let opcode = bits(i, 15, 12);
        let h = bits(i, 11, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        // Integer MUL/MLA/MLS by element and FP FMUL/FMLA by element.
        let (eb, index, rm) = match size {
            1 => (2usize, ((h << 2) | (l << 1) | mbit) as usize, rm_lo),
            2 => (4, ((h << 1) | l) as usize, (mbit << 4) | rm_lo),
            3 => (8, h as usize, (mbit << 4) | rm_lo),
            _ => return Err(self.undefined()),
        };
        let b = self.velem(rm, index, eb);
        let bits_e = (eb * 8) as u32;
        if matches!((u, opcode), (_, 0b1010) | (_, 0b0010) | (_, 0b0110) | (false, 0b1011) | (false, 0b0011) | (false, 0b0111)) {
            // Long forms: [SU]MULL/[SU]MLAL/[SU]MLSL, SQDMULL/SQDMLAL/SQDMLSL
            // by element; Q selects the upper half of Vn.
            if eb == 8 {
                return Err(self.undefined());
            }
            let lanes = 8 / eb;
            let part = if q { 1 } else { 0 };
            let wb = (eb * 16) as u32;
            let wm = emask(eb * 2);
            let ext = |v: u64| if u { v as i128 } else { sx(v, eb) as i128 };
            let mut out = 0u128;
            for e in 0..lanes {
                let a = ext(self.velem(rn, part * lanes + e, eb));
                let d = self.velem(rd, e, eb * 2);
                let ds = sx(d, eb * 2) as i128;
                let p = a * ext(b);
                let r = match opcode {
                    0b1010 => p as u64,
                    0b0010 => d.wrapping_add(p as u64),
                    0b0110 => d.wrapping_sub(p as u64),
                    0b1011 => sat(2 * p, true, wb),
                    0b0011 => sat(ds + sx(sat(2 * p, true, wb), eb * 2) as i128, true, wb),
                    _ => sat(ds - sx(sat(2 * p, true, wb), eb * 2) as i128, true, wb),
                };
                out |= ((r & wm) as u128) << (e * eb * 16);
            }
            self.vreg[rd as usize] = out;
            return Ok(());
        }
        match (u, opcode) {
            (false, 0b1100) | (false, 0b1101) if eb == 2 || eb == 4 => {
                // SQDMULH / SQRDMULH (by element)
                let round = opcode == 0b1101;
                self.vmap2(rd, rn, rd, q, eb, |a, _, _| {
                    let p = 2 * sx(a, eb) as i128 * sx(b, eb) as i128;
                    let p = if round { p + (1i128 << (bits_e - 1)) } else { p };
                    sat(p >> bits_e, true, bits_e)
                })
            }
            (false, 0b1000) => self.vmap2(rd, rn, rd, q, eb, |a, _, _| a.wrapping_mul(b)),
            (true, 0b0000) => self.vmap2(rd, rn, rd, q, eb, |a, _, d| d.wrapping_add(a.wrapping_mul(b))),
            (true, 0b0100) => self.vmap2(rd, rn, rd, q, eb, |a, _, d| d.wrapping_sub(a.wrapping_mul(b))),
            (false, 0b1001) | (true, 0b1001) | (false, 0b0001) | (false, 0b0101) => {
                // FMUL / FMULX / FMLA / FMLS (by element)
                let sz = size == 3;
                let (eb, index, rm) = if sz {
                    (8, h as usize, (mbit << 4) | rm_lo)
                } else {
                    (4, ((h << 1) | l) as usize, (mbit << 4) | rm_lo)
                };
                let to = |v: u64| if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 };
                let from = |f: f64| if sz { f.to_bits() } else { (f as f32).to_bits() as u64 };
                let bv = to(self.velem(rm, index, eb));
                self.vmap2(rd, rn, rd, q, eb, |a, _, d| match opcode {
                    0b1001 if u => from(fmulx(to(a), bv)),
                    0b1001 => from(to(a) * bv),
                    0b0001 => from(to(a).mul_add(bv, to(d))),
                    _ => from((-to(a)).mul_add(bv, to(d))),
                });
            }
            _ => return Err(self.undefined()),
        }
        self.vfinish(rd, q);
        Ok(())
    }

    /// Scalar x indexed element: FMUL / FMULX / FMLA / FMLS and
    /// SQDMULH / SQRDMULH with one operand taken from a vector lane.
    fn scalar_by_element(&mut self, i: u32) -> Exec {
        let u = bit(i, 29);
        let size = bits(i, 23, 22);
        let l = bits(i, 21, 21);
        let mbit = bits(i, 20, 20);
        let rm_lo = bits(i, 19, 16);
        let opcode = bits(i, 15, 12);
        let h = bits(i, 11, 11);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        match (u, opcode) {
            (false, 0b1001) | (true, 0b1001) | (false, 0b0001) | (false, 0b0101) if size >= 2 => {
                let sz = size == 3;
                let (eb, index) = if sz { (8, h as usize) } else { (4, ((h << 1) | l) as usize) };
                if sz && l == 1 {
                    return Err(self.undefined());
                }
                let rm = (mbit << 4) | rm_lo;
                let to = |v: u64| if sz { f64::from_bits(v) } else { f32::from_bits(v as u32) as f64 };
                let from = |f: f64| if sz { f.to_bits() } else { (f as f32).to_bits() as u64 };
                let (a, b, d) = (to(self.velem(rn, 0, eb)), to(self.velem(rm, index, eb)), to(self.velem(rd, 0, eb)));
                let r = match opcode {
                    0b1001 if u => fmulx(a, b),
                    0b1001 => a * b,
                    0b0001 => a.mul_add(b, d),
                    _ => (-a).mul_add(b, d),
                };
                self.set_vscalar(rd, eb, from(r) as u128);
            }
            (false, 0b1100) | (false, 0b1101) if size == 1 || size == 2 => {
                let (eb, index, rm) = if size == 1 {
                    (2usize, ((h << 2) | (l << 1) | mbit) as usize, rm_lo)
                } else {
                    (4, ((h << 1) | l) as usize, (mbit << 4) | rm_lo)
                };
                let bits_e = (eb * 8) as u32;
                let p = 2 * sx(self.velem(rn, 0, eb), eb) as i128 * sx(self.velem(rm, index, eb), eb) as i128;
                let p = if opcode == 0b1101 { p + (1i128 << (bits_e - 1)) } else { p };
                self.set_vscalar(rd, eb, (sat(p >> bits_e, true, bits_e) & emask(eb)) as u128);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    // --- scalar floating point ------------------------------------------------

    /// Scalar FP register as f64 by type (0 single, 1 double, 3 half).
    fn fp_get(&self, r: u32, ftype: u32) -> f64 {
        match ftype {
            0 => f32::from_bits(self.vreg[r as usize] as u32) as f64,
            1 => f64::from_bits(self.vreg[r as usize] as u64),
            _ => f16_to_f32(self.vreg[r as usize] as u16) as f64,
        }
    }

    fn fp_set(&mut self, r: u32, ftype: u32, v: f64) {
        match ftype {
            0 => self.set_vscalar(r, 4, (v as f32).to_bits() as u128),
            1 => self.set_vscalar(r, 8, v.to_bits() as u128),
            _ => self.set_vscalar(r, 2, f32_to_f16(v as f32) as u128),
        }
    }

    fn fp_bytes(ftype: u32) -> usize {
        match ftype {
            0 => 4,
            1 => 8,
            _ => 2,
        }
    }

    fn fp_int_conv(&mut self, i: u32) -> Exec {
        let sf = bit(i, 31);
        let ftype = bits(i, 23, 22);
        let rmode = bits(i, 20, 19);
        let opcode = bits(i, 18, 16);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        if ftype == 2 {
            // FMOV Xd, Vn.D[1] / FMOV Vd.D[1], Xn
            if sf && rmode == 1 && opcode == 6 {
                let v = self.velem(rn, 1, 8);
                self.set_xr(rd, v);
                return Ok(());
            }
            if sf && rmode == 1 && opcode == 7 {
                let v = self.xr(rn);
                self.set_velem(rd, 1, 8, v);
                return Ok(());
            }
            return Err(self.undefined());
        }
        match opcode {
            6 if rmode == 0 => {
                // FMOV general <- fp
                let bytes = Self::fp_bytes(ftype);
                let v = (self.vreg[rn as usize] as u64) & emask(bytes);
                self.set_reg(sf, rd, v);
            }
            7 if rmode == 0 => {
                let bytes = Self::fp_bytes(ftype);
                let v = self.xr(rn) & emask(bytes);
                self.set_vscalar(rd, bytes, v as u128);
            }
            2 | 3 if rmode == 0 => {
                // SCVTF / UCVTF (integer)
                let x = self.xr(rn);
                let f = if opcode == 2 {
                    if sf {
                        x as i64 as f64
                    } else {
                        x as u32 as i32 as f64
                    }
                } else if sf {
                    x as f64
                } else {
                    x as u32 as f64
                };
                if ftype == 0 {
                    // Convert directly to f32 to avoid double rounding.
                    let f32v = if opcode == 2 {
                        if sf {
                            x as i64 as f32
                        } else {
                            x as u32 as i32 as f32
                        }
                    } else if sf {
                        x as f32
                    } else {
                        x as u32 as f32
                    };
                    self.set_vscalar(rd, 4, f32v.to_bits() as u128);
                } else {
                    self.fp_set(rd, ftype, f);
                }
            }
            0 | 1 | 4 | 5 => {
                // FCVT[NPMZ]S/U and FCVTA[SU]
                let v = self.fp_get(rn, ftype);
                let round = match (opcode, rmode) {
                    (4 | 5, 0) => Round::TiesAway,
                    (_, 0) => Round::Nearest,
                    (_, 1) => Round::PlusInf,
                    (_, 2) => Round::MinusInf,
                    _ => Round::Zero,
                };
                let signed = opcode & 1 == 0;
                let r = fp_to_int(v, round, signed, sf);
                self.set_reg(sf, rd, r);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn fp_fixed_conv(&mut self, i: u32) -> Exec {
        let sf = bit(i, 31);
        let ftype = bits(i, 23, 22);
        let rmode = bits(i, 20, 19);
        let opcode = bits(i, 18, 16);
        let scale = bits(i, 15, 10);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let fbits = 64 - scale;
        let factor = (2f64).powi(fbits as i32);
        match (rmode, opcode) {
            (0, 2) | (0, 3) => {
                let x = self.xr(rn);
                let f = if opcode == 2 {
                    if sf {
                        x as i64 as f64
                    } else {
                        x as u32 as i32 as f64
                    }
                } else if sf {
                    x as f64
                } else {
                    x as u32 as f64
                };
                self.fp_set(rd, ftype, f / factor);
            }
            (3, 0) | (3, 1) => {
                let v = self.fp_get(rn, ftype) * factor;
                let r = fp_to_int(v, Round::Zero, opcode == 0, sf);
                self.set_reg(sf, rd, r);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn fp_1src(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let opcode = bits(i, 20, 15);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let v = self.fp_get(rn, ftype);
        match opcode {
            0 => {
                // FMOV (register): copy raw bits
                let bytes = Self::fp_bytes(ftype);
                let raw = self.vreg[rn as usize] & ((1u128 << (bytes * 8)) - 1);
                self.set_vscalar(rd, bytes, raw);
            }
            1 => {
                let bytes = Self::fp_bytes(ftype);
                let sign = 1u128 << (bytes * 8 - 1);
                let raw = self.vreg[rn as usize] & (sign - 1);
                self.set_vscalar(rd, bytes, raw);
            }
            2 => {
                let bytes = Self::fp_bytes(ftype);
                let sign = 1u128 << (bytes * 8 - 1);
                let raw = (self.vreg[rn as usize] & ((sign << 1) - 1)) ^ sign;
                self.set_vscalar(rd, bytes, raw);
            }
            3 => self.fp_set(rd, ftype, v.sqrt()),
            4 | 5 | 7 => {
                // FCVT to single / double / half
                let to = match opcode {
                    4 => 0,
                    5 => 1,
                    _ => 3,
                };
                self.fp_set(rd, to, v);
            }
            8..=15 => {
                let r = match opcode {
                    8 => Round::Nearest,
                    9 => Round::PlusInf,
                    10 => Round::MinusInf,
                    11 => Round::Zero,
                    12 => Round::TiesAway,
                    _ => self.rmode(),
                };
                self.fp_set(rd, ftype, round_f64(v, r));
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn fp_compare_flags(&mut self, a: f64, b: f64) {
        let (n, z, c, v) = if a.is_nan() || b.is_nan() {
            (false, false, true, true)
        } else if a == b {
            (false, true, true, false)
        } else if a < b {
            (true, false, false, false)
        } else {
            (false, false, true, false)
        };
        self.n = n;
        self.z = z;
        self.c = c;
        self.v = v;
    }

    fn fp_compare(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let rn = bits(i, 9, 5);
        let opc = bits(i, 4, 3);
        let a = self.fp_get(rn, ftype);
        let b = if opc & 1 != 0 { 0.0 } else { self.fp_get(rm, ftype) };
        self.fp_compare_flags(a, b);
        Ok(())
    }

    fn fp_ccmp(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let cond = bits(i, 15, 12);
        let rn = bits(i, 9, 5);
        let nzcv = bits(i, 3, 0) as u64;
        if self.condition(cond) {
            let a = self.fp_get(rn, ftype);
            let b = self.fp_get(rm, ftype);
            self.fp_compare_flags(a, b);
        } else {
            self.set_nzcv(nzcv << 28);
        }
        Ok(())
    }

    fn fp_imm(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let imm8 = bits(i, 20, 13);
        let rd = bits(i, 4, 0);
        match ftype {
            0 => self.set_vscalar(rd, 4, vfp_expand_imm32(imm8) as u128),
            1 => self.set_vscalar(rd, 8, vfp_expand_imm64(imm8) as u128),
            3 => self.set_vscalar(rd, 2, vfp_expand_imm16(imm8) as u128),
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn fp_2src(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let a = self.fp_get(rn, ftype);
        let b = self.fp_get(rm, ftype);
        let single = ftype == 0;
        let r = match opcode {
            0 => {
                if single {
                    ((a as f32) * (b as f32)) as f64
                } else {
                    a * b
                }
            }
            1 => {
                if single {
                    ((a as f32) / (b as f32)) as f64
                } else {
                    a / b
                }
            }
            2 => {
                if single {
                    ((a as f32) + (b as f32)) as f64
                } else {
                    a + b
                }
            }
            3 => {
                if single {
                    ((a as f32) - (b as f32)) as f64
                } else {
                    a - b
                }
            }
            4 => {
                if a.is_nan() || b.is_nan() {
                    f64::NAN
                } else {
                    a.max(b)
                }
            }
            5 => {
                if a.is_nan() || b.is_nan() {
                    f64::NAN
                } else {
                    a.min(b)
                }
            }
            6 => a.max(b), // FMAXNM: number wins over NaN
            7 => a.min(b),
            8 => {
                if single {
                    -((a as f32) * (b as f32)) as f64
                } else {
                    -(a * b)
                }
            }
            _ => return Err(self.undefined()),
        };
        self.fp_set(rd, ftype, r);
        Ok(())
    }

    fn fp_csel(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let rm = bits(i, 20, 16);
        let cond = bits(i, 15, 12);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let bytes = Self::fp_bytes(ftype);
        let src = if self.condition(cond) { rn } else { rm };
        let raw = self.vreg[src as usize] & ((1u128 << (bytes * 8)) - 1);
        self.set_vscalar(rd, bytes, raw);
        Ok(())
    }

    fn fp_3src(&mut self, i: u32) -> Exec {
        let ftype = bits(i, 23, 22);
        let o1 = bit(i, 21);
        let rm = bits(i, 20, 16);
        let o0 = bit(i, 15);
        let ra = bits(i, 14, 10);
        let rn = bits(i, 9, 5);
        let rd = bits(i, 4, 0);
        let a = self.fp_get(ra, ftype);
        let n = self.fp_get(rn, ftype);
        let m = self.fp_get(rm, ftype);
        // FMADD: a + n*m, FMSUB: a - n*m, FNMADD: -a - n*m, FNMSUB: -a + n*m
        let (neg_n, neg_a) = (o0 != o1, o1);
        let r = if ftype == 0 {
            let (n, m, a) = (n as f32, m as f32, a as f32);
            let n = if neg_n { -n } else { n };
            n.mul_add(m, if neg_a { -a } else { a }) as f64
        } else {
            let n = if neg_n { -n } else { n };
            n.mul_add(m, if neg_a { -a } else { a })
        };
        self.fp_set(rd, ftype, r);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn imm_expansion() {
        assert_eq!(f32::from_bits(vfp_expand_imm32(0x70)), 1.0);
        assert_eq!(f64::from_bits(vfp_expand_imm64(0x00)), 2.0);
        assert_eq!(f64::from_bits(vfp_expand_imm64(0xf0)), -1.0);
        assert_eq!(f16_to_f32(0x3c00), 1.0);
        assert_eq!(f32_to_f16(1.0), 0x3c00);
        assert_eq!(f32_to_f16(-2.5), 0xc100);
    }

    #[test]
    fn scalar_fp_three_same() {
        let mut c = Core::new(0);
        let s = |v: f32| v.to_bits() as u128;
        c.vreg[4] = s(1.5);
        c.vreg[5] = s(4.0) | 0xffff_0000_0000_0000;
        // fabd s4, s4, s5 (hid's controller filtering)
        c.exec_simd_fp(0x7ea5d484).unwrap();
        assert_eq!(c.vreg[4], s(2.5));
        // fcmgt s0, s4, s5: 2.5 > 4.0 is false; facge s0, s5, s4 is true.
        c.exec_simd_fp(0x7ea5e480).unwrap();
        assert_eq!(c.vreg[0], 0);
        c.exec_simd_fp(0x7e24eca0).unwrap();
        assert_eq!(c.vreg[0], 0xffff_ffff);
    }

    #[test]
    fn movi_value_matches_the_interpreter() {
        let mut checked = 0;
        for q in 0..2u32 {
            for op in 0..2u32 {
                for cmode in 0..16u32 {
                    for imm8 in 0..256u32 {
                        let i = 0x0f00_0400 | q << 30 | op << 29 | (imm8 >> 5) << 16 | cmode << 12 | (imm8 & 31) << 5 | 7;
                        let Some(v) = movi_value(i) else { continue };
                        let mut c = Core::new(0);
                        c.vreg[7] = 0x1234_5678_9abc_def0_0fed_cba9_8765_4321;
                        c.exec_simd_fp(i).unwrap();
                        assert_eq!(c.vreg[7], v, "{:#010x}", i);
                        checked += 1;
                    }
                }
            }
        }
        assert!(checked > 5000, "{}", checked);
    }

    #[test]
    fn fixed_point_convert_vector() {
        let mut c = Core::new(0);
        let lanes = |v: [u32; 4]| v.iter().enumerate().fold(0u128, |a, (i, &x)| a | (x as u128) << (32 * i));
        c.vreg[29] = lanes([0.5f32.to_bits(), (-0.25f32).to_bits(), 1.5f32.to_bits(), f32::NAN.to_bits()]);
        // fcvtzs v29.4s, v29.4s, #31 (seen in sLaunch): Q31, saturating.
        c.exec_simd_fp(0x4f21ffbd).unwrap();
        assert_eq!(c.vreg[29], lanes([0x4000_0000, 0xe000_0000, 0x7fff_ffff, 0]));
        // scvtf v29.4s, v29.4s, #31 back.
        c.exec_simd_fp(0x4f21e7bd).unwrap();
        assert_eq!(c.vreg[29] as u32, 0.5f32.to_bits());
    }
}

/// Whether the host has AES-NI (checked once).
#[cfg(target_arch = "x86_64")]
fn host_aes() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("aes") && std::arch::is_x86_feature_detected!("sse2"))
}

/// ARMv8 AESE / AESD / AESMC / AESIMC on AES-NI. The byte order of a
/// vector register matches the x86 AES state (byte 0 = row 0, column 0).
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "aes,sse2")]
unsafe fn aes_ni(op: u32, d: u128, n: u128) -> u128 {
    use std::arch::x86_64::*;
    let ld = |v: u128| _mm_loadu_si128(&v as *const u128 as *const __m128i);
    let zero = _mm_setzero_si128();
    let r = match op {
        // AESE: SubBytes(ShiftRows(d ^ n))
        0b00100 => _mm_aesenclast_si128(_mm_xor_si128(ld(d), ld(n)), zero),
        // AESD: InvSubBytes(InvShiftRows(d ^ n))
        0b00101 => _mm_aesdeclast_si128(_mm_xor_si128(ld(d), ld(n)), zero),
        // AESMC: MixColumns(n); the inverse steps of aesdeclast cancel
        // the ShiftRows/SubBytes of aesenc.
        0b00110 => _mm_aesenc_si128(_mm_aesdeclast_si128(ld(n), zero), zero),
        // AESIMC: InvMixColumns(n)
        _ => _mm_aesimc_si128(ld(n)),
    };
    let mut out = 0u128;
    _mm_storeu_si128(&mut out as *mut u128 as *mut __m128i, r);
    out
}
