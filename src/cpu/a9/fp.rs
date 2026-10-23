//! VFP arithmetic with ARM semantics on raw bit patterns: NaN propagation
//! (signalling NaNs first, quietened; invalid operations give the positive
//! default NaN), FPSCR.DN, flush-to-zero (FPSCR.FZ) and the rounding of
//! conversions. Values are `u64`: single precision uses the low 32 bits.
//!
//! Arithmetic itself runs on the host in round-to-nearest. Single precision
//! goes through f64, which is correctly rounded for add, sub, mul, div and
//! sqrt (53 >= 2 * 24 + 2 bits). Other FPSCR rounding modes are only honoured
//! by the float-to-integer conversions. Exception flags are not tracked.

pub const DEFAULT_NAN32: u64 = 0x7fc0_0000;
pub const DEFAULT_NAN64: u64 = 0x7ff8_0000_0000_0000;

/// The FPSCR controls that change results.
#[derive(Clone, Copy, Default)]
pub struct Ctl {
    /// Default NaN mode.
    pub dn: bool,
    /// Flush-to-zero mode.
    pub fz: bool,
    /// Rounding mode: 0 nearest, 1 towards +inf, 2 towards -inf, 3 zero.
    pub rmode: u32,
}

impl Ctl {
    pub fn from_fpscr(fpscr: u32) -> Ctl {
        Ctl { dn: fpscr >> 25 & 1 != 0, fz: fpscr >> 24 & 1 != 0, rmode: fpscr >> 22 & 3 }
    }
}

fn sign_bit(dp: bool) -> u64 {
    if dp {
        1 << 63
    } else {
        1 << 31
    }
}

fn is_nan(dp: bool, x: u64) -> bool {
    if dp {
        x & 0x7ff0_0000_0000_0000 == 0x7ff0_0000_0000_0000 && x & 0x000f_ffff_ffff_ffff != 0
    } else {
        x & 0x7f80_0000 == 0x7f80_0000 && x & 0x007f_ffff != 0
    }
}

fn is_snan(dp: bool, x: u64) -> bool {
    is_nan(dp, x) && x & if dp { 1 << 51 } else { 1 << 22 } == 0
}

fn quiet(dp: bool, x: u64) -> u64 {
    x | if dp { 1 << 51 } else { 1 << 22 }
}

fn default_nan(dp: bool) -> u64 {
    if dp {
        DEFAULT_NAN64
    } else {
        DEFAULT_NAN32
    }
}

fn is_denormal(dp: bool, x: u64) -> bool {
    if dp {
        x & 0x7ff0_0000_0000_0000 == 0 && x & 0x000f_ffff_ffff_ffff != 0
    } else {
        x & 0x7f80_0000 == 0 && x & 0x007f_ffff != 0
    }
}

/// FPProcessNaNs: the NaN result for these operands, if any is a NaN.
fn process_nans(c: Ctl, dp: bool, ops: &[u64]) -> Option<u64> {
    let pick = ops.iter().find(|&&x| is_snan(dp, x)).map(|&x| quiet(dp, x)).or_else(|| ops.iter().copied().find(|&x| is_nan(dp, x)));
    pick.map(|n| if c.dn { default_nan(dp) } else { n })
}

/// Flush a denormal input to a signed zero in flush-to-zero mode.
fn flush_in(c: Ctl, dp: bool, x: u64) -> u64 {
    if c.fz && is_denormal(dp, x) {
        x & sign_bit(dp)
    } else {
        x
    }
}

fn to_f64(dp: bool, x: u64) -> f64 {
    if dp {
        f64::from_bits(x)
    } else {
        f32::from_bits(x as u32) as f64
    }
}

/// Round a host result to the operation's precision, with the default NaN
/// for invalid operations and flush-to-zero of tiny results.
fn finish(c: Ctl, dp: bool, r: f64) -> u64 {
    if r.is_nan() {
        return default_nan(dp);
    }
    if dp {
        let b = r.to_bits();
        if c.fz && is_denormal(true, b) {
            return b & sign_bit(true);
        }
        b
    } else {
        if c.fz && r != 0.0 && r.abs() < f32::MIN_POSITIVE as f64 {
            return if r < 0.0 { 1 << 31 } else { 0 };
        }
        (r as f32).to_bits() as u64
    }
}

fn binop(c: Ctl, dp: bool, a: u64, b: u64, f: impl Fn(f64, f64) -> f64) -> u64 {
    let (a, b) = (flush_in(c, dp, a), flush_in(c, dp, b));
    if let Some(n) = process_nans(c, dp, &[a, b]) {
        return n;
    }
    finish(c, dp, f(to_f64(dp, a), to_f64(dp, b)))
}

pub fn add(c: Ctl, dp: bool, a: u64, b: u64) -> u64 {
    binop(c, dp, a, b, |x, y| x + y)
}

pub fn sub(c: Ctl, dp: bool, a: u64, b: u64) -> u64 {
    binop(c, dp, a, b, |x, y| x - y)
}

pub fn mul(c: Ctl, dp: bool, a: u64, b: u64) -> u64 {
    binop(c, dp, a, b, |x, y| x * y)
}

pub fn div(c: Ctl, dp: bool, a: u64, b: u64) -> u64 {
    binop(c, dp, a, b, |x, y| x / y)
}

pub fn sqrt(c: Ctl, dp: bool, a: u64) -> u64 {
    let a = flush_in(c, dp, a);
    if let Some(n) = process_nans(c, dp, &[a]) {
        return n;
    }
    finish(c, dp, to_f64(dp, a).sqrt())
}

/// FPNeg: flips the sign bit (NaNs included, no NaN processing).
pub fn neg(dp: bool, a: u64) -> u64 {
    a ^ sign_bit(dp)
}

/// FPAbs: clears the sign bit.
pub fn abs(dp: bool, a: u64) -> u64 {
    a & !sign_bit(dp)
}

/// FPCompare: the NZCV flags (in bits 31:28).
pub fn compare(c: Ctl, dp: bool, a: u64, b: u64) -> u32 {
    let (a, b) = (flush_in(c, dp, a), flush_in(c, dp, b));
    if is_nan(dp, a) || is_nan(dp, b) {
        return 0x3 << 28;
    }
    let (x, y) = (to_f64(dp, a), to_f64(dp, b));
    if x == y {
        0x6 << 28
    } else if x < y {
        0x8 << 28
    } else {
        0x2 << 28
    }
}

/// Single <-> double precision.
pub fn convert(c: Ctl, to_dp: bool, a: u64) -> u64 {
    let from_dp = !to_dp;
    let a = flush_in(c, from_dp, a);
    if is_nan(from_dp, a) {
        if c.dn {
            return default_nan(to_dp);
        }
        let q = quiet(from_dp, a);
        return if to_dp {
            // sign, then the single precision payload at the top of the fraction
            (q & 1 << 31) << 32 | 0x7ff0_0000_0000_0000 | (q & 0x007f_ffff) << 29
        } else {
            (q >> 32 & 0x8000_0000) | 0x7f80_0000 | (q >> 29 & 0x007f_ffff)
        };
    }
    finish(c, to_dp, to_f64(from_dp, a))
}

/// Round to an integral value in mode `rmode`.
fn round(x: f64, rmode: u32) -> f64 {
    match rmode {
        0 => x.round_ties_even(),
        1 => x.ceil(),
        2 => x.floor(),
        _ => x.trunc(),
    }
}

/// Float to 32-bit integer, saturating (NaN gives 0).
pub fn to_int(c: Ctl, dp: bool, a: u64, unsigned: bool, round_zero: bool) -> u32 {
    let a = flush_in(c, dp, a);
    if is_nan(dp, a) {
        return 0;
    }
    let r = round(to_f64(dp, a), if round_zero { 3 } else { c.rmode });
    if unsigned {
        r.clamp(0.0, u32::MAX as f64) as u32
    } else {
        r.clamp(i32::MIN as f64, i32::MAX as f64) as i32 as u32
    }
}

/// 32-bit integer to float.
pub fn from_int(c: Ctl, dp: bool, v: u32, unsigned: bool) -> u64 {
    let x = if unsigned { v as f64 } else { v as i32 as f64 };
    finish(c, dp, x)
}

/// Float to fixed point (`size` = 16 or 32 bits, `frac` fraction bits),
/// rounding towards zero; the result is extended to 64 bits.
pub fn to_fixed(c: Ctl, dp: bool, a: u64, size: u32, frac: u32, unsigned: bool) -> u64 {
    let a = flush_in(c, dp, a);
    if is_nan(dp, a) {
        return 0;
    }
    let r = (to_f64(dp, a) * (2f64).powi(frac as i32)).trunc();
    if unsigned {
        r.clamp(0.0, ((1u64 << size) - 1) as f64) as u64
    } else {
        let lim = (1i64 << (size - 1)) as f64;
        r.clamp(-lim, lim - 1.0) as i64 as u64
    }
}

/// Fixed point (the low `size` bits of `v`) to float.
pub fn from_fixed(c: Ctl, dp: bool, v: u64, size: u32, frac: u32, unsigned: bool) -> u64 {
    let raw = v & ((1u64 << size) - 1);
    let x = if unsigned { raw as f64 } else { ((raw << (64 - size)) as i64 >> (64 - size)) as f64 };
    finish(c, dp, x / (2f64).powi(frac as i32))
}

/// Half precision (IEEE format) to single precision, exactly.
pub fn f16_to_f32(c: Ctl, h: u16) -> u32 {
    let h = h as u32;
    let sign = (h & 0x8000) << 16;
    let exp = h >> 10 & 0x1f;
    let frac = h & 0x3ff;
    if exp == 0x1f {
        if frac == 0 {
            return sign | 0x7f80_0000;
        }
        if c.dn {
            return DEFAULT_NAN32 as u32;
        }
        return sign | 0x7fc0_0000 | frac << 13;
    }
    let v = if exp == 0 {
        frac as f32 * (2f32).powi(-24)
    } else {
        (1.0 + frac as f32 / 1024.0) * (2f32).powi(exp as i32 - 15)
    };
    sign | v.to_bits()
}

/// Single precision to half precision (IEEE format), round to nearest even.
pub fn f32_to_f16(c: Ctl, s: u32) -> u16 {
    let s = flush_in(c, false, s as u64) as u32;
    let sign = (s >> 16 & 0x8000) as u16;
    if is_nan(false, s as u64) {
        if c.dn {
            return 0x7e00;
        }
        return sign | 0x7e00 | (s >> 13 & 0x1ff) as u16;
    }
    let x = f32::from_bits(s).abs() as f64;
    if x.is_infinite() || x >= 65520.0 {
        return sign | 0x7c00;
    }
    if x < (2f64).powi(-14) {
        // Denormal (or zero): units of 2^-24.
        return sign | (x * (2f64).powi(24)).round_ties_even() as u16;
    }
    let e = x.log2().floor() as i32;
    let e = if (2f64).powi(e) > x { e - 1 } else { e };
    let m = (x / (2f64).powi(e) - 1.0) * 1024.0;
    let mut m = m.round_ties_even() as u32;
    let mut e = e + 15;
    if m == 1024 {
        m = 0;
        e += 1;
    }
    if e >= 0x1f {
        return sign | 0x7c00;
    }
    sign | (e as u16) << 10 | m as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_gives_positive_default_nan() {
        let c = Ctl::default();
        let inf = f32::INFINITY.to_bits() as u64;
        assert_eq!(sub(c, false, inf, inf), DEFAULT_NAN32);
        assert_eq!(sqrt(c, false, (-1.0f32).to_bits() as u64), DEFAULT_NAN32);
    }

    #[test]
    fn signalling_nans_win_and_are_quietened() {
        let c = Ctl::default();
        let q = 0xffc0_0001u64;
        let s = 0x7f80_0002u64;
        assert_eq!(add(c, false, q, s), 0x7fc0_0002);
        assert_eq!(add(c, false, q, 1.0f32.to_bits() as u64), q);
    }

    #[test]
    fn conversions_round_as_asked() {
        let c = Ctl::default();
        let x = 2.5f32.to_bits() as u64;
        assert_eq!(to_int(c, false, x, false, true), 2);
        assert_eq!(to_int(c, false, x, false, false), 2);
        assert_eq!(to_int(c, false, 3.5f32.to_bits() as u64, false, false), 4);
        assert_eq!(to_int(c, false, (-1.0f32).to_bits() as u64, true, true), 0);
    }

    #[test]
    fn half_precision_round_trip() {
        let c = Ctl::default();
        for h in [0u16, 0x3c00, 0xc000, 0x0001, 0x03ff, 0x7bff, 0x7c00] {
            assert_eq!(f32_to_f16(c, f16_to_f32(c, h)), h, "{:#x}", h);
        }
    }
}
