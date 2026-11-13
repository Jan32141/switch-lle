//! The depth/stencil ("zeta") buffer of Maxwell 3D: its formats, the depth
//! and stencil tests, and the state they read from the 3D registers.
//!
//! The buffer lives in GPU memory in its real format and layout (pitch or
//! block linear, like a colour target), so clears, draws and shaders that
//! sample it as a texture all see the same bytes.
//!
//! Registers (word offsets, as in yuzu / Eden's maxwell_3d.h):
//!   0x3f8..0x3fc  zeta address high/low, format, tile mode (block dims)
//!   0x48a, 0x48b  zeta width, height (pixels)
//!   0x54e         zeta enable
//!   0x364, 0x368  clear depth (float), clear stencil
//!   0x4b3, 0x4ba, 0x4c3  depth test enable, depth write enable, depth func
//!   0x4e0         stencil enable; front: 0x4e1..0x4e4 fail/zfail/zpass ops
//!                 and func, 0x4e5 ref, 0x4e6 func mask, 0x4e7 write mask
//!   0x565         two-sided stencil; back: 0x566..0x569 ops and func,
//!                 0x3d5 ref, 0x3d6 func mask, 0x3d7 write mask
//!   0x647         front face (0x900 clockwise, 0x901 counter-clockwise)

use super::maxwell3d::RenderTarget;

pub const ZETA: usize = 0x3f8;
pub const ZETA_SIZE: usize = 0x48a;
pub const ZETA_ENABLE: usize = 0x54e;
pub const CLEAR_DEPTH: usize = 0x364;
pub const CLEAR_STENCIL: usize = 0x368;
const DEPTH_TEST: usize = 0x4b3;
const DEPTH_WRITE: usize = 0x4ba;
const DEPTH_FUNC: usize = 0x4c3;
const STENCIL_ENABLE: usize = 0x4e0;
const STENCIL_FRONT: usize = 0x4e1;
const STENCIL_TWO_SIDE: usize = 0x565;
const STENCIL_BACK_OPS: usize = 0x566;
const STENCIL_BACK_REF: usize = 0x3d5;
const FRONT_FACE: usize = 0x647;

pub const Z32_FLOAT: u32 = 0x0a;
pub const Z16_UNORM: u32 = 0x13;
/// Depth in the top 24 bits, stencil in the low byte.
pub const Z24_UNORM_S8_UINT: u32 = 0x14;
pub const X8Z24_UNORM: u32 = 0x15;
/// Stencil in the top byte, depth in the low 24 bits.
pub const S8Z24_UNORM: u32 = 0x16;
pub const S8_UINT: u32 = 0x17;
pub const V8Z24_UNORM: u32 = 0x18;
pub const Z32_FLOAT_X24S8_UINT: u32 = 0x19;

pub fn is_depth_format(format: u32) -> bool {
    matches!(format, Z32_FLOAT | Z16_UNORM..=Z32_FLOAT_X24S8_UINT)
}

pub fn bytes_per_pixel(format: u32) -> u32 {
    match format {
        Z16_UNORM => 2,
        S8_UINT => 1,
        Z32_FLOAT_X24S8_UINT => 8,
        _ => 4,
    }
}

pub fn has_depth(format: u32) -> bool {
    format != S8_UINT
}

pub fn has_stencil(format: u32) -> bool {
    matches!(format, Z24_UNORM_S8_UINT | S8Z24_UNORM | S8_UINT | Z32_FLOAT_X24S8_UINT)
}

const D24: f32 = 16_777_215.0;

/// (depth 0..1, stencil) of one stored pixel.
pub fn read(format: u32, p: &[u8]) -> (f32, u8) {
    let w = |o: usize| u32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]]);
    match format {
        Z32_FLOAT => (f32::from_bits(w(0)), 0),
        Z16_UNORM => (u16::from_le_bytes([p[0], p[1]]) as f32 / 65535.0, 0),
        Z24_UNORM_S8_UINT => (((w(0) >> 8) as f32) / D24, w(0) as u8),
        X8Z24_UNORM | S8Z24_UNORM | V8Z24_UNORM => (((w(0) & 0xff_ffff) as f32) / D24, (w(0) >> 24) as u8),
        S8_UINT => (0.0, p[0]),
        Z32_FLOAT_X24S8_UINT => (f32::from_bits(w(0)), p[4]),
        _ => (f32::from_bits(w(0)), 0),
    }
}

/// Store depth and/or stencil into one pixel, keeping what is `None`.
pub fn write(format: u32, p: &mut [u8], depth: Option<f32>, stencil: Option<u8>) {
    let (d0, s0) = read(format, p);
    let d = depth.unwrap_or(d0).clamp(0.0, 1.0);
    let s = stencil.unwrap_or(s0);
    let unorm = |d: f32, max: f32| (d * max).round() as u32;
    let put = |p: &mut [u8], v: u32| p[..4].copy_from_slice(&v.to_le_bytes());
    match format {
        Z32_FLOAT => put(p, d.to_bits()),
        Z16_UNORM => p[..2].copy_from_slice(&(unorm(d, 65535.0) as u16).to_le_bytes()),
        Z24_UNORM_S8_UINT => put(p, unorm(d, D24) << 8 | s as u32),
        X8Z24_UNORM | S8Z24_UNORM | V8Z24_UNORM => put(p, unorm(d, D24) | (s as u32) << 24),
        S8_UINT => p[0] = s,
        Z32_FLOAT_X24S8_UINT => {
            put(p, d.to_bits());
            p[4] = s;
        }
        _ => put(p, d.to_bits()),
    }
}

/// One pixel holding `depth` and `stencil`: a clear's fill pattern.
pub fn pattern(format: u32, depth: f32, stencil: u8) -> Vec<u8> {
    let mut p = vec![0u8; bytes_per_pixel(format) as usize];
    write(format, &mut p, Some(depth), Some(stencil));
    p
}

/// The bound depth/stencil buffer, if enabled.
pub fn target(regs: &[u32]) -> Option<RenderTarget> {
    if regs[ZETA_ENABLE] == 0 {
        return None;
    }
    let z = &regs[ZETA..ZETA + 4];
    let rt = RenderTarget {
        va: (z[0] as u64 & 0xff) << 32 | z[1] as u64,
        width: regs[ZETA_SIZE],
        height: regs[ZETA_SIZE + 1],
        format: z[2],
        // The zeta block dimensions are the tile mode's low bits; a zeta
        // buffer is always block linear.
        tile_mode: z[3] & !(1 << 12),
    };
    (rt.va != 0 && rt.width != 0 && rt.height != 0 && is_depth_format(rt.format)).then_some(rt)
}

/// A comparison, normalised to 0 never, 1 less, 2 equal, 3 less-equal,
/// 4 greater, 5 not-equal, 6 greater-equal, 7 always (both the D3D-style
/// 1..8 and the GL-style 0x200..0x207 encodings occur).
fn func(v: u32) -> u32 {
    match v {
        0x200..=0x207 => v - 0x200,
        1..=8 => v - 1,
        _ => 7,
    }
}

fn compare(f: u32, a: f32, b: f32) -> bool {
    match f {
        0 => false,
        1 => a < b,
        2 => a == b,
        3 => a <= b,
        4 => a > b,
        5 => a != b,
        6 => a >= b,
        _ => true,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StencilFace {
    pub fail: u32,
    pub zfail: u32,
    pub zpass: u32,
    pub func: u32,
    pub reference: u8,
    pub func_mask: u8,
    pub write_mask: u8,
}

impl StencilFace {
    fn test(&self, s: u8) -> bool {
        let m = self.func_mask;
        compare(self.func, (self.reference & m) as f32, (s & m) as f32)
    }

    fn apply(&self, op: u32, s: u8) -> u8 {
        let v = match op {
            1 | 0x1e00 => s,                       // keep
            2 | 0 => 0,                            // zero
            3 | 0x1e01 => self.reference,          // replace
            4 | 0x1e02 => s.saturating_add(1),     // increment, clamped
            5 | 0x1e03 => s.saturating_sub(1),     // decrement, clamped
            6 | 0x150a => !s,                      // invert
            7 | 0x8507 => s.wrapping_add(1),       // increment, wrapping
            8 | 0x8508 => s.wrapping_sub(1),       // decrement, wrapping
            _ => s,
        };
        (v & self.write_mask) | (s & !self.write_mask)
    }
}

/// The depth/stencil state of a draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub depth_test: bool,
    pub depth_write: bool,
    pub depth_func: u32,
    /// Front and back faces' stencil (None: stencil off).
    pub stencil: Option<[StencilFace; 2]>,
    /// Counter-clockwise triangles (in normalised device coordinates,
    /// y up) are front facing.
    pub front_ccw: bool,
}

impl State {
    pub fn from_regs(regs: &[u32], format: u32) -> State {
        let face = |ops: usize, refs: usize| StencilFace {
            fail: regs[ops],
            zfail: regs[ops + 1],
            zpass: regs[ops + 2],
            func: func(regs[ops + 3]),
            reference: regs[refs] as u8,
            func_mask: regs[refs + 1] as u8,
            write_mask: regs[refs + 2] as u8,
        };
        let front = face(STENCIL_FRONT, STENCIL_FRONT + 4);
        let back = if regs[STENCIL_TWO_SIDE] != 0 { face(STENCIL_BACK_OPS, STENCIL_BACK_REF) } else { front };
        State {
            depth_test: regs[DEPTH_TEST] != 0 && has_depth(format),
            depth_write: regs[DEPTH_WRITE] != 0 && has_depth(format),
            depth_func: func(regs[DEPTH_FUNC]),
            stencil: (regs[STENCIL_ENABLE] != 0 && has_stencil(format)).then_some([front, back]),
            front_ccw: regs[FRONT_FACE] != 0x900,
        }
    }

    /// Whether this draw reads or writes the depth/stencil buffer at all.
    pub fn active(&self) -> bool {
        self.depth_test || self.depth_write || self.stencil.is_some()
    }

    /// Test a fragment at depth `z` against the stored pixel `p` (`back`:
    /// the triangle faces away). Returns whether it passes and the pixel's
    /// new bytes (`None`: unchanged). A passing fragment that its shader
    /// then discards must not store them.
    pub fn test(&self, format: u32, p: &[u8], z: f32, back: bool) -> (bool, Option<Vec<u8>>) {
        let (d, s) = read(format, p);
        let z = z.clamp(0.0, 1.0);
        let depth_ok = !self.depth_test || compare(self.depth_func, z, d);
        let Some(faces) = self.stencil else {
            let new = (depth_ok && self.depth_write).then(|| {
                let mut q = p.to_vec();
                write(format, &mut q, Some(z), None);
                q
            });
            return (depth_ok, new);
        };
        let f = &faces[back as usize];
        let (pass, ns, nd) = if !f.test(s) {
            (false, f.apply(f.fail, s), None)
        } else if !depth_ok {
            (false, f.apply(f.zfail, s), None)
        } else {
            (true, f.apply(f.zpass, s), self.depth_write.then_some(z))
        };
        let new = (ns != s || nd.is_some()).then(|| {
            let mut q = p.to_vec();
            write(format, &mut q, nd, Some(ns));
            q
        });
        (pass, new)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_round_trip() {
        for f in [Z32_FLOAT, Z16_UNORM, Z24_UNORM_S8_UINT, X8Z24_UNORM, S8Z24_UNORM, V8Z24_UNORM, Z32_FLOAT_X24S8_UINT] {
            let p = pattern(f, 0.25, 0x5a);
            assert_eq!(p.len(), bytes_per_pixel(f) as usize);
            let (d, s) = read(f, &p);
            assert!((d - 0.25).abs() < 1e-4, "format {:#x} depth {}", f, d);
            if has_stencil(f) {
                assert_eq!(s, 0x5a, "format {:#x}", f);
            }
        }
        let p = pattern(S8_UINT, 0.0, 7);
        assert_eq!(read(S8_UINT, &p).1, 7);
    }

    #[test]
    fn writing_depth_keeps_stencil() {
        let mut p = pattern(Z24_UNORM_S8_UINT, 1.0, 3);
        write(Z24_UNORM_S8_UINT, &mut p, Some(0.5), None);
        let (d, s) = read(Z24_UNORM_S8_UINT, &p);
        assert!((d - 0.5).abs() < 1e-6);
        assert_eq!(s, 3);
    }

    fn state(regs: &mut [u32]) -> State {
        regs[ZETA_ENABLE] = 1;
        State::from_regs(regs, Z24_UNORM_S8_UINT)
    }

    #[test]
    fn depth_test_less_keeps_the_nearest() {
        let mut regs = vec![0u32; 0x1000];
        regs[DEPTH_TEST] = 1;
        regs[DEPTH_WRITE] = 1;
        regs[DEPTH_FUNC] = 0x201; // less
        let st = state(&mut regs);
        let far = pattern(Z24_UNORM_S8_UINT, 1.0, 0);
        let (pass, new) = st.test(Z24_UNORM_S8_UINT, &far, 0.4, false);
        assert!(pass);
        let near = new.unwrap();
        assert!((read(Z24_UNORM_S8_UINT, &near).0 - 0.4).abs() < 1e-6);
        // Something behind it fails and leaves the pixel alone.
        let (pass, new) = st.test(Z24_UNORM_S8_UINT, &near, 0.6, false);
        assert!(!pass);
        assert!(new.is_none());
        // Old-style encoding of "less" (2) works too.
        regs[DEPTH_FUNC] = 2;
        assert!(state(&mut regs).test(Z24_UNORM_S8_UINT, &near, 0.3, false).0);
    }

    #[test]
    fn stencil_replace_then_equal_masks_a_region() {
        let mut regs = vec![0u32; 0x1000];
        regs[STENCIL_ENABLE] = 1;
        // Pass 1: always, replace with 1.
        regs[STENCIL_FRONT..STENCIL_FRONT + 7].copy_from_slice(&[1, 1, 3, 0x207, 1, 0xff, 0xff]);
        let st = state(&mut regs);
        let clear = pattern(Z24_UNORM_S8_UINT, 1.0, 0);
        let (pass, marked) = st.test(Z24_UNORM_S8_UINT, &clear, 0.5, false);
        assert!(pass);
        let marked = marked.unwrap();
        assert_eq!(read(Z24_UNORM_S8_UINT, &marked).1, 1);
        // Pass 2: draw only where stencil == 1, keep it.
        regs[STENCIL_FRONT..STENCIL_FRONT + 7].copy_from_slice(&[1, 1, 1, 0x202, 1, 0xff, 0xff]);
        let st = state(&mut regs);
        assert!(st.test(Z24_UNORM_S8_UINT, &marked, 0.5, false).0);
        assert!(!st.test(Z24_UNORM_S8_UINT, &clear, 0.5, false).0);
    }

    #[test]
    fn two_sided_stencil_uses_the_back_face_state() {
        let mut regs = vec![0u32; 0x1000];
        regs[STENCIL_ENABLE] = 1;
        regs[STENCIL_TWO_SIDE] = 1;
        regs[STENCIL_FRONT..STENCIL_FRONT + 7].copy_from_slice(&[1, 1, 7, 0x207, 0, 0xff, 0xff]); // incr wrap
        regs[STENCIL_BACK_OPS..STENCIL_BACK_OPS + 4].copy_from_slice(&[1, 1, 8, 0x207]); // decr wrap
        regs[STENCIL_BACK_REF..STENCIL_BACK_REF + 3].copy_from_slice(&[0, 0xff, 0xff]);
        let st = state(&mut regs);
        let p = pattern(Z24_UNORM_S8_UINT, 1.0, 0);
        assert_eq!(read(Z24_UNORM_S8_UINT, &st.test(Z24_UNORM_S8_UINT, &p, 0.5, false).1.unwrap()).1, 1);
        assert_eq!(read(Z24_UNORM_S8_UINT, &st.test(Z24_UNORM_S8_UINT, &p, 0.5, true).1.unwrap()).1, 0xff);
    }
}
