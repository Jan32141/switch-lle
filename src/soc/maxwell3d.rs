//! Maxwell 3D (class B197) and friends: the GPU engines a channel's
//! pushbuffer drives through its subchannels.
//!
//! What is executed so far: colour clears of render target 0 (CLEAR_BUFFERS).
//! Everything else is kept as register state, so later commands (draws,
//! blits) can be added on top. Register layout as in yuzu's maxwell_3d.h /
//! NVIDIA's open class headers (cl_b197).
//!
//! Render targets are block linear (16x2-byte sectors in 64x8-byte GOBs,
//! GOBs stacked `block_height` high) unless TILE_MODE bit 12 says pitch.

use std::collections::HashMap;

pub const MAXWELL_3D: u32 = 0xb197;

/// Word offsets of the 3D registers used here.
const RT: usize = 0x200;
const RT_STRIDE: usize = 0x10;
const CLEAR_COLOR: usize = 0x360;
const RT_CONTROL: usize = 0x487;
const CLEAR_BUFFERS: usize = 0x674;
pub const NUM_REGS: usize = 0x1000;

/// A render target as programmed in RT(i).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderTarget {
    pub va: u64,
    /// Pixels (block linear) or bytes per row (pitch).
    pub width: u32,
    pub height: u32,
    pub format: u32,
    pub tile_mode: u32,
}

impl RenderTarget {
    pub fn pitch_linear(&self) -> bool {
        self.tile_mode & (1 << 12) != 0
    }

    /// GOBs per block, vertically.
    pub fn block_height(&self) -> u32 {
        1 << ((self.tile_mode >> 4) & 7)
    }

    pub fn bytes_per_pixel(&self) -> u32 {
        bytes_per_pixel(self.format)
    }

    /// Width in pixels.
    pub fn pixels_wide(&self) -> u32 {
        if self.pitch_linear() { self.width / self.bytes_per_pixel() } else { self.width }
    }

    /// Bytes covered in GPU memory.
    pub fn size(&self) -> u64 {
        if self.pitch_linear() {
            self.width as u64 * self.height as u64
        } else {
            let row_bytes = (self.width * self.bytes_per_pixel()).div_ceil(64) as u64 * 64;
            let rows = (self.height as u64).div_ceil(8 * self.block_height() as u64) * 8 * self.block_height() as u64;
            row_bytes * rows
        }
    }

    /// Byte offset of pixel (x, y).
    pub fn offset(&self, x: u32, y: u32) -> u64 {
        let bpp = self.bytes_per_pixel();
        if self.pitch_linear() {
            return y as u64 * self.width as u64 + (x * bpp) as u64;
        }
        block_linear_offset(x * bpp, y, (self.width * bpp).div_ceil(64), self.block_height())
    }
}

/// Offset of byte column `xb`, row `y` in a block-linear surface whose rows
/// are `gobs_wide` GOBs wide, with blocks `bh` GOBs high.
pub fn block_linear_offset(xb: u32, y: u32, gobs_wide: u32, bh: u32) -> u64 {
    let gob = ((xb % 64) / 32) * 256 + ((y % 8) / 2) * 64 + ((xb % 32) / 16) * 32 + (y % 2) * 16 + xb % 16;
    let block_rows = 8 * bh;
    let block_row = (y / block_rows) as u64;
    let gob_y = (y % block_rows) / 8;
    block_row * gobs_wide as u64 * bh as u64 * 512 + (xb / 64) as u64 * bh as u64 * 512 + gob_y as u64 * 512 + gob as u64
}

pub fn bytes_per_pixel(format: u32) -> u32 {
    match format {
        0xc0..=0xc3 => 16,  // RGBA32 / RGBX32
        0xc4..=0xcb => 8,   // RGBA16 / RGBX16 / RG32
        0xe8..=0xf2 => 2,   // B5G6R5, BGR5A1, RG8, R16, ...
        0xf3..=0xff => 1,   // R8
        _ => 4,
    }
}

/// The clear value of `rgba` (0..1 floats) in `format`, as bytes.
pub fn pack_color(format: u32, rgba: [f32; 4]) -> Vec<u8> {
    let u8c = |c: f32| (c.clamp(0.0, 1.0) * 255.0).round() as u8;
    match format {
        // B8G8R8A8 (UNORM / SRGB)
        0xcf | 0xd0 => vec![u8c(rgba[2]), u8c(rgba[1]), u8c(rgba[0]), u8c(rgba[3])],
        // RGBA16 float
        0xca => rgba.iter().flat_map(|&c| f32_to_f16(c).to_le_bytes()).collect(),
        // A2B10G10R10
        0xd1 => {
            let c10 = |c: f32| (c.clamp(0.0, 1.0) * 1023.0).round() as u32;
            let v = c10(rgba[0]) | c10(rgba[1]) << 10 | c10(rgba[2]) << 20 | ((rgba[3].clamp(0.0, 1.0) * 3.0).round() as u32) << 30;
            v.to_le_bytes().to_vec()
        }
        _ => {
            let mut v = vec![u8c(rgba[0]), u8c(rgba[1]), u8c(rgba[2]), u8c(rgba[3])];
            v.resize(bytes_per_pixel(format) as usize, 0);
            v
        }
    }
}

fn f32_to_f16(f: f32) -> u16 {
    let b = f.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    let exp = ((b >> 23) & 0xff) as i32 - 127 + 15;
    if exp <= 0 {
        sign
    } else if exp >= 31 {
        sign | 0x7c00
    } else {
        sign | (exp as u16) << 10 | ((b >> 13) & 0x3ff) as u16
    }
}

/// One pixel of `format` to RGB for viewing.
pub fn to_rgb(format: u32, p: &[u8]) -> [u8; 3] {
    match format {
        0xcf | 0xd0 => [p[2], p[1], p[0]],
        0xca => {
            let h = |i: usize| f16_to_f32(u16::from_le_bytes([p[2 * i], p[2 * i + 1]]));
            let c = |v: f32| (v.clamp(0.0, 1.0) * 255.0) as u8;
            [c(h(0)), c(h(1)), c(h(2))]
        }
        0xd1 => {
            let v = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
            [((v & 0x3ff) >> 2) as u8, ((v >> 12) & 0xff) as u8, ((v >> 22) & 0xff) as u8]
        }
        _ if p.len() >= 3 => [p[0], p[1], p[2]],
        _ => [p[0], p[0], p[0]],
    }
}

fn f16_to_f32(h: u16) -> f32 {
    let sign = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exp = ((h >> 10) & 0x1f) as i32;
    let man = (h & 0x3ff) as f32;
    match exp {
        0 => sign * man * 2f32.powi(-24),
        31 => sign * f32::INFINITY,
        _ => sign * (1.0 + man / 1024.0) * 2f32.powi(exp - 15),
    }
}

/// What a method write asks the GPU model to do.
pub enum Action {
    None,
    /// Fill `size` bytes at GPU VA `va` with `pattern` repeated.
    Fill { va: u64, size: u64, pattern: Vec<u8> },
}

/// Engine state of all channels' subchannels.
#[derive(Default)]
pub struct Engines {
    /// (channel, subchannel) -> bound class.
    class: HashMap<(u32, u32), u32>,
    /// (channel, subchannel) -> engine registers.
    regs: HashMap<(u32, u32), Vec<u32>>,
    /// The render target last drawn to, with its channel's instance block.
    pub last_rt: Option<(RenderTarget, u64)>,
    /// Last fill per surface address (pattern), to skip repeated clears.
    filled: HashMap<u64, Vec<u8>>,
}

impl Engines {
    /// A method write (word offset `m`) to subchannel `sub` of `ch`.
    pub fn method(&mut self, ch: u32, inst: u64, sub: u32, m: u32, v: u32) -> Action {
        if m == 0 {
            if self.class.insert((ch, sub), v) != Some(v) {
                crate::debug!("GPU: channel {} subchannel {} bound to class {:#x}", ch, sub, v);
            }
            return Action::None;
        }
        let m = m as usize;
        if m >= NUM_REGS {
            return Action::None;
        }
        let is_3d = self.class_of(ch, sub) == MAXWELL_3D;
        let regs = self.regs.entry((ch, sub)).or_insert_with(|| vec![0; NUM_REGS]);
        regs[m] = v;
        if !is_3d || m != CLEAR_BUFFERS {
            return Action::None;
        }
        // CLEAR_BUFFERS: [0] Z, [1] S, [5:2] RGBA, [9:6] render target.
        if v & 0x3c == 0 {
            return Action::None;
        }
        let idx = ((v >> 6) & 0xf) as usize;
        let _count = regs[RT_CONTROL] & 0xf;
        let r = &regs[RT + idx * RT_STRIDE..RT + idx * RT_STRIDE + 6];
        let rt = RenderTarget {
            va: (r[0] as u64 & 0xff) << 32 | r[1] as u64,
            width: r[2],
            height: r[3],
            format: r[4],
            tile_mode: r[5],
        };
        static LOGGED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        if LOGGED.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 16 {
            crate::debug!("GPU: channel {} CLEAR_BUFFERS {:#x} rt{} {:x?}", ch, v, idx, &regs[RT + idx * RT_STRIDE..RT + idx * RT_STRIDE + 8]);
        }
        if rt.va == 0 || rt.width == 0 || rt.height == 0 || rt.format == 0 {
            return Action::None;
        }
        let rgba = [0, 1, 2, 3].map(|i| f32::from_bits(regs[CLEAR_COLOR + i]));
        let pattern = pack_color(rt.format, rgba);
        if self.last_rt.map(|l| l.0) != Some(rt) {
            crate::info!(
                "GPU: render target {:#x} {}x{} format {:#x} tile {:#x}, clear to {:?}",
                rt.va, rt.width, rt.height, rt.format, rt.tile_mode, rgba
            );
        }
        self.last_rt = Some((rt, inst));
        if self.filled.get(&rt.va) == Some(&pattern) {
            return Action::None;
        }
        self.filled.insert(rt.va, pattern.clone());
        Action::Fill { va: rt.va, size: rt.size(), pattern }
    }

    /// The class bound to a subchannel; without SET_OBJECT, NVN's fixed
    /// assignment (0 3D, 1 compute, 2 inline-to-memory, 3 2D, 4 DMA copy).
    pub fn class_of(&self, ch: u32, sub: u32) -> u32 {
        self.class.get(&(ch, sub)).copied().unwrap_or(match sub {
            0 => MAXWELL_3D,
            1 => 0xb1c0,
            2 => 0xa140,
            3 => 0x902d,
            4 => 0xb0b5,
            _ => 0,
        })
    }

    /// Forget cached fills (memory was drawn to or written otherwise).
    pub fn invalidate(&mut self) {
        self.filled.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_linear_first_gob() {
        // Byte 0..15 of row 0, then row 1 at 16, row 2 at 64.
        assert_eq!(block_linear_offset(0, 0, 20, 16), 0);
        assert_eq!(block_linear_offset(0, 1, 20, 16), 16);
        assert_eq!(block_linear_offset(0, 2, 20, 16), 64);
        assert_eq!(block_linear_offset(16, 0, 20, 16), 32);
        assert_eq!(block_linear_offset(32, 0, 20, 16), 256);
        // Next GOB down within the block, then the next GOB across.
        assert_eq!(block_linear_offset(0, 8, 20, 16), 512);
        assert_eq!(block_linear_offset(64, 0, 20, 16), 16 * 512);
    }

    #[test]
    fn clear_reports_a_fill() {
        let mut e = Engines::default();
        e.method(0, 0, 0, 0, MAXWELL_3D);
        for (k, v) in [(0u32, 0x5u32), (1, 0x1d_0000), (2, 1280), (3, 720), (4, 0xd5), (5, 0x40)] {
            e.method(0, 0, 0, (RT + k as usize) as u32, v);
        }
        for (i, c) in [0.0f32, 0.5, 1.0, 1.0].iter().enumerate() {
            e.method(0, 0, 0, (CLEAR_COLOR + i) as u32, c.to_bits());
        }
        match e.method(0, 0, 0, CLEAR_BUFFERS as u32, 0x3c) {
            Action::Fill { va, size, pattern } => {
                assert_eq!(va, 0x5_001d_0000);
                assert_eq!(size, 1280 * 4 * 768);
                assert_eq!(pattern, vec![0, 128, 255, 255]);
            }
            Action::None => panic!("no fill"),
        }
        // The same clear again is skipped.
        assert!(matches!(e.method(0, 0, 0, CLEAR_BUFFERS as u32, 0x3c), Action::None));
    }
}
