//! Display controller (DC) at 0x54200000 (DC A) / 0x54240000 (DC B).
//!
//! Registers are 32-bit words; the TRM lists them by *word* index. Window
//! registers (word 0x700..0x8FF) are banked per window; which bank a CPU
//! access hits is selected by DC_CMD_DISPLAY_WINDOW_HEADER bits 4..6.
//! Enough is modelled to locate and dump the scan-out framebuffer.

use super::{Ctx, Mmio, RegFile};

const CMD_STATE_CONTROL: u32 = 0x041 * 4;
const CMD_DISPLAY_WINDOW_HEADER: u32 = 0x042 * 4;
const WIN_FIRST: u32 = 0x700 * 4;
const WIN_LAST: u32 = 0x8ff * 4;

pub const WIN_COLOR_DEPTH: u32 = 0x703 * 4;
pub const WIN_SIZE: u32 = 0x705 * 4;
pub const WIN_LINE_STRIDE: u32 = 0x70a * 4;
pub const WIN_OPTIONS: u32 = 0x700 * 4;
pub const WINBUF_START_ADDR: u32 = 0x800 * 4;

pub struct Display {
    regs: RegFile,
    win: [RegFile; 3],
}

#[derive(Debug, Clone, Copy)]
pub struct FbInfo {
    pub addr: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub depth: u32,
}

impl Display {
    pub fn new() -> Display {
        Display { regs: RegFile::default(), win: [RegFile::default(), RegFile::default(), RegFile::default()] }
    }

    fn selected(&self) -> usize {
        let h = self.regs.get(CMD_DISPLAY_WINDOW_HEADER);
        (0..3).find(|i| h & (0x10 << i) != 0).unwrap_or(0)
    }

    /// Framebuffer description for window `w` if it is enabled.
    pub fn framebuffer(&self, w: usize) -> Option<FbInfo> {
        let r = &self.win[w];
        let addr = r.get(WINBUF_START_ADDR) as u64;
        let size = r.get(WIN_SIZE);
        let (width, height) = (size & 0x1fff, (size >> 16) & 0x1fff);
        if addr == 0 || width == 0 || height == 0 {
            return None;
        }
        let stride = match r.get(WIN_LINE_STRIDE) & 0xffff {
            0 => width * 4,
            s => s,
        };
        Some(FbInfo { addr, width, height, stride, depth: r.get(WIN_COLOR_DEPTH) & 0x7f })
    }
}

impl Default for Display {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Display {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        if (WIN_FIRST..=WIN_LAST).contains(&off) {
            let w = self.selected();
            self.win[w].set(off, val);
            if off == WINBUF_START_ADDR {
                crate::debug!("DC: window {} framebuffer at {:#x}", (b'A' + w as u8) as char, val);
            }
        } else {
            self.regs.set(off, val);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if (WIN_FIRST..=WIN_LAST).contains(&off) {
            self.win[self.selected()].get(off)
        } else if off == CMD_STATE_CONTROL {
            // ACT_REQ / UPDATE bits complete immediately.
            0
        } else {
            self.regs.get(off)
        }
    }
}

/// Convert a framebuffer in memory to a binary PPM image.
pub fn framebuffer_to_ppm(fb: &FbInfo, read: impl Fn(u64, &mut [u8])) -> Vec<u8> {
    let mut out = format!("P6\n{} {}\n255\n", fb.width, fb.height).into_bytes();
    let mut line = vec![0u8; fb.stride as usize];
    for y in 0..fb.height {
        read(fb.addr + y as u64 * fb.stride as u64, &mut line);
        for x in 0..fb.width as usize {
            let p = &line[x * 4..x * 4 + 4];
            // Depth 12 = B8G8R8A8 in memory order (A8R8G8B8 little-endian
            // word); 13 = R8G8B8A8.
            if fb.depth == 13 {
                out.extend_from_slice(&[p[0], p[1], p[2]]);
            } else {
                out.extend_from_slice(&[p[2], p[1], p[0]]);
            }
        }
    }
    out
}
