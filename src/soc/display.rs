//! Display controller (DC) at 0x54200000 (DC A) / 0x54240000 (DC B).
//!
//! Registers are 32-bit words; the TRM lists them by *word* index. Window
//! registers (word 0x700..0x8FF) are banked per window; which bank a CPU
//! access hits is selected by DC_CMD_DISPLAY_WINDOW_HEADER bits 4..7
//! (windows A, B, C and D). Enough is modelled to locate the scan-out
//! windows and composite them into a screenshot.

use super::{Ctx, Mmio, RegFile};

/// DC_CMD_GENERAL_INCR_SYNCPT: [15:8] condition, [7:0] host1x syncpoint.
/// Every condition (register write safe, frame done, ...) has been met by
/// the time the write lands, so the increment is immediate.
const CMD_GENERAL_INCR_SYNCPT: u32 = 0x000;
/// DC_CMD_WIN_A/B/C_INCR_SYNCPT: [15:8] condition, [7:0] syncpoint, for a
/// window's update. The driver hands these out as flip-completion fences:
/// any condition but 0 (immediate) is met once the update has been latched,
/// i.e. at the next vertical blank.
const CMD_WIN_INCR_SYNCPT: [u32; 3] = [0x008 * 4, 0x010 * 4, 0x018 * 4];
/// DC_CMD_CONT_SYNCPT_VSYNC: [8] enable, [7:0] syncpoint incremented at
/// every vertical blank.
const CMD_CONT_SYNCPT_VSYNC: u32 = 0x028 * 4;
const CMD_STATE_CONTROL: u32 = 0x041 * 4;
/// DC_CMD_INT_STATUS (write 1 to clear), INT_MASK, INT_ENABLE: [1] frame
/// end, [2] vertical blank. The driver learns from these when a flip has
/// been latched and completes its fences.
const CMD_INT_STATUS: u32 = 0x037 * 4;
const CMD_INT_ENABLE: u32 = 0x039 * 4;
const INT_FRAME_END: u32 = 1 << 1;
const INT_VBLANK: u32 = 1 << 2;
/// Tegra interrupt numbers of DC A and DC B.
pub const DC_IRQS: [usize; 2] = [73, 74];
const CMD_DISPLAY_WINDOW_HEADER: u32 = 0x042 * 4;
const WIN_FIRST: u32 = 0x700 * 4;
const WIN_LAST: u32 = 0x8ff * 4;

pub const WIN_COLOR_DEPTH: u32 = 0x703 * 4;
pub const WIN_SIZE: u32 = 0x705 * 4;
pub const WIN_LINE_STRIDE: u32 = 0x70a * 4;
pub const WIN_OPTIONS: u32 = 0x700 * 4;
pub const WIN_POSITION: u32 = 0x704 * 4;
const WIN_OPTIONS_ENABLE: u32 = 1 << 30;
pub const NUM_WINDOWS: usize = 4;
pub const WINBUF_START_ADDR: u32 = 0x800 * 4;

pub struct Display {
    regs: RegFile,
    win: [RegFile; NUM_WINDOWS],
    /// Syncpoint increments requested and not yet passed to host1x.
    pub syncpt_incrs: Vec<usize>,
    /// Window update syncpoints that fire at the next vertical blank.
    pending_incrs: Vec<usize>,
}

#[derive(Debug, Clone, Copy)]
pub struct FbInfo {
    pub addr: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub depth: u32,
}

impl FbInfo {
    /// Bytes per pixel of the colour depth: 16-bit formats (4..=7) or
    /// 32-bit ones.
    pub fn bytes_per_pixel(&self) -> u32 {
        if (4..=7).contains(&self.depth) { 2 } else { 4 }
    }

    /// Pixel `x` of a line as (r, g, b, a). Depths as the Linux Tegra DC
    /// driver maps them: 4 = ARGB4444, 5 = ARGB1555, 6 = RGB565, 7 =
    /// RGBA5551 (16-bit words); 12 = B8G8R8A8 in memory order, 13 =
    /// R8G8B8A8. Past the line's end reads as black.
    pub fn pixel(&self, line: &[u8], x: u32) -> [u8; 4] {
        let bpp = self.bytes_per_pixel() as usize;
        let o = x as usize * bpp;
        let Some(p) = line.get(o..o + bpp) else { return [0, 0, 0, 255] };
        let w = u16::from_le_bytes([p[0], p.get(1).copied().unwrap_or(0)]) as u32;
        let scale = |v: u32, bits: u32| (v * 255 / ((1 << bits) - 1)) as u8;
        match self.depth {
            4 => [scale(w >> 8 & 15, 4), scale(w >> 4 & 15, 4), scale(w & 15, 4), scale(w >> 12, 4)],
            5 => [scale(w >> 10 & 31, 5), scale(w >> 5 & 31, 5), scale(w & 31, 5), if w >> 15 != 0 { 255 } else { 0 }],
            6 => [scale(w >> 11, 5), scale(w >> 5 & 63, 6), scale(w & 31, 5), 255],
            7 => [scale(w >> 11, 5), scale(w >> 6 & 31, 5), scale(w >> 1 & 31, 5), if w & 1 != 0 { 255 } else { 0 }],
            13 => [p[0], p[1], p[2], p[3]],
            _ => [p[2], p[1], p[0], p[3]],
        }
    }
}

impl Display {
    pub fn new() -> Display {
        Display { regs: RegFile::default(), win: Default::default(), syncpt_incrs: Vec::new(), pending_incrs: Vec::new() }
    }

    /// A frame has been scanned out: raise frame end and vertical blank.
    pub fn frame(&mut self) {
        let v = self.regs.get(CMD_INT_STATUS) | INT_FRAME_END | INT_VBLANK;
        self.regs.set(CMD_INT_STATUS, v);
        // Window updates requested since the last frame are now latched.
        self.syncpt_incrs.append(&mut self.pending_incrs);
    }

    /// The controller's interrupt output.
    pub fn interrupt_line(&self) -> bool {
        self.regs.get(CMD_INT_STATUS) & self.regs.get(CMD_INT_ENABLE) != 0
    }

    /// The syncpoint to increment at vertical blank, when enabled.
    pub fn vsync_syncpt(&self) -> Option<usize> {
        let v = self.regs.get(CMD_CONT_SYNCPT_VSYNC);
        (v & (1 << 8) != 0).then_some((v & 0xff) as usize)
    }

    fn selected(&self) -> usize {
        let h = self.regs.get(CMD_DISPLAY_WINDOW_HEADER);
        (0..NUM_WINDOWS).find(|i| h & (0x10 << i) != 0).unwrap_or(0)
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
        let depth = r.get(WIN_COLOR_DEPTH) & 0x7f;
        let stride = match r.get(WIN_LINE_STRIDE) & 0xffff {
            0 => width * if (4..=7).contains(&depth) { 2 } else { 4 },
            s => s,
        };
        Some(FbInfo { addr, width, height, stride, depth })
    }

    /// Window `w`'s non-zero registers (word index, value), for logs.
    pub fn window_regs(&self, w: usize) -> Vec<(u32, u32)> {
        (WIN_FIRST / 4..=WIN_LAST / 4).map(|i| (i, self.win[w].get(i * 4))).filter(|&(_, v)| v != 0).collect()
    }

    pub fn window_enabled(&self, w: usize) -> bool {
        self.win[w].get(WIN_OPTIONS) & WIN_OPTIONS_ENABLE != 0
    }

    /// Composite all enabled windows (A at the bottom, D on top, alpha
    /// blended) into an RGB image of the size of the largest extent.
    pub fn composite(&self, read: impl Fn(u64, &mut [u8])) -> Option<(u32, u32, Vec<u8>)> {
        let wins: Vec<(FbInfo, u32, u32)> = (0..NUM_WINDOWS)
            .filter(|&w| self.window_enabled(w))
            .filter_map(|w| {
                let pos = self.win[w].get(WIN_POSITION);
                self.framebuffer(w).map(|fb| (fb, pos & 0x1fff, (pos >> 16) & 0x1fff))
            })
            .collect();
        let width = wins.iter().map(|(f, x, _)| f.width + x).max()?;
        let height = wins.iter().map(|(f, _, y)| f.height + y).max()?;
        let mut img = vec![0u8; (width * height * 3) as usize];
        for (i, (fb, px, py)) in wins.iter().enumerate() {
            let mut line = vec![0u8; fb.stride as usize];
            for y in 0..fb.height {
                read(fb.addr + y as u64 * fb.stride as u64, &mut line);
                for x in 0..fb.width {
                    let [r, g, b, a] = fb.pixel(&line, x);
                    // The bottom window is opaque; others blend by alpha.
                    let a = if i == 0 { 255 } else { a as u32 };
                    let o = (((y + py) * width + x + px) * 3) as usize;
                    for (c, v) in [r, g, b].into_iter().enumerate() {
                        img[o + c] = ((v as u32 * a + img[o + c] as u32 * (255 - a)) / 255) as u8;
                    }
                }
            }
        }
        Some((width, height, img))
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
            if off < 0x30 * 4 && std::env::var_os("SL_HOST1X_LOG").is_some() {
                crate::info!("display: reg {:#05x} <- {:#x}", off / 4, val);
            }
            if off == CMD_GENERAL_INCR_SYNCPT || off == CMD_CONT_SYNCPT_VSYNC {
                crate::debug!("display: {} <- {:#x}", if off == 0 { "GENERAL_INCR_SYNCPT" } else { "CONT_SYNCPT_VSYNC" }, val);
            }
            if off == CMD_GENERAL_INCR_SYNCPT {
                self.syncpt_incrs.push((val & 0xff) as usize);
            }
            if CMD_WIN_INCR_SYNCPT.contains(&off) {
                if (val >> 8) & 0xff == 0 {
                    self.syncpt_incrs.push((val & 0xff) as usize);
                } else {
                    self.pending_incrs.push((val & 0xff) as usize);
                }
            }
            if (0x37 * 4..=0x3b * 4).contains(&off) && off != CMD_INT_STATUS {
                crate::debug!("DC: int reg {:#x} <- {:#x}", off / 4, val);
            }
            if off == CMD_INT_STATUS {
                let v = self.regs.get(off) & !val;
                self.regs.set(off, v);
                return;
            }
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
        for x in 0..fb.width {
            out.extend_from_slice(&fb.pixel(&line, x)[..3]);
        }
    }
    out
}

#[cfg(test)]
mod pixel_tests {
    use super::*;

    #[test]
    fn sixteen_bit_framebuffers_decode() {
        let fb = FbInfo { addr: 0, width: 2, height: 1, stride: 4, depth: 6 };
        // RGB565: pure red, then pure blue; a third pixel is past the line.
        let line = [0x00, 0xf8, 0x1f, 0x00];
        assert_eq!(fb.pixel(&line, 0), [255, 0, 0, 255]);
        assert_eq!(fb.pixel(&line, 1), [0, 0, 255, 255]);
        assert_eq!(fb.pixel(&line, 2), [0, 0, 0, 255]);
        let fb = FbInfo { depth: 12, stride: 4, ..fb };
        assert_eq!(fb.pixel(&[1, 2, 3, 4], 0), [3, 2, 1, 4]);
    }
}
