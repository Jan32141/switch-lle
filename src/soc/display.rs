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
/// DC_WIN_PRESCALED_SIZE: [14:0] bytes per source line, [28:16] lines.
const WIN_PRESCALED_SIZE: u32 = 0x706 * 4;
/// DC_WIN_BLEND_LAYER_CONTROL: [7:0] layer depth (255 = bottom), [24]
/// blend bypass (opaque).
const WIN_BLEND_LAYER_CONTROL: u32 = 0x716 * 4;
/// DC_WIN_BLEND_MATCH_SELECT: the blend factors, [2:0] source colour, [6:4]
/// destination colour (as Linux' tegra DRM driver names them).
const WIN_BLEND_MATCH_SELECT: u32 = 0x717 * 4;
/// DC_WINBUF_SURFACE_KIND: [1:0] 0 pitch, 2 block linear; [6:4] log2 GOBs
/// per block.
const WINBUF_SURFACE_KIND: u32 = 0x80b * 4;
/// WIN_OPTIONS [4]: scan column (the source is read column by column: the
/// 90 degree rotation for the Switch's portrait-mounted panel).
const WIN_OPTIONS_SCAN_COLUMN: u32 = 1 << 4;
/// WIN_OPTIONS [0] H_DIRECTION, [2] V_DIRECTION: scan the source backwards
/// along a line / across lines. With column scanning a line runs down a
/// source column; on the Switch's panel H mirrors the landscape picture
/// left-right and V top-bottom (seen with DevMenu).
const WIN_OPTIONS_H_DIRECTION: u32 = 1 << 0;
const WIN_OPTIONS_V_DIRECTION: u32 = 1 << 2;
const WIN_OPTIONS_DIRECTIONS: u32 = WIN_OPTIONS_H_DIRECTION | WIN_OPTIONS_V_DIRECTION;

pub struct Display {
    regs: RegFile,
    win: [RegFile; NUM_WINDOWS],
    /// Syncpoint increments requested and not yet passed to host1x.
    pub syncpt_incrs: Vec<usize>,
    /// Window update syncpoints that fire at the next vertical blank.
    pending_incrs: Vec<usize>,
    /// Framebuffer address writes so far: each is a new frame handed to
    /// the display (the window shows frames as they come).
    pub flips: u64,
    /// Direction bits of the first column-scanned frame (the boot logo,
    /// which is upright on the panel): the orientation the window shows as
    /// is. Frames with other bits are mirrored relative to it.
    upright_dirs: Option<u32>,
    last_dirs: u32,
}

#[derive(Debug, Clone, Copy)]
pub struct FbInfo {
    pub addr: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub depth: u32,
    /// Block linear: GOBs per block (else pitch).
    pub block_height: Option<u32>,
    /// Read column by column (the source is the landscape picture).
    pub scan_column: bool,
    /// Source size in pixels (columns, rows), before scaling.
    pub src_w: u32,
    pub src_h: u32,
    /// Layer depth (255 = bottom) and whether blending is bypassed.
    pub layer_depth: u32,
    pub opaque: bool,
    /// Mirror the landscape picture left-right / top-bottom.
    pub flip_x: bool,
    pub flip_y: bool,
    /// The blender: constant alphas K1, K2 (0..255) and the factors
    /// (DC_WIN_BLEND_MATCH_SELECT; 0 = never programmed: blend by alpha).
    pub k1: u32,
    pub k2: u32,
    pub blend_select: u32,
    /// Window position on the panel (pixel in a line, line).
    pub pos_x: u32,
    pub pos_y: u32,
    /// The panel's active area (pixels per line, lines); 0 when unknown.
    pub panel_w: u32,
    pub panel_h: u32,
}

impl FbInfo {
    /// Byte offset of source pixel (x, y).
    pub fn offset(&self, x: u32, y: u32) -> u64 {
        let xb = x * self.bytes_per_pixel();
        match self.block_height {
            Some(bh) => super::maxwell3d::block_linear_offset(xb, y, self.stride.div_ceil(64), bh),
            None => y as u64 * self.stride as u64 + xb as u64,
        }
    }

    /// Bytes the source occupies.
    pub fn source_size(&self) -> u64 {
        match self.block_height {
            Some(bh) => self.stride.div_ceil(64) as u64 * 512 * bh as u64 * self.src_h.div_ceil(8 * bh) as u64,
            None => self.stride as u64 * self.src_h as u64,
        }
    }

    /// Bytes per pixel of the colour depth: 16-bit formats (4..=7,
    /// 27..=34) or 32-bit ones.
    pub fn bytes_per_pixel(&self) -> u32 {
        depth_bytes(self.depth)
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
            // The Tegra 124+ formats, as packed little-endian words (DRM
            // names): 27 ABGR4444, 28 ABGR1555, 29 BGRA5551, 30 XRGB1555,
            // 31 RGBX5551, 32 XBGR1555, 33 BGRX5551, 34 BGR565.
            27 => [scale(w & 15, 4), scale(w >> 4 & 15, 4), scale(w >> 8 & 15, 4), scale(w >> 12, 4)],
            28 => [scale(w & 31, 5), scale(w >> 5 & 31, 5), scale(w >> 10 & 31, 5), if w >> 15 != 0 { 255 } else { 0 }],
            29 => [scale(w >> 1 & 31, 5), scale(w >> 6 & 31, 5), scale(w >> 11, 5), if w & 1 != 0 { 255 } else { 0 }],
            30 => [scale(w >> 10 & 31, 5), scale(w >> 5 & 31, 5), scale(w & 31, 5), 255],
            31 => [scale(w >> 11, 5), scale(w >> 6 & 31, 5), scale(w >> 1 & 31, 5), 255],
            32 => [scale(w & 31, 5), scale(w >> 5 & 31, 5), scale(w >> 10 & 31, 5), 255],
            33 => [scale(w >> 1 & 31, 5), scale(w >> 6 & 31, 5), scale(w >> 11, 5), 255],
            34 => [scale(w & 31, 5), scale(w >> 5 & 63, 6), scale(w >> 11, 5), 255],
            // 35 BGRA8888 / 36 RGBA8888 (alpha in the low byte), 37
            // XRGB8888, 38 XBGR8888.
            35 => [p[1], p[2], p[3], p[0]],
            36 => [p[3], p[2], p[1], p[0]],
            37 => [p[2], p[1], p[0], 255],
            13 => [p[0], p[1], p[2], p[3]],
            38 => [p[0], p[1], p[2], 255],
            _ => [p[2], p[1], p[0], p[3]],
        }
    }
}

/// Bytes per pixel of DC colour depth `d`.
fn depth_bytes(d: u32) -> u32 {
    if (4..=7).contains(&d) || (27..=34).contains(&d) { 2 } else { 4 }
}

/// DC_DISP_DISP_ACTIVE: [12:0] pixels per line, [28:16] lines.
const DISP_ACTIVE: u32 = 0x40e * 4;

impl Display {
    pub fn new() -> Display {
        Display { regs: RegFile::default(), win: Default::default(), syncpt_incrs: Vec::new(), pending_incrs: Vec::new(), flips: 0, upright_dirs: None, last_dirs: 0 }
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
        // Address 0 is a buffer like any other (an application's first
        // buffer can sit at IOVA 0); only a window without a size has none.
        if width == 0 || height == 0 || addr == 0 && !self.window_enabled(w) {
            return None;
        }
        let depth = r.get(WIN_COLOR_DEPTH) & 0x7f;
        let bpp = depth_bytes(depth);
        let stride = match r.get(WIN_LINE_STRIDE) & 0xffff {
            0 => width * bpp,
            s => s,
        };
        let kind = r.get(WINBUF_SURFACE_KIND);
        let block_height = (kind & 3 == 2).then(|| 1 << ((kind >> 4) & 7));
        let scan_column = r.get(WIN_OPTIONS) & WIN_OPTIONS_SCAN_COLUMN != 0;
        let pre = r.get(WIN_PRESCALED_SIZE);
        let (pre_px, pre_lines) = ((pre & 0x7fff) / bpp, (pre >> 16) & 0x1fff);
        let (src_w, src_h) = match (pre_px, pre_lines) {
            (0, _) | (_, 0) => (width, height),
            // Scanning columns, a line of the window is a source column.
            _ if scan_column => (pre_lines, pre_px),
            _ => (pre_px, pre_lines),
        };
        let blend = r.get(WIN_BLEND_LAYER_CONTROL);
        let mirror = if scan_column { (r.get(WIN_OPTIONS) ^ self.upright_dirs.unwrap_or(0)) & WIN_OPTIONS_DIRECTIONS } else { 0 };
        Some(FbInfo {
            addr,
            width,
            height,
            stride,
            depth,
            block_height,
            scan_column,
            src_w,
            src_h,
            layer_depth: blend & 0xff,
            opaque: blend & (1 << 24) != 0,
            k1: (blend >> 8) & 0xff,
            k2: (blend >> 16) & 0xff,
            blend_select: r.get(WIN_BLEND_MATCH_SELECT),
            flip_x: mirror & WIN_OPTIONS_H_DIRECTION != 0,
            flip_y: mirror & WIN_OPTIONS_V_DIRECTION != 0,
            pos_x: r.get(WIN_POSITION) & 0x1fff,
            pos_y: (r.get(WIN_POSITION) >> 16) & 0x1fff,
            panel_w: self.regs.get(DISP_ACTIVE) & 0x1fff,
            panel_h: (self.regs.get(DISP_ACTIVE) >> 16) & 0x1fff,
        })
    }

    /// Is Horizon's compositor scanning out (an enabled column-scanned
    /// window)?
    pub fn composited(&self) -> bool {
        (0..NUM_WINDOWS).any(|w| self.window_enabled(w) && self.win[w].get(WIN_OPTIONS) & WIN_OPTIONS_SCAN_COLUMN != 0)
    }

    /// Window `w`'s non-zero registers (word index, value), for logs.
    pub fn window_regs(&self, w: usize) -> Vec<(u32, u32)> {
        (WIN_FIRST / 4..=WIN_LAST / 4).map(|i| (i, self.win[w].get(i * 4))).filter(|&(_, v)| v != 0).collect()
    }

    pub fn window_enabled(&self, w: usize) -> bool {
        self.win[w].get(WIN_OPTIONS) & WIN_OPTIONS_ENABLE != 0
    }

    /// Horizon's full-screen layers and their pixels, read now, to be
    /// composed elsewhere (`compose_layers`, e.g. on another thread). None
    /// unless every layer is of that kind.
    pub fn capture_layers(&self, read: impl Fn(u64, &mut [u8])) -> Option<Vec<(FbInfo, Vec<u8>)>> {
        let wins: Vec<FbInfo> = (0..NUM_WINDOWS).filter(|&w| self.window_enabled(w)).filter_map(|w| self.framebuffer(w)).collect();
        if wins.is_empty() || !wins.iter().any(|f| f.scan_column) {
            return None;
        }
        // Each new combination of layers and their blend settings, once.
        static SEEN: std::sync::Mutex<Option<std::collections::HashSet<Vec<(u32, u32, u32, u32, bool)>>>> = std::sync::Mutex::new(None);
        let key: Vec<(u32, u32, u32, u32, bool)> = wins.iter().map(|f| (f.layer_depth, f.k1, f.k2, f.blend_select, f.opaque)).collect();
        if SEEN.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(Default::default).insert(key) {
            let d: Vec<String> = wins
                .iter()
                .map(|f| format!("[{:#x} depth {} K1 {} K2 {} select {:#x}{}]", f.addr, f.layer_depth, f.k1, f.k2, f.blend_select, if f.opaque { " bypass" } else { "" }))
                .collect();
            crate::info!("DC: layers {}", d.join(" "));
        }
        Some(
            wins.into_iter()
                .map(|fb| {
                    let mut src = vec![0u8; fb.source_size() as usize];
                    read(fb.addr, &mut src);
                    (fb, src)
                })
                .collect(),
        )
    }

    /// The landscape picture of layers from `capture_layers`.
    pub fn compose_layers(layers: &[(FbInfo, Vec<u8>)]) -> (u32, u32, Vec<u8>) {
        let read = |addr: u64, out: &mut [u8]| {
            if let Some((_, src)) = layers.iter().find(|(f, s)| f.addr == addr && s.len() == out.len()) {
                out.copy_from_slice(src);
            }
        };
        Self::composite_landscape(layers.iter().map(|l| l.0).collect(), read)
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
        if wins.iter().any(|(fb, _, _)| fb.scan_column) {
            return Some(Self::composite_landscape(wins.into_iter().map(|w| w.0).collect(), read));
        }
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

impl Display {
    /// Horizon's layout: windows scanned by column from landscape buffers.
    /// Compose the buffers as the landscape picture the user sees, bottom
    /// layer first, each scaled into its window's place on the panel (a
    /// panel line is a screen column).
    fn composite_landscape(mut wins: Vec<FbInfo>, read: impl Fn(u64, &mut [u8])) -> (u32, u32, Vec<u8>) {
        // A scanned line is a source column: the screen is (lines, pixels),
        // the panel's whole active area when known (a small window, such
        // as an error dialog, sits in its place on it).
        // Unknown: the Switch's 720x1280 panel when a window is smaller.
        let panel = wins.iter().find(|f| f.panel_w != 0 && f.panel_h != 0).map(|f| (f.panel_h, f.panel_w)).or_else(|| wins.iter().any(|f| f.pos_x + f.pos_y != 0 && f.pos_x + f.width <= 720 && f.pos_y + f.height <= 1280).then_some((1280, 720)));
        let w = wins.iter().map(|f| f.pos_y + f.height).max().unwrap_or(0).max(panel.map_or(0, |p| p.0));
        let h = wins.iter().map(|f| f.pos_x + f.width).max().unwrap_or(0).max(panel.map_or(0, |p| p.1));
        wins.sort_by_key(|f| std::cmp::Reverse(f.layer_depth));
        let mut img = vec![0u8; (w * h * 3) as usize];
        for (i, fb) in wins.iter().enumerate() {
            let mut src = vec![0u8; fb.source_size() as usize];
            read(fb.addr, &mut src);
            let bpp = fb.bytes_per_pixel() as usize;
            // Programmed factors: the constant alpha K1 can hide a whole
            // layer (an applet behind the running application).
            let factors = (!fb.opaque && fb.blend_select != 0).then(|| (fb.blend_select & 7, (fb.blend_select >> 4) & 7));
            let opaque = fb.opaque || (i == 0 && factors.is_none());
            if factors.is_some_and(|(s, _)| s == 0 || matches!(s, 2..=6) && fb.k1 == 0) {
                // Contributes nothing (src factor zero).
                continue;
            }
            // The source offset is a column part plus a row part (in both
            // layouts): look both up instead of computing per pixel.
            let (lw, lh) = (fb.height.min(w - fb.pos_y), fb.width.min(h - fb.pos_x));
            let cols: Vec<usize> = (0..lw)
                .map(|x| {
                    let sx = (x as u64 * fb.src_w as u64 / fb.height as u64) as u32;
                    fb.offset(if fb.flip_x { fb.src_w - 1 - sx } else { sx }, 0) as usize
                })
                .collect();
            for ly in 0..lh {
                let sy = (ly as u64 * fb.src_h as u64 / fb.width as u64) as u32;
                let sy = if fb.flip_y { fb.src_h - 1 - sy } else { sy };
                let row = fb.offset(0, sy) as usize;
                let y = ly + fb.pos_x;
                let line = &mut img[((y * w + fb.pos_y) * 3) as usize..((y + 1) * w * 3) as usize];
                for (x, &c) in cols.iter().enumerate() {
                    let o = row + c;
                    let Some(p) = src.get(o..o + bpp) else { continue };
                    let d = &mut line[x * 3..x * 3 + 3];
                    if opaque && fb.depth == 13 {
                        d.copy_from_slice(&p[..3]);
                        continue;
                    }
                    let [r, g, b, a] = fb.pixel(p, 0);
                    if let Some((sf, df)) = factors {
                        // Factors in 1/255: K1 x source alpha and the like
                        // (destination alpha taken as one).
                        let (k1, k2, a) = (fb.k1, fb.k2, a as u32);
                        let s = match sf {
                            1 => 255,
                            2 | 3 => k1,
                            5 => k1 * a / 255,
                            4 | 6 => 255 - k1 * a / 255,
                            _ => 0,
                        };
                        let dd = match df {
                            0 => 0,
                            1 => 255,
                            2 | 4 => k1,
                            3 => k2,
                            5 | 7 => 255 - k1,
                            6 => 255 - k1 * a / 255,
                            _ => 255 - s,
                        };
                        for (k, v) in [r, g, b].into_iter().enumerate() {
                            d[k] = ((v as u32 * s + d[k] as u32 * dd) / 255).min(255) as u8;
                        }
                        continue;
                    }
                    let a = if opaque { 255 } else { a as u32 };
                    if a == 0 {
                        continue;
                    }
                    for (k, v) in [r, g, b].into_iter().enumerate() {
                        d[k] = ((v as u32 * a + d[k] as u32 * (255 - a)) / 255) as u8;
                    }
                }
            }
        }
        (w, h, img)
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
            if off == WIN_OPTIONS && (self.win[w].get(WIN_OPTIONS) ^ val) & WIN_OPTIONS_ENABLE != 0 {
                crate::info!("DC: window {} {}", (b'A' + w as u8) as char, if val & WIN_OPTIONS_ENABLE != 0 { "on" } else { "off" });
            }
            self.win[w].set(off, val);
            if off == WINBUF_START_ADDR || off == WIN_OPTIONS {
                let opts = self.win[w].get(WIN_OPTIONS);
                if opts & (WIN_OPTIONS_ENABLE | WIN_OPTIONS_SCAN_COLUMN) == WIN_OPTIONS_ENABLE | WIN_OPTIONS_SCAN_COLUMN && self.win[w].get(WINBUF_START_ADDR) != 0 {
                    let dirs = opts & WIN_OPTIONS_DIRECTIONS;
                    match self.upright_dirs {
                        None => {
                            self.upright_dirs = Some(dirs);
                            crate::info!("DC: window {} scans by column, direction bits {:#x} taken as upright", (b'A' + w as u8) as char, dirs);
                        }
                        Some(u) if dirs != self.last_dirs => crate::info!("DC: window {} direction bits now {:#x} (upright {:#x})", (b'A' + w as u8) as char, dirs, u),
                        _ => {}
                    }
                    self.last_dirs = dirs;
                }
            }
            if off == WINBUF_START_ADDR {
                self.flips += 1;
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
    fn mirrored_windows_compose_flipped() {
        // 2x2 landscape source, top row red, bottom row blue.
        let fb = FbInfo { addr: 0x1000, width: 2, height: 2, stride: 8, depth: 13, block_height: None, scan_column: true, src_w: 2, src_h: 2, layer_depth: 0, opaque: true, flip_x: false, flip_y: false, k1: 255, k2: 0, blend_select: 0, pos_x: 0, pos_y: 0, panel_w: 0, panel_h: 0 };
        let src = [[255u8, 0, 0, 255]; 2].concat().into_iter().chain([[0u8, 0, 255, 255]; 2].concat()).collect::<Vec<u8>>();
        let (_, _, img) = Display::compose_layers(&[(fb, src.clone())]);
        assert_eq!(&img[..3], &[255, 0, 0]);
        let (_, _, img) = Display::compose_layers(&[(FbInfo { flip_y: true, ..fb }, src)]);
        assert_eq!(&img[..3], &[0, 0, 255]);
    }

    #[test]
    fn a_layer_with_k1_zero_is_hidden() {
        // Bottom: red, opaque. Top: black, K1 = 0 with K1 x source alpha /
        // 1 - K1 x source alpha (an applet hidden behind an application).
        let base = FbInfo { addr: 0x1000, width: 2, height: 2, stride: 8, depth: 13, block_height: None, scan_column: true, src_w: 2, src_h: 2, layer_depth: 255, opaque: true, flip_x: false, flip_y: false, k1: 255, k2: 0, blend_select: 0, pos_x: 0, pos_y: 0, panel_w: 0, panel_h: 0 };
        let top = FbInfo { addr: 0x2000, layer_depth: 1, opaque: false, k1: 0, blend_select: 6 << 4 | 5, ..base };
        let red = [[255u8, 0, 0, 255]; 4].concat();
        let black = [[0u8, 0, 0, 255]; 4].concat();
        let (_, _, img) = Display::compose_layers(&[(base, red.clone()), (top, black.clone())]);
        assert_eq!(&img[..3], &[255, 0, 0]);
        // With K1 = 255 the top layer covers it.
        let (_, _, img) = Display::compose_layers(&[(base, red), (FbInfo { k1: 255, ..top }, black)]);
        assert_eq!(&img[..3], &[0, 0, 0]);
    }

    #[test]
    fn a_small_rgba4444_window_sits_in_its_place() {
        // A 4x2 landscape dialog (ABGR4444, opaque red) in a 2x4 window
        // at panel pixel 1, line 2 of a 4x8 panel.
        let fb = FbInfo { addr: 0, width: 2, height: 4, stride: 8, depth: 27, block_height: None, scan_column: true, src_w: 4, src_h: 2, layer_depth: 0, opaque: true, flip_x: false, flip_y: false, k1: 255, k2: 0, blend_select: 0, pos_x: 1, pos_y: 2, panel_w: 4, panel_h: 8 };
        let src = [0x0fu8, 0xf0].repeat(8);
        let (w, h, img) = Display::compose_layers(&[(fb, src)]);
        assert_eq!((w, h), (8, 4));
        let px = |x: u32, y: u32| &img[((y * w + x) * 3) as usize..][..3];
        assert_eq!(px(0, 0), [0, 0, 0]);
        assert_eq!(px(2, 1), [255, 0, 0]);
        assert_eq!(px(5, 2), [255, 0, 0]);
        assert_eq!(px(6, 2), [0, 0, 0]);
        assert_eq!(px(2, 3), [0, 0, 0]);
    }

    #[test]
    fn block_linear_offsets_split_into_column_and_row() {
        let fb = FbInfo { addr: 0, width: 720, height: 1280, stride: 5120, depth: 13, block_height: Some(16), scan_column: true, src_w: 1280, src_h: 720, layer_depth: 255, opaque: true, flip_x: false, flip_y: false, k1: 255, k2: 0, blend_select: 0, pos_x: 0, pos_y: 0, panel_w: 0, panel_h: 0 };
        for (x, y) in [(0, 0), (17, 9), (1279, 719), (640, 130), (63, 127)] {
            assert_eq!(fb.offset(x, y), fb.offset(x, 0) + fb.offset(0, y), "({}, {})", x, y);
        }
    }

    #[test]
    fn sixteen_bit_framebuffers_decode() {
        let fb = FbInfo { addr: 0, width: 2, height: 1, stride: 4, depth: 6, block_height: None, scan_column: false, src_w: 2, src_h: 1, layer_depth: 0, opaque: true, flip_x: false, flip_y: false, k1: 255, k2: 0, blend_select: 0, pos_x: 0, pos_y: 0, panel_w: 0, panel_h: 0 };
        // RGB565: pure red, then pure blue; a third pixel is past the line.
        let line = [0x00, 0xf8, 0x1f, 0x00];
        assert_eq!(fb.pixel(&line, 0), [255, 0, 0, 255]);
        assert_eq!(fb.pixel(&line, 1), [0, 0, 255, 255]);
        assert_eq!(fb.pixel(&line, 2), [0, 0, 0, 255]);
        let fb = FbInfo { depth: 12, stride: 4, ..fb };
        assert_eq!(fb.pixel(&[1, 2, 3, 4], 0), [3, 2, 1, 4]);
    }
}
