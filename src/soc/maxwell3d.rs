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

// Internal state: a fast hasher (SipHash showed in profiles).
type HashMap<K, V> = super::FxMap<K, V>;
type HashSet<K> = std::collections::HashSet<K, std::hash::BuildHasherDefault<super::FxHasher>>;

pub const MAXWELL_3D: u32 = 0xb197;

/// Word offsets of the 3D registers used here.
const RT: usize = 0x200;
const RT_STRIDE: usize = 0x10;
const CLEAR_COLOR: usize = 0x360;
const CLEAR_BUFFERS: usize = 0x674;
/// The front stencil write mask, which also masks stencil clears.
const ZETA_STENCIL_WRITE_MASK: usize = 0x4e7;
/// Draw state (non-indexed vertex range, index buffer range) and the
/// method that starts a draw.
const VB_FIRST: usize = 0x35d;
const VB_COUNT: usize = 0x35e;
const IB_FORMAT: usize = 0x5f6;
const IB_FIRST: usize = 0x5f7;
const IB_COUNT: usize = 0x5f8;
const VERTEX_BEGIN: usize = 0x586;
const VERTEX_END: usize = 0x585;
/// Constant buffer selection, inline updates and per-stage binding.
const CB_SIZE: usize = 0x8e0;
const CB_ADDRESS: usize = 0x8e1;
const CB_POS: usize = 0x8e3;
const CB_DATA: usize = 0x8e4;
const CB_DATA_END: usize = 0x8f3;
const BIND_GROUPS: usize = 0x900;
const BIND_GROUPS_END: usize = 0x927;
/// Macro (MME) upload and binding.
const MACRO_UPLOAD_ADDRESS: usize = 0x45;
const MACRO_UPLOAD_DATA: usize = 0x46;
const MACRO_START_ADDR_BIND: usize = 0x47;
const MACRO_START_ADDR: usize = 0x48;
/// Methods from here on call macro (m - 0xe00) / 2: the even method starts
/// a call with its first parameter, the odd one adds parameters.
const MACRO_CALLS: usize = 0xe00;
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
    if super::zeta::is_depth_format(format) {
        return super::zeta::bytes_per_pixel(format);
    }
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

pub fn f32_to_f16(f: f32) -> u16 {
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

/// A pixel's alpha (0..=255), for the formats `to_rgb` reads.
pub fn alpha(format: u32, p: &[u8]) -> u8 {
    match format {
        0xca if p.len() >= 8 => (f16_to_f32(u16::from_le_bytes([p[6], p[7]])).clamp(0.0, 1.0) * 255.0) as u8,
        0xd1 => (u32::from_le_bytes([p[0], p[1], p[2], p[3]]) >> 30) as u8 * 85,
        _ if p.len() >= 4 => p[3],
        _ => 255,
    }
}

pub fn f16_to_f32(h: u16) -> f32 {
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
    /// Fill `size` bytes at GPU VA `va` with `pattern` repeated.
    Fill { va: u64, size: u64, pattern: Vec<u8> },
    /// Run a draw with this snapshot of the 3D registers and the bound
    /// constant buffers ((stage, slot) -> (GPU VA, size)).
    /// `instance`: the instance ID (instanced draws repeat begin/end).
    Draw { regs: Vec<u32>, cbufs: HashMap<(u32, u32), (u64, u32)>, instance: u32 },
    /// A copy engine transfer.
    Copy(Copy),
    /// A compute grid launch: the compute class registers at LAUNCH.
    Compute { regs: Vec<u32> },
    /// Clear the depth and/or stencil of a zeta buffer (stencil: value and
    /// write mask).
    ClearZeta { rt: RenderTarget, depth: Option<f32>, stencil: Option<(u8, u8)> },
    /// A 2D engine blit.
    Blit(Blit),
}

/// The 2D engine (Fermi 2D, class 902D): surface to surface copies with
/// scaling (NVIDIA's cl_902d).
pub const TWOD: u32 = 0x902d;
const TWOD_DST: usize = 0x200 / 4;
const TWOD_SRC: usize = 0x230 / 4;
/// PIXELS_FROM_MEMORY: destination rectangle, then du/dx, dv/dy and the
/// source origin as 32.32 fixed point (fraction word first); writing the
/// source y origin's integer part starts the blit.
const TWOD_DST_X0: usize = 0x8b0 / 4;
const TWOD_SRC_Y0_INT: usize = 0x8dc / 4;

/// A 2D engine blit: the destination rectangle `dst_rect` (x, y, width,
/// height) of `dst` takes `src` sampled from `src_origin` in steps of
/// `step` (32.32 fixed point), nearest texel.
#[derive(Clone, Copy, Debug)]
pub struct Blit {
    pub src: RenderTarget,
    pub dst: RenderTarget,
    pub dst_rect: (u32, u32, u32, u32),
    pub src_origin: (i64, i64),
    pub step: (i64, i64),
}

impl Blit {
    fn surface(regs: &[u32], base: usize) -> RenderTarget {
        let r = |i: usize| regs[base + i];
        let linear = r(1) & 1 != 0;
        RenderTarget {
            va: (r(8) as u64 & 0xff) << 32 | r(9) as u64,
            // Pitch surfaces: width in bytes (the pitch), as RT does.
            width: if linear { r(5) } else { r(6) },
            height: r(7),
            format: r(0),
            tile_mode: if linear { 1 << 12 } else { r(2) & 0xff },
        }
    }

    fn from_regs(regs: &[u32]) -> Blit {
        let fixed = |i: usize| ((regs[i + 1] as i32 as i64) << 32) | regs[i] as i64;
        let d = TWOD_DST_X0;
        Blit {
            src: Self::surface(regs, TWOD_SRC),
            dst: Self::surface(regs, TWOD_DST),
            dst_rect: (regs[d], regs[d + 1], regs[d + 2], regs[d + 3]),
            step: (fixed(d + 4), fixed(d + 6)),
            src_origin: (fixed(d + 8), fixed(d + 10)),
        }
    }
}

/// The inline-to-memory engine (class A140); the 3D and compute classes
/// have the same methods at the same place (NVIDIA's cl_a140).
pub const INLINE_TO_MEMORY: u32 = 0xa140;
pub const COMPUTE: u32 = 0xb1c0;
const I2M_LINE_LENGTH_IN: usize = 0x180 / 4;
const I2M_LINE_COUNT: usize = 0x184 / 4;
const I2M_OFFSET_OUT_UPPER: usize = 0x188 / 4;
const I2M_PITCH_OUT: usize = 0x190 / 4;
const I2M_DST_BLOCK_SIZE: usize = 0x194 / 4;
const I2M_DST_WIDTH: usize = 0x198 / 4;
const I2M_DST_HEIGHT: usize = 0x19c / 4;
const I2M_DST_ORIGIN_X: usize = 0x1a8 / 4;
const I2M_DST_ORIGIN_Y: usize = 0x1ac / 4;
const I2M_LAUNCH_DMA: usize = 0x1b0 / 4;
const I2M_LOAD_INLINE_DATA: usize = 0x1b4 / 4;

/// The DMA copy engine (class B0B5).
pub const DMA_COPY: u32 = 0xb0b5;
/// Its method words (NVIDIA's cl_b0b5).
const COPY_LAUNCH_DMA: usize = 0x300 / 4;
const COPY_SEMAPHORE_A: usize = 0x240 / 4;
const COPY_OFFSET_IN_UPPER: usize = 0x400 / 4;
const COPY_REMAP_CONST_A: usize = 0x700 / 4;
const COPY_DST_BLOCK_SIZE: usize = 0x70c / 4;
const COPY_SRC_BLOCK_SIZE: usize = 0x728 / 4;

/// One side of a copy: address, and the layout of its surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CopySurface {
    pub va: u64,
    /// Pitch layout: bytes per line. Block linear: none.
    pub pitch: Option<u32>,
    /// Block linear: surface width in bytes, height in lines, block height
    /// in GOBs.
    pub width: u32,
    pub height: u32,
    pub block_height: u32,
}

impl CopySurface {
    /// Offset of byte `x` of line `y`.
    pub fn offset(&self, x: u32, y: u32) -> u64 {
        match self.pitch {
            Some(p) => y as u64 * p as u64 + x as u64,
            None => block_linear_offset(x, y, self.width.div_ceil(64), self.block_height),
        }
    }

    /// Bytes spanned by `lines` lines of `len` bytes from the start.
    pub fn span(&self, len: u32, lines: u32) -> u64 {
        match self.pitch {
            Some(p) => (lines.max(1) - 1) as u64 * p as u64 + len as u64,
            None => {
                let rows = self.height.max(lines);
                self.width.div_ceil(64) as u64 * 512 * self.block_height as u64 * rows.div_ceil(8 * self.block_height) as u64
            }
        }
    }
}

/// A copy engine transfer: `lines` lines of `len` bytes from `src` to `dst`,
/// then an optional semaphore release (GPU VA, payload, four words?).
#[derive(Debug, Clone, PartialEq)]
pub struct Copy {
    pub src: CopySurface,
    pub dst: CopySurface,
    pub len: u32,
    pub lines: u32,
    pub semaphore: Option<(u64, u32, bool)>,
    /// Component remapping (LAUNCH_DMA REMAP_ENABLE): `len` is then in
    /// elements, not bytes.
    pub remap: Option<Remap>,
}

/// The copy engine's component remapping: each destination component takes
/// a source component (0..=3), constant A (4) or B (5), or is left
/// unwritten (6); components are `size` bytes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Remap {
    pub dst: [u8; 4],
    pub size: u32,
    pub src_comps: u32,
    pub dst_comps: u32,
    pub consts: [u32; 2],
}

impl Remap {
    pub fn src_bpp(&self) -> u32 {
        self.size * self.src_comps
    }
    pub fn dst_bpp(&self) -> u32 {
        self.size * self.dst_comps
    }
    /// A plain copy of whole elements (each component from its own place).
    pub fn is_identity(&self) -> bool {
        self.src_comps == self.dst_comps && (0..self.dst_comps as usize).all(|i| self.dst[i] as usize == i)
    }
}

impl Copy {
    /// The transfer LAUNCH_DMA = `launch` starts, from the engine's registers.
    fn from_regs(r: &[u32], launch: u32) -> Copy {
        let addr = |i: usize| (r[i] as u64 & 0xff) << 32 | r[i + 1] as u64;
        let multi_line = launch & (1 << 9) != 0;
        // LINE_LENGTH_IN, LINE_COUNT.
        let (len, lines) = (r[COPY_OFFSET_IN_UPPER + 6], if multi_line { r[COPY_OFFSET_IN_UPPER + 7] } else { 1 });
        // SET_*_BLOCK_SIZE [7:4]: log2 GOBs high; then WIDTH, HEIGHT.
        let surface = |va: u64, pitch_layout: bool, pitch: u32, bs: usize| CopySurface {
            va,
            pitch: (pitch_layout || !multi_line).then_some(pitch),
            width: r[bs + 1],
            height: r[bs + 2],
            block_height: 1 << ((r[bs] >> 4) & 7).min(5),
        };
        let mut src = surface(addr(COPY_OFFSET_IN_UPPER), launch & (1 << 7) != 0, r[COPY_OFFSET_IN_UPPER + 4], COPY_SRC_BLOCK_SIZE);
        let mut dst = surface(addr(COPY_OFFSET_IN_UPPER + 2), launch & (1 << 8) != 0, r[COPY_OFFSET_IN_UPPER + 5], COPY_DST_BLOCK_SIZE);
        // REMAP_ENABLE [10]: SET_REMAP_CONST_A/B, SET_REMAP_COMPONENTS
        // (DST_X..W [14:0] in nibbles, COMPONENT_SIZE [17:16] = bytes - 1,
        // NUM_SRC/DST_COMPONENTS [21:20]/[25:24] = count - 1). Lengths and
        // block-linear widths are then in elements.
        let remap = (launch & (1 << 10) != 0).then(|| {
            let c = r[COPY_REMAP_CONST_A + 2];
            Remap {
                dst: std::array::from_fn(|i| ((c >> (4 * i)) & 7) as u8),
                size: ((c >> 16) & 3) + 1,
                src_comps: ((c >> 20) & 3) + 1,
                dst_comps: ((c >> 24) & 3) + 1,
                consts: [r[COPY_REMAP_CONST_A], r[COPY_REMAP_CONST_A + 1]],
            }
        });
        if let Some(m) = &remap {
            src.width *= m.src_bpp();
            dst.width *= m.dst_bpp();
        }
        // SEMAPHORE_TYPE [4:3]: 1 = release one word, 2 = four words.
        let semaphore = match (launch >> 3) & 3 {
            1 | 2 => Some((addr(COPY_SEMAPHORE_A), r[COPY_SEMAPHORE_A + 2], (launch >> 3) & 3 == 2)),
            _ => None,
        };
        Copy { src, dst, len, lines, semaphore, remap }
    }
}

/// Engine state of all channels' subchannels.
#[derive(Default)]
pub struct Engines {
    /// (channel, subchannel) -> bound class.
    class: HashMap<(u32, u32), u32>,
    /// (channel, subchannel) -> bytes written so far by the running
    /// inline-to-memory transfer.
    i2m_pos: HashMap<(u32, u32), u32>,
    /// (channel, subchannel) -> whether the next draw is indexed: the
    /// later of a VB_COUNT (no) or IB_COUNT (yes) write decides.
    indexed: HashMap<(u32, u32), bool>,
    /// (channel, subchannel) -> engine registers.
    regs: HashMap<(u32, u32), Vec<u32>>,
    /// The render target last drawn to, with its channel's instance block.
    pub last_rt: Option<(RenderTarget, u64)>,
    /// The render target last drawn to (not merely cleared), that is not
    /// an overlay.
    pub last_draw_rt: Option<(RenderTarget, u64)>,
    /// The overlay layer last drawn to: a target last cleared to
    /// transparent (notifications drawn over the screen).
    pub last_overlay_rt: Option<(RenderTarget, u64)>,
    /// An overlay was drawn since the GPU last looked.
    pub overlay_drawn: bool,
    /// Per target address: whether its last clear was transparent.
    clear_transparent: HashMap<u64, bool>,
    /// Last fill per surface address (pattern), to skip repeated clears.
    filled: HashMap<u64, Vec<u8>>,
    /// Current instance ID per channel (VERTEX_BEGIN [27:26]: 0 first,
    /// 1 next, 2 unchanged).
    instance: HashMap<u32, u32>,
    /// Per channel: macro code, macro entry points, upload cursors.
    mme: HashMap<u32, Mme>,
    /// A macro call being collected: (channel, subchannel, macro, params).
    pending_call: Option<(u32, u32, usize, Vec<u32>)>,
    /// Work for the GPU model, drained after each method.
    pub actions: Vec<Action>,
    /// Bound constant buffers: (channel, stage, slot) -> (GPU VA, size).
    cbufs: HashMap<(u32, u32, u32), (u64, u32)>,
}

#[derive(Default)]
struct Mme {
    /// Shared: each macro call runs from it without copying it.
    code: std::sync::Arc<Vec<u32>>,
    entry: Vec<u32>,
    upload: usize,
    bind: usize,
}

impl Engines {
    /// A method write (word offset `m`) to subchannel `sub` of `ch`; work
    /// for the GPU model is queued in `actions`.
    pub fn method(&mut self, ch: u32, inst: u64, sub: u32, m: u32, v: u32) {
        let m = m as usize;
        if m >= MACRO_CALLS && m < NUM_REGS && self.class_of(ch, sub) == MAXWELL_3D {
            let idx = (m - MACRO_CALLS) / 2;
            match &mut self.pending_call {
                Some((c, s, i, params)) if m & 1 == 1 && *c == ch && *s == sub && *i == idx => params.push(v),
                _ => {
                    self.flush(ch, inst);
                    self.pending_call = Some((ch, sub, idx, vec![v]));
                }
            }
            return;
        }
        self.flush(ch, inst);
        self.write(ch, inst, sub, m, v);
    }

    /// Inline-to-memory: LAUNCH_DMA starts a transfer of LINE_COUNT lines
    /// of LINE_LENGTH_IN bytes to OFFSET_OUT; the data follows as
    /// LOAD_INLINE_DATA words.
    fn inline_to_memory(&mut self, ch: u32, sub: u32, m: usize, v: u32) {
        let regs = self.regs.entry((ch, sub)).or_insert_with(|| vec![0; NUM_REGS]);
        if m == I2M_LAUNCH_DMA {
            regs[m] = v;
            self.i2m_pos.insert((ch, sub), 0);
            // COMPLETION_TYPE [5:4] = 2: release a semaphore (not modelled).
            if (v >> 4) & 3 == 2 {
                crate::warn!("GPU: inline-to-memory semaphore release not emulated");
            }
            return;
        }
        let len = regs[I2M_LINE_LENGTH_IN].max(1);
        let lines = regs[I2M_LINE_COUNT].max(1);
        let base = (regs[I2M_OFFSET_OUT_UPPER] as u64 & 0xff) << 32 | regs[I2M_OFFSET_OUT_UPPER + 1] as u64;
        // LAUNCH_DMA bit 0: destination in pitch layout (else block linear).
        let dst = CopySurface {
            va: base,
            pitch: (regs[I2M_LAUNCH_DMA] & 1 != 0).then_some(regs[I2M_PITCH_OUT]),
            width: regs[I2M_DST_WIDTH],
            height: regs[I2M_DST_HEIGHT],
            block_height: 1 << ((regs[I2M_DST_BLOCK_SIZE] >> 4) & 7).min(5),
        };
        let origin = (regs[I2M_DST_ORIGIN_X], regs[I2M_DST_ORIGIN_Y]);
        let pos = self.i2m_pos.entry((ch, sub)).or_insert(0);
        let bytes = v.to_le_bytes();
        for b in bytes {
            let (x, y) = (*pos % len, *pos / len);
            *pos += 1;
            if y >= lines {
                continue;
            }
            // Pitch layout from OFFSET_OUT; block linear at the origin
            // (bytes, lines) inside the surface.
            let at = base
                + match dst.pitch {
                    Some(p) => y as u64 * p as u64 + x as u64,
                    None => dst.offset(x + origin.0, y + origin.1),
                };
            // Consecutive bytes extend one fill.
            match self.actions.last_mut() {
                Some(Action::Fill { va, size, pattern }) if *va + *size == at && pattern.len() as u64 == *size => {
                    pattern.push(b);
                    *size += 1;
                }
                _ => self.actions.push(Action::Fill { va: at, size: 1, pattern: vec![b] }),
            }
        }
    }

    /// Run a collected macro call (at the next other method, or the end of
    /// a pushbuffer).
    pub fn flush(&mut self, ch: u32, inst: u64) {
        let Some((c, sub, idx, params)) = self.pending_call.take() else { return };
        let _ = ch;
        self.run_macro(c, inst, sub, idx, &params);
    }

    fn write(&mut self, ch: u32, inst: u64, sub: u32, m: usize, v: u32) {
        if m == 0 {
            if self.class.insert((ch, sub), v) != Some(v) {
                crate::info!("GPU: channel {} subchannel {} bound to class {:#x}", ch, sub, v);
            }
            return;
        }
        let class = self.class_of(ch, sub);
        let i2m = matches!(class, MAXWELL_3D | COMPUTE | INLINE_TO_MEMORY);
        if i2m && (m == I2M_LAUNCH_DMA || m == I2M_LOAD_INLINE_DATA) {
            self.inline_to_memory(ch, sub, m, v);
            return;
        }
        if class != MAXWELL_3D && class != DMA_COPY && class != COMPUTE && class != TWOD {
            // Methods of engines not emulated yet, once each.
            static SEEN: std::sync::Mutex<Option<HashSet<(u32, usize)>>> = std::sync::Mutex::new(None);
            if SEEN.lock().unwrap().get_or_insert_with(HashSet::default).insert((class, m)) || std::env::var_os("SL_GPU_CLASS_LOG").is_some() {
                crate::info!("GPU: class {:#x} method {:#x} = {:#x} (not emulated)", class, m * 4, v);
            }
        }
        if m >= NUM_REGS {
            return;
        }
        let is_3d = self.class_of(ch, sub) == MAXWELL_3D;
        // SL_GPU_TRACE=<lo>-<hi>: log 3D register writes in a word range.
        static TRACE: std::sync::OnceLock<Option<(usize, usize)>> = std::sync::OnceLock::new();
        if let Some((lo, hi)) = *TRACE.get_or_init(|| {
            let v = std::env::var("SL_GPU_TRACE").ok()?;
            let (a, b) = v.split_once('-')?;
            Some((usize::from_str_radix(a.trim_start_matches("0x"), 16).ok()?, usize::from_str_radix(b.trim_start_matches("0x"), 16).ok()?))
        }) {
            if (lo..=hi).contains(&m) {
                crate::info!("GPU: ch {} sub {} reg {:#x} <- {:#x}", ch, sub, m, v);
            }
        }
        let regs = self.regs.entry((ch, sub)).or_insert_with(|| vec![0; NUM_REGS]);
        regs[m] = v;
        if !is_3d {
            if class == COMPUTE && m == super::compute::LAUNCH {
                self.actions.push(Action::Compute { regs: regs.clone() });
            }
            if class == TWOD && m == TWOD_SRC_Y0_INT {
                let b = Blit::from_regs(regs);
                crate::debug!("GPU: 2D blit {:x?}", b);
                self.actions.push(Action::Blit(b));
            }
            if class == DMA_COPY && m == COPY_LAUNCH_DMA {
                let c = Copy::from_regs(regs, v);
                crate::debug!("GPU: copy {:x?}", c);
                self.actions.push(Action::Copy(c));
            }
            return;
        }
        match m {
            VB_COUNT => {
                self.indexed.insert((ch, sub), false);
            }
            IB_COUNT => {
                self.indexed.insert((ch, sub), true);
            }
            MACRO_UPLOAD_ADDRESS => self.mme.entry(ch).or_default().upload = v as usize,
            MACRO_UPLOAD_DATA => {
                let mme = self.mme.entry(ch).or_default();
                let code = std::sync::Arc::make_mut(&mut mme.code);
                if code.len() <= mme.upload {
                    code.resize(mme.upload + 1, 0);
                }
                code[mme.upload] = v;
                mme.upload += 1;
            }
            MACRO_START_ADDR_BIND => self.mme.entry(ch).or_default().bind = v as usize,
            MACRO_START_ADDR => {
                let mme = self.mme.entry(ch).or_default();
                if mme.entry.len() <= mme.bind {
                    mme.entry.resize(mme.bind + 1, 0);
                }
                mme.entry[mme.bind] = v;
                mme.bind += 1;
            }
            CLEAR_BUFFERS => self.clear(ch, inst, sub, v),
            VERTEX_END => {
                let mut regs = self.regs[&(ch, sub)].clone();
                // A plain draw after an indexed one: the stale index count
                // must not make it indexed.
                if !self.indexed.get(&(ch, sub)).copied().unwrap_or(true) {
                    regs[IB_COUNT] = 0;
                }
                let cbufs = self.cbufs.iter().filter(|(k, _)| k.0 == ch).map(|(k, v)| ((k.1, k.2), *v)).collect();
                // The draw changes surfaces: later clears must not be skipped.
                self.filled.clear();
                let r = &regs[RT..RT + 6];
                let rt = RenderTarget { va: (r[0] as u64 & 0xff) << 32 | r[1] as u64, width: r[2], height: r[3], format: r[4], tile_mode: r[5] };
                if rt.va != 0 && rt.width != 0 {
                    self.last_rt = Some((rt, inst));
                    if self.clear_transparent.get(&rt.va) == Some(&true) {
                        self.last_overlay_rt = Some((rt, inst));
                        self.overlay_drawn = true;
                    } else {
                        self.last_draw_rt = Some((rt, inst));
                    }
                }
                let instance = self.instance.get(&ch).copied().unwrap_or(0);
                self.actions.push(Action::Draw { regs, cbufs, instance });
            }
            CB_DATA..=CB_DATA_END => {
                let regs = self.regs.get_mut(&(ch, sub)).unwrap();
                let va = (regs[CB_ADDRESS] as u64) << 32 | regs[CB_ADDRESS + 1] as u64;
                let pos = regs[CB_POS];
                regs[CB_POS] = pos.wrapping_add(4);
                // Consecutive words extend one upload (a fill whose pattern
                // is the data itself) instead of one fill per word.
                let at = va + pos as u64;
                match self.actions.last_mut() {
                    Some(Action::Fill { va, size, pattern }) if *va + *size == at && pattern.len() as u64 == *size => {
                        pattern.extend_from_slice(&v.to_le_bytes());
                        *size += 4;
                    }
                    _ => self.actions.push(Action::Fill { va: at, size: 4, pattern: v.to_le_bytes().to_vec() }),
                }
            }
            BIND_GROUPS..=BIND_GROUPS_END if (m - BIND_GROUPS) % 8 == 4 => {
                let stage = ((m - BIND_GROUPS) / 8) as u32;
                let slot = (v >> 4) & 0x1f;
                let regs = &self.regs[&(ch, sub)];
                if v & 1 != 0 {
                    let va = (regs[CB_ADDRESS] as u64) << 32 | regs[CB_ADDRESS + 1] as u64;
                    self.cbufs.insert((ch, stage, slot), (va, regs[CB_SIZE]));
                } else {
                    self.cbufs.remove(&(ch, stage, slot));
                }
            }
            VERTEX_BEGIN => {
                let id = self.instance.entry(ch).or_insert(0);
                match (v >> 26) & 3 {
                    0 => *id = 0,
                    1 => *id += 1,
                    _ => {}
                }
                static DRAWS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                let k = DRAWS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if k < 40 || k.is_power_of_two() {
                    let r = &self.regs[&(ch, sub)];
                    crate::info!(
                        "GPU: draw #{} ch {} topology {:#x} vertices {}+{} indices {}+{} (fmt {:#x})",
                        k, ch, v, r[VB_FIRST], r[VB_COUNT], r[IB_FIRST], r[IB_COUNT], r[IB_FORMAT]
                    );
                }
            }
            _ => {}
        }
    }

    fn clear(&mut self, ch: u32, inst: u64, sub: u32, v: u32) {
        let Some(regs) = self.regs.get(&(ch, sub)) else { return };
        // CLEAR_BUFFERS: [0] Z, [1] S, [5:2] RGBA, [9:6] render target.
        if v & 3 != 0 {
            if let Some(zt) = super::zeta::target(regs) {
                let depth = (v & 1 != 0 && super::zeta::has_depth(zt.format)).then(|| f32::from_bits(regs[super::zeta::CLEAR_DEPTH]));
                let stencil = (v & 2 != 0 && super::zeta::has_stencil(zt.format))
                    .then(|| (regs[super::zeta::CLEAR_STENCIL] as u8, regs[ZETA_STENCIL_WRITE_MASK] as u8));
                if depth.is_some() || stencil.is_some() {
                    self.actions.push(Action::ClearZeta { rt: zt, depth, stencil });
                }
            }
        }
        if v & 0x3c == 0 {
            return;
        }
        let idx = ((v >> 6) & 0xf) as usize;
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
            return;
        }
        let rgba = [0, 1, 2, 3].map(|i| f32::from_bits(regs[CLEAR_COLOR + i]));
        self.clear_transparent.insert(rt.va, rgba[3] == 0.0);
        let pattern = pack_color(rt.format, rgba);
        if self.last_rt.map(|l| l.0) != Some(rt) {
            // Menus alternate between targets every frame: a target seen for
            // the first time is worth an info line, the rest go to debug.
            static SEEN: std::sync::Mutex<Option<std::collections::HashSet<(u64, u32, u32, u32)>>> = std::sync::Mutex::new(None);
            let new = SEEN.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(Default::default).insert((rt.va, rt.width, rt.height, rt.format));
            if new {
                crate::info!(
                    "GPU: render target {:#x} {}x{} format {:#x} tile {:#x}, clear to {:?}",
                    rt.va, rt.width, rt.height, rt.format, rt.tile_mode, rgba
                );
            } else {
                crate::debug!(
                    "GPU: render target {:#x} {}x{} format {:#x} tile {:#x}, clear to {:?}",
                    rt.va, rt.width, rt.height, rt.format, rt.tile_mode, rgba
                );
            }
        }
        self.last_rt = Some((rt, inst));
        if self.filled.get(&rt.va) == Some(&pattern) {
            return;
        }
        self.filled.insert(rt.va, pattern.clone());
        self.actions.push(Action::Fill { va: rt.va, size: rt.size(), pattern });
    }

    /// Execute macro `idx` (Maxwell MME): 8 registers (r0 = 0), r1 starts
    /// with the first parameter; results can set a method address and send
    /// values to it (as method writes on the same subchannel).
    fn run_macro(&mut self, ch: u32, inst: u64, sub: u32, idx: usize, params: &[u32]) {
        let t = std::time::Instant::now();
        let _time = super::gpu::TimeOn(super::gpu::T_MACROS, t);
        let Some(mme) = self.mme.get(&ch) else { return };
        let Some(&start) = mme.entry.get(idx) else {
            crate::warn!("GPU: macro {} called but not bound", idx);
            return;
        };
        let code = mme.code.clone();
        let log = std::env::var_os("SL_MME_LOG").is_some();
        if log {
            crate::info!("MME: ch {} macro {} at {:#x} params {:x?}", ch, idx, start, &params[..params.len().min(8)]);
        }
        let mut r = [0u32; 8];
        r[1] = params.first().copied().unwrap_or(0);
        let mut next_param = 1usize;
        let mut method_addr = 0u32; // [11:0] method, [17:12] increment
        let mut carry = false;
        let mut pc = start as usize;
        let mut delayed: Option<usize> = None;
        let mut exit_after_delay = false;
        for _ in 0..1_000_000 {
            let Some(&op) = code.get(pc) else { break };
            let base = pc;
            pc += 1;
            // This instruction is a delay slot (of a branch or an exit).
            let in_delay_slot = delayed.is_some() || exit_after_delay;
            if let Some(d) = delayed.take() {
                pc = d;
            }
            let mut branch_taken = false;
            let operation = op & 7;
            let result_op = (op >> 4) & 7;
            let is_exit = op & 0x80 != 0;
            let dst = ((op >> 8) & 7) as usize;
            let src_a = r[((op >> 11) & 7) as usize];
            let src_b = r[((op >> 14) & 7) as usize];
            let imm = ((op as i32) >> 14) as u32; // signed 18-bit
            let bf_src = (op >> 17) & 0x1f;
            let bf_size = (op >> 22) & 0x1f;
            let bf_dst = (op >> 27) & 0x1f;
            let mask = if bf_size >= 32 { u32::MAX } else { (1u32 << bf_size) - 1 };
            let result = match operation {
                0 => {
                    let alu = (op >> 17) & 0x1f;
                    let (res, c) = match alu {
                        0 => { let w = src_a as u64 + src_b as u64; (w as u32, w >> 32 != 0) }
                        1 => { let w = src_a as u64 + src_b as u64 + carry as u64; (w as u32, w >> 32 != 0) }
                        2 => { let w = (src_a as u64).wrapping_sub(src_b as u64); (w as u32, w < 0x1_0000_0000) }
                        3 => { let w = (src_a as u64).wrapping_sub(src_b as u64).wrapping_sub(!carry as u64); (w as u32, w < 0x1_0000_0000) }
                        8 => (src_a ^ src_b, carry),
                        9 => (src_a | src_b, carry),
                        10 => (src_a & src_b, carry),
                        11 => (src_a & !src_b, carry),
                        12 => (!(src_a & src_b), carry),
                        _ => (0, carry),
                    };
                    carry = c;
                    Some(res)
                }
                1 => Some(src_a.wrapping_add(imm)),
                2 => {
                    let v = (src_b >> bf_src) & mask;
                    Some((src_a & !(mask << bf_dst)) | (v << bf_dst))
                }
                3 => Some(((src_a >> (src_b & 0x1f)) & mask) << bf_dst),
                4 => Some(((src_a >> bf_src) & mask) << (src_b & 0x1f)),
                5 => {
                    let reg = (src_a.wrapping_add(imm) as usize) & (NUM_REGS - 1);
                    Some(self.regs.get(&(ch, sub)).map_or(0, |regs| regs[reg]))
                }
                7 => {
                    // Branch: [4] on not-zero, [5] annul (no delay slot).
                    let taken = if (op >> 4) & 1 == 0 { src_a == 0 } else { src_a != 0 };
                    if taken {
                        branch_taken = true;
                        let target = (base as i64 + imm as i32 as i64) as usize;
                        if (op >> 5) & 1 != 0 {
                            pc = target;
                        } else {
                            delayed = Some(target);
                        }
                    }
                    None
                }
                _ => None,
            };
            if let Some(res) = result {
                let mut fetch = || {
                    let p = params.get(next_param).copied().unwrap_or(0);
                    next_param += 1;
                    p
                };
                let set = |r: &mut [u32; 8], v: u32| {
                    if dst != 0 {
                        r[dst] = v;
                    }
                };
                let mut sends: Vec<u32> = Vec::new();
                match result_op {
                    0 => { let p = fetch(); set(&mut r, p); }
                    1 => set(&mut r, res),
                    2 => { set(&mut r, res); method_addr = res; }
                    3 => { let p = fetch(); set(&mut r, p); sends.push(res); }
                    4 => { set(&mut r, res); sends.push(res); }
                    5 => { let p = fetch(); set(&mut r, p); method_addr = res; }
                    6 => { set(&mut r, res); method_addr = res; let p = fetch(); sends.push(p); }
                    _ => { set(&mut r, res); method_addr = res; sends.push((res >> 12) & 0x3f); }
                }
                for val in sends {
                    let m = (method_addr & 0xfff) as usize;
                    if log {
                        crate::info!("MME:   send {:#x} -> method {:#x}", val, m);
                    }
                    self.write(ch, inst, sub, m, val);
                    let inc = (method_addr >> 12) & 0x3f;
                    method_addr = (method_addr & !0xfff) | ((m as u32 + inc) & 0xfff);
                }
            }
            if exit_after_delay {
                return;
            }
            // The exit has a delay slot. A taken branch ignores its exit
            // bit (a conditional exit: exit only if the branch falls
            // through), and so does an instruction in a delay slot.
            if is_exit && !branch_taken && !in_delay_slot {
                exit_after_delay = true;
            }
        }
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
    /// The blit the DevKitUpdater issues: 1280x100 from one 1280x728
    /// block-linear RGBA8 target to another, sampled at pixel centres.
    #[test]
    fn a_2d_blit_is_read_from_its_methods() {
        let mut e = super::Engines::default();
        let w = |e: &mut super::Engines, byte: u32, v: u32| e.method(1, 0, 3, byte / 4, v);
        w(&mut e, 0, super::TWOD);
        for (b, v) in [(0x200, 0xd5), (0x204, 0), (0x208, 0x40), (0x218, 0x500), (0x21c, 0x2d8), (0x220, 5), (0x224, 0x1170000)] {
            w(&mut e, b, v);
        }
        for (b, v) in [(0x230, 0xd5), (0x234, 0), (0x238, 0x40), (0x248, 0x500), (0x24c, 0x2d8), (0x250, 5), (0x254, 0x1530000)] {
            w(&mut e, b, v);
        }
        for (b, v) in [(0x8b0, 0), (0x8b4, 0), (0x8b8, 0x500), (0x8bc, 0x64), (0x8c0, 0), (0x8c4, 1), (0x8c8, 0), (0x8cc, 1), (0x8d0, 0x8000_0000), (0x8d4, 0), (0x8d8, 0x8000_0000)] {
            w(&mut e, b, v);
        }
        assert!(e.actions.is_empty());
        w(&mut e, 0x8dc, 0);
        let Some(super::Action::Blit(b)) = e.actions.pop() else { panic!("no blit") };
        assert_eq!((b.src.va, b.dst.va), (0x5_0153_0000, 0x5_0117_0000));
        assert_eq!((b.src.width, b.src.height, b.src.block_height()), (1280, 728, 16));
        assert_eq!(b.dst_rect, (0, 0, 1280, 100));
        assert_eq!((b.step.0 >> 32, b.src_origin.0 >> 32, (b.src_origin.0 + 5 * b.step.0) >> 32), (1, 0, 5));
    }

    use super::*;

    #[test]
    fn copy_engine_pitch_to_block_linear() {
        // The registers Horizon set for a 1280x720 RGBA frame (from a log).
        let mut r = vec![0u32; NUM_REGS];
        for (m, v) in [(0x400, 5), (0x404, 0x169_0000), (0x408, 5), (0x40c, 0x79_0000), (0x410, 0x1400), (0x418, 0x1400), (0x41c, 0x2d0), (0x70c, 0x1040), (0x710, 0x1400), (0x714, 0x2d0), (0x718, 1)] {
            r[m / 4] = v;
        }
        let c = Copy::from_regs(&r, 0x286);
        assert_eq!(c.src, CopySurface { va: 0x5_0169_0000, pitch: Some(0x1400), width: 0, height: 0, block_height: 1 });
        assert_eq!(c.dst, CopySurface { va: 0x5_0079_0000, pitch: None, width: 0x1400, height: 720, block_height: 16 });
        assert_eq!((c.len, c.lines, c.semaphore), (0x1400, 720, None));
        // The destination lands where a render target of that shape reads.
        let rt = RenderTarget { va: 0, width: 1280, height: 720, format: 0xd5, tile_mode: 0x40 };
        assert_eq!(c.dst.offset(4 * 77, 333), rt.offset(77, 333));
        assert_eq!(c.dst.span(0x1400, 720), rt.size());
    }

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
        e.method(0, 0, 0, CLEAR_BUFFERS as u32, 0x3c);
        match e.actions.pop() {
            Some(Action::Fill { va, size, pattern }) => {
                assert_eq!(va, 0x5_001d_0000);
                assert_eq!(size, 1280 * 4 * 768);
                assert_eq!(pattern, vec![0, 128, 255, 255]);
            }
            _ => panic!("no fill"),
        }
        // The same clear again is skipped.
        e.method(0, 0, 0, CLEAR_BUFFERS as u32, 0x3c);
        assert!(e.actions.is_empty());
    }

    #[test]
    /// deko3d's ClearColor macro (as its assembler emits it): a branch
    /// with the exit bit set into a loop that sends CLEAR_BUFFERS once per
    /// layer. A taken branch must not exit.
    fn deko3d_clear_macro_clears_every_layer() {
        let code = [
            0x210C4212u32, // ei: r2 = target id << 4
            0x00819215,    // ldr: r2 = RT(r2).array_mode (0x206)
            0x00015097,    // *bnz r2 CommonClearLoop (exit if not taken)
            0x019D0021,    // (delay slot) method address = CLEAR_BUFFERS
            0x01230215,    // ClearDepthStencil: ...
            0x00009097,
            0x019D0021,
            0xFFFFD211,    // CommonClearLoop: r2 -= 1
            0x00000841,    // send r1
            0xFFFF9097,    // *bnz r2 CommonClearLoop
            0x01000911,    // (delay slot) r1 += 1 << layer shift
        ];
        let run = |layers: u32| {
            let mut e = Engines::default();
            e.method(0, 0, 0, MACRO_UPLOAD_ADDRESS as u32, 0);
            for c in code {
                e.method(0, 0, 0, MACRO_UPLOAD_DATA as u32, c);
            }
            e.method(0, 0, 0, MACRO_START_ADDR_BIND as u32, 0);
            e.method(0, 0, 0, MACRO_START_ADDR as u32, 0);
            e.method(0, 0, 0, 0x206, layers); // RT0 array mode: layers
            e.method(0, 0, 0, MACRO_CALLS as u32, 0x3c);
            e.flush(0, 0);
            e.regs[&(0, 0)][CLEAR_BUFFERS]
        };
        // One layer: CLEAR_BUFFERS = 0x3c; two: the last write is layer 1.
        assert_eq!(run(1), 0x3c);
        assert_eq!(run(2), 0x3c + (1 << 10));
    }

    #[test]
    fn macro_forwards_its_parameter() {
        // Macro 0: r1 (first parameter) -> method CLEAR_BUFFERS via
        // "move and set method, send": r2 = 0x674 | inc 0 << 12, then send r1.
        let mut e = Engines::default();
        let addi = |dst: u32, src: u32, imm: i32, res: u32| (imm as u32) << 14 | src << 11 | dst << 8 | res << 4 | 1;
        let code = [
            addi(2, 0, CLEAR_BUFFERS as i32, 2), // r2 = 0x674, method address
            // r0 + r1 with "move and send": sends r1 to the method.
            (1 << 14) | (1 << 8) | (4 << 4) | 0x80, // ALU add r0+r1 -> r1, send, exit
            0,                                      // delay slot
        ];
        e.method(0, 0, 0, MACRO_UPLOAD_ADDRESS as u32, 0);
        for c in code {
            e.method(0, 0, 0, MACRO_UPLOAD_DATA as u32, c);
        }
        e.method(0, 0, 0, MACRO_START_ADDR_BIND as u32, 0);
        e.method(0, 0, 0, MACRO_START_ADDR as u32, 0);
        e.method(0, 0, 0, MACRO_CALLS as u32, 0x3c);
        e.flush(0, 0);
        assert_eq!(e.regs[&(0, 0)][CLEAR_BUFFERS], 0x3c);
    }
}
