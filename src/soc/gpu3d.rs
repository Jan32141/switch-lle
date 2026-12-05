//! Software execution of Maxwell 3D draws: vertex fetch, the vertex
//! shader, viewport transform, triangle rasterisation, the pixel shader
//! (with texture sampling), blending and the render target write.
//!
//! Enough for 2D UI: triangle lists/strips/fans and quads into render
//! target 0, unsigned-normalised colour formats, no depth or stencil.
//! Register layout as in yuzu / Eden's maxwell_3d.h and texture.h
//! (GPL-2.0-or-later).

use super::gpu::{gpu_read, gpu_write};
use super::maxwell3d::{block_linear_offset, RenderTarget};
use super::maxwell_ops::opcode;
use super::shader::{self, Io, Program, Thread};
use super::{zeta, Ctx};
use std::sync::Arc;
// Internal caches: a fast hasher (SipHash showed in profiles).
type HashMap<K, V> = super::FxMap<K, V>;
type HashSet<K> = std::collections::HashSet<K, std::hash::BuildHasherDefault<super::FxHasher>>;

/// Word offsets of the 3D registers used here.
const RT: usize = 0x200;
const VIEWPORT: usize = 0x280;
const VB_FIRST: usize = 0x35d;
const VB_COUNT: usize = 0x35e;
const VERTEX_ATTRIB: usize = 0x458;
const BLEND_PER_TARGET_ENABLED: usize = 0x4b9;
const BLEND: usize = 0x4cf;
const TEX_SAMPLER: usize = 0x557;
const TEX_HEADER: usize = 0x55d;
const PROGRAM_REGION: usize = 0x582;
const VERTEX_BEGIN: usize = 0x586;
/// PRIMITIVE_TOPOLOGY override: 0 none, 1 points, 2 lines, 3 line strip,
/// 4 triangles, 5 triangle strip, 0xa..0xd adjacency, 0xe patches.
const TOPOLOGY_OVERRIDE: usize = 0x65c;
const INDEX_BUFFER: usize = 0x5f2;
const VERTEX_STREAMS: usize = 0x700;
const BLEND_PER_TARGET: usize = 0x780;
const PIPELINES: usize = 0x800;
const PIPELINE_STRIDE: usize = 0x10;
const BINDLESS_SLOT: usize = 0x982;
/// Shader program header (SPH) size before the code.
pub(crate) const SPH_SIZE: usize = 0x50;
const MAX_CODE: usize = 0x4000;
/// Attribute space of a vertex (byte addresses 0..0x400).
const ATTRS: usize = 0x100;

#[path = "gpu3d_gl.rs"]
mod gl;

/// The host-GPU renderer: not tried yet, unavailable, or running.
#[derive(Default)]
enum HostGpu {
    #[default]
    Untried,
    Off,
    On(Box<gl::GlRenderer>),
}

impl HostGpu {
    /// Running on a graphics card (a software rasterizer counts only with
    /// SL_GPU_RESIDENT=1): worth keeping render targets there.
    fn keeps_targets(&self) -> bool {
        static FORCE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let force = *FORCE.get_or_init(|| std::env::var("SL_GPU_RESIDENT").is_ok_and(|v| v == "1"));
        matches!(self, HostGpu::On(gl) if force || !gl.is_software())
    }
}

#[derive(Default)]
pub struct Renderer {
    /// SL_HOST_GPU=1: pixel shading on the host's GPU.
    host_gpu: HostGpu,
    /// Render targets drawn on the host GPU and kept there (GPU VA ->
    /// state); see `Resident`.
    resident: HashMap<u64, Resident>,
    /// Programs already surveyed (GPU VA).
    seen: HashSet<u64>,
    pub draws: u64,
    pub pixels: u64,
    /// Host time spent in `draw` (nanoseconds).
    pub draw_ns: u64,
    /// Host time per draw stage: setup, render target read, memo key,
    /// memo reuse, shading.
    pub stage_ns: [u64; 5],
    /// Setup split up: programs, vertices (fetch and vertex shader), pixel
    /// shader inputs (constant buffers, textures) and the rest.
    pub setup_ns: [u64; 4],
    /// Results of recent draws by a hash of everything they read (see
    /// `draw_inner`): the band of the render target they produced.
    memo: HashMap<u64, Vec<u8>>,
    /// Draws answered from `memo`.
    pub memo_hits: u64,
    /// Host-GPU resident targets: [draws, uploads, upload ns, draw-call ns,
    /// write-backs for textures, for CPU-side draws, at kicks / other
    /// engines, write-back ns].
    pub res_stats: [u64; 8],
    /// SL_SHADE_PROFILE: per pixel program (draws, pixels, ns, ops).
    shade_profile: HashMap<u64, (u64, u64, u64, String)>,
    shaded_draws: u64,
    /// Host copies of render targets by address (see `draw_inner`).
    surfaces: HashMap<u64, Vec<u8>>,
    /// The same for depth/stencil buffers.
    zsurfaces: HashMap<u64, Vec<u8>>,
    /// Decoded shader programs by address, with a hash of their code, the
    /// instance block they were read through and their physical pages
    /// (watched like texture pages: unwritten means unchanged).
    /// Keyed by (channel instance block, VA): channels often place their
    /// programs at the same addresses.
    programs: HashMap<(u64, u64), (u64, Arc<Program>, u64, Watched)>,
    /// Decoded textures kept across draws (see `TexStore`).
    textures: TexStore,
    /// Constant buffers kept across draws (see `CbStore`).
    cbufs_kept: CbStore,
    /// Write generations of the pages the stores above watch.
    page_gens: PageGens,
}

/// Constant buffers by (instance block, address, size): the words, their
/// hash and the physical pages they were read from. The pages stay
/// watched (as for `TexStore`) until written, so an unchanged buffer is
/// neither read nor hashed again.
type CbStore = HashMap<(u64, u64, u32), (Arc<Vec<u32>>, u64, Watched)>;

/// Decoded textures by (texture header, sampler words): each with a hash
/// of the data it was decoded from, so a texture rewritten in memory is
/// decoded again.
type TexStore = HashMap<([u32; 8], [u32; 2]), (u64, Arc<Texture>, Watched)>;

/// The physical pages behind `size` bytes at GPU address `va` (empty if
/// any is unmapped).
fn phys_pages(ctx: &mut Ctx, inst: u64, va: u64, size: u64) -> Vec<u64> {
    let mut pages = Vec::new();
    let mut a = va & !0xfff;
    while a < va + size {
        match super::gpu::gpu_phys(ctx, inst, a) {
            Some(pa) => pages.push(pa >> 12),
            None => return Vec::new(),
        }
        a += 0x1000;
    }
    pages
}

/// Physical pages a cached item (texture, constant buffer, program) was
/// read from, each with its write generation at the time.
type Watched = Vec<(u64, u32)>;

/// A render target whose current pixels may live on the host GPU: drawn
/// there without uploading or reading back each time. `dirty` is the box
/// the GPU has newer than guest memory (written back by `flush_one` before
/// anything else reads or writes the target, and at the end of each
/// pushbuffer); `watched` notices guest-memory writes that make the GPU
/// copy stale (it is uploaded again before the next draw).
struct Resident {
    rt: RenderTarget,
    inst: u64,
    dirty: Option<(u32, u32, u32, u32)>,
    watched: Watched,
    /// A write-back started at the end of a kick (on the GPU thread) whose
    /// pixels have not reached memory yet, with its box.
    pending: Option<(gl::PendingRead, (u32, u32, u32, u32))>,
}

impl Resident {
    fn new(rt: RenderTarget, inst: u64) -> Resident {
        Resident { rt, inst, dirty: None, watched: Vec::new(), pending: None }
    }

    /// The GPU copy has pixels memory does not.
    fn ahead(&self) -> bool {
        self.dirty.is_some() || self.pending.is_some()
    }
}

/// Debug outputs that need every draw's pixels in memory.
fn draw_debugging() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| ["SL_DRAW_DUMP", "SL_DEBUG_PIXEL", "SL_DEBUG_TEX"].iter().any(|v| std::env::var_os(v).is_some()))
}

/// SL_GPU_RESIDENT=0: read every host-GPU draw back at once (the old way).
fn resident_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_GPU_RESIDENT", true))
}

/// The byte ranges of a render target the box (x0..x1, y0..y1) touches:
/// row pieces when pitch-linear, whole GOBs (64 bytes x 8 rows) when
/// block-linear, merged where adjacent and clipped to `size`.
fn rt_spans(rt: &RenderTarget, (xlo, xhi, ylo, yhi): (i32, i32, i32, i32), size: usize) -> Vec<(usize, usize)> {
    let mut spans: Vec<(usize, usize)> = Vec::new();
    if xlo < xhi && ylo < yhi {
        let bpp = rt.bytes_per_pixel();
        let (xlo, xhi, ylo, yhi) = (xlo as u32, xhi as u32, ylo as u32, yhi as u32);
        if rt.pitch_linear() {
            for y in ylo..yhi {
                spans.push(((y * rt.width + xlo * bpp) as usize, ((xhi - xlo) * bpp) as usize));
            }
        } else {
            let gobs_wide = (rt.width * bpp).div_ceil(64);
            let bh = rt.block_height();
            for gx in (xlo * bpp / 64)..=((xhi * bpp - 1) / 64) {
                for gy in (ylo / 8)..=((yhi - 1) / 8) {
                    let o = block_linear_offset(gx * 64, gy * 8, gobs_wide, bh) as usize;
                    match spans.last_mut() {
                        Some(last) if last.0 + last.1 == o => last.1 += 512,
                        _ => spans.push((o, 512)),
                    }
                }
            }
        }
        spans.retain_mut(|sp| {
            sp.1 = sp.1.min(size.saturating_sub(sp.0));
            sp.1 > 0
        });
    }
    spans
}

/// After the CPU drew the box `b` of a resident target into `surf` and
/// memory: bring the GPU copy along (just that box) when it matched memory
/// before (`in_step`), else leave it stale (uploaded whole when next used).
fn resident_after_cpu_draw(gl: &mut gl::GlRenderer, res: &mut Resident, in_step: bool, ctx: &mut Ctx, gens: &mut PageGens, b: (i32, i32, i32, i32), surf: &[u8]) {
    let rt = res.rt;
    let (x0, x1, y0, y1) = (b.0.max(0) as u32, (b.1.max(0) as u32).min(rt.pixels_wide()), b.2.max(0) as u32, (b.3.max(0) as u32).min(rt.height));
    if !in_step || res.ahead() || x0 >= x1 || y0 >= y1 {
        return;
    }
    let mut px = vec![0u8; ((x1 - x0) * (y1 - y0) * 4) as usize];
    copy_box_from_target(&rt, (x0, x1, y0, y1), surf, &mut px);
    gl.upload_box(rt.va, rt.pixels_wide(), rt.height, matches!(rt.format, 0xcf | 0xd0), (x0, x1, y0, y1), &px);
    let pages = phys_pages(ctx, res.inst, rt.va, rt.size());
    res.watched = gens.watch(ctx, pages);
}

/// The contiguous runs of a box of 4-byte pixels in a render target's
/// memory layout, as (memory offset, offset in the linear box, bytes): a
/// whole row when pitch-linear; block-linear, a GOB row (16 pixels: four
/// 16-byte runs at +0, +32, +256 and +288) where the box covers it, else
/// a 16-byte run (4 pixels).
fn box_runs(rt: &RenderTarget, (x0, x1, y0, y1): (u32, u32, u32, u32), mut f: impl FnMut(usize, usize, usize)) {
    let bw = (x1 - x0) as usize;
    let gob_rows = !rt.pitch_linear() && rt.bytes_per_pixel() == 4;
    for y in y0..y1 {
        let row = (y - y0) as usize * bw * 4;
        if rt.pitch_linear() {
            f(rt.offset(x0, y) as usize, row, bw * 4);
            continue;
        }
        let mut x = x0;
        while x < x1 {
            let i = row + (x - x0) as usize * 4;
            if gob_rows && x % 16 == 0 && x + 16 <= x1 {
                let o = rt.offset(x, y) as usize;
                f(o, i, 16);
                f(o + 32, i + 16, 16);
                f(o + 256, i + 32, 16);
                f(o + 288, i + 48, 16);
                x += 16;
                continue;
            }
            let end = (((x / 4) + 1) * 4).min(x1);
            f(rt.offset(x, y) as usize, i, (end - x) as usize * 4);
            x = end;
        }
    }
}

/// Copy a linear box of 4-byte pixels into a render target's memory layout.
fn copy_box_into_target(rt: &RenderTarget, b: (u32, u32, u32, u32), px: &[u8], buf: &mut [u8]) {
    box_runs(rt, b, |o, i, n| {
        if let (Some(d), Some(s)) = (buf.get_mut(o..o + n), px.get(i..i + n)) {
            d.copy_from_slice(s);
        }
    });
}

/// The reverse: a box of a render target's memory as linear pixels.
fn copy_box_from_target(rt: &RenderTarget, b: (u32, u32, u32, u32), mem: &[u8], px: &mut [u8]) {
    box_runs(rt, b, |o, i, n| {
        if let (Some(s), Some(d)) = (mem.get(o..o + n), px.get_mut(i..i + n)) {
            d.copy_from_slice(s);
        }
    });
}

/// SCISSOR_ENABLE of viewport 0 (word index); the x and y ranges follow.
const SCISSOR: usize = 0x380;
/// Face culling: enable, front face (0x900 clockwise, 0x901 counter-
/// clockwise), which faces (0x404 front, 0x405 back, 0x408 both).
const CULL_ENABLE: usize = 0x646;
const FRONT_FACE: usize = 0x647;
const CULL_FACE: usize = 0x648;
/// Colour write mask of render target 0: R [0], G [4], B [8], A [12].
const COLOR_MASK: usize = 0x680;

/// Write-back time by part (ns): reading from the graphics card (wait,
/// map, copy out), arranging into the target's layout, writing guest
/// memory, re-watching the pages. Shown in the progress line.
/// Draws made in software although the host GPU is on, by reason: the
/// pixel shader is not translated, the render target's format is not 4
/// bytes per pixel, the host GPU path is off, other.
pub static SW_DRAWS: [std::sync::atomic::AtomicU64; 4] = [const { std::sync::atomic::AtomicU64::new(0) }; 4];
pub const SW_SHADER: usize = 0;
pub const SW_FORMAT: usize = 1;
pub const SW_OFF: usize = 2;
pub const SW_OTHER: usize = 3;

pub static WRITE_BACK_NS: [std::sync::atomic::AtomicU64; 4] = [const { std::sync::atomic::AtomicU64::new(0) }; 4];

fn wb_time(part: usize, t: std::time::Instant) -> std::time::Instant {
    let now = std::time::Instant::now();
    WRITE_BACK_NS[part].fetch_add((now - t).as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
    now
}

/// Put a read-back box (`px`, linear) into guest memory and watch the
/// target again (memory and the GPU copy agree up to it).
fn write_box(res: &mut Resident, b: (u32, u32, u32, u32), px: &[u8], ctx: &mut Ctx, gens: &mut PageGens) {
    let rt = res.rt;
    let (x0, x1, y0, y1) = b;
    let (w, h) = (rt.pixels_wide(), rt.height);
    let size = rt.size() as usize;
    let t = std::time::Instant::now();
    let spans = rt_spans(&rt, (x0 as i32, x1 as i32, y0 as i32, y1 as i32), size);
    // A buffer kept between write-backs (a new 3.6 MB one each frame costs
    // its page faults); zeroed only where the box leaves bytes unwritten.
    thread_local!(static BUF: std::cell::RefCell<Vec<u8>> = const { std::cell::RefCell::new(Vec::new()) });
    let mut buf = BUF.with(|b| std::mem::take(&mut *b.borrow_mut()));
    buf.resize(size, 0);
    let whole = (x0, x1, y0, y1) == (0, w, 0, h);
    if whole && (rt.pitch_linear() || w % 16 != 0 || h % 8 != 0) {
        buf.fill(0);
    }
    // Bytes of the touched GOBs / rows outside the box are kept (read
    // first) unless the box is the whole target.
    if !whole {
        for &(o, n) in &spans {
            gpu_read(ctx, res.inst, rt.va + o as u64, &mut buf[o..o + n]);
        }
    }
    copy_box_into_target(&rt, (x0, x1, y0, y1), px, &mut buf);
    let t = wb_time(1, t);
    for &(o, n) in &spans {
        gpu_write(ctx, res.inst, rt.va + o as u64, &buf[o..o + n]);
    }
    BUF.with(|b| *b.borrow_mut() = buf);
    let t = wb_time(2, t);
    let pages = phys_pages(ctx, res.inst, rt.va, size as u64);
    res.watched = gens.watch(ctx, pages);
    wb_time(3, t);
}

/// Collect a write-back started earlier into memory.
fn finish_pending(gl: &mut gl::GlRenderer, res: &mut Resident, ctx: &mut Ctx, gens: &mut PageGens) {
    if let Some((p, b)) = res.pending.take() {
        let t = std::time::Instant::now();
        let px = gl.finish_read(p);
        wb_time(0, t);
        write_box(res, b, &px, ctx, gens);
    }
}

/// Start writing the dirty box back without waiting for the GPU (see
/// `Resident::pending`).
fn start_flush(gl: &mut gl::GlRenderer, res: &mut Resident, ctx: &mut Ctx, gens: &mut PageGens) {
    finish_pending(gl, res, ctx, gens);
    if let Some(b) = res.dirty.take() {
        let rt = res.rt;
        res.pending = Some((gl.start_read(rt.va, rt.pixels_wide(), rt.height, matches!(rt.format, 0xcf | 0xd0), b), b));
    }
}

/// Write everything the GPU copy has that memory lacks back now.
fn flush_one(gl: &mut gl::GlRenderer, res: &mut Resident, ctx: &mut Ctx, gens: &mut PageGens) -> u64 {
    if !res.ahead() {
        return 0;
    }
    let t = std::time::Instant::now();
    finish_pending(gl, res, ctx, gens);
    if let Some(b) = res.dirty.take() {
        let rt = res.rt;
        let t = std::time::Instant::now();
        let px = gl.read_back(rt.va, rt.pixels_wide(), rt.height, matches!(rt.format, 0xcf | 0xd0), b);
        wb_time(0, t);
        write_box(res, b, &px, ctx, gens);
    }
    t.elapsed().as_nanos() as u64
}

/// Write generations of watched pages. A watched page that is written
/// stops being watched (`CodePages`) and its generation goes up, so an item
/// read before is stale even after another item on the same page watches
/// it again.
#[derive(Default)]
struct PageGens(HashMap<u64, u32>);

impl PageGens {
    /// Count the watched pages written since the last call.
    fn absorb(&mut self, ctx: &mut Ctx) {
        for p in ctx.mem.gpu_pages.take_dirty() {
            *self.0.entry(p as u64).or_default() += 1;
        }
    }

    fn gen(&self, page: u64) -> u32 {
        self.0.get(&page).copied().unwrap_or(0)
    }

    /// Watch `pages` (just read) for writes.
    fn watch(&mut self, ctx: &mut Ctx, pages: Vec<u64>) -> Watched {
        self.absorb(ctx);
        pages
            .into_iter()
            .map(|p| {
                ctx.mem.gpu_pages.mark(p as u32);
                (p, self.gen(p))
            })
            .collect()
    }

    /// Whether nothing was written to `w` since it was watched.
    fn unwritten(&mut self, ctx: &mut Ctx, w: &Watched) -> bool {
        self.absorb(ctx);
        !w.is_empty() && w.iter().all(|&(p, g)| ctx.mem.gpu_pages.is_marked(p) && self.gen(p) == g)
    }
}

/// A fast (non-cryptographic) hash of texture data.
fn data_hash(data: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64 ^ data.len() as u64;
    let mut chunks = data.chunks_exact(8);
    for c in &mut chunks {
        h = (h ^ u64::from_le_bytes(c.try_into().unwrap())).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(29);
    }
    for &b in chunks.remainder() {
        h = (h ^ b as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
    h
}

/// The bytes of a slice of plain numbers (u32, f32, u64 and arrays of
/// them), for hashing without copying. Little-endian hosts only, so the
/// bytes are what `to_le_bytes` would give.
fn as_bytes<T: Copy>(v: &[T]) -> &[u8] {
    const { assert!(cfg!(target_endian = "little")) };
    // SAFETY: plain-old-data elements without padding; the bytes live as
    // long as `v`.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

/// Instructions of a program up to its end: words at multiples of 4 are
/// scheduling control and skipped. Ends at an unconditional EXIT that no
/// earlier branch jumps past.
pub fn program_code(code: &[u8]) -> Vec<(usize, u64)> {
    let mut out = Vec::new();
    let mut furthest = 0usize;
    for (i, w) in code.chunks_exact(8).enumerate() {
        if i % 4 == 0 {
            continue;
        }
        let insn = u64::from_le_bytes(w.try_into().unwrap());
        let pc = i * 8;
        out.push((pc, insn));
        match opcode(insn) {
            Some("BRA") | Some("SSY") | Some("PBK") | Some("CAL") => {
                let off = ((insn >> 20) & 0xff_ffff) as u32;
                let off = ((off << 8) as i32 >> 8) as i64;
                let target = pc as i64 + 8 + off;
                if target > 0 {
                    furthest = furthest.max(target as usize);
                }
            }
            Some("EXIT") if (insn >> 16) & 0xf == 7 && pc >= furthest => break,
            _ => {}
        }
    }
    out
}

/// A decoded texture (RGBA8) with its sampler state.
#[derive(Clone)]
pub(crate) struct Texture {
    /// Hash of the source data and sampler state (for draw memoization).
    hash: u64,
    /// GPU address of the texture data.
    va: u64,
    w: u32,
    h: u32,
    rgba: Vec<[u8; 4]>,
    linear: bool,
    wrap: [u32; 2],
}

/// Per-draw state the shaders see.
struct DrawIo<'a, 'c> {
    ctx: &'a mut Ctx<'c>,
    inst: u64,
    regs: &'a [u32],
    /// Constant buffers of the current stage, read lazily: slot -> words.
    cbufs: &'a HashMap<(u32, u32), (u64, u32)>,
    cb_cache: HashMap<(u32, u32), (Arc<Vec<u32>>, u64)>,
    /// Shader reads: constant buffer by stage * 32 + slot, once resolved
    /// (shaders read constants per instruction; this skips the lookups).
    cb_fast: Vec<Option<Arc<Vec<u32>>>>,
    cb_store: &'a mut CbStore,
    gens: &'a mut PageGens,
    stage: u32,
    tex_cache: HashMap<u32, Option<Arc<Texture>>>,
    tex_store: &'a mut TexStore,
    /// Vertex stage: inputs (attribute words) and outputs.
    vin: [f32; ATTRS],
    vout: [f32; ATTRS],
    /// Pixel stage: the three vertices' outputs, barycentrics (screen
    /// space) and 1/w per vertex; the pixel centre.
    tri: [[f32; ATTRS]; 3],
    bary: [f32; 3],
    inv_w: [f32; 3],
    frag: [f32; 2],
}

impl DrawIo<'_, '_> {
    /// The current stage's constant buffer `slot` and a hash of it.
    fn cbuf_entry(&mut self, slot: u32) -> &(Arc<Vec<u32>>, u64) {
        let key = (self.stage, slot);
        if !self.cb_cache.contains_key(&key) {
            let entry = match self.cbufs.get(&key) {
                Some(&(va, size)) => {
                    // Only the mapped part: drivers bind buffers larger
                    // than what is behind them, and unmapped pages could not
                    // be watched (the buffer would be read again each draw).
                    let size = size.min(0x10000);
                    let k = (self.inst, va, size);
                    let cached = self.cb_store.get(&k).map(|(w, h, watched)| (w.clone(), *h, watched.clone()));
                    match cached {
                        Some((w, h, watched)) if self.gens.unwritten(self.ctx, &watched) => (w, h),
                        _ => {
                            // The unmapped tail reads as zeros (and its
                            // pages are not watched).
                            let mapped = super::gpu::gpu_mapped_len(self.ctx, self.inst, va, size as usize);
                            // Watched before it is read (see `load_texture`).
                            let pages = phys_pages(self.ctx, self.inst, va, mapped as u64);
                            let pages = self.gens.watch(self.ctx, pages);
                            let mut raw = vec![0u8; size as usize];
                            gpu_read(self.ctx, self.inst, va, &mut raw[..mapped]);
                            let hash = data_hash(&raw);
                            let words: Arc<Vec<u32>> =
                                Arc::new(raw.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect());
                            if self.cb_store.len() >= 4096 {
                                self.cb_store.clear();
                            }
                            self.cb_store.insert(k, (words.clone(), hash, pages));
                            (words, hash)
                        }
                    }
                }
                None => (Arc::default(), 0),
            };
            self.cb_cache.insert(key, entry);
        }
        &self.cb_cache[&key]
    }

    fn cbuf_words(&mut self, slot: u32) -> &[u32] {
        &self.cbuf_entry(slot).0
    }

    fn texture(&mut self, handle: u32) -> Option<&Texture> {
        if !self.tex_cache.contains_key(&handle) {
            let t = self.load_texture(handle);
            self.tex_cache.insert(handle, t);
        }
        self.tex_cache[&handle].as_deref()
    }

    /// Where the texture behind `handle_offset` lives (GPU VA, bytes), from
    /// its header alone.
    fn texture_span(&mut self, handle_offset: u32) -> Option<(u64, u64)> {
        let slot = self.regs[BINDLESS_SLOT] & 0x1f;
        let raw_handle = *self.cbuf_words(slot).get(handle_offset as usize / 4)?;
        let tic_base = (self.regs[TEX_HEADER] as u64) << 32 | self.regs[TEX_HEADER + 1] as u64;
        let mut tic = [0u8; 32];
        gpu_read(self.ctx, self.inst, tic_base + (raw_handle & 0xfffff) as u64 * 32, &mut tic);
        let w: [u32; 8] = std::array::from_fn(|i| u32::from_le_bytes(tic[i * 4..i * 4 + 4].try_into().unwrap()));
        let va = (w[2] as u64 & 0xffff) << 32 | w[1] as u64;
        let fmt = TexFormat::of(w[0] & 0x7f)?;
        let (width, height) = ((w[4] & 0xffff) + 1, (w[5] & 0xffff) + 1);
        let (bw, bhp) = fmt.block;
        let (blocks_w, blocks_h) = (width.div_ceil(bw), height.div_ceil(bhp));
        let row_bytes = blocks_w * fmt.bytes;
        let version = (w[2] >> 21) & 7;
        // As `load_texture` sizes it.
        let size = if version == 3 || version == 4 {
            let bh = 1u64 << ((w[3] >> 3) & 7);
            row_bytes.div_ceil(64) as u64 * 512 * bh * (blocks_h as u64).div_ceil(8 * bh)
        } else {
            ((w[3] & 0xffff) << 5) as u64 * blocks_h as u64
        };
        Some((va, size))
    }

    fn load_texture(&mut self, handle_offset: u32) -> Option<Arc<Texture>> {
        let slot = self.regs[BINDLESS_SLOT] & 0x1f;
        let raw_handle = *self.cbuf_words(slot).get(handle_offset as usize / 4)?;
        let (tic_id, tsc_id) = (raw_handle & 0xfffff, raw_handle >> 20);
        let tic_base = (self.regs[TEX_HEADER] as u64) << 32 | self.regs[TEX_HEADER + 1] as u64;
        let tsc_base = (self.regs[TEX_SAMPLER] as u64) << 32 | self.regs[TEX_SAMPLER + 1] as u64;
        let mut tic = [0u8; 32];
        gpu_read(self.ctx, self.inst, tic_base + tic_id as u64 * 32, &mut tic);
        let mut tsc = [0u8; 32];
        gpu_read(self.ctx, self.inst, tsc_base + tsc_id as u64 * 32, &mut tsc);
        let w: [u32; 8] = std::array::from_fn(|i| u32::from_le_bytes(tic[i * 4..i * 4 + 4].try_into().unwrap()));
        let s: [u32; 8] = std::array::from_fn(|i| u32::from_le_bytes(tsc[i * 4..i * 4 + 4].try_into().unwrap()));
        let format = w[0] & 0x7f;
        let va = (w[2] as u64 & 0xffff) << 32 | w[1] as u64;
        let version = (w[2] >> 21) & 7;
        let width = (w[4] & 0xffff) + 1;
        let height = (w[5] & 0xffff) + 1;
        let block_linear = version == 3 || version == 4;
        let bh = 1 << ((w[3] >> 3) & 7);
        let pitch = (w[3] & 0xffff) << 5;
        if format == 0 {
            // An empty texture header: the handle names a pool entry the
            // driver never filled. Say which (the first few times).
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 12 {
                let words = self.cbuf_words(slot);
                let (lo, hi) = ((handle_offset as usize / 4).saturating_sub(2), (handle_offset as usize / 4 + 3).min(words.len()));
                let around: Vec<String> = (lo..hi).map(|i| format!("{:#x}", words[i])).collect();
                crate::warn!(
                    "GPU: empty texture header: handle {:#x} (header {}, sampler {}) from cbuf {} offset {:#x} [{}], header pool {:#x}, sampler pool {:#x}, words {:x?}",
                    raw_handle, tic_id, tsc_id, slot, handle_offset, around.join(" "), tic_base, tsc_base, w
                );
            }
            // The hardware samples an empty descriptor as all zeros
            // (transparent black): HOME's title backdrop samples handle
            // 0xffffffff and must not show (it drew as a solid box).
            return Some(empty_texture());
        }
        let fmt = TexFormat::of(format)?;
        let (bw, bhp) = fmt.block;
        let (blocks_w, blocks_h) = (width.div_ceil(bw), height.div_ceil(bhp));
        let row_bytes = blocks_w * fmt.bytes;
        let size = if block_linear {
            let gobs_wide = row_bytes.div_ceil(64);
            gobs_wide as u64 * 512 * bh as u64 * (blocks_h as u64).div_ceil(8 * bh as u64)
        } else {
            pitch as u64 * blocks_h as u64
        };
        if va == 0 || size == 0 || size > 64 << 20 {
            return None;
        }
        let key = (w, [s[0], s[1]]);
        // Unwritten since it was decoded (every page still watched): reuse
        // without reading it.
        if let Some((_, t, watched)) = self.tex_store.get(&key) {
            let (t, watched) = (t.clone(), watched.clone());
            if self.gens.unwritten(self.ctx, &watched) {
                return Some(t);
            }
        }
        // Watched before it is read: a write while (or after) it is read
        // is noticed next time. (Watched after, a write in between, from a
        // CPU core running beside the GPU thread, was lost: HOME's font
        // texture kept letters it got late missing.)
        let pages = phys_pages(self.ctx, self.inst, va, size);
        let pages = self.gens.watch(self.ctx, pages);
        let mut data = vec![0u8; size as usize];
        gpu_read(self.ctx, self.inst, va, &mut data);
        let hash = data_hash(&data);
        if let Some((h, t, watched)) = self.tex_store.get_mut(&key) {
            if *h == hash {
                *watched = pages;
                return Some(t.clone());
            }
        }
        let rgba = decode_rgba(&w, &data)?;
        static LOGGED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        if LOGGED.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 32 {
            crate::info!("GPU: texture {}x{} format {:#x} at {:#x} ({})", width, height, format, va, if block_linear { "block linear" } else { "pitch" });
        }
        // SL_TEX_DUMP=<dir>: save each newly decoded texture (RGBA as RGB,
        // alpha as a second image).
        if let Ok(dir) = std::env::var("SL_TEX_DUMP") {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if n < 400 {
                let rgb: Vec<u8> = rgba.iter().flat_map(|p| [p[0], p[1], p[2]]).collect();
                let a: Vec<u8> = rgba.iter().flat_map(|p| [p[3]; 3]).collect();
                let stem = format!("{}/tex_{:04}_{:x}_{}x{}_f{:x}", dir, n, va, width, height, format);
                let _ = std::fs::write(format!("{}.png", stem), crate::png::encode_rgb(width, height, &rgb));
                let _ = std::fs::write(format!("{}_a.png", stem), crate::png::encode_rgb(width, height, &a));
            }
        }
        let t = Arc::new(Texture { va, hash: hash ^ data_hash(&tsc) ^ data_hash(&tic).rotate_left(17), w: width, h: height, rgba, linear: s[1] & 3 == 2, wrap: [s[0] & 7, (s[0] >> 3) & 7] });
        if self.tex_store.len() >= 256 {
            self.tex_store.clear();
        }
        self.tex_store.insert(key, (hash, t.clone(), pages));
        Some(t)
    }
}

/// What an empty texture header samples as: transparent black.
fn empty_texture() -> Arc<Texture> {
    static T: std::sync::OnceLock<Arc<Texture>> = std::sync::OnceLock::new();
    T.get_or_init(|| Arc::new(Texture { hash: 0x0e3e_7e7e_0000_0001, va: 0, w: 1, h: 1, rgba: vec![[0; 4]], linear: false, wrap: [0, 0] })).clone()
}

/// Where a texture header's data is and how big it is: (GPU VA, bytes).
fn tic_layout(w: &[u32; 8]) -> Option<(u64, u64)> {
    let va = (w[2] as u64 & 0xffff) << 32 | w[1] as u64;
    let fmt = TexFormat::of(w[0] & 0x7f)?;
    let (width, height) = ((w[4] & 0xffff) + 1, (w[5] & 0xffff) + 1);
    let (bw, bhp) = fmt.block;
    let (blocks_w, blocks_h) = (width.div_ceil(bw), height.div_ceil(bhp));
    let row_bytes = blocks_w * fmt.bytes;
    let version = (w[2] >> 21) & 7;
    let size = if version == 3 || version == 4 {
        let bh = 1u64 << ((w[3] >> 3) & 7);
        row_bytes.div_ceil(64) as u64 * 512 * bh * (blocks_h as u64).div_ceil(8 * bh)
    } else {
        ((w[3] & 0xffff) << 5) as u64 * blocks_h as u64
    };
    (va != 0 && size != 0 && size <= 64 << 20).then_some((va, size))
}

/// The texels of a texture (header words `w`, its `data`) as RGBA, with
/// the header's component swizzle applied.
fn decode_rgba(w: &[u32; 8], data: &[u8]) -> Option<Vec<[u8; 4]>> {
    let format = w[0] & 0x7f;
    let fmt = TexFormat::of(format)?;
    let (width, height) = ((w[4] & 0xffff) + 1, (w[5] & 0xffff) + 1);
    let swz = [(w[0] >> 19) & 7, (w[0] >> 22) & 7, (w[0] >> 25) & 7, (w[0] >> 28) & 7];
    let version = (w[2] >> 21) & 7;
    let block_linear = version == 3 || version == 4;
    let bh = 1 << ((w[3] >> 3) & 7);
    let pitch = (w[3] & 0xffff) << 5;
    let (bw, bhp) = fmt.block;
    let (blocks_w, blocks_h) = (width.div_ceil(bw), height.div_ceil(bhp));
    let row_bytes = blocks_w * fmt.bytes;
    let mut rgba = vec![[0u8; 4]; (width * height) as usize];
    for by in 0..blocks_h {
        for bx in 0..blocks_w {
            let o = if block_linear {
                block_linear_offset(bx * fmt.bytes, by, row_bytes.div_ceil(64), bh) as usize
            } else {
                (by * pitch + bx * fmt.bytes) as usize
            };
            let Some(b) = data.get(o..o + fmt.bytes as usize) else { continue };
            let texels = decode_block(format, b);
            for ty in 0..bhp {
                for tx in 0..bw {
                    let (x, y) = (bx * bw + tx, by * bhp + ty);
                    if x < width && y < height {
                        let c = texels[(ty * bw + tx) as usize];
                        let pick = |src: u32| match src {
                            2..=5 => c[src as usize - 2],
                            6 | 7 => 255,
                            _ => 0,
                        };
                        rgba[(y * width + x) as usize] = [pick(swz[0]), pick(swz[1]), pick(swz[2]), pick(swz[3])];
                    }
                }
            }
        }
    }
    Some(rgba)
}

/// The texture pools and handle slot of an engine's registers (at the same
/// place in the 3D and compute classes): (texture headers, samplers, the
/// constant buffer slot holding shaders' texture handles).
pub(crate) fn texture_pools(regs: &[u32]) -> (u64, u64, u32) {
    (
        (regs[TEX_HEADER] as u64) << 32 | regs[TEX_HEADER + 1] as u64,
        (regs[TEX_SAMPLER] as u64) << 32 | regs[TEX_SAMPLER + 1] as u64,
        regs[BINDLESS_SLOT] & 0x1f,
    )
}

/// The texture a shader's handle word names (header index [19:0], sampler
/// index [31:20] in the pools at `tic_base` / `tsc_base`), read through
/// `read` (GPU VA). For compute shaders; draws keep decoded textures
/// across draws (`DrawIo::load_texture`).
pub(crate) fn texture_for(read: &mut dyn FnMut(u64, &mut [u8]), tic_base: u64, tsc_base: u64, raw_handle: u32) -> Option<Texture> {
    let (tic_id, tsc_id) = (raw_handle & 0xfffff, raw_handle >> 20);
    let mut tic = [0u8; 32];
    read(tic_base + tic_id as u64 * 32, &mut tic);
    let mut tsc = [0u8; 32];
    read(tsc_base + tsc_id as u64 * 32, &mut tsc);
    let w: [u32; 8] = std::array::from_fn(|i| u32::from_le_bytes(tic[i * 4..i * 4 + 4].try_into().unwrap()));
    let s: [u32; 8] = std::array::from_fn(|i| u32::from_le_bytes(tsc[i * 4..i * 4 + 4].try_into().unwrap()));
    let (va, size) = tic_layout(&w)?;
    let mut data = vec![0u8; size as usize];
    read(va, &mut data);
    let rgba = decode_rgba(&w, &data)?;
    Some(Texture {
        va,
        hash: data_hash(&data) ^ data_hash(&tsc) ^ data_hash(&tic).rotate_left(17),
        w: (w[4] & 0xffff) + 1,
        h: (w[5] & 0xffff) + 1,
        rgba,
        linear: s[1] & 3 == 2,
        wrap: [s[0] & 7, (s[0] >> 3) & 7],
    })
}

/// Texture format layout: texels per block and bytes per block.
struct TexFormat {
    block: (u32, u32),
    bytes: u32,
}

impl TexFormat {
    fn of(format: u32) -> Option<TexFormat> {
        let (block, bytes) = match format {
            0x08 | 0x07 | 0x09 => ((1, 1), 4),
            0x12 | 0x13 | 0x14 | 0x15 | 0x18 | 0x1b => ((1, 1), 2),
            0x1d | 0x34 => ((1, 1), 1),
            0x24 | 0x27 => ((4, 4), 8),
            0x25 | 0x26 | 0x28 => ((4, 4), 16),
            f if astc_footprint(f).is_some() => (astc_footprint(f).unwrap(), 16),
            _ => {
                static WARNED: std::sync::Mutex<Option<HashSet<u32>>> = std::sync::Mutex::new(None);
                if WARNED.lock().unwrap().get_or_insert_with(HashSet::default).insert(format) {
                    crate::warn!("GPU: texture format {:#x} not supported", format);
                }
                return None;
            }
        };
        Some(TexFormat { block, bytes })
    }
}

/// ASTC block size of a Maxwell texture format (Eden's TextureFormat).
fn astc_footprint(format: u32) -> Option<(u32, u32)> {
    Some(match format {
        0x40 => (4, 4),
        0x41 => (5, 5),
        0x42 => (6, 6),
        0x44 => (8, 8),
        0x45 => (10, 10),
        0x46 => (12, 12),
        0x50 => (5, 4),
        0x51 => (6, 5),
        0x52 => (8, 6),
        0x53 => (10, 8),
        0x54 => (12, 10),
        0x55 => (8, 5),
        0x56 => (10, 5),
        0x57 => (10, 6),
        _ => return None,
    })
}

/// Texels of one block as RGBA (R, G, B, A before the swizzle).
fn decode_block(format: u32, b: &[u8]) -> Vec<[u8; 4]> {
    if let Some((bw, bh)) = astc_footprint(format) {
        let mut out = vec![[0u8; 4]; (bw * bh) as usize];
        if let Ok(block) = <&[u8; 16]>::try_from(&b[..16]) {
            astc_decode::astc_decode_block(block, astc_decode::Footprint::new(bw, bh), |x, y, c| {
                if let Some(t) = out.get_mut((y * bw + x) as usize) {
                    *t = c;
                }
            });
        }
        return out;
    }
    let x5 = |v: u32| ((v << 3) | (v >> 2)) as u8;
    let x6 = |v: u32| ((v << 2) | (v >> 4)) as u8;
    let x4 = |v: u32| (v * 17) as u8;
    let h = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]) as u32;
    match format {
        0x08 | 0x07 => vec![[b[0], b[1], b[2], if format == 0x07 { 255 } else { b[3] }]],
        0x09 => {
            let v = u32::from_le_bytes(b[..4].try_into().unwrap());
            vec![[(v & 0x3ff) as u8 >> 0, ((v >> 12) & 0xff) as u8, ((v >> 22) & 0xff) as u8, x4((v >> 30) * 5)]]
        }
        0x15 => {
            let v = h(0);
            vec![[x5(v & 31), x6((v >> 5) & 63), x5(v >> 11), 255]]
        }
        0x12 => {
            let v = h(0);
            vec![[x4(v & 15), x4((v >> 4) & 15), x4((v >> 8) & 15), x4(v >> 12)]]
        }
        0x13 => {
            let v = h(0);
            vec![[x5(v & 31), x5((v >> 5) & 31), x5((v >> 10) & 31), if v >> 15 != 0 { 255 } else { 0 }]]
        }
        0x14 => {
            let v = h(0);
            vec![[x5((v >> 11) & 31), x5((v >> 6) & 31), x5((v >> 1) & 31), if v & 1 != 0 { 255 } else { 0 }]]
        }
        0x18 => vec![[b[0], b[1], 0, 255]],
        0x1b => vec![[b[1], 0, 0, 255]],
        0x1d => vec![[b[0], 0, 0, 255]],
        0x34 => vec![[0, 0, 0, b[0]]],
        0x24 => bc1(b, true),
        0x25 => {
            let mut c = bc1(&b[8..], false);
            for (i, t) in c.iter_mut().enumerate() {
                let a = (b[i / 2] >> (4 * (i % 2))) & 15;
                t[3] = a * 17;
            }
            c
        }
        0x26 => {
            let mut c = bc1(&b[8..], false);
            let a = bc4(&b[..8]);
            for (t, a) in c.iter_mut().zip(a) {
                t[3] = a;
            }
            c
        }
        0x27 => bc4(b).into_iter().map(|r| [r, 0, 0, 255]).collect(),
        0x28 => bc4(&b[..8]).into_iter().zip(bc4(&b[8..])).map(|(r, g)| [r, g, 0, 255]).collect(),
        _ => vec![[255, 0, 255, 255]; 1],
    }
}

/// BC1 colour block (16 texels).
fn bc1(b: &[u8], alpha: bool) -> Vec<[u8; 4]> {
    let c0 = u16::from_le_bytes([b[0], b[1]]) as u32;
    let c1 = u16::from_le_bytes([b[2], b[3]]) as u32;
    let rgb = |c: u32| [((c >> 11) * 255 / 31) as i32, (((c >> 5) & 63) * 255 / 63) as i32, ((c & 31) * 255 / 31) as i32];
    let (a, bb) = (rgb(c0), rgb(c1));
    let mix = |x: i32, y: i32, n: i32, d: i32| ((x * (d - n) + y * n) / d) as u8;
    let mut pal = [[0u8; 4]; 4];
    pal[0] = [a[0] as u8, a[1] as u8, a[2] as u8, 255];
    pal[1] = [bb[0] as u8, bb[1] as u8, bb[2] as u8, 255];
    if c0 > c1 || !alpha {
        pal[2] = [mix(a[0], bb[0], 1, 3), mix(a[1], bb[1], 1, 3), mix(a[2], bb[2], 1, 3), 255];
        pal[3] = [mix(a[0], bb[0], 2, 3), mix(a[1], bb[1], 2, 3), mix(a[2], bb[2], 2, 3), 255];
    } else {
        pal[2] = [mix(a[0], bb[0], 1, 2), mix(a[1], bb[1], 1, 2), mix(a[2], bb[2], 1, 2), 255];
        pal[3] = [0, 0, 0, 0];
    }
    let idx = u32::from_le_bytes(b[4..8].try_into().unwrap());
    (0..16).map(|i| pal[((idx >> (2 * i)) & 3) as usize]).collect()
}

/// BC4 single-channel block (16 values).
fn bc4(b: &[u8]) -> Vec<u8> {
    let (r0, r1) = (b[0] as u32, b[1] as u32);
    let mut pal = [0u32; 8];
    pal[0] = r0;
    pal[1] = r1;
    if r0 > r1 {
        for i in 1..7 {
            pal[i + 1] = (r0 * (7 - i as u32) + r1 * i as u32) / 7;
        }
    } else {
        for i in 1..5 {
            pal[i + 1] = (r0 * (5 - i as u32) + r1 * i as u32) / 5;
        }
        pal[6] = 0;
        pal[7] = 255;
    }
    let mut bits = 0u64;
    for k in 0..6 {
        bits |= (b[2 + k] as u64) << (8 * k);
    }
    (0..16).map(|i| pal[((bits >> (3 * i)) & 7) as usize] as u8).collect()
}

fn wrap(c: f32, mode: u32) -> f32 {
    match mode {
        0 => c - c.floor(),
        1 => {
            let t = (c * 0.5 - (c * 0.5).floor()) * 2.0;
            if t > 1.0 { 2.0 - t } else { t }
        }
        _ => c.clamp(0.0, 1.0),
    }
}

impl Texture {
    /// The texel at (x, y), clamped to the texture, in 0..=255 per channel.
    fn texel(&self, x: i32, y: i32) -> [f32; 4] {
        let x = x.clamp(0, self.w as i32 - 1) as u32;
        let y = y.clamp(0, self.h as i32 - 1) as u32;
        self.rgba[(y * self.w + x) as usize].map(|c| c as f32)
    }

    pub(crate) fn sample(&self, u: f32, v: f32) -> [f32; 4] {
        let (u, v) = (wrap(u, self.wrap[0]), wrap(v, self.wrap[1]));
        let (x, y) = (u * self.w as f32 - 0.5, v * self.h as f32 - 0.5);
        const UNIT: f32 = 1.0 / 255.0;
        if !self.linear {
            return self.texel((x + 0.5).floor() as i32, (y + 0.5).floor() as i32).map(|c| c * UNIT);
        }
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let (x0, y0) = (x0 as i32, y0 as i32);
        let (a, b, c, d) = (self.texel(x0, y0), self.texel(x0 + 1, y0), self.texel(x0, y0 + 1), self.texel(x0 + 1, y0 + 1));
        std::array::from_fn(|i| ((a[i] * (1.0 - fx) + b[i] * fx) * (1.0 - fy) + (c[i] * (1.0 - fx) + d[i] * fx) * fy) * UNIT)
    }
}

impl Io for DrawIo<'_, '_> {
    fn attr(&mut self, addr: u32) -> f32 {
        if self.stage == 4 {
            // Pixel stage: position is the fragment coordinate.
            return match addr {
                0x70 => self.frag[0],
                0x74 => self.frag[1],
                _ => self.ipa(addr),
            };
        }
        self.vin.get(addr as usize / 4).copied().unwrap_or(0.0)
    }

    fn set_attr(&mut self, addr: u32, v: f32) {
        if let Some(o) = self.vout.get_mut(addr as usize / 4) {
            *o = v;
        }
    }

    fn ipa(&mut self, addr: u32) -> f32 {
        let k = addr as usize / 4;
        match addr {
            0x70 => self.frag[0],
            0x74 => self.frag[1],
            0x7c => (0..3).map(|i| self.bary[i] * self.inv_w[i]).sum(),
            _ if k < ATTRS => (0..3).map(|i| self.bary[i] * self.tri[i][k] * self.inv_w[i]).sum(),
            _ => 0.0,
        }
    }

    fn cbuf(&mut self, slot: u32, offset: u32) -> u32 {
        let k = (self.stage as usize & 7) * 32 + (slot as usize & 31);
        if self.cb_fast[k].is_none() {
            let words = self.cbuf_entry(slot).0.clone();
            self.cb_fast[k] = Some(words);
        }
        self.cb_fast[k].as_ref().and_then(|w| w.get(offset as usize / 4)).copied().unwrap_or(0)
    }

    fn global(&mut self, addr: u64, out: &mut [u8]) {
        gpu_read(self.ctx, self.inst, addr, out);
    }

    fn sample(&mut self, handle: u32, u: f32, v: f32) -> [f32; 4] {
        match self.texture(handle) {
            Some(t) => t.sample(u, v),
            None => [1.0, 0.0, 1.0, 1.0],
        }
    }
}

/// What the pixel shader reads, loaded before shading.
#[derive(Default)]
struct PixelEnv {
    /// Indexed by slot (shaders name at most 18), with their hashes.
    cbufs: Vec<Arc<Vec<u32>>>,
    cb_hashes: Vec<u64>,
    /// (handle, texture): usually one or two, so a list beats hashing.
    textures: Vec<(u32, Option<Arc<Texture>>)>,
}

/// The pixel shader's view of one triangle (one per shading thread).
struct PixelIo<'a> {
    env: &'a PixelEnv,
    tri: [&'a [f32; ATTRS]; 3],
    inv_w: [f32; 3],
    bary: [f32; 3],
    frag: [f32; 2],
}

impl Io for PixelIo<'_> {
    fn attr(&mut self, addr: u32) -> f32 {
        match addr {
            0x70 => self.frag[0],
            0x74 => self.frag[1],
            _ => self.ipa(addr),
        }
    }

    fn set_attr(&mut self, _: u32, _: f32) {}

    fn ipa(&mut self, addr: u32) -> f32 {
        let k = addr as usize / 4;
        match addr {
            0x70 => self.frag[0],
            0x74 => self.frag[1],
            0x7c => (0..3).map(|i| self.bary[i] * self.inv_w[i]).sum(),
            _ if k < ATTRS => (0..3).map(|i| self.bary[i] * self.tri[i][k] * self.inv_w[i]).sum(),
            _ => 0.0,
        }
    }

    fn cbuf(&mut self, slot: u32, offset: u32) -> u32 {
        self.env.cbufs.get(slot as usize).and_then(|w| w.get(offset as usize / 4)).copied().unwrap_or(0)
    }

    fn sample(&mut self, handle: u32, u: f32, v: f32) -> [f32; 4] {
        match self.env.textures.iter().find(|e| e.0 == handle) {
            Some((_, Some(t))) => t.sample(u, v),
            _ => [1.0, 0.0, 1.0, 1.0],
        }
    }
}

/// Threads for pixel shading: SL_RENDER_THREADS, else half the host's
/// cores (at most 4), leaving the rest of the machine responsive.
fn render_threads() -> usize {
    static N: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *N.get_or_init(|| {
        std::env::var("SL_RENDER_THREADS").ok().and_then(|v| v.parse().ok()).unwrap_or_else(|| {
            std::thread::available_parallelism().map_or(1, |n| n.get() / 2).clamp(1, 4)
        })
        .max(1)
    })
}

fn f(v: u32) -> f32 {
    f32::from_bits(v)
}

/// One component of a vertex attribute.
fn fetch_attr(data: &[u8], size: u32, ty: u32) -> [f32; 4] {
    // (components, bits per component)
    let (n, bits) = match size {
        0x01 => (4, 32),
        0x02 => (3, 32),
        0x03 => (4, 16),
        0x04 => (2, 32),
        0x05 => (3, 16),
        0x0a | 0x33 => (4, 8),
        0x0f => (2, 16),
        0x12 => (1, 32),
        0x13 => (3, 8),
        0x18 | 0x32 => (2, 8),
        0x1b => (1, 16),
        0x1d | 0x34 => (1, 8),
        _ => (0, 8),
    };
    let mut out = [0.0, 0.0, 0.0, 1.0];
    for (c, o) in out.iter_mut().enumerate().take(n) {
        let b = c * bits / 8;
        let raw: u32 = match bits {
            8 => data.get(b).copied().unwrap_or(0) as u32,
            16 => data.get(b..b + 2).map_or(0, |d| u16::from_le_bytes([d[0], d[1]]) as u32),
            _ => data.get(b..b + 4).map_or(0, |d| u32::from_le_bytes(d.try_into().unwrap())),
        };
        let max = if bits == 32 { u32::MAX as f32 } else { ((1u64 << bits) - 1) as f32 };
        let signed = |r: u32| ((r << (32 - bits)) as i32 >> (32 - bits)) as f32;
        *o = match ty {
            1 => (signed(raw) / (max / 2.0).floor()).max(-1.0),
            2 => raw as f32 / max,
            3 | 6 => signed(raw),
            4 | 5 => raw as f32,
            _ if bits == 16 => super::maxwell3d::f16_to_f32(raw as u16),
            _ => f32::from_bits(raw),
        };
    }
    out
}

/// The alpha channel's blend (equation, source and destination factor) of
/// blend state `b` = [separate alpha, colour op, src, dst, alpha op, src,
/// dst]. The hardware uses the alpha fields even with "separate alpha"
/// off: HOME clears alpha with colour (ZERO, ONE) and alpha (ZERO, ZERO)
/// and the flag 0, then colours its titles by destination alpha. Fields
/// never filled in (zero) fall back to the colour's.
pub(crate) fn alpha_blend(b: &[u32; 7]) -> (u32, u32, u32) {
    if b[0] != 0 || (b[4] != 0 && b[5] != 0 && b[6] != 0) {
        (b[4], b[5], b[6])
    } else {
        (b[1], b[2], b[3])
    }
}

/// Blend factor (D3D and GL encodings).
fn factor(f: u32, src: [f32; 4], dst: [f32; 4], c: usize) -> f32 {
    match f {
        0x1 | 0x4000 => 0.0,
        0x2 | 0x4001 => 1.0,
        0x3 | 0x4300 => src[c],
        0x4 | 0x4301 => 1.0 - src[c],
        0x5 | 0x4302 => src[3],
        0x6 | 0x4303 => 1.0 - src[3],
        0x7 | 0x4304 => dst[3],
        0x8 | 0x4305 => 1.0 - dst[3],
        0x9 | 0x4306 => dst[c],
        0xa | 0x4307 => 1.0 - dst[c],
        _ => 1.0,
    }
}

fn equation(op: u32, s: f32, d: f32) -> f32 {
    match op {
        2 | 0x800a => s - d,
        3 | 0x800b => d - s,
        4 | 0x8007 => s.min(d),
        5 | 0x8008 => s.max(d),
        _ => s + d,
    }
}

/// Log, once per distinct reason, why a draw produced nothing.
fn note_skip(reason: String) {
    static SEEN: std::sync::Mutex<Option<std::collections::HashSet<String>>> = std::sync::Mutex::new(None);
    let mut g = SEEN.lock().unwrap_or_else(|e| e.into_inner());
    let set = g.get_or_insert_with(Default::default);
    if set.len() < 64 && set.insert(reason.clone()) {
        crate::info!("GPU: draw skipped: {}", reason);
    }
}

impl Renderer {
    /// Shade on the host's GPU (SL_HOST_GPU=1). False: draw in software.
    #[allow(clippy::too_many_arguments)]
    fn host_gpu_draw(
        &mut self,
        ps: &Program,
        rt: &RenderTarget,
        tris: &[[usize; 3]],
        screen: &[[f32; 3]],
        outs: &[[f32; ATTRS]],
        env: &PixelEnv,
        blend: Option<[u32; 7]>,
        bbox: (i32, i32, i32, i32),
        surf: &mut [u8],
    ) -> bool {
        self.ensure_host_gpu();
        let HostGpu::On(r) = &mut self.host_gpu else { return false };
        // The triangles the software rasterizer would draw.
        let list: Vec<[([f32; 3], &[f32]); 3]> = tris
            .iter()
            .filter_map(|t| {
                if t.iter().any(|&v| v >= screen.len() || v >= outs.len()) {
                    return None;
                }
                let p = t.map(|v| screen[v]);
                let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
                if area.abs() < 1e-6 || !area.is_finite() {
                    return None;
                }
                Some(t.map(|v| (screen[v], &outs[v][..])))
            })
            .collect();
        let (xlo, xhi, ylo, yhi) = bbox;
        let offset = |x: u32, y: u32| rt.offset(x, y) as usize;
        r.draw(gl::GlDraw {
            ps,
            ps_hash: data_hash(as_bytes(&ps.code)),
            width: rt.pixels_wide(),
            height: rt.height,
            bgra: matches!(rt.format, 0xcf | 0xd0),
            offset: &offset,
            surf,
            bbox: (xlo.max(0) as u32, xhi.max(0) as u32, ylo.max(0) as u32, yhi.max(0) as u32),
            tris: list,
            textures: &env.textures,
            cbufs: &env.cbufs,
            blend,
        })
    }

    fn survey(&mut self, va: u64, stage: usize, raw: &[u8], code: &[(usize, u64)], kind: u32) {
        if !self.seen.insert(va) {
            return;
        }
        let mut names: Vec<&str> = code.iter().map(|&(_, i)| opcode(i).unwrap_or("?")).collect();
        if let Ok(dir) = std::env::var("SL_SHADER_DUMP") {
            let len = SPH_SIZE + code.last().map_or(0, |c| c.0 + 8);
            let _ = std::fs::write(format!("{}/shader_{:x}_s{}.bin", dir, va, stage), &raw[..len.min(raw.len())]);
        }
        let n = names.len();
        names.sort();
        names.dedup();
        crate::info!("GPU: shader stage {} at {:#x} (type {}): {} instructions, {}", stage, va, kind, n, names.join(" "));
    }

    /// A draw with the 3D registers `regs` of the channel (instance block
    /// `inst`) and its bound constant buffers.
    /// Start the host-GPU renderer on first use (if enabled and present).
    fn ensure_host_gpu(&mut self) {
        if matches!(self.host_gpu, HostGpu::Untried) {
            self.host_gpu = if crate::log::flag("SL_HOST_GPU", true) {
                match gl::GlRenderer::new() {
                    Ok(r) => HostGpu::On(Box::new(r)),
                    Err(e) => {
                        crate::warn!("GPU: no host GPU ({}); drawing in software", e);
                        HostGpu::Off
                    }
                }
            } else {
                HostGpu::Off
            };
        }
    }

    /// Write back what the host GPU drew into render targets overlapping
    /// `range` (GPU VA, bytes), or into all of them (None): before guest
    /// memory there is read or written by something else, and at the end
    /// of a pushbuffer.
    pub fn flush_resident(&mut self, ctx: &mut Ctx, range: Option<(u64, u64)>) {
        if !self.resident.values().any(|r| r.ahead()) {
            return;
        }
        let HostGpu::On(gl) = &mut self.host_gpu else { return };
        let mut gens = std::mem::take(&mut self.page_gens);
        // At the end of a kick on the GPU thread the read-backs only start;
        // they are collected when something needs the memory (or the
        // thread is idle, see `finish_pending_all`).
        let defer = range.is_none() && super::ON_GPU_WORKER.with(|w| w.get());
        for res in self.resident.values_mut() {
            let hit = range.is_none_or(|(a, n)| a < res.rt.va + res.rt.size() && res.rt.va < a + n);
            if hit && res.ahead() {
                let t = std::time::Instant::now();
                if defer {
                    if res.dirty.is_some() {
                        start_flush(gl, res, ctx, &mut gens);
                    }
                } else {
                    flush_one(gl, res, ctx, &mut gens);
                }
                self.res_stats[7] += t.elapsed().as_nanos() as u64;
                self.res_stats[6] += 1;
            }
        }
        self.page_gens = gens;
    }

    /// Collect every started write-back into memory (at the start of a kick,
    /// and when the GPU thread has nothing to do).
    pub fn finish_pending_all(&mut self, ctx: &mut Ctx) {
        if !self.resident.values().any(|r| r.pending.is_some()) {
            return;
        }
        let HostGpu::On(gl) = &mut self.host_gpu else { return };
        let mut gens = std::mem::take(&mut self.page_gens);
        for res in self.resident.values_mut() {
            let t = std::time::Instant::now();
            finish_pending(gl, res, ctx, &mut gens);
            self.res_stats[7] += t.elapsed().as_nanos() as u64;
        }
        self.page_gens = gens;
    }

    /// A fill just wrote `pattern` over `size` bytes at `va`: a resident
    /// target it covers whole with one repeated 4-byte pixel (a clear) is
    /// cleared on the GPU too and stays current; one it touches otherwise
    /// becomes stale (its pages were written).
    pub fn after_fill(&mut self, ctx: &mut Ctx, va: u64, size: u64, pattern: &[u8]) {
        let Some(res) = self.resident.get_mut(&va) else { return };
        let HostGpu::On(gl) = &mut self.host_gpu else { return };
        // (A started write-back was collected before the fill ran, see
        // `GpuBack::run_actions`; one left now would be older than the fill.)
        if res.pending.is_some() {
            return;
        }
        let rt = res.rt;
        let pixel: Option<[u8; 4]> = match pattern.len() {
            1 => Some([pattern[0]; 4]),
            4 => Some([pattern[0], pattern[1], pattern[2], pattern[3]]),
            n if n % 4 == 0 && pattern.chunks_exact(4).all(|c| c == &pattern[..4]) => Some([pattern[0], pattern[1], pattern[2], pattern[3]]),
            _ => None,
        };
        let (Some(p), true) = (pixel, size >= rt.size() && res.dirty.is_none()) else { return };
        // Stored bytes are R, G, B, A (B, G, R, A for the BGRA formats).
        let c = |k: usize| p[k] as f32 / 255.0;
        let rgba = if matches!(rt.format, 0xcf | 0xd0) { [c(2), c(1), c(0), c(3)] } else { [c(0), c(1), c(2), c(3)] };
        gl.clear_resident(rt.va, rt.pixels_wide(), rt.height, rgba);
        let mut gens = std::mem::take(&mut self.page_gens);
        let pages = phys_pages(ctx, res.inst, rt.va, rt.size());
        res.watched = gens.watch(ctx, pages);
        self.page_gens = gens;
    }

    pub fn draw(&mut self, ctx: &mut Ctx, inst: u64, regs: &[u32], cbufs: &HashMap<(u32, u32), (u64, u32)>, instance: u32) {
        let started = std::time::Instant::now();
        self.draw_inner(ctx, inst, regs, cbufs, instance);
        self.draw_ns += started.elapsed().as_nanos() as u64;
    }

    fn draw_inner(&mut self, ctx: &mut Ctx, inst: u64, regs: &[u32], cbufs: &HashMap<(u32, u32), (u64, u32)>, instance: u32) {
        let t_draw = std::time::Instant::now();
        self.draws += 1;
        // Taken for the draw and put back on every way out: lost, the
        // write counts of watched pages start over, and a cache entry
        // watching a page another entry then watches again reads as
        // unwritten although it was written (HOME showed text without the
        // letters its font texture got after a skipped draw).
        let mut gens = std::mem::take(&mut self.page_gens);
        gens.absorb(ctx);
        // Programs: VertexB (stage 1) and Pixel (stage 5).
        let base = (regs[PROGRAM_REGION] as u64) << 32 | regs[PROGRAM_REGION + 1] as u64;
        let mut progs: [Option<Arc<Program>>; 2] = Default::default();
        for stage in 0..6 {
            let p = &regs[PIPELINES + stage * PIPELINE_STRIDE..];
            if p[0] & 1 == 0 && stage != 1 {
                continue;
            }
            let va = base + p[1] as u64;
            // Decoded programs are kept by address and a hash of their
            // header and code: only those bytes are read to check them.
            let entry = self.programs.get(&(inst, va)).map(|(h, prog, pinst, watched)| (*h, prog.clone(), *pinst, watched.clone()));
            let cached = entry.and_then(|(h, prog, pinst, watched)| {
                if pinst != inst {
                    return None;
                }
                if gens.unwritten(ctx, &watched) {
                    return Some(prog);
                }
                // Watched again before it is read (see `load_texture`).
                let pages = watched.iter().map(|w| w.0).collect();
                let watched = gens.watch(ctx, pages);
                let mut raw = vec![0u8; SPH_SIZE + prog.code.len() * 8];
                gpu_read(ctx, inst, va, &mut raw);
                if data_hash(&raw) != h {
                    return None;
                }
                // Written but unchanged.
                self.programs.insert((inst, va), (h, prog.clone(), inst, watched));
                Some(prog)
            });
            let prog = match cached {
                Some(prog) => prog,
                None => {
                    // Read only as far as the program goes: 2 KiB, then
                    // twice as much until its end is in what was read (the
                    // pages past a program can be unmapped).
                    let mut size = 0x800;
                    let (raw, code) = loop {
                        let mut raw = vec![0u8; SPH_SIZE + size];
                        gpu_read(ctx, inst, va, &mut raw);
                        let code = program_code(&raw[SPH_SIZE..]);
                        let end = code.last().map_or(0, |c| c.0 + 8);
                        if end + 8 < size || size >= MAX_CODE {
                            break (raw, code);
                        }
                        size *= 2;
                    };
                    self.survey(va, stage, &raw, &code, (p[0] >> 4) & 0xf);
                    let len = code.last().map_or(0, |c| c.0 / 8 + 1);
                    let words: Vec<u64> = raw[SPH_SIZE..].chunks_exact(8).take(len).map(|w| u64::from_le_bytes(w.try_into().unwrap())).collect();
                    let hash = data_hash(&raw[..SPH_SIZE + words.len() * 8]);
                    let prog = Arc::new(Program::new(words));
                    if self.programs.len() >= 1024 {
                        self.programs.clear();
                    }
                    let pages = phys_pages(ctx, inst, va, (SPH_SIZE + prog.code.len() * 8) as u64);
                    let mut watched = gens.watch(ctx, pages);
                    // Its length is known only once read: watched after,
                    // so read again; a change in between is not kept.
                    let mut again = vec![0u8; SPH_SIZE + prog.code.len() * 8];
                    gpu_read(ctx, inst, va, &mut again);
                    if data_hash(&again) != hash {
                        watched.clear();
                    }
                    self.programs.insert((inst, va), (hash, prog.clone(), inst, watched));
                    prog
                }
            };
            match stage {
                1 => progs[0] = Some(prog),
                5 => progs[1] = Some(prog),
                _ => {}
            }
        }
        let [Some(vs), Some(ps)] = progs else {
            note_skip(format!("no vertex or pixel program (program region {:#x})", base));
            self.page_gens = gens;
            return;
        };
        let t_progs = std::time::Instant::now();
        self.setup_ns[0] += t_progs.duration_since(t_draw).as_nanos() as u64;
        if vs.is_empty() || ps.is_empty() {
            note_skip(format!("empty program (vertex {} / pixel {} instructions)", vs.code.len(), ps.code.len()));
            self.page_gens = gens;
            return;
        }

        // Render target 0.
        let r = &regs[RT..RT + 6];
        let rt = RenderTarget { va: (r[0] as u64 & 0xff) << 32 | r[1] as u64, width: r[2], height: r[3], format: r[4], tile_mode: r[5] };
        if rt.va == 0 || rt.width == 0 || rt.height == 0 || rt.bytes_per_pixel() != 4 {
            note_skip(format!(
                "render target {:#x} {}x{} format {:#x} ({} bytes per pixel) not supported",
                rt.va, rt.width, rt.height, rt.format, rt.bytes_per_pixel()
            ));
            self.page_gens = gens;
            return;
        }

        // Vertices: indexed or a plain range.
        let ib_count = regs[INDEX_BUFFER + 6];
        let indices: Vec<u32> = if ib_count > 0 {
            let ib = (regs[INDEX_BUFFER] as u64) << 32 | regs[INDEX_BUFFER + 1] as u64;
            let size = 1u64 << regs[INDEX_BUFFER + 4].min(2);
            let first = regs[INDEX_BUFFER + 5] as u64;
            let mut raw = vec![0u8; (ib_count as u64 * size) as usize];
            gpu_read(ctx, inst, ib + first * size, &mut raw);
            raw.chunks_exact(size as usize)
                .map(|c| match size {
                    1 => c[0] as u32,
                    2 => u16::from_le_bytes([c[0], c[1]]) as u32,
                    _ => u32::from_le_bytes(c.try_into().unwrap()),
                })
                .collect()
        } else {
            (regs[VB_FIRST]..regs[VB_FIRST] + regs[VB_COUNT].min(1 << 16)).collect()
        };
        // The topology override (as yuzu's register map has it): when set it
        // replaces the one in VERTEX_BEGIN (deko3d homebrew draws this way).
        let topology = match regs[TOPOLOGY_OVERRIDE] {
            0 => regs[VERTEX_BEGIN] & 0xffff,
            o => {
                static NOTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
                if !NOTED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    crate::info!("GPU: topology override {:#x} in use", o);
                }
                match o {
                    1 => 0,         // points
                    2 => 1,         // lines
                    v => v & 0xf,   // line strip, triangles, triangle strip, adjacency, patches
                }
            }
        };
        // Points and lines become small quads once the vertices are shaded
        // (see `expand_points_lines`).
        let n = indices.len();
        let points: Vec<usize> = if topology == 0 { (0..n).collect() } else { Vec::new() };
        let lines: Vec<[usize; 2]> = match topology {
            1 => (0..n / 2).map(|l| [2 * l, 2 * l + 1]).collect(),
            2 => (0..n).map(|l| [l, (l + 1) % n]).filter(|_| n >= 2).collect(),
            3 => (1..n).map(|l| [l - 1, l]).collect(),
            _ => Vec::new(),
        };
        let mut tris: Vec<[usize; 3]> = match topology {
            0..=3 => Vec::new(),
            4 => (0..indices.len() / 3).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect(),
            5 => (0..indices.len().saturating_sub(2)).map(|t| if t % 2 == 0 { [t, t + 1, t + 2] } else { [t + 1, t, t + 2] }).collect(),
            6 => (1..indices.len().saturating_sub(1)).map(|t| [0, t, t + 1]).collect(),
            7 => (0..indices.len() / 4).flat_map(|q| [[4 * q, 4 * q + 1, 4 * q + 2], [4 * q, 4 * q + 2, 4 * q + 3]]).collect(),
            _ => {
                static WARNED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
                if !WARNED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    crate::warn!("GPU: topology {:#x} not drawn", topology);
                }
                self.page_gens = gens;
                return;
            }
        };

        let mut textures = std::mem::take(&mut self.textures);
        let mut cbufs_kept = std::mem::take(&mut self.cbufs_kept);
        let mut io = DrawIo {
            ctx,
            inst,
            regs,
            cbufs,
            cb_cache: HashMap::default(),
            cb_fast: vec![None; 8 * 32],
            cb_store: &mut cbufs_kept,
            gens: &mut gens,
            stage: 0,
            tex_cache: HashMap::default(),
            tex_store: &mut textures,
            vin: [0.0; ATTRS],
            vout: [0.0; ATTRS],
            tri: [[0.0; ATTRS]; 3],
            bary: [0.0; 3],
            inv_w: [1.0; 3],
            frag: [0.0; 2],
        };

        // Vertex shader per vertex.
        let mut stream_cache: HashMap<(u64, u32), Vec<u8>> = HashMap::default();
        let mut outs: Vec<[f32; ATTRS]> = Vec::with_capacity(indices.len());
        for &idx in &indices {
            io.vin = [0.0; ATTRS];
            for a in 0..32 {
                let fmt = regs[VERTEX_ATTRIB + a];
                let size = (fmt >> 21) & 0x3f;
                if size == 0 {
                    continue;
                }
                let v = if fmt & (1 << 6) != 0 {
                    [0.0, 0.0, 0.0, 1.0]
                } else {
                    let s = (fmt & 0x1f) as usize;
                    let st = &regs[VERTEX_STREAMS + 4 * s..];
                    let stride = st[0] & 0xfff;
                    let va = (st[1] as u64) << 32 | st[2] as u64;
                    let o = idx as u64 * stride as u64 + ((fmt >> 7) & 0x3fff) as u64;
                    let data = stream_cache.entry((va + o, 16)).or_insert_with(|| {
                        let mut d = vec![0u8; 16];
                        gpu_read(io.ctx, inst, va + o, &mut d);
                        d
                    });
                    fetch_attr(data, size, (fmt >> 27) & 7)
                };
                for c in 0..4 {
                    io.vin[0x80 / 4 + 4 * a + c] = v[c];
                }
            }
            // System values: instance ID (0x2f8) and vertex ID (0x2fc), as
            // integers.
            io.vin[0x2f8 / 4] = f32::from_bits(instance);
            io.vin[0x2fc / 4] = f32::from_bits(idx);
            io.vout = [0.0; ATTRS];
            io.vout[0x7c / 4] = 1.0;
            io.stage = 0;
            let mut t = Thread::default();
            shader::run_fast(&mut t, &vs, &mut io);
            outs.push(io.vout);
        }

        let t_verts = std::time::Instant::now();
        self.setup_ns[1] += t_verts.duration_since(t_progs).as_nanos() as u64;
        // Viewport 0.
        let vp: [f32; 6] = std::array::from_fn(|i| f(regs[VIEWPORT + i]));
        expand_points_lines(&points, &lines, &mut tris, &mut outs, &vp);
        // Triangles reaching behind the eye are cut at the near side.
        clip_near(&mut tris, &mut outs);
        let screen: Vec<[f32; 3]> = outs
            .iter()
            .map(|o| {
                let w = if o[0x7c / 4] == 0.0 { 1.0 } else { o[0x7c / 4] };
                [o[0x70 / 4] / w * vp[0] + vp[3], o[0x74 / 4] / w * vp[1] + vp[4], 1.0 / w]
            })
            .collect();
        // Window depth per vertex (linear in screen space).
        let zs: Vec<f32> = outs
            .iter()
            .map(|o| {
                let w = if o[0x7c / 4] == 0.0 { 1.0 } else { o[0x7c / 4] };
                o[0x78 / 4] / w * vp[2] + vp[5]
            })
            .collect();

        // Blending for render target 0.
        let per_target = regs[BLEND_PER_TARGET_ENABLED] != 0;
        let blend_on = regs[BLEND + 9] != 0;
        let b: [u32; 7] = if per_target {
            std::array::from_fn(|i| regs[BLEND_PER_TARGET + i])
        } else {
            [regs[BLEND], regs[BLEND + 1], regs[BLEND + 2], regs[BLEND + 3], regs[BLEND + 4], regs[BLEND + 5], regs[BLEND + 7]]
        };

        // Everything the pixel shader reads, loaded up front so rows can be
        // shaded on several threads: its constant buffers and the textures
        // its texture instructions name.
        io.stage = 4;
        let slots: Vec<u32> = cbufs.keys().filter(|k| k.0 == 4).map(|k| k.1).collect();
        let mut env = PixelEnv::default();
        for slot in slots {
            let slot = slot as usize;
            if slot < 32 {
                if env.cbufs.len() <= slot {
                    env.cbufs.resize(slot + 1, Arc::default());
                    env.cb_hashes.resize(slot + 1, 0);
                }
                let (words, hash) = io.cbuf_entry(slot as u32).clone();
                env.cbufs[slot] = words;
                env.cb_hashes[slot] = hash;
            }
        }
        // Textures drawn on the host GPU must be in memory before they are read.
        if self.resident.values().any(|r| r.ahead()) && !ps.texture_handles().is_empty() {
            let spans: Vec<(u64, u64)> = ps.texture_handles().iter().filter_map(|&h| io.texture_span(h)).collect();
            if let HostGpu::On(gl) = &mut self.host_gpu {
                for res in self.resident.values_mut() {
                    let (a0, a1) = (res.rt.va, res.rt.va + res.rt.size());
                    if res.ahead() && spans.iter().any(|&(va, n)| va < a1 && a0 < va + n) {
                        self.res_stats[7] += flush_one(gl, res, io.ctx, io.gens);
                        self.res_stats[4] += 1;
                    }
                }
            }
        }
        for &handle in ps.texture_handles() {
            if !env.textures.iter().any(|e| e.0 == handle) {
                io.texture(handle);
                env.textures.push((handle, io.tex_cache.remove(&handle).flatten()));
            }
        }

        let t_env = std::time::Instant::now();
        self.setup_ns[2] += t_env.duration_since(t_verts).as_nanos() as u64;
        // Only the parts of the render target the triangles cover are read
        // and written back: whole GOBs (64 bytes x 8 rows) for block-linear
        // targets, row pieces for pitch-linear ones. `surf` is a host copy
        // of the target kept between draws; only these spans of it are
        // current.
        let (rw, rh) = (rt.pixels_wide() as i32, rt.height as i32);
        let (mut xlo, mut xhi, mut ylo, mut yhi) = (rw, 0, rh, 0);
        for tri in &tris {
            for &v in tri {
                if let Some(q) = screen.get(v) {
                    if q[0].is_finite() && q[1].is_finite() {
                        xlo = xlo.min(q[0].floor().max(0.0) as i32);
                        xhi = xhi.max((q[0].ceil() as i32).min(rw));
                        ylo = ylo.min(q[1].floor().max(0.0) as i32);
                        yhi = yhi.max((q[1].ceil() as i32).min(rh));
                    }
                }
            }
        }
        // The scissor rectangle of viewport 0 (SCISSOR_ENABLE, then x and
        // y as min | max << 16, top-left origin): menus clip scrolled
        // lists to their area with it.
        if regs[SCISSOR] & 1 != 0 {
            let (sx, sy) = (regs[SCISSOR + 1], regs[SCISSOR + 2]);
            xlo = xlo.max((sx & 0xffff) as i32);
            xhi = xhi.min((sx >> 16) as i32);
            ylo = ylo.max((sy & 0xffff) as i32);
            yhi = yhi.min((sy >> 16) as i32);
        }
        if !(xlo < xhi && ylo < yhi) {
            let first: Vec<[f32; 2]> = tris.first().map(|t| t.iter().filter_map(|&v| screen.get(v).map(|q| [q[0], q[1]])).collect()).unwrap_or_default();
            note_skip(format!(
                "{} triangles all outside the {}x{} target {:#x} (first at {:?})",
                tris.len(), rw, rh, rt.va, first
            ));
            // The first time: what went into those positions.
            static DETAIL: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
            if !DETAIL.swap(true, std::sync::atomic::Ordering::Relaxed) {
                let pos: Vec<[f32; 4]> = outs.iter().take(3).map(|o| [o[0x70 / 4], o[0x74 / 4], o[0x78 / 4], o[0x7c / 4]]).collect();
                crate::info!(
                    "GPU: off-target draw details: viewport scale/offset {:?}, vertex positions (x y z w) {:?}, indices {:?}, vertex attributes {:x?}, stream 0 {:x?}, vertex program {} instructions",
                    vp, pos, &indices[..indices.len().min(6)],
                    &regs[VERTEX_ATTRIB..VERTEX_ATTRIB + 8], &regs[VERTEX_STREAMS..VERTEX_STREAMS + 4], vs.code.len()
                );
                for (k, (i, n)) in vs.insns().enumerate() {
                    if k % 4 != 0 {
                        crate::info!("GPU:   vs {:3} {:016x} {}", k, i, n.unwrap_or("?"));
                    }
                }
                // Where vertex stream 0 lives and what it holds.
                let s0 = &regs[VERTEX_STREAMS..VERTEX_STREAMS + 4];
                let sva = (s0[1] as u64) << 32 | s0[2] as u64;
                let pa = super::gpu::gmmu_translate(io.ctx, inst, sva);
                let mut head = [0u8; 32];
                gpu_read(io.ctx, inst, sva, &mut head);
                let words: Vec<u32> = head.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
                crate::info!("GPU:   vertex stream 0 at {:#x} -> {:x?}, first words {:x?}", sva, pa, words);
                {
                    let q = super::gpu::RECENT_WRITES.lock().unwrap_or_else(|e| e.into_inner());
                    let hits: Vec<_> = q.iter().filter(|w| w.1 < sva + 0x1000 && sva < w.1 + w.2).collect();
                    let last: Vec<_> = q.iter().rev().take(8).collect();
                    crate::info!(
                        "GPU:   {} recent GPU writes, {} touching the vertex buffer {:x?}; latest {:x?}",
                        q.len(), hits.len(), hits.iter().take(8).collect::<Vec<_>>(), last
                    );
                }
                // Through the SMMU (bit 34): the device page directories and
                // the physical address the IOVA ends at.
                if let (Some(pa), Some(pds)) = (pa, io.ctx.iommu) {
                    if pa & (1 << 34) != 0 {
                        let iova = pa & ((1 << 34) - 1);
                        let t = (iova >> 32) as usize & 3;
                        let phys = super::mc::smmu_translate(io.ctx.mem, pds[t], iova & 0xffff_ffff);
                        let nonzero = phys.map(|p| {
                            let mut page = vec![0u8; 0x1000];
                            io.ctx.mem.read_bytes(p & !0xfff, &mut page);
                            page.iter().filter(|&&b| b != 0).count()
                        });
                        crate::info!(
                            "GPU:   SMMU page directories {:x?}, IOVA {:#x} (table {}) -> physical {:x?} ({:?} nonzero bytes in that page)",
                            pds, iova, t, phys, nonzero
                        );
                    }
                }
            }
        }
        let dump = std::env::var_os("SL_DRAW_DUMP").is_some();
        if dump {
            (xlo, xhi, ylo, yhi) = (0, rw, 0, rh);
        }
        let size = rt.size() as usize;
        let spans = rt_spans(&rt, (xlo, xhi, ylo, yhi), size);
        // On the host GPU, into its own copy of the target: no upload, no
        // read-back, no memo (that needs the pixels in memory).
        if resident_enabled() && !draw_debugging() && xlo < xhi && ylo < yhi && rt.bytes_per_pixel() == 4 {
            self.ensure_host_gpu();
            let keeps = self.host_gpu.keeps_targets();
            if let (true, HostGpu::On(gl)) = (keeps, &mut self.host_gpu) {
                let ps_hash = data_hash(as_bytes(&ps.code));
                if gl.can_draw(&ps, ps_hash, &env.cbufs) {
                    let (w, h) = (rt.pixels_wide(), rt.height);
                    let bgra = matches!(rt.format, 0xcf | 0xd0);
                    let res = self.resident.entry(rt.va).or_insert_with(|| Resident::new(rt, inst));
                    if res.rt != rt || res.inst != inst {
                        // Another target at this address now: the old one's
                        // pixels go to memory first.
                        self.res_stats[7] += flush_one(gl, res, io.ctx, io.gens);
                        self.res_stats[6] += 1;
                        *res = Resident::new(rt, inst);
                    }
                    // A started write-back goes to memory first (or the
                    // staleness check below would see memory without it).
                    finish_pending(gl, res, io.ctx, io.gens);
                    if !io.gens.unwritten(io.ctx, &res.watched) {
                        // New, or written in memory since: upload it whole.
                        let t_up = std::time::Instant::now();
                        self.res_stats[1] += 1;
                        // Watched before it is read (see `load_texture`).
                        let pages = phys_pages(io.ctx, inst, rt.va, size as u64);
                        res.watched = io.gens.watch(io.ctx, pages);
                        let mut raw = vec![0u8; size];
                        gpu_read(io.ctx, inst, rt.va, &mut raw);
                        let mut px = vec![0u8; (w * h * 4) as usize];
                        copy_box_from_target(&rt, (0, w, 0, h), &raw, &mut px);
                        gl.upload(rt.va, w, h, bgra, &px);
                        res.dirty = None;
                        self.res_stats[2] += t_up.elapsed().as_nanos() as u64;
                    }
                    let list: Vec<[([f32; 3], &[f32]); 3]> = tris
                        .iter()
                        .filter_map(|t| {
                            if t.iter().any(|&v| v >= screen.len() || v >= outs.len()) {
                                return None;
                            }
                            let p = t.map(|v| screen[v]);
                            let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
                            if area.abs() < 1e-6 || !area.is_finite() {
                                return None;
                            }
                            Some(t.map(|v| (screen[v], &outs[v][..])))
                        })
                        .collect();
                    let offset = |x: u32, y: u32| rt.offset(x, y) as usize;
                    let mut nothing: [u8; 0] = [];
                    let bbox = (xlo.max(0) as u32, xhi.max(0) as u32, ylo.max(0) as u32, yhi.max(0) as u32);
                    let t_call = std::time::Instant::now();
                    let ok = gl.draw_resident(
                        rt.va,
                        gl::GlDraw {
                            ps: &ps,
                            ps_hash,
                            width: w,
                            height: h,
                            bgra,
                            offset: &offset,
                            surf: &mut nothing,
                            bbox,
                            tris: list,
                            textures: &env.textures,
                            cbufs: &env.cbufs,
                            blend: blend_on.then_some(b),
                        },
                    );
                    self.res_stats[3] += t_call.elapsed().as_nanos() as u64;
                    if ok {
                        self.res_stats[0] += 1;
                        res.dirty = Some(match res.dirty {
                            Some((a, b2, c, d)) => (a.min(bbox.0), b2.max(bbox.1), c.min(bbox.2), d.max(bbox.3)),
                            None => bbox,
                        });
                        self.pixels += ((xhi - xlo) * (yhi - ylo)) as u64;
                        drop(io);
                        self.textures = textures;
                        self.cbufs_kept = cbufs_kept;
                        self.page_gens = gens;
                        return;
                    }
                }
            }
        }
        if resident_enabled() && self.host_gpu.keeps_targets() && self.resident.contains_key(&rt.va) && xlo < xhi && ylo < yhi {
            let ps_hash = data_hash(as_bytes(&ps.code));
            note_skip(format!(
                "(not a skip) draw into a GPU-resident target done on the CPU: pixel shader {:016x} ({} instructions), {} bytes per pixel, box {}..{} x {}..{}",
                ps_hash, ps.code.len(), rt.bytes_per_pixel(), xlo, xhi, ylo, yhi
            ));
        }
        // Why this draw is not on the host GPU (counted, the first times logged).
        if xlo < xhi && ylo < yhi && matches!(self.host_gpu, HostGpu::On(_)) {
            let why = if !resident_enabled() || draw_debugging() {
                SW_OFF
            } else if rt.bytes_per_pixel() != 4 {
                static FORMATS: std::sync::Mutex<Vec<u32>> = std::sync::Mutex::new(Vec::new());
                let mut f = FORMATS.lock().unwrap_or_else(|e| e.into_inner());
                if !f.contains(&rt.format) {
                    f.push(rt.format);
                    crate::info!("GPU: render target format {:#x} ({} bytes per pixel) is drawn in software", rt.format, rt.bytes_per_pixel());
                }
                SW_FORMAT
            } else if !self.host_gpu.keeps_targets() {
                SW_OFF
            } else {
                let ps_hash = data_hash(as_bytes(&ps.code));
                let HostGpu::On(gl) = &mut self.host_gpu else { unreachable!() };
                if gl.can_draw(&ps, ps_hash, &env.cbufs) {
                    SW_OTHER
                } else {
                    static SHADERS: std::sync::Mutex<Vec<u64>> = std::sync::Mutex::new(Vec::new());
                    let mut seen = SHADERS.lock().unwrap_or_else(|e| e.into_inner());
                    if !seen.contains(&ps_hash) && seen.len() < 64 {
                        seen.push(ps_hash);
                        crate::info!(
                            "GPU: pixel shader {:016x} ({} instructions) drawn in software, not translated: {:?}",
                            ps_hash,
                            ps.code.len(),
                            crate::soc::shader::glsl::untranslated(&ps)
                        );
                    }
                    SW_SHADER
                }
            };
            SW_DRAWS[why].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        // Drawn on the CPU (or not at all): the GPU copy goes to memory first.
        // (A draw covering nothing writes nothing: no need.)
        if let (Some(res), HostGpu::On(gl), true) = (self.resident.get_mut(&rt.va), &mut self.host_gpu, xlo < xhi && ylo < yhi) {
            if res.ahead() {
                self.res_stats[7] += flush_one(gl, res, io.ctx, io.gens);
                self.res_stats[5] += 1;
            }
        }
        let t_setup = std::time::Instant::now();
        self.stage_ns[0] += t_setup.duration_since(t_draw).as_nanos() as u64;
        self.setup_ns[3] += t_setup.duration_since(t_env).as_nanos() as u64;
        let mut surf = self.surfaces.remove(&rt.va).unwrap_or_default();
        surf.resize(size, 0);
        for &(o, n) in &spans {
            gpu_read(io.ctx, inst, rt.va + o as u64, &mut surf[o..o + n]);
        }
        // SL_RASTER_LOG: the culling and colour-mask registers of draws
        // (distinct combinations), to check how software sets them.
        if std::env::var_os("SL_RASTER_LOG").is_some() {
            static SEEN: std::sync::Mutex<Option<std::collections::HashSet<Vec<u32>>>> = std::sync::Mutex::new(None);
            let key: Vec<u32> = [0x646, 0x647, 0x648, 0x680, 0x681, 0x4fd, 0x4f0, 0x4b5, 0x54e].iter().map(|&r| regs[r]).collect();
            let mut g = SEEN.lock().unwrap_or_else(|e| e.into_inner());
            if g.get_or_insert_with(Default::default).insert(key.clone()) {
                crate::info!("raster: cull 0x646..0x648 {:x?}, mask 0x680 {:#x} 0x681 {:#x}, 0x4fd {:#x} 0x4f0 {:#x}, 0x4b5 {:#x}, zeta {:#x}", &key[0..3], key[3], key[4], key[5], key[6], key[7], key[8]);
            }
        }
        // The depth/stencil buffer, when the draw tests or writes it: the
        // same box of it is read, tested and written back.
        let zstate = zeta::target(regs).and_then(|z| {
            let st = zeta::State::from_regs(regs, z.format);
            st.active().then_some((z, st))
        });
        if let Some((zt, st)) = &zstate {
            static LOGGED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if LOGGED.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 4 {
                crate::info!("GPU: depth/stencil buffer {:#x} {}x{} format {:#x}: {:?}", zt.va, zt.width, zt.height, zt.format, st);
            }
        }
        let mut zsurf = Vec::new();
        let mut zspans = Vec::new();
        if let Some((zt, _)) = &zstate {
            zsurf = self.zsurfaces.remove(&zt.va).unwrap_or_default();
            zsurf.resize(zt.size() as usize, 0);
            let zb = (xlo, xhi.min(zt.pixels_wide() as i32), ylo, yhi.min(zt.height as i32));
            zspans = rt_spans(zt, zb, zsurf.len());
            for &(o, n) in &zspans {
                gpu_read(io.ctx, inst, zt.va + o as u64, &mut zsurf[o..o + n]);
            }
        }
        let spans_hash = || {
            let mut h = 0u64;
            for &(o, n) in &spans {
                h = (h ^ data_hash(&surf[o..o + n]) ^ (o as u64) << 32).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(23);
            }
            h
        };

        // A draw whose inputs all match an earlier one (registers, vertex
        // results, pixel program, constants, textures and the pixels it
        // draws over) produces the same pixels: UI redraws the same frame
        // over and over, so reuse the result instead of shading again.
        let t_read = std::time::Instant::now();
        self.stage_ns[1] += t_read.duration_since(t_setup).as_nanos() as u64;
        let memo_key = {
            if std::env::var_os("SL_MEMO_DEBUG").is_some() {
                let cb: Vec<u64> = env.cbufs.iter().map(|w| data_hash(as_bytes(w))).collect();
                crate::info!(
                    "memo: draw {} rt {:#x} band {:#x}+{:#x} surf {:016x} regs {:016x} outs {:016x} ps {:016x} cb {:x?} tex {:x?}",
                    self.draws, rt.va, spans.first().map_or(0, |s| s.0), spans.iter().map(|s| s.1).sum::<usize>(),
                    spans_hash(),
                    data_hash(as_bytes(regs)),
                    data_hash(as_bytes(&outs)),
                    data_hash(as_bytes(&ps.code)),
                    cb,
                    env.textures.iter().map(|(h, t)| (*h, t.as_ref().map_or(0, |t| t.hash))).collect::<Vec<_>>()
                );
            }
            let mut h = spans_hash();
            let mut mix = |v: u64| h = (h ^ v).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(31);
            mix(rt.va ^ (spans.len() as u64) << 40);
            // Only the registers shading depends on: other state (counters,
            // addresses already folded into the vertex results, textures
            // and constants below) changes from draw to draw without
            // changing the pixels.
            let state: Vec<u32> = [
                rt.width, rt.height, rt.format, rt.tile_mode, blend_on as u32, topology, regs[SCISSOR] & 1, regs[SCISSOR + 1], regs[SCISSOR + 2],
                regs[CULL_ENABLE], regs[FRONT_FACE], regs[CULL_FACE], regs[COLOR_MASK],
            ]
                .into_iter()
                .chain(b)
                .chain(vp.iter().map(|v| v.to_bits()))
                .chain(indices.iter().copied())
                .collect();
            mix(data_hash(as_bytes(&state)));
            mix(data_hash(as_bytes(&outs)));
            mix(data_hash(as_bytes(&ps.code)));
            for (slot, &hash) in env.cb_hashes.iter().enumerate() {
                mix(slot as u64);
                mix(hash);
            }
            for (handle, t) in &env.textures {
                mix(*handle as u64);
                mix(t.as_ref().map_or(0, |t| t.hash));
            }
            h
        };
        let t_key = std::time::Instant::now();
        self.stage_ns[2] += t_key.duration_since(t_read).as_nanos() as u64;
        // A GPU copy of this target that matches memory before the CPU writes.
        let in_step = match self.resident.get(&rt.va) {
            Some(res) if res.rt == rt && res.inst == inst && !res.ahead() => io.gens.unwritten(io.ctx, &res.watched),
            _ => false,
        };
        // (Depth-tested draws depend on the depth buffer too: never reused.)
        if let Some(result) = self.memo.get(&memo_key).filter(|_| zstate.is_none()) {
            if result.len() == spans.iter().map(|s| s.1).sum::<usize>() {
                let mut k = 0;
                for &(o, n) in &spans {
                    gpu_write(io.ctx, inst, rt.va + o as u64, &result[k..k + n]);
                    surf[o..o + n].copy_from_slice(&result[k..k + n]);
                    k += n;
                }
                if let (Some(res), HostGpu::On(gl)) = (self.resident.get_mut(&rt.va), &mut self.host_gpu) {
                    resident_after_cpu_draw(gl, res, in_step, io.ctx, io.gens, (xlo, xhi, ylo, yhi), &surf);
                }
                self.surfaces.insert(rt.va, surf);
                self.memo_hits += 1;
                self.stage_ns[3] += t_key.elapsed().as_nanos() as u64;
                drop(io);
                self.textures = textures;
                self.cbufs_kept = cbufs_kept;
                self.page_gens = gens;
                return;
            }
        }

        let shade_start = std::time::Instant::now();
        let pixels_before = self.pixels;
        let threads = render_threads();
        // SL_DEBUG_TEX=<va>: log draws sampling the texture at that address.
        let debug_draw = std::env::var("SL_DEBUG_TEX").ok().and_then(|v| u64::from_str_radix(v.trim_start_matches("0x"), 16).ok()).is_some_and(|va| {
            env.textures.iter().any(|(_, t)| t.as_ref().is_some_and(|t| t.va == va))
        });
        // SL_DEBUG_PIXEL=x,y: log draws covering that pixel, with their
        // depth state.
        let debug_px: Option<(i32, i32)> = std::env::var("SL_DEBUG_PIXEL").ok().and_then(|v| {
            let (a, b) = v.split_once(',')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        });
        let debug_px = debug_px.filter(|&(px, py)| (xlo..xhi).contains(&px) && (ylo..yhi).contains(&py));
        if debug_px.is_some() {
            crate::info!(
                "pxdbg: draw {} rt {:#x} ps {} insns blend {} {:x?} z {:?} depth test {:#x} write {:#x} func {:#x} stencil {:#x} zeta_enable {:#x} zeta {:x?} textures {:x?}",
                self.draws, rt.va, ps.code.len(), blend_on, b,
                outs.iter().take(4).map(|o| o[0x78 / 4] / o[0x7c / 4]).collect::<Vec<_>>(),
                regs[0x4b3], regs[0x4ba], regs[0x4c3], regs[0x4e0], regs[0x54e], &regs[0x3f8..0x3fd],
                env.textures.iter().map(|(_, t)| t.as_ref().map(|t| (t.va, t.w, t.h))).collect::<Vec<_>>()
            );
        }
        if debug_draw {
            crate::info!(
                "texdbg: draw {} bbox x {}..{} y {}..{} instance {} rt {:#x} fmt {:#x} tris {} blend {} {:x?} ps {} insns, textures {:x?}",
                self.draws, xlo, xhi, ylo, yhi, instance, rt.va, rt.format, tris.len(), blend_on, b, ps.code.len(),
                env.textures.iter().map(|(h, t)| (*h, t.as_ref().map(|t| (t.va, t.w, t.h)))).collect::<Vec<_>>()
            );
            static VS_LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
            if !VS_LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                for (k, (i, n)) in ps.insns().enumerate() {
                    if k % 4 != 0 {
                        crate::info!("texdbg: ps {:3} {:016x} {}", k, i, n.unwrap_or("?"));
                    }
                }
                for (k, (i, n)) in vs.insns().enumerate() {
                    if k % 4 != 0 {
                        crate::info!("texdbg: vs {:3} {:016x} {}", k, i, n.unwrap_or("?"));
                    }
                }
                crate::info!("texdbg: indices {:?} vb_first {} attribs {:x?}", &indices[..indices.len().min(8)], regs[VB_FIRST], (0..8).map(|a| regs[VERTEX_ATTRIB + a]).collect::<Vec<_>>());
            }
            for (k, o) in outs.iter().enumerate().take(4) {
                let nz: Vec<(usize, f32)> = o.iter().enumerate().filter(|(_, v)| **v != 0.0).map(|(i, v)| (i * 4, *v)).collect();
                crate::info!("texdbg:  v{} outputs {:x?}", k, nz);
            }
        }
        let on_host_gpu = debug_px.is_none()
            && !debug_draw
            && zstate.is_none()
            // (The host GPU path does not cull or mask colours yet.)
            && regs[CULL_ENABLE] == 0
            && regs[COLOR_MASK] & 0x1111 == 0x1111
            && self.host_gpu_draw(&ps, &rt, &tris, &screen, &outs, &env, blend_on.then_some(b), (xlo, xhi, ylo, yhi), &mut surf);
        if on_host_gpu {
            self.pixels += ((xhi - xlo).max(0) * (yhi - ylo).max(0)) as u64;
        }
        let mut zdirty = false;
        let mask = regs[COLOR_MASK] & 0x1111;
        for tri in tris.iter().filter(|_| !on_host_gpu) {
            let (Some(&i0), Some(&i1), Some(&i2)) = (tri.first(), tri.get(1), tri.get(2)) else { continue };
            if i2 >= screen.len() {
                continue;
            }
            let mut vi = [i0, i1, i2];
            let mut p = [screen[i0], screen[i1], screen[i2]];
            let mut area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
            if area.abs() < 1e-6 || !area.is_finite() {
                continue;
            }
            // Facing from the winding in window coordinates (after the
            // viewport), positive area being counter-clockwise.
            let front = (area > 0.0) == (regs[FRONT_FACE] != 0x900);
            if regs[CULL_ENABLE] != 0 {
                let cull = match regs[CULL_FACE] {
                    0x404 => front,
                    0x408 => true,
                    _ => !front,
                };
                if cull {
                    continue;
                }
            }
            // One winding for all triangles, so the fill rule below sees a
            // shared edge in opposite directions from its two triangles.
            if area < 0.0 {
                vi.swap(1, 2);
                p.swap(1, 2);
                area = -area;
            }
            let tri_out = [&outs[vi[0]], &outs[vi[1]], &outs[vi[2]]];
            let tz = [zs[vi[0]], zs[vi[1]], zs[vi[2]]];
            let back = !front;
            let zref = &zsurf;
            let minx = p.iter().map(|q| q[0]).fold(f32::MAX, f32::min).floor().max(0.0) as i32;
            let maxx = p.iter().map(|q| q[0]).fold(f32::MIN, f32::max).ceil().min(rw as f32) as i32;
            let miny = p.iter().map(|q| q[1]).fold(f32::MAX, f32::min).floor().max(0.0) as i32;
            let maxy = p.iter().map(|q| q[1]).fold(f32::MIN, f32::max).ceil().min(rh as f32) as i32;
            if minx >= maxx || miny >= maxy {
                continue;
            }
            let shade = |k: i32| -> (Vec<(usize, [u8; 4])>, Vec<(usize, Vec<u8>)>) {
                let mut pio = PixelIo { env: &env, tri: tri_out, inv_w: [p[0][2], p[1][2], p[2][2]], bary: [0.0; 3], frag: [0.0; 2] };
                let mut out = Vec::new();
                let mut zout = Vec::new();
                // One thread state reused across pixels: the shaders only
                // read registers they wrote, so only flags need resetting.
                let mut t = Thread::default();
                let fresh_p = t.p;
                let mut y = miny + k;
                while y < maxy {
                    for x in minx..maxx {
                        let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                        let e = |a: [f32; 3], b: [f32; 3]| (b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0]);
                        let ws = [e(p[1], p[2]), e(p[2], p[0]), e(p[0], p[1])];
                        // Top-left style rule: a pixel exactly on an edge
                        // belongs to only one of the triangles sharing it.
                        let edges = [(p[1], p[2]), (p[2], p[0]), (p[0], p[1])];
                        let inside = ws.iter().zip(edges).all(|(&w, (a, b))| {
                            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                            w > 0.0 || (w == 0.0 && (dy > 0.0 || (dy == 0.0 && dx < 0.0)))
                        });
                        if !inside {
                            continue;
                        }
                        pio.bary = ws.map(|w| w / area);
                        // Depth and stencil tests before shading; what a
                        // passing fragment stores waits for it to survive
                        // the shader.
                        let mut zpending = None;
                        if let Some((zt, st)) = &zstate {
                            let zo = zt.offset(x as u32, y as u32) as usize;
                            let zbpp = zt.bytes_per_pixel() as usize;
                            let Some(zp) = zref.get(zo..zo + zbpp) else { continue };
                            let z = (0..3).map(|i| pio.bary[i] * tz[i]).sum::<f32>();
                            let (pass, new) = st.test(zt.format, zp, z, back);
                            if !pass {
                                if let Some(n) = new {
                                    zout.push((zo, n));
                                }
                                continue;
                            }
                            zpending = new.map(|n| (zo, n));
                        }
                        pio.frag = [px, py];
                        t.p = fresh_p;
                        t.killed = false;
                        t.trace = debug_px == Some((x, y)) && std::env::var_os("SL_TRACE_SHADER").is_some();
                        shader::run_fast(&mut t, &ps, &mut pio);
                        if debug_px == Some((x, y)) {
                            crate::info!("pxdbg:   -> killed {} r0-3 {:?}", t.killed, [f(t.r[0]), f(t.r[1]), f(t.r[2]), f(t.r[3])]);
                        }
                        if debug_draw && y == (miny + maxy) / 2 && (x - minx) % 3 == 0 {
                            crate::info!("texdbg: px ({},{}) killed {} r0-3 {:?}", x, y, t.killed, [f(t.r[0]), f(t.r[1]), f(t.r[2]), f(t.r[3])]);
                        }
                        if t.killed {
                            continue;
                        }
                        if let Some(z) = zpending {
                            zout.push(z);
                        }
                        let src: [f32; 4] = std::array::from_fn(|c| f(t.r[c]));
                        let o = rt.offset(x as u32, y as u32) as usize;
                        let Some(px) = surf.get(o..o + 4) else { continue };
                        let dst = read_pixel(rt.format, px);
                        let v = if blend_on {
                            std::array::from_fn(|c| {
                                let (op, sf, df) = if c < 3 { (b[1], b[2], b[3]) } else { alpha_blend(&b) };
                                // A zero factor contributes zero even for
                                // NaN/inf inputs, as the hardware blender
                                // does (shaders divide by alpha 0 there).
                                let term = |v: f32, k: f32| if k == 0.0 { 0.0 } else { v * k };
                                equation(op, term(src[c], factor(sf, src, dst, c)), term(dst[c], factor(df, src, dst, c)))
                            })
                        } else {
                            src
                        };
                        if mask == 0 {
                            continue;
                        }
                        // Masked-off components keep what is there.
                        let v: [f32; 4] = std::array::from_fn(|c| if mask >> (4 * c) & 1 != 0 { v[c] } else { dst[c] });
                        let mut bytes = [0u8; 4];
                        write_pixel(rt.format, &mut bytes, v);
                        out.push((o, bytes));
                    }
                    y += threads as i32;
                }
                (out, zout)
            };
            type Shaded = (Vec<(usize, [u8; 4])>, Vec<(usize, Vec<u8>)>);
            let results: Vec<Shaded> = if threads == 1 || maxy - miny < 16 {
                let n = threads as i32;
                (0..n).map(&shade).collect()
            } else {
                std::thread::scope(|sc| {
                    let hs: Vec<_> = (0..threads as i32).map(|k| sc.spawn(move || shade(k))).collect();
                    hs.into_iter().map(|h| h.join().unwrap_or_default()).collect()
                })
            };
            for (colours, depths) in results {
                for (o, bytes) in colours {
                    surf[o..o + 4].copy_from_slice(&bytes);
                    self.pixels += 1;
                }
                for (o, bytes) in depths {
                    zsurf[o..o + bytes.len()].copy_from_slice(&bytes);
                    zdirty = true;
                }
            }
        }
        if let Some((zt, _)) = &zstate {
            if zdirty {
                for &(o, n) in &zspans {
                    gpu_write(io.ctx, inst, zt.va + o as u64, &zsurf[o..o + n]);
                }
            }
            self.zsurfaces.insert(zt.va, std::mem::take(&mut zsurf));
        }
        if std::env::var_os("SL_SHADE_PROFILE").is_some() {
            let key = ps.code.as_ptr() as u64;
            let e = self.shade_profile.entry(key).or_insert((0, 0, 0, String::new()));
            e.0 += 1;
            e.1 += self.pixels - pixels_before;
            e.2 += shade_start.elapsed().as_nanos() as u64;
            if e.3.is_empty() {
                let mut ops: Vec<&str> = ps.insns().map(|(_, n)| n.unwrap_or("?")).collect();
                ops.retain(|n| *n != "NOP");
                e.3 = format!("{} insns: {}", ops.len(), ops.join(" "));
            }
            self.shaded_draws += 1;
            if self.shaded_draws % 500 == 0 {
                let mut v: Vec<_> = self.shade_profile.values().collect();
                v.sort_by(|a, b| b.2.cmp(&a.2));
                for (d, px, ns, ops) in v.iter().take(6) {
                    crate::info!("shade: {:.0} ms, {} draws, {:.2}M px, {:.0} ns/px; {}", *ns as f64 / 1e6, d, *px as f64 / 1e6, *ns as f64 / (*px).max(1) as f64, ops);
                }
            }
        }
        let mut result = Vec::with_capacity(spans.iter().map(|s| s.1).sum());
        for &(o, n) in &spans {
            gpu_write(io.ctx, inst, rt.va + o as u64, &surf[o..o + n]);
            result.extend_from_slice(&surf[o..o + n]);
        }
        if let (Some(res), HostGpu::On(gl)) = (self.resident.get_mut(&rt.va), &mut self.host_gpu) {
            resident_after_cpu_draw(gl, res, in_step, io.ctx, io.gens, (xlo, xhi, ylo, yhi), &surf);
        }
        // Keep at most ~64 MiB of results.
        if self.memo.values().map(|v| v.len()).sum::<usize>() + result.len() > 64 << 20 {
            self.memo.clear();
        }
        if zstate.is_none() {
            self.memo.insert(memo_key, result);
        }
        self.stage_ns[4] += t_key.elapsed().as_nanos() as u64;
        // SL_DRAW_DUMP=<dir>: save the render target after draws 1, 2, 4,
        // 8, ... and every 64th.
        if let Ok(dir) = std::env::var("SL_DRAW_DUMP") {
            let k = self.draws;
            if k.is_power_of_two() || k % 64 == 0 {
                let (w, h) = (rt.pixels_wide(), rt.height);
                let mut rgb = Vec::with_capacity((w * h * 3) as usize);
                for y in 0..h {
                    for x in 0..w {
                        let o = rt.offset(x, y) as usize;
                        let p = read_pixel(rt.format, surf.get(o..o + 4).unwrap_or(&[0; 4]));
                        rgb.extend(p[..3].iter().map(|c| (c.clamp(0.0, 1.0) * 255.0) as u8));
                    }
                }
                let path = format!("{}/draw_{:06}_{:x}.png", dir, k, rt.va);
                let _ = std::fs::write(&path, crate::png::encode_rgb(w, h, &rgb));
            }
        }
        static LOGGED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = LOGGED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if n < 20 || n.is_power_of_two() {
            let pa = super::gpu::gmmu_translate(io.ctx, inst, rt.va);
            crate::info!("GPU: drew {} triangles into {:#x} (PA {:#x?}; {} pixels shaded so far)", tris.len(), rt.va, pa, self.pixels);
        }
        drop(io);
        self.textures = textures;
        self.cbufs_kept = cbufs_kept;
        self.page_gens = gens;
        self.surfaces.insert(rt.va, surf);
    }
}

/// An RGBA8 render target pixel as 0..1 floats.
/// Points and lines as triangles: each line a quad one pixel wide along
/// it, each point a one-pixel square, both in window space (offsets are
/// turned back into clip space with the viewport scale and the vertex's
/// w). The new vertices keep their source vertex's outputs.
fn expand_points_lines(points: &[usize], lines: &[[usize; 2]], tris: &mut Vec<[usize; 3]>, outs: &mut Vec<[f32; ATTRS]>, vp: &[f32; 6]) {
    if points.is_empty() && lines.is_empty() {
        return;
    }
    let (sx, sy) = (if vp[0] == 0.0 { 1.0 } else { vp[0] }, if vp[1] == 0.0 { 1.0 } else { vp[1] });
    let w_of = |o: &[f32; ATTRS]| if o[0x7c / 4] == 0.0 { 1.0 } else { o[0x7c / 4] };
    // A copy of vertex `i` moved by (dx, dy) pixels.
    let moved = |outs: &mut Vec<[f32; ATTRS]>, i: usize, dx: f32, dy: f32| -> usize {
        let mut v = outs[i];
        let w = w_of(&v);
        v[0x70 / 4] += dx / sx * w;
        v[0x74 / 4] += dy / sy * w;
        outs.push(v);
        outs.len() - 1
    };
    for &[a, b] in lines {
        if a >= outs.len() || b >= outs.len() {
            continue;
        }
        let screen = |o: &[f32; ATTRS]| {
            let w = w_of(o);
            (o[0x70 / 4] / w * sx, o[0x74 / 4] / w * sy)
        };
        let (pa, pb) = (screen(&outs[a]), screen(&outs[b]));
        let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
        let len = (dx * dx + dy * dy).sqrt();
        if !(len > 1e-6) {
            continue;
        }
        // Half a pixel either side of the line.
        let (nx, ny) = (-dy / len * 0.5, dx / len * 0.5);
        let a0 = moved(outs, a, nx, ny);
        let a1 = moved(outs, a, -nx, -ny);
        let b0 = moved(outs, b, nx, ny);
        let b1 = moved(outs, b, -nx, -ny);
        tris.push([a0, a1, b1]);
        tris.push([a0, b1, b0]);
    }
    for &p in points {
        if p >= outs.len() {
            continue;
        }
        let c = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)].map(|(dx, dy)| moved(outs, p, dx, dy));
        tris.push([c[0], c[1], c[2]]);
        tris.push([c[0], c[2], c[3]]);
    }
}

/// Vertices with w at or below this are behind (or at) the eye.
const NEAR_W: f32 = 1e-5;

/// Cut triangles that reach behind the eye at w = NEAR_W, so the part in
/// front projects correctly; new vertices (all outputs interpolated) are
/// appended to `outs`. Triangles wholly behind are dropped.
fn clip_near(tris: &mut Vec<[usize; 3]>, outs: &mut Vec<[f32; ATTRS]>) {
    let w = |o: &[f32; ATTRS]| o[0x7c / 4];
    if !tris.iter().any(|t| t.iter().any(|&i| outs.get(i).is_some_and(|o| w(o) <= NEAR_W))) {
        return;
    }
    let mut out = Vec::with_capacity(tris.len());
    for &t in tris.iter() {
        if t.iter().any(|&i| i >= outs.len()) {
            continue;
        }
        let inside = t.map(|i| w(&outs[i]) > NEAR_W);
        if inside.iter().all(|&b| b) {
            out.push(t);
            continue;
        }
        if !inside.iter().any(|&b| b) {
            continue;
        }
        // Sutherland-Hodgman against the plane w = NEAR_W.
        let mut poly: Vec<usize> = Vec::with_capacity(4);
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let (wa, wb) = (w(&outs[a]), w(&outs[b]));
            if wa > NEAR_W {
                poly.push(a);
            }
            if (wa > NEAR_W) != (wb > NEAR_W) {
                let s = (NEAR_W - wa) / (wb - wa);
                let (oa, ob) = (outs[a], outs[b]);
                let v: [f32; ATTRS] = std::array::from_fn(|c| oa[c] + (ob[c] - oa[c]) * s);
                outs.push(v);
                poly.push(outs.len() - 1);
            }
        }
        for k in 1..poly.len().saturating_sub(1) {
            out.push([poly[0], poly[k], poly[k + 1]]);
        }
    }
    *tris = out;
}

fn read_pixel(format: u32, p: &[u8]) -> [f32; 4] {
    let c: [f32; 4] = std::array::from_fn(|i| p.get(i).map_or(0.0, |&b| b as f32 / 255.0));
    match format {
        0xcf | 0xd0 => [c[2], c[1], c[0], c[3]],
        _ => [c[0], c[1], c[2], c[3]],
    }
}

fn write_pixel(format: u32, p: &mut [u8], v: [f32; 4]) {
    let u = |c: f32| (c.clamp(0.0, 1.0) * 255.0).round() as u8;
    let bytes = match format {
        0xcf | 0xd0 => [u(v[2]), u(v[1]), u(v[0]), u(v[3])],
        _ => [u(v[0]), u(v[1]), u(v[2]), u(v[3])],
    };
    p.copy_from_slice(&bytes);
}

#[cfg(test)]
mod tests {

    /// The GOB-row copy matches a pixel-by-pixel copy, for boxes of every
    /// alignment, both directions.
    #[test]
    fn box_copy_matches_per_pixel() {
        let rt = RenderTarget { va: 0, width: 80, height: 40, format: 0xd5, tile_mode: 0x20 };
        let size = rt.size() as usize;
        let mut seed = 7u64;
        let mut rnd = |n: u32| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 33) % n as u64) as u32
        };
        for _ in 0..300 {
            let (x0, y0) = (rnd(80), rnd(40));
            let (x1, y1) = (x0 + 1 + rnd(80 - x0), y0 + 1 + rnd(40 - y0));
            let b = (x0, x1, y0, y1);
            let px: Vec<u8> = (0..(x1 - x0) * (y1 - y0) * 4).map(|_| rnd(256) as u8).collect();
            let (mut fast, mut slow) = (vec![0u8; size], vec![0u8; size]);
            copy_box_into_target(&rt, b, &px, &mut fast);
            for y in y0..y1 {
                for x in x0..x1 {
                    let (o, i) = (rt.offset(x, y) as usize, (((y - y0) * (x1 - x0) + x - x0) * 4) as usize);
                    slow[o..o + 4].copy_from_slice(&px[i..i + 4]);
                }
            }
            assert!(fast == slow, "into {:?}", b);
            let mut back = vec![0u8; px.len()];
            copy_box_from_target(&rt, b, &fast, &mut back);
            assert!(back == px, "from {:?}", b);
        }
    }

    use super::*;

    #[test]
    fn alpha_uses_its_own_factors_when_they_are_set() {
        // HOME's "clear alpha" draw: colour (ADD, ZERO, ONE), alpha (ADD,
        // ZERO, ZERO), separate alpha off.
        assert_eq!(alpha_blend(&[0, 1, 1, 2, 1, 1, 1]), (1, 1, 1));
        // Never filled in: the colour's.
        assert_eq!(alpha_blend(&[0, 1, 5, 6, 0, 0, 0]), (1, 5, 6));
        assert_eq!(alpha_blend(&[1, 1, 5, 6, 1, 2, 1]), (1, 2, 1));
    }

    #[test]
    fn an_empty_texture_header_samples_transparent() {
        assert_eq!(empty_texture().sample(0.5, 0.5), [0.0; 4]);
    }

    /// A 2x2 RGBA8 pitch texture through its header and sampler pools, as
    /// compute shaders reach it.
    #[test]
    fn texture_for_decodes_and_samples() {
        let mut mem: HashMap<u64, u8> = HashMap::default();
        let mut put = |va: u64, data: &[u8]| {
            for (k, &b) in data.iter().enumerate() {
                mem.insert(va + k as u64, b);
            }
        };
        let (tic_base, tsc_base, data_va) = (0x1_0000u64, 0x2_0000u64, 0x3_0000u64);
        // Header 3: A8B8G8R8 (0x08), swizzle R G B A, pitch layout with a
        // 32-byte row, 2x2.
        let w0 = 0x08 | 2 << 19 | 3 << 22 | 4 << 25 | 5 << 28;
        let tic: [u32; 8] = [w0, data_va as u32, 2 << 21, 1, 1, 1, 0, 0];
        put(tic_base + 3 * 32, &tic.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>());
        put(tsc_base + 32, &[0u8; 32]); // sampler 1: nearest
        put(data_va, &[255, 0, 0, 255, 0, 255, 0, 255]);
        put(data_va + 32, &[0, 0, 255, 255, 255, 255, 255, 128]);
        let mut read = |va: u64, out: &mut [u8]| {
            for (k, b) in out.iter_mut().enumerate() {
                *b = mem.get(&(va + k as u64)).copied().unwrap_or(0);
            }
        };
        let t = texture_for(&mut read, tic_base, tsc_base, 3 | 1 << 20).expect("texture");
        assert_eq!((t.w, t.h), (2, 2));
        assert_eq!(t.sample(0.25, 0.25), [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(t.sample(0.75, 0.25), [0.0, 1.0, 0.0, 1.0]);
        assert_eq!(t.sample(0.25, 0.75), [0.0, 0.0, 1.0, 1.0]);
        let a = t.sample(0.75, 0.75)[3];
        assert!((a - 128.0 / 255.0).abs() < 1e-6);
    }

    #[test]
    fn lines_and_points_become_quads() {
        let v = |x: f32, y: f32| {
            let mut o = [0.0f32; ATTRS];
            o[0x70 / 4] = x;
            o[0x74 / 4] = y;
            o[0x7c / 4] = 1.0;
            o
        };
        let vp = [640.0, 360.0, 0.5, 640.0, 360.0, 0.5];
        let mut outs = vec![v(0.0, 0.0), v(0.5, 0.0), v(0.25, 0.5)];
        let mut tris = Vec::new();
        expand_points_lines(&[2], &[[0, 1]], &mut tris, &mut outs, &vp);
        assert_eq!(tris.len(), 4);
        assert_eq!(outs.len(), 3 + 4 + 4);
        // The line's quad is one pixel wide in window space: its corners
        // at the start lie half a pixel above and below the line.
        let ys: Vec<f32> = outs[3..5].iter().map(|o| o[0x74 / 4] * vp[1]).collect();
        assert!((ys[0] - 0.5).abs() < 1e-4 && (ys[1] + 0.5).abs() < 1e-4, "{:?}", ys);
        // The point's square is one pixel across.
        let xs: Vec<f32> = outs[7..].iter().map(|o| o[0x70 / 4] * vp[0]).collect();
        assert!((xs.iter().cloned().fold(f32::MIN, f32::max) - xs.iter().cloned().fold(f32::MAX, f32::min) - 1.0).abs() < 1e-3);
    }

    #[test]
    fn near_clipping_cuts_at_the_eye() {
        let v = |x: f32, w: f32, attr: f32| {
            let mut o = [0.0f32; ATTRS];
            o[0x70 / 4] = x;
            o[0x7c / 4] = w;
            o[0x80 / 4] = attr;
            o
        };
        // One vertex behind the eye (w < 0): a quad remains, as two triangles.
        let mut outs = vec![v(0.0, 1.0, 0.0), v(1.0, 1.0, 1.0), v(0.5, -1.0, 2.0)];
        let mut tris = vec![[0, 1, 2]];
        clip_near(&mut tris, &mut outs);
        assert_eq!(tris.len(), 2);
        assert_eq!(outs.len(), 5);
        for &i in tris.iter().flatten() {
            assert!(outs[i][0x7c / 4] > 0.0);
        }
        // The new vertices sit on the near plane, outputs interpolated.
        for o in &outs[3..] {
            assert!((o[0x7c / 4] - NEAR_W).abs() < 1e-6);
            assert!(o[0x80 / 4] > 0.0 && o[0x80 / 4] < 2.0);
        }
        // Wholly behind: gone. In front: untouched.
        let mut outs = vec![v(0.0, -1.0, 0.0), v(1.0, -2.0, 0.0), v(0.5, -1.0, 0.0), v(0.0, 1.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 2.0, 0.0)];
        let mut tris = vec![[0, 1, 2], [3, 4, 5]];
        clip_near(&mut tris, &mut outs);
        assert_eq!(tris, vec![[3, 4, 5]]);
        assert_eq!(outs.len(), 6);
    }

    #[test]
    fn program_ends_at_exit() {
        // control word, MOV32I, EXIT (predicate PT), then garbage.
        let words: [u64; 4] = [0, 0x0103_f800_0000_0007, 0xe300_0000_0007_000f, 0xffff_ffff_ffff_ffff];
        let raw: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let code = program_code(&raw);
        assert_eq!(code.len(), 2);
        assert_eq!(opcode(code[1].1), Some("EXIT"));
    }

    #[test]
    fn bc1_two_colour_block() {
        // c0 = white, c1 = black, all texels index 1 (black).
        let b = [0xff, 0xff, 0, 0, 0x55, 0x55, 0x55, 0x55];
        let t = bc1(&b, true);
        assert_eq!(t[0], [0, 0, 0, 255]);
        assert_eq!(t[15], [0, 0, 0, 255]);
    }
}
