//! Drawing on the host's GPU (SL_HOST_GPU=1): pixel shaders translated to
//! GLSL (`shader::glsl`) run there instead of in the software rasterizer.
//!
//! The vertex stage stays on the CPU (it is cheap); its results go to the
//! GPU as vertex attributes. The part of the render target a draw covers
//! is uploaded, drawn into with the Maxwell blend state mapped to OpenGL,
//! and read back into the renderer's host copy of the surface, from where
//! the software path's write-back and draw reuse carry on unchanged.

use super::Texture;
use crate::soc::shader::glsl::{brx_targets, translate_brx, Translation};
use crate::soc::shader::Program;
use crate::hostgl::*;
use std::collections::HashMap;
use std::ffi::{c_void, CString};
use std::sync::Arc;

/// A compiled pixel program and its vertex shader.
struct GlProgram {
    prog: GLuint,
    tr: Translation,
    /// vec4 attribute groups after the position.
    groups: usize,
}

pub struct GlRenderer {
    h: HostGl,
    /// By pixel program code hash; None when not translated.
    programs: HashMap<u64, Option<GlProgram>>,
    /// Textures by their hash (data and sampler state).
    textures: HashMap<u64, GLuint>,
    /// A magenta texel for missing textures (the software sampler's
    /// colour for them).
    missing: GLuint,
    /// Render target textures and framebuffers by (width, height).
    targets: HashMap<(u32, u32), (GLuint, GLuint)>,
    /// Render targets kept on the GPU between draws: GPU VA -> (texture,
    /// framebuffer, width, height).
    resident: HashMap<u64, (GLuint, GLuint, u32, u32)>,
    /// Storage buffers for constant buffer slots.
    cbuf_buffers: Vec<GLuint>,
    vao: GLuint,
    vbo: GLuint,
    pub draws: u64,
    pub fallbacks: u64,
    /// A GL error happened: draw in software from now on.
    broken: bool,
}

/// One draw for the GPU.
/// A read-back the GPU may still be doing (see `GlRenderer::start_read`).
pub struct PendingRead {
    pbo: GLuint,
    len: isize,
    fence: *const c_void,
}

// SAFETY: only used by the thread that owns the GL context.
unsafe impl Send for PendingRead {}

const GL_PIXEL_PACK_BUFFER: GLenum = 0x88eb;
const GL_STREAM_READ: GLenum = 0x88e1;
const GL_MAP_READ_BIT: GLenum = 0x0001;
const GL_SYNC_GPU_COMMANDS_COMPLETE: GLenum = 0x9117;
const GL_SYNC_FLUSH_COMMANDS_BIT: GLenum = 0x0001;

pub struct GlDraw<'a> {
    pub ps: &'a Program,
    pub ps_hash: u64,
    /// Render target size in pixels and byte order (BGRA or RGBA).
    pub width: u32,
    pub height: u32,
    pub bgra: bool,
    /// Byte offset of pixel (x, y) in `surf`.
    pub offset: &'a dyn Fn(u32, u32) -> usize,
    pub surf: &'a mut [u8],
    /// Covered box: x and y ranges.
    pub bbox: (u32, u32, u32, u32),
    /// Triangles: per vertex screen x, y, 1/w, and its outputs.
    pub tris: Vec<[([f32; 3], &'a [f32]); 3]>,
    pub textures: &'a [(u32, Option<Arc<Texture>>)],
    pub cbufs: &'a [Arc<Vec<u32>>],
    /// Blend registers (separate alpha, then colour and alpha op / source
    /// / destination factors), if blending.
    pub blend: Option<[u32; 7]>,
}

fn gl_factor(f: u32) -> GLenum {
    match f {
        0x1 | 0x4000 => 0,
        0x2 | 0x4001 => 1,
        0x3 | 0x4300 => 0x300,
        0x4 | 0x4301 => 0x301,
        0x5 | 0x4302 => 0x302,
        0x6 | 0x4303 => 0x303,
        0x7 | 0x4304 => 0x304,
        0x8 | 0x4305 => 0x305,
        0x9 | 0x4306 => 0x306,
        0xa | 0x4307 => 0x307,
        _ => 1,
    }
}

fn gl_equation(op: u32) -> GLenum {
    match op {
        2 | 0x800a => 0x800a,
        3 | 0x800b => 0x800b,
        4 | 0x8007 => 0x8007,
        5 | 0x8008 => 0x8008,
        _ => 0x8006,
    }
}

const GL_BGRA: GLenum = 0x80e1;

impl GlRenderer {
    pub fn new() -> Result<GlRenderer, String> {
        let h = HostGl::new()?;
        let gl = &h.gl;
        let (mut vao, mut vbo, mut missing) = (0, 0, 0);
        let mut cbuf_buffers = vec![0; 18];
        unsafe {
            (gl.gen_vertex_arrays)(1, &mut vao);
            (gl.gen_buffers)(1, &mut vbo);
            (gl.gen_buffers)(cbuf_buffers.len() as i32, cbuf_buffers.as_mut_ptr());
            (gl.gen_textures)(1, &mut missing);
            (gl.bind_texture)(GL_TEXTURE_2D, missing);
            let magenta = [255u8, 0, 255, 255];
            (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA8 as i32, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, magenta.as_ptr() as *const c_void);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            (gl.pixel_store_i)(GL_PACK_ALIGNMENT, 1);
            (gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 1);
        }
        crate::info!("GPU: drawing on the host GPU ({})", h.description);
        Ok(GlRenderer { h, programs: HashMap::new(), textures: HashMap::new(), missing, targets: HashMap::new(), resident: HashMap::new(), cbuf_buffers, vao, vbo, draws: 0, fallbacks: 0, broken: false })
    }

    fn program(&mut self, ps: &Program, ps_hash: u64, cbufs: &[Arc<Vec<u32>>]) -> Option<&GlProgram> {
        // Indirect branch targets come from the constant buffers: they are
        // part of what was compiled.
        let cbuf = |slot: u32, o: u32| cbufs.get(slot as usize).and_then(|w| w.get(o as usize / 4)).copied().unwrap_or(0);
        let targets = brx_targets(ps, &cbuf);
        if targets.is_none() && !self.programs.contains_key(&(ps_hash ^ 1)) {
            crate::info!(
                "GPU: pixel shader {:016x} has an indirect branch not through a jump table: drawn in software\n{}",
                ps_hash,
                crate::soc::shader::glsl::brx_report(ps).trim_end()
            );
        }
        let hash = ps_hash ^ targets.as_ref().map_or(1, |t| super::data_hash(super::as_bytes(t)).rotate_left(17));
        if !self.programs.contains_key(&hash) {
            let p = targets.as_deref().and_then(|t| translate_brx(ps, t)).and_then(|tr| {
                let groups = tr.attrs.len().div_ceil(4);
                if groups > 15 {
                    return None;
                }
                let mut vs = String::from("#version 430 core\nlayout(location = 0) in vec2 pos;\n");
                for j in 0..groups {
                    vs += &format!("layout(location = {}) in vec4 g{};\n", j + 1, j);
                }
                for a in &tr.attrs {
                    vs += &format!("noperspective out float a{};\n", a);
                }
                vs += "void main() {\n  gl_Position = vec4(pos, 0.0, 1.0);\n";
                for (n, a) in tr.attrs.iter().enumerate() {
                    vs += &format!("  a{} = g{}.{};\n", a, n / 4, ["x", "y", "z", "w"][n % 4]);
                }
                vs += "}\n";
                match self.h.program(&vs, &tr.source) {
                    Ok(prog) => {
                        if let Some(t) = targets.as_ref().filter(|t| !t.is_empty()) {
                            crate::info!("GPU: pixel shader {:016x} on the host GPU, indirect branch targets {:?}", ps_hash, t);
                        }
                        let gl = &self.h.gl;
                        unsafe {
                            (gl.use_program)(prog);
                            let name = CString::new("origin").unwrap();
                            (gl.uniform_2f)((gl.get_uniform_location)(prog, name.as_ptr()), 0.0, 0.0);
                        }
                        Some(GlProgram { prog, tr, groups })
                    }
                    Err(e) => {
                        crate::warn!("GPU: pixel shader {:016x} did not compile on the host GPU: {}", hash, e.lines().next().unwrap_or(""));
                        None
                    }
                }
            });
            if self.programs.len() >= 512 {
                self.programs.clear();
            }
            self.programs.insert(hash, p);
        }
        self.programs[&hash].as_ref()
    }

    fn texture(&mut self, t: &Texture) -> GLuint {
        if let Some(&id) = self.textures.get(&t.hash) {
            return id;
        }
        let gl = &self.h.gl;
        if self.textures.len() >= 1024 {
            let ids: Vec<GLuint> = self.textures.drain().map(|e| e.1).collect();
            unsafe { (gl.delete_textures)(ids.len() as i32, ids.as_ptr()) };
        }
        let wrap = |m: u32| match m {
            0 => GL_REPEAT,
            1 => GL_MIRRORED_REPEAT,
            _ => GL_CLAMP_TO_EDGE,
        };
        let filter = if t.linear { GL_LINEAR } else { GL_NEAREST };
        let mut id = 0;
        unsafe {
            (gl.gen_textures)(1, &mut id);
            (gl.bind_texture)(GL_TEXTURE_2D, id);
            (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA8 as i32, t.w as i32, t.h as i32, 0, GL_RGBA, GL_UNSIGNED_BYTE, t.rgba.as_ptr() as *const c_void);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap(t.wrap[0]));
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap(t.wrap[1]));
        }
        self.textures.insert(t.hash, id);
        id
    }

    fn target(&mut self, w: u32, h: u32) -> (GLuint, GLuint) {
        let gl = &self.h.gl;
        *self.targets.entry((w, h)).or_insert_with(|| {
            let (mut tex, mut fbo) = (0, 0);
            unsafe {
                (gl.gen_textures)(1, &mut tex);
                (gl.bind_texture)(GL_TEXTURE_2D, tex);
                (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA8 as i32, w as i32, h as i32, 0, GL_RGBA, GL_UNSIGNED_BYTE, std::ptr::null());
                (gl.gen_framebuffers)(1, &mut fbo);
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
                (gl.framebuffer_texture_2d)(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
            }
            (tex, fbo)
        })
    }

    /// A software rasterizer (llvmpipe, softpipe, SwiftShader) rather than
    /// a graphics card: drawing every draw costs CPU time there, so the
    /// draw cache is worth more than keeping targets on the "GPU".
    pub fn is_software(&self) -> bool {
        let d = self.h.description.to_ascii_lowercase();
        ["llvmpipe", "softpipe", "swiftshader", "software"].iter().any(|n| d.contains(n))
    }

    /// Whether the pixel shader can be drawn here (compiled once).
    pub fn can_draw(&mut self, ps: &Program, ps_hash: u64, cbufs: &[Arc<Vec<u32>>]) -> bool {
        !self.broken && self.program(ps, ps_hash, cbufs).is_some()
    }

    /// The GPU-side copy of the render target at `va` (made on first use).
    fn resident_target(&mut self, va: u64, w: u32, h: u32) -> (GLuint, GLuint) {
        if let Some(&(tex, fbo, rw, rh)) = self.resident.get(&va) {
            if (rw, rh) == (w, h) {
                return (tex, fbo);
            }
            let gl = &self.h.gl;
            unsafe {
                (gl.delete_textures)(1, &tex);
            }
        }
        let gl = &self.h.gl;
        let (mut tex, mut fbo) = (0, 0);
        unsafe {
            (gl.gen_textures)(1, &mut tex);
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA8 as i32, w as i32, h as i32, 0, GL_RGBA, GL_UNSIGNED_BYTE, std::ptr::null());
            (gl.gen_framebuffers)(1, &mut fbo);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.framebuffer_texture_2d)(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
        }
        self.resident.insert(va, (tex, fbo, w, h));
        (tex, fbo)
    }

    /// Replace the GPU copy of the render target at `va` with `pixels`
    /// (linear, w x h, 4 bytes each).
    pub fn upload(&mut self, va: u64, w: u32, h: u32, bgra: bool, pixels: &[u8]) {
        let (tex, _) = self.resident_target(va, w, h);
        let gl = &self.h.gl;
        unsafe {
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.tex_sub_image_2d)(GL_TEXTURE_2D, 0, 0, 0, w as i32, h as i32, if bgra { GL_BGRA } else { GL_RGBA }, GL_UNSIGNED_BYTE, pixels.as_ptr() as *const c_void);
        }
    }

    /// Replace a box (x0..x1, y0..y1) of the GPU copy of the render target
    /// at `va` with `pixels` (linear, the box's size, 4 bytes each).
    pub fn upload_box(&mut self, va: u64, w: u32, h: u32, bgra: bool, b: (u32, u32, u32, u32), pixels: &[u8]) {
        let (tex, _) = self.resident_target(va, w, h);
        let (x0, x1, y0, y1) = b;
        let gl = &self.h.gl;
        unsafe {
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.tex_sub_image_2d)(GL_TEXTURE_2D, 0, x0 as i32, y0 as i32, (x1 - x0) as i32, (y1 - y0) as i32, if bgra { GL_BGRA } else { GL_RGBA }, GL_UNSIGNED_BYTE, pixels.as_ptr() as *const c_void);
        }
    }

    /// Clear the GPU copy of the render target at `va` to `rgba` (0..1).
    pub fn clear_resident(&mut self, va: u64, w: u32, h: u32, rgba: [f32; 4]) {
        let (_, fbo) = self.resident_target(va, w, h);
        let gl = &self.h.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.disable)(GL_SCISSOR_TEST);
            (gl.clear_color)(rgba[0], rgba[1], rgba[2], rgba[3]);
            (gl.clear)(0x4000); // GL_COLOR_BUFFER_BIT
        }
    }

    /// Start reading a box of the GPU copy of the render target at `va`
    /// back without waiting for the GPU: into a pixel buffer, with a fence;
    /// `finish_read` collects it.
    pub fn start_read(&mut self, va: u64, w: u32, h: u32, bgra: bool, b: (u32, u32, u32, u32)) -> PendingRead {
        let (_, fbo) = self.resident_target(va, w, h);
        let (x0, x1, y0, y1) = b;
        let len = ((x1 - x0) * (y1 - y0) * 4) as isize;
        let gl = &self.h.gl;
        let mut pbo = 0;
        unsafe {
            (gl.gen_buffers)(1, &mut pbo);
            (gl.bind_buffer)(GL_PIXEL_PACK_BUFFER, pbo);
            (gl.buffer_data)(GL_PIXEL_PACK_BUFFER, len, std::ptr::null(), GL_STREAM_READ);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.read_pixels)(x0 as i32, y0 as i32, (x1 - x0) as i32, (y1 - y0) as i32, if bgra { GL_BGRA } else { GL_RGBA }, GL_UNSIGNED_BYTE, std::ptr::null_mut());
            (gl.bind_buffer)(GL_PIXEL_PACK_BUFFER, 0);
            let fence = (gl.fence_sync)(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
            (gl.flush)();
            PendingRead { pbo, len, fence }
        }
    }

    /// The pixels of a read `start_read` began (waits for the GPU only if it
    /// has not finished yet).
    pub fn finish_read(&mut self, p: PendingRead) -> Vec<u8> {
        let gl = &self.h.gl;
        let mut px = vec![0u8; p.len as usize];
        unsafe {
            (gl.client_wait_sync)(p.fence, GL_SYNC_FLUSH_COMMANDS_BIT, 5_000_000_000);
            (gl.delete_sync)(p.fence);
            (gl.bind_buffer)(GL_PIXEL_PACK_BUFFER, p.pbo);
            let m = (gl.map_buffer_range)(GL_PIXEL_PACK_BUFFER, 0, p.len, GL_MAP_READ_BIT) as *const u8;
            if !m.is_null() {
                std::ptr::copy_nonoverlapping(m, px.as_mut_ptr(), p.len as usize);
                (gl.unmap_buffer)(GL_PIXEL_PACK_BUFFER);
            }
            (gl.bind_buffer)(GL_PIXEL_PACK_BUFFER, 0);
            (gl.delete_buffers)(1, &p.pbo);
        }
        px
    }

    /// Read a box (x0..x1, y0..y1) of the GPU copy of the render target at
    /// `va` back, linear, 4 bytes a pixel.
    pub fn read_back(&mut self, va: u64, w: u32, h: u32, bgra: bool, b: (u32, u32, u32, u32)) -> Vec<u8> {
        let (_, fbo) = self.resident_target(va, w, h);
        let (x0, x1, y0, y1) = b;
        let mut px = vec![0u8; ((x1 - x0) * (y1 - y0) * 4) as usize];
        let gl = &self.h.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.read_pixels)(x0 as i32, y0 as i32, (x1 - x0) as i32, (y1 - y0) as i32, if bgra { GL_BGRA } else { GL_RGBA }, GL_UNSIGNED_BYTE, px.as_mut_ptr() as *mut c_void);
        }
        px
    }

    /// Draw into the GPU copy of the render target at `va`: no upload, no
    /// read-back (the caller keeps track of what is newer).
    pub fn draw_resident(&mut self, va: u64, d: GlDraw) -> bool {
        self.draw_with(d, Some(va))
    }

    /// Draw on the GPU. False: not possible here (use the software path).
    pub fn draw(&mut self, d: GlDraw) -> bool {
        self.draw_with(d, None)
    }

    fn draw_with(&mut self, d: GlDraw, resident: Option<u64>) -> bool {
        if self.broken {
            return false;
        }
        let Some(p) = self.program(d.ps, d.ps_hash, d.cbufs) else {
            self.fallbacks += 1;
            return false;
        };
        let (prog, groups) = (p.prog, p.groups);
        let attrs = p.tr.attrs.clone();
        let tex_handles = p.tr.textures.clone();
        let cbuf_slots = p.tr.cbufs.clone();
        let (x0, x1, y0, y1) = d.bbox;
        if x0 >= x1 || y0 >= y1 {
            return true;
        }
        let (bw, bh) = (x1 - x0, y1 - y0);
        let fmt = if d.bgra { GL_BGRA } else { GL_RGBA };

        // Vertices: position in clip space, then the attributes the
        // shader interpolates (attribute * 1/w; 1/w itself for 0x7c).
        let stride = 2 + 4 * groups;
        let mut verts: Vec<f32> = Vec::with_capacity(d.tris.len() * 3 * stride);
        for tri in &d.tris {
            for (p, out) in tri {
                verts.push(p[0] / d.width as f32 * 2.0 - 1.0);
                verts.push(p[1] / d.height as f32 * 2.0 - 1.0);
                for n in 0..4 * groups {
                    verts.push(match attrs.get(n) {
                        Some(&k) if k == 0x7c / 4 => p[2],
                        Some(&k) => out.get(k as usize).copied().unwrap_or(0.0) * p[2],
                        None => 0.0,
                    });
                }
            }
        }
        // The covered box, as linear pixels (not needed when the target
        // lives on the GPU).
        let mut pixels = vec![0u8; if resident.is_some() { 0 } else { (bw * bh * 4) as usize }];
        for y in 0..if resident.is_some() { 0 } else { bh } {
            for x in 0..bw {
                let o = (d.offset)(x0 + x, y0 + y);
                if let Some(s) = d.surf.get(o..o + 4) {
                    let i = ((y * bw + x) * 4) as usize;
                    pixels[i..i + 4].copy_from_slice(s);
                }
            }
        }
        let tex_ids: Vec<GLuint> = tex_handles
            .iter()
            .map(|h| match d.textures.iter().find(|e| e.0 == *h).and_then(|e| e.1.clone()) {
                Some(t) => self.texture(&t),
                None => self.missing,
            })
            .collect();
        let (target, fbo) = match resident {
            Some(va) => self.resident_target(va, d.width, d.height),
            None => self.target(d.width, d.height),
        };
        let gl = &self.h.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.bind_texture)(GL_TEXTURE_2D, target);
            if resident.is_none() {
                (gl.tex_sub_image_2d)(GL_TEXTURE_2D, 0, x0 as i32, y0 as i32, bw as i32, bh as i32, fmt, GL_UNSIGNED_BYTE, pixels.as_ptr() as *const c_void);
            }
            (gl.viewport)(0, 0, d.width as i32, d.height as i32);
            (gl.enable)(GL_SCISSOR_TEST);
            (gl.scissor)(x0 as i32, y0 as i32, bw as i32, bh as i32);
            for (n, &id) in tex_ids.iter().enumerate() {
                (gl.active_texture)(GL_TEXTURE0 + n as u32);
                (gl.bind_texture)(GL_TEXTURE_2D, id);
            }
            (gl.active_texture)(GL_TEXTURE0);
            for &slot in &cbuf_slots {
                let Some(&buf) = self.cbuf_buffers.get(slot as usize) else { continue };
                let words: &[u32] = d.cbufs.get(slot as usize).map_or(&[0], |w| if w.is_empty() { &[0] } else { &w[..] });
                (gl.bind_buffer)(GL_SHADER_STORAGE_BUFFER, buf);
                (gl.buffer_data)(GL_SHADER_STORAGE_BUFFER, (words.len() * 4) as isize, words.as_ptr() as *const c_void, GL_STREAM_DRAW);
                (gl.bind_buffer_base)(GL_SHADER_STORAGE_BUFFER, slot, buf);
            }
            match d.blend {
                Some(b) => {
                    (gl.enable)(GL_BLEND);
                    let (ca, aa) = ((b[1], b[2], b[3]), super::alpha_blend(&b));
                    (gl.blend_equation_separate)(gl_equation(ca.0), gl_equation(aa.0));
                    (gl.blend_func_separate)(gl_factor(ca.1), gl_factor(ca.2), gl_factor(aa.1), gl_factor(aa.2));
                }
                None => (gl.disable)(GL_BLEND),
            }
            (gl.use_program)(prog);
            (gl.bind_vertex_array)(self.vao);
            (gl.bind_buffer)(GL_ARRAY_BUFFER, self.vbo);
            (gl.buffer_data)(GL_ARRAY_BUFFER, (verts.len() * 4) as isize, verts.as_ptr() as *const c_void, GL_STREAM_DRAW);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, 0, (stride * 4) as i32, std::ptr::null());
            (gl.enable_vertex_attrib_array)(0);
            for j in 0..groups {
                (gl.vertex_attrib_pointer)(j as u32 + 1, 4, GL_FLOAT, 0, (stride * 4) as i32, ((2 + 4 * j) * 4) as *const c_void);
                (gl.enable_vertex_attrib_array)(j as u32 + 1);
            }
            (gl.draw_arrays)(GL_TRIANGLES, 0, (d.tris.len() * 3) as i32);
            if resident.is_none() {
                (gl.read_pixels)(x0 as i32, y0 as i32, bw as i32, bh as i32, fmt, GL_UNSIGNED_BYTE, pixels.as_mut_ptr() as *mut c_void);
            }
            (gl.disable)(GL_SCISSOR_TEST);
            let err = (gl.get_error)();
            if err != 0 {
                crate::warn!("GPU: host GPU error {:#x}; drawing in software from now on", err);
                self.broken = true;
                return false;
            }
        }
        for y in 0..if resident.is_some() { 0 } else { bh } {
            for x in 0..bw {
                let o = (d.offset)(x0 + x, y0 + y);
                if let Some(s) = d.surf.get_mut(o..o + 4) {
                    let i = ((y * bw + x) * 4) as usize;
                    s.copy_from_slice(&pixels[i..i + 4]);
                }
            }
        }
        self.draws += 1;
        true
    }
}
