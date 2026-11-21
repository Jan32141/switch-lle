//! The host's GPU through OpenGL 4.3 core, for rendering.
//!
//! libEGL is loaded at run time (no build-time dependency, and machines
//! without it simply keep the software renderer). The context is headless:
//! drawing goes to framebuffer objects whose pixels are read back into
//! guest memory. EGL displays are tried in order: an EGL device (NVIDIA's
//! driver), Mesa's surfaceless platform, then the default display.
//!
//! On Windows (no EGL there) the context comes from WGL: a hidden window
//! for the pixel format, a legacy context to reach
//! wglCreateContextAttribsARB, then the 4.3 core context.

use std::ffi::{c_char, c_int, c_uint, c_void, CStr, CString};

use crate::dl::{open as dlopen, sym as dlsym};
const RTLD_NOW: c_int = 2;

type EglDisplay = *mut c_void;
type EglConfig = *mut c_void;
type EglContext = *mut c_void;

const EGL_NONE: i32 = 0x3038;
const EGL_RENDERABLE_TYPE: i32 = 0x3040;
const EGL_OPENGL_BIT: i32 = 0x0008;
const EGL_SURFACE_TYPE: i32 = 0x3033;
const EGL_OPENGL_API: u32 = 0x30a2;
const EGL_CONTEXT_MAJOR_VERSION: i32 = 0x3098;
const EGL_CONTEXT_MINOR_VERSION: i32 = 0x30fb;
const EGL_CONTEXT_OPENGL_PROFILE_MASK: i32 = 0x30fd;
const EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT: i32 = 1;
const EGL_PLATFORM_DEVICE_EXT: u32 = 0x313f;
const EGL_PLATFORM_SURFACELESS_MESA: u32 = 0x31dd;

pub type GLenum = c_uint;
pub type GLuint = c_uint;
pub type GLint = c_int;
pub type GLsizei = c_int;

pub const GL_TEXTURE_2D: GLenum = 0x0de1;
pub const GL_RGBA: GLenum = 0x1908;
pub const GL_RGBA8: GLenum = 0x8058;
pub const GL_UNSIGNED_BYTE: GLenum = 0x1401;
pub const GL_FLOAT: GLenum = 0x1406;
pub const GL_FRAMEBUFFER: GLenum = 0x8d40;
pub const GL_COLOR_ATTACHMENT0: GLenum = 0x8ce0;
pub const GL_FRAMEBUFFER_COMPLETE: GLenum = 0x8cd5;
pub const GL_COLOR_BUFFER_BIT: GLenum = 0x4000;
pub const GL_TEXTURE_MIN_FILTER: GLenum = 0x2801;
pub const GL_TEXTURE_MAG_FILTER: GLenum = 0x2800;
pub const GL_TEXTURE_WRAP_S: GLenum = 0x2802;
pub const GL_TEXTURE_WRAP_T: GLenum = 0x2803;
pub const GL_NEAREST: GLint = 0x2600;
pub const GL_LINEAR: GLint = 0x2601;
pub const GL_REPEAT: GLint = 0x2901;
pub const GL_MIRRORED_REPEAT: GLint = 0x8370;
pub const GL_CLAMP_TO_EDGE: GLint = 0x812f;
pub const GL_VERTEX_SHADER: GLenum = 0x8b31;
pub const GL_FRAGMENT_SHADER: GLenum = 0x8b30;
pub const GL_COMPILE_STATUS: GLenum = 0x8b81;
pub const GL_LINK_STATUS: GLenum = 0x8b82;
pub const GL_ARRAY_BUFFER: GLenum = 0x8892;
pub const GL_UNIFORM_BUFFER: GLenum = 0x8a11;
pub const GL_SHADER_STORAGE_BUFFER: GLenum = 0x90d2;
pub const GL_RGBA32F: GLenum = 0x8814;
pub const GL_STREAM_DRAW: GLenum = 0x88e0;
pub const GL_TRIANGLES: GLenum = 0x0004;
pub const GL_BLEND: GLenum = 0x0be2;
pub const GL_SCISSOR_TEST: GLenum = 0x0c11;
pub const GL_TEXTURE0: GLenum = 0x84c0;
pub const GL_PACK_ALIGNMENT: GLenum = 0x0d05;
pub const GL_UNPACK_ALIGNMENT: GLenum = 0x0cf5;
pub const GL_VERSION: GLenum = 0x1f02;
pub const GL_RENDERER: GLenum = 0x1f01;

/// Declares the GL entry points: a struct of function pointers and its
/// loader.
macro_rules! gl_fns {
    ($($name:ident = $sym:literal : fn($($arg:ty),*) $(-> $ret:ty)?;)*) => {
        #[allow(non_snake_case)]
        pub struct Gl {
            $(pub $name: unsafe extern "C" fn($($arg),*) $(-> $ret)?,)*
        }

        impl Gl {
            fn load(get: &dyn Fn(&str) -> *mut c_void) -> Result<Gl, String> {
                Ok(Gl {
                    $($name: {
                        let p = get($sym);
                        if p.is_null() {
                            return Err(format!("missing GL function {}", $sym));
                        }
                        // SAFETY: the driver's entry point with this signature.
                        unsafe { std::mem::transmute::<*mut c_void, unsafe extern "C" fn($($arg),*) $(-> $ret)?>(p) }
                    },)*
                })
            }
        }
    };
}

gl_fns! {
    get_string = "glGetString": fn(GLenum) -> *const u8;
    get_error = "glGetError": fn() -> GLenum;
    gen_textures = "glGenTextures": fn(GLsizei, *mut GLuint);
    delete_textures = "glDeleteTextures": fn(GLsizei, *const GLuint);
    bind_texture = "glBindTexture": fn(GLenum, GLuint);
    active_texture = "glActiveTexture": fn(GLenum);
    tex_image_2d = "glTexImage2D": fn(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, *const c_void);
    tex_sub_image_2d = "glTexSubImage2D": fn(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, *const c_void);
    tex_parameter_i = "glTexParameteri": fn(GLenum, GLenum, GLint);
    pixel_store_i = "glPixelStorei": fn(GLenum, GLint);
    gen_framebuffers = "glGenFramebuffers": fn(GLsizei, *mut GLuint);
    delete_framebuffers = "glDeleteFramebuffers": fn(GLsizei, *const GLuint);
    bind_framebuffer = "glBindFramebuffer": fn(GLenum, GLuint);
    framebuffer_texture_2d = "glFramebufferTexture2D": fn(GLenum, GLenum, GLenum, GLuint, GLint);
    check_framebuffer_status = "glCheckFramebufferStatus": fn(GLenum) -> GLenum;
    viewport = "glViewport": fn(GLint, GLint, GLsizei, GLsizei);
    scissor = "glScissor": fn(GLint, GLint, GLsizei, GLsizei);
    clear_color = "glClearColor": fn(f32, f32, f32, f32);
    clear = "glClear": fn(GLenum);
    read_pixels = "glReadPixels": fn(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, *mut c_void);
    enable = "glEnable": fn(GLenum);
    disable = "glDisable": fn(GLenum);
    blend_func_separate = "glBlendFuncSeparate": fn(GLenum, GLenum, GLenum, GLenum);
    blend_equation_separate = "glBlendEquationSeparate": fn(GLenum, GLenum);
    color_mask = "glColorMask": fn(u8, u8, u8, u8);
    create_shader = "glCreateShader": fn(GLenum) -> GLuint;
    delete_shader = "glDeleteShader": fn(GLuint);
    shader_source = "glShaderSource": fn(GLuint, GLsizei, *const *const c_char, *const GLint);
    compile_shader = "glCompileShader": fn(GLuint);
    get_shader_iv = "glGetShaderiv": fn(GLuint, GLenum, *mut GLint);
    get_shader_info_log = "glGetShaderInfoLog": fn(GLuint, GLsizei, *mut GLsizei, *mut c_char);
    create_program = "glCreateProgram": fn() -> GLuint;
    attach_shader = "glAttachShader": fn(GLuint, GLuint);
    link_program = "glLinkProgram": fn(GLuint);
    get_program_iv = "glGetProgramiv": fn(GLuint, GLenum, *mut GLint);
    get_program_info_log = "glGetProgramInfoLog": fn(GLuint, GLsizei, *mut GLsizei, *mut c_char);
    use_program = "glUseProgram": fn(GLuint);
    get_uniform_location = "glGetUniformLocation": fn(GLuint, *const c_char) -> GLint;
    uniform_1i = "glUniform1i": fn(GLint, GLint);
    uniform_4f = "glUniform4f": fn(GLint, f32, f32, f32, f32);
    uniform_2f = "glUniform2f": fn(GLint, f32, f32);
    uniform_1fv = "glUniform1fv": fn(GLint, GLsizei, *const f32);
    delete_program = "glDeleteProgram": fn(GLuint);
    delete_buffers = "glDeleteBuffers": fn(GLsizei, *const GLuint);
    buffer_sub_data = "glBufferSubData": fn(GLenum, isize, isize, *const c_void);
    get_buffer_sub_data = "glGetBufferSubData": fn(GLenum, isize, isize, *mut c_void);
    gen_vertex_arrays = "glGenVertexArrays": fn(GLsizei, *mut GLuint);
    bind_vertex_array = "glBindVertexArray": fn(GLuint);
    gen_buffers = "glGenBuffers": fn(GLsizei, *mut GLuint);
    bind_buffer = "glBindBuffer": fn(GLenum, GLuint);
    bind_buffer_base = "glBindBufferBase": fn(GLenum, GLuint, GLuint);
    buffer_data = "glBufferData": fn(GLenum, isize, *const c_void, GLenum);
    map_buffer_range = "glMapBufferRange": fn(GLenum, isize, isize, GLenum) -> *mut c_void;
    unmap_buffer = "glUnmapBuffer": fn(GLenum) -> u8;
    fence_sync = "glFenceSync": fn(GLenum, GLenum) -> *const c_void;
    client_wait_sync = "glClientWaitSync": fn(*const c_void, GLenum, u64) -> GLenum;
    delete_sync = "glDeleteSync": fn(*const c_void);
    flush = "glFlush": fn();
    vertex_attrib_pointer = "glVertexAttribPointer": fn(GLuint, GLint, GLenum, u8, GLsizei, *const c_void);
    enable_vertex_attrib_array = "glEnableVertexAttribArray": fn(GLuint);
    draw_arrays = "glDrawArrays": fn(GLenum, GLint, GLsizei);
    finish = "glFinish": fn();
}

/// A headless OpenGL context, current on the thread that made it.
pub struct HostGl {
    pub gl: Gl,
    /// "renderer (version)" as the driver reports it.
    pub description: String,
    _display: EglDisplay,
    _context: EglContext,
}

/// The EGL entry points used to set the context up.
struct Egl {
    get_proc_address: unsafe extern "C" fn(*const c_char) -> *mut c_void,
    get_display: unsafe extern "C" fn(*mut c_void) -> EglDisplay,
    initialize: unsafe extern "C" fn(EglDisplay, *mut i32, *mut i32) -> u32,
    choose_config: unsafe extern "C" fn(EglDisplay, *const i32, *mut EglConfig, i32, *mut i32) -> u32,
    bind_api: unsafe extern "C" fn(u32) -> u32,
    create_context: unsafe extern "C" fn(EglDisplay, EglConfig, EglContext, *const i32) -> EglContext,
    make_current: unsafe extern "C" fn(EglDisplay, *mut c_void, *mut c_void, EglContext) -> u32,
}

impl Egl {
    fn load() -> Result<Egl, String> {
        let lib = unsafe { dlopen(c"libEGL.so.1".as_ptr(), RTLD_NOW) };
        if lib.is_null() {
            return Err("libEGL.so.1 not found".into());
        }
        let sym = |name: &str| {
            let c = CString::new(name).unwrap();
            // SAFETY: lib is a valid handle.
            let p = unsafe { dlsym(lib, c.as_ptr()) };
            if p.is_null() { Err(format!("libEGL lacks {}", name)) } else { Ok(p) }
        };
        // SAFETY: the EGL 1.4 entry points with these signatures.
        unsafe {
            Ok(Egl {
                get_proc_address: std::mem::transmute(sym("eglGetProcAddress")?),
                get_display: std::mem::transmute(sym("eglGetDisplay")?),
                initialize: std::mem::transmute(sym("eglInitialize")?),
                choose_config: std::mem::transmute(sym("eglChooseConfig")?),
                bind_api: std::mem::transmute(sym("eglBindAPI")?),
                create_context: std::mem::transmute(sym("eglCreateContext")?),
                make_current: std::mem::transmute(sym("eglMakeCurrent")?),
            })
        }
    }

    fn ext<T>(&self, name: &str) -> Option<T> {
        let c = CString::new(name).unwrap();
        // SAFETY: eglGetProcAddress takes any name.
        let p = unsafe { (self.get_proc_address)(c.as_ptr()) };
        // SAFETY: T is the extension's function pointer type.
        (!p.is_null()).then(|| unsafe { std::mem::transmute_copy(&p) })
    }

    /// Displays to try, best first.
    fn displays(&self) -> Vec<(EglDisplay, &'static str)> {
        type PlatformDisplay = unsafe extern "C" fn(u32, *mut c_void, *const i32) -> EglDisplay;
        type QueryDevices = unsafe extern "C" fn(i32, *mut *mut c_void, *mut i32) -> u32;
        let mut out = Vec::new();
        let platform: Option<PlatformDisplay> = self.ext("eglGetPlatformDisplayEXT");
        if let (Some(platform), Some(query)) = (platform, self.ext::<QueryDevices>("eglQueryDevicesEXT")) {
            let mut devices = [std::ptr::null_mut(); 8];
            let mut n = 0;
            // SAFETY: room for 8 devices.
            if unsafe { query(8, devices.as_mut_ptr(), &mut n) } != 0 {
                for &d in &devices[..n.clamp(0, 8) as usize] {
                    // SAFETY: a device from eglQueryDevicesEXT.
                    out.push((unsafe { platform(EGL_PLATFORM_DEVICE_EXT, d, std::ptr::null()) }, "EGL device"));
                }
            }
        }
        if let Some(platform) = platform {
            // SAFETY: the surfaceless platform takes EGL_DEFAULT_DISPLAY.
            out.push((unsafe { platform(EGL_PLATFORM_SURFACELESS_MESA, std::ptr::null_mut(), std::ptr::null()) }, "surfaceless"));
        }
        // SAFETY: EGL_DEFAULT_DISPLAY.
        out.push((unsafe { (self.get_display)(std::ptr::null_mut()) }, "default display"));
        out.retain(|(d, _)| !d.is_null());
        out
    }
}

impl HostGl {
    /// Create a context and make it current on this thread.
    pub fn new() -> Result<HostGl, String> {
        #[cfg(windows)]
        return wgl::new_context();
        #[cfg(not(windows))]
        Self::new_egl()
    }

    #[cfg_attr(windows, allow(dead_code))]
    fn new_egl() -> Result<HostGl, String> {
        let egl = Egl::load()?;
        let mut errors = Vec::new();
        for (display, kind) in egl.displays() {
            match Self::on_display(&egl, display) {
                Ok(h) => {
                    crate::info!("host GPU: {} ({})", h.description, kind);
                    return Ok(h);
                }
                Err(e) => errors.push(format!("{}: {}", kind, e)),
            }
        }
        Err(if errors.is_empty() { "no EGL display".into() } else { errors.join("; ") })
    }

    fn on_display(egl: &Egl, display: EglDisplay) -> Result<HostGl, String> {
        let (mut major, mut minor) = (0, 0);
        // SAFETY: a display from Egl::displays.
        if unsafe { (egl.initialize)(display, &mut major, &mut minor) } == 0 {
            return Err("eglInitialize failed".into());
        }
        if unsafe { (egl.bind_api)(EGL_OPENGL_API) } == 0 {
            return Err("no desktop OpenGL".into());
        }
        // Rendering only goes to framebuffer objects: no surface needed.
        let attrs = [EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_SURFACE_TYPE, 0, EGL_NONE];
        let mut config = std::ptr::null_mut();
        let mut n = 0;
        if unsafe { (egl.choose_config)(display, attrs.as_ptr(), &mut config, 1, &mut n) } == 0 || n == 0 {
            return Err("no OpenGL config".into());
        }
        let ctx_attrs = [
            EGL_CONTEXT_MAJOR_VERSION,
            4,
            EGL_CONTEXT_MINOR_VERSION,
            3,
            EGL_CONTEXT_OPENGL_PROFILE_MASK,
            EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT,
            EGL_NONE,
        ];
        let context = unsafe { (egl.create_context)(display, config, std::ptr::null_mut(), ctx_attrs.as_ptr()) };
        if context.is_null() {
            return Err("no OpenGL 4.3 core context".into());
        }
        if unsafe { (egl.make_current)(display, std::ptr::null_mut(), std::ptr::null_mut(), context) } == 0 {
            return Err("cannot make the context current without a surface".into());
        }
        let gl = Gl::load(&|name| {
            let c = CString::new(name).unwrap();
            // SAFETY: eglGetProcAddress takes any name.
            unsafe { (egl.get_proc_address)(c.as_ptr()) }
        })?;
        let text = |e| {
            // SAFETY: glGetString returns a static string or null.
            let p = unsafe { (gl.get_string)(e) };
            if p.is_null() { String::new() } else { unsafe { CStr::from_ptr(p as *const c_char) }.to_string_lossy().into_owned() }
        };
        let description = format!("{} ({})", text(GL_RENDERER), text(GL_VERSION));
        Ok(HostGl { gl, description, _display: display, _context: context })
    }

    /// Compile and link a program from vertex and fragment GLSL.
    pub fn program(&self, vs: &str, fs: &str) -> Result<GLuint, String> {
        let gl = &self.gl;
        let shader = |kind, src: &str| -> Result<GLuint, String> {
            unsafe {
                let s = (gl.create_shader)(kind);
                let c = CString::new(src).map_err(|e| e.to_string())?;
                let p = c.as_ptr();
                (gl.shader_source)(s, 1, &p, std::ptr::null());
                (gl.compile_shader)(s);
                let mut ok = 0;
                (gl.get_shader_iv)(s, GL_COMPILE_STATUS, &mut ok);
                if ok == 0 {
                    let mut log = vec![0u8; 4096];
                    let mut len = 0;
                    (gl.get_shader_info_log)(s, log.len() as i32, &mut len, log.as_mut_ptr() as *mut c_char);
                    (gl.delete_shader)(s);
                    return Err(String::from_utf8_lossy(&log[..len.max(0) as usize]).into_owned());
                }
                Ok(s)
            }
        };
        let (v, f) = (shader(GL_VERTEX_SHADER, vs)?, shader(GL_FRAGMENT_SHADER, fs)?);
        unsafe {
            let p = (gl.create_program)();
            (gl.attach_shader)(p, v);
            (gl.attach_shader)(p, f);
            (gl.link_program)(p);
            (gl.delete_shader)(v);
            (gl.delete_shader)(f);
            let mut ok = 0;
            (gl.get_program_iv)(p, GL_LINK_STATUS, &mut ok);
            if ok == 0 {
                let mut log = vec![0u8; 4096];
                let mut len = 0;
                (gl.get_program_info_log)(p, log.len() as i32, &mut len, log.as_mut_ptr() as *mut c_char);
                return Err(String::from_utf8_lossy(&log[..len.max(0) as usize]).into_owned());
            }
            Ok(p)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Draw a triangle into an offscreen target and read it back. Skipped
    /// (passes) where the machine has no OpenGL.
    #[test]
    fn draws_offscreen() {
        let h = match HostGl::new() {
            Ok(h) => h,
            Err(e) => {
                eprintln!("no host OpenGL here, skipped: {}", e);
                return;
            }
        };
        eprintln!("host OpenGL: {}", h.description);
        let gl = &h.gl;
        let prog = h
            .program(
                "#version 430 core\nlayout(location=0) in vec2 p;\nvoid main(){gl_Position=vec4(p,0,1);}",
                "#version 430 core\nout vec4 c;\nvoid main(){c=vec4(1.0,0.5,0.0,1.0);}",
            )
            .unwrap();
        unsafe {
            let (mut tex, mut fbo, mut vao, mut vbo) = (0, 0, 0, 0);
            (gl.gen_textures)(1, &mut tex);
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA8 as i32, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, std::ptr::null());
            (gl.gen_framebuffers)(1, &mut fbo);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.framebuffer_texture_2d)(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
            assert_eq!((gl.check_framebuffer_status)(GL_FRAMEBUFFER), GL_FRAMEBUFFER_COMPLETE);
            (gl.viewport)(0, 0, 16, 16);
            (gl.clear_color)(0.0, 0.0, 1.0, 1.0);
            (gl.clear)(GL_COLOR_BUFFER_BIT);
            // Covers the left half (x < 0 in clip space).
            let tri: [f32; 6] = [-1.0, -1.0, 0.0, -1.0, -1.0, 3.0];
            (gl.gen_vertex_arrays)(1, &mut vao);
            (gl.bind_vertex_array)(vao);
            (gl.gen_buffers)(1, &mut vbo);
            (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
            (gl.buffer_data)(GL_ARRAY_BUFFER, 24, tri.as_ptr() as *const c_void, GL_STREAM_DRAW);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, 0, 8, std::ptr::null());
            (gl.enable_vertex_attrib_array)(0);
            (gl.use_program)(prog);
            (gl.draw_arrays)(GL_TRIANGLES, 0, 3);
            let mut px = vec![0u8; 16 * 16 * 4];
            (gl.pixel_store_i)(GL_PACK_ALIGNMENT, 1);
            (gl.read_pixels)(0, 0, 16, 16, GL_RGBA, GL_UNSIGNED_BYTE, px.as_mut_ptr() as *mut c_void);
            assert_eq!((gl.get_error)(), 0);
            let at = |x: usize, y: usize| &px[(y * 16 + x) * 4..][..4];
            assert_eq!(at(2, 8), &[255, 128, 0, 255], "drawn half");
            assert_eq!(at(13, 8), &[0, 0, 255, 255], "cleared half");
        }
    }
}

/// OpenGL 4.3 core through WGL (Windows).
#[cfg(windows)]
mod wgl {
    use super::*;

    #[repr(C)]
    struct WndClassExW {
        cb_size: u32,
        style: u32,
        wnd_proc: extern "system" fn(isize, u32, usize, isize) -> isize,
        cls_extra: i32,
        wnd_extra: i32,
        instance: isize,
        icon: isize,
        cursor: isize,
        background: isize,
        menu_name: *const u16,
        class_name: *const u16,
        icon_sm: isize,
    }

    #[repr(C)]
    #[derive(Default)]
    struct PixelFormatDescriptor {
        size: u16,
        version: u16,
        flags: u32,
        pixel_type: u8,
        color_bits: u8,
        red_bits: u8,
        red_shift: u8,
        green_bits: u8,
        green_shift: u8,
        blue_bits: u8,
        blue_shift: u8,
        alpha_bits: u8,
        alpha_shift: u8,
        accum_bits: u8,
        accum_red_bits: u8,
        accum_green_bits: u8,
        accum_blue_bits: u8,
        accum_alpha_bits: u8,
        depth_bits: u8,
        stencil_bits: u8,
        aux_buffers: u8,
        layer_type: u8,
        reserved: u8,
        layer_mask: u32,
        visible_mask: u32,
        damage_mask: u32,
    }

    #[link(name = "user32")]
    extern "system" {
        fn RegisterClassExW(c: *const WndClassExW) -> u16;
        fn CreateWindowExW(
            ex_style: u32,
            class: *const u16,
            title: *const u16,
            style: u32,
            x: i32,
            y: i32,
            w: i32,
            h: i32,
            parent: isize,
            menu: isize,
            instance: isize,
            param: *mut c_void,
        ) -> isize;
        fn DefWindowProcW(h: isize, msg: u32, w: usize, l: isize) -> isize;
        fn GetDC(h: isize) -> isize;
    }

    #[link(name = "gdi32")]
    extern "system" {
        fn ChoosePixelFormat(dc: isize, pfd: *const PixelFormatDescriptor) -> i32;
        fn SetPixelFormat(dc: isize, format: i32, pfd: *const PixelFormatDescriptor) -> i32;
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn GetModuleHandleW(name: *const u16) -> isize;
    }

    #[link(name = "opengl32")]
    extern "system" {
        fn wglCreateContext(dc: isize) -> isize;
        fn wglDeleteContext(rc: isize) -> i32;
        fn wglMakeCurrent(dc: isize, rc: isize) -> i32;
        fn wglGetProcAddress(name: *const c_char) -> *mut c_void;
    }

    type CreateContextAttribs = unsafe extern "system" fn(isize, isize, *const i32) -> isize;
    const WGL_CONTEXT_MAJOR_VERSION_ARB: i32 = 0x2091;
    const WGL_CONTEXT_MINOR_VERSION_ARB: i32 = 0x2092;
    const WGL_CONTEXT_PROFILE_MASK_ARB: i32 = 0x9126;
    const WGL_CONTEXT_CORE_PROFILE_BIT_ARB: i32 = 1;

    extern "system" fn wnd_proc(h: isize, msg: u32, w: usize, l: isize) -> isize {
        // SAFETY: plain Win32 call with this message's arguments.
        unsafe { DefWindowProcW(h, msg, w, l) }
    }

    fn wide(s: &str) -> Vec<u16> {
        s.encode_utf16().chain(Some(0)).collect()
    }

    /// Create the context and make it current on this thread.
    pub fn new_context() -> Result<HostGl, String> {
        // SAFETY: Win32 / WGL calls with valid structures; every handle is
        // checked before use.
        unsafe {
            let instance = GetModuleHandleW(std::ptr::null());
            let class = wide("switch-lle-gl");
            let wc = WndClassExW {
                cb_size: std::mem::size_of::<WndClassExW>() as u32,
                style: 0x20, // CS_OWNDC
                wnd_proc,
                cls_extra: 0,
                wnd_extra: 0,
                instance,
                icon: 0,
                cursor: 0,
                background: 0,
                menu_name: std::ptr::null(),
                class_name: class.as_ptr(),
                icon_sm: 0,
            };
            RegisterClassExW(&wc);
            // A hidden window: only its pixel format matters (drawing goes
            // to framebuffer objects).
            let hwnd = CreateWindowExW(0, class.as_ptr(), class.as_ptr(), 0, 0, 0, 16, 16, 0, 0, instance, std::ptr::null_mut());
            if hwnd == 0 {
                return Err("cannot create the GL window".into());
            }
            let dc = GetDC(hwnd);
            let pfd = PixelFormatDescriptor {
                size: std::mem::size_of::<PixelFormatDescriptor>() as u16,
                version: 1,
                flags: 0x4 | 0x20 | 0x1, // DRAW_TO_WINDOW | SUPPORT_OPENGL | DOUBLEBUFFER
                color_bits: 32,
                depth_bits: 24,
                stencil_bits: 8,
                ..Default::default()
            };
            let format = ChoosePixelFormat(dc, &pfd);
            if format == 0 || SetPixelFormat(dc, format, &pfd) == 0 {
                return Err("no OpenGL pixel format".into());
            }
            let legacy = wglCreateContext(dc);
            if legacy == 0 || wglMakeCurrent(dc, legacy) == 0 {
                return Err("no OpenGL context".into());
            }
            let create = wglGetProcAddress(c"wglCreateContextAttribsARB".as_ptr());
            if create.is_null() {
                return Err("no wglCreateContextAttribsARB".into());
            }
            let create: CreateContextAttribs = std::mem::transmute(create);
            let attrs = [
                WGL_CONTEXT_MAJOR_VERSION_ARB,
                4,
                WGL_CONTEXT_MINOR_VERSION_ARB,
                3,
                WGL_CONTEXT_PROFILE_MASK_ARB,
                WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
                0,
            ];
            let context = create(dc, 0, attrs.as_ptr());
            wglMakeCurrent(0, 0);
            wglDeleteContext(legacy);
            if context == 0 {
                return Err("no OpenGL 4.3 core context".into());
            }
            if wglMakeCurrent(dc, context) == 0 {
                return Err("cannot make the OpenGL context current".into());
            }
            // OpenGL 1.1 functions come from opengl32.dll, the rest from
            // the driver through wglGetProcAddress (which then returns
            // null, or 1, 2, 3 or -1 on some drivers).
            let opengl32 = crate::dl::open(c"opengl32.dll".as_ptr(), 0);
            let gl = Gl::load(&|name| {
                let c = CString::new(name).unwrap();
                let p = wglGetProcAddress(c.as_ptr());
                if matches!(p as isize, 0 | 1 | 2 | 3 | -1) {
                    crate::dl::sym(opengl32, c.as_ptr())
                } else {
                    p
                }
            })?;
            let text = |e| {
                let p = (gl.get_string)(e);
                if p.is_null() { String::new() } else { CStr::from_ptr(p as *const c_char).to_string_lossy().into_owned() }
            };
            let description = format!("{} ({})", text(GL_RENDERER), text(GL_VERSION));
            crate::info!("host GPU: {} (WGL)", description);
            Ok(HostGl { gl, description, _display: dc as *mut c_void, _context: context as *mut c_void })
        }
    }
}
