//! switch-lle as an Android app: a NativeActivity (no Java code) whose
//! library is this one. Android calls `ANativeActivity_onCreate`; the app
//! shows the setup (`switch_lle::touchui`: which console, which files),
//! then runs the emulator on its own thread; its window and input go
//! through `switch_lle::window::android`, with an on-screen keyboard
//! under the picture.

#![allow(dead_code)]
// The command line front end, unchanged: `run_with_args` is its entry.
#[path = "../../src/main.rs"]
mod app;

use std::ffi::{c_char, c_void, CStr};
use std::io::Write;
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};
use std::sync::Mutex;
use switch_lle::launcher::Machine;
use switch_lle::touchui::{self, Action, KeyOut, Keyboard, Setup, Touch};
use switch_lle::window::android as win;
use switch_lle::window::Event;

// ---------------------------------------------------------------- NDK API

#[repr(C)]
pub struct ANativeActivity {
    callbacks: *mut Callbacks,
    vm: *mut c_void,
    env: *mut c_void,
    clazz: *mut c_void,
    internal_data_path: *const c_char,
    external_data_path: *const c_char,
    sdk_version: i32,
    instance: *mut c_void,
    asset_manager: *mut c_void,
    obb_path: *const c_char,
}

pub type Act = *mut ANativeActivity;
pub type Ptr = *mut c_void;

#[repr(C)]
pub struct Callbacks {
    on_start: Option<extern "C" fn(Act)>,
    on_resume: Option<extern "C" fn(Act)>,
    on_save_instance_state: Option<extern "C" fn(Act, *mut usize) -> Ptr>,
    on_pause: Option<extern "C" fn(Act)>,
    on_stop: Option<extern "C" fn(Act)>,
    on_destroy: Option<extern "C" fn(Act)>,
    on_window_focus_changed: Option<extern "C" fn(Act, i32)>,
    on_native_window_created: Option<extern "C" fn(Act, Ptr)>,
    on_native_window_resized: Option<extern "C" fn(Act, Ptr)>,
    on_native_window_redraw_needed: Option<extern "C" fn(Act, Ptr)>,
    on_native_window_destroyed: Option<extern "C" fn(Act, Ptr)>,
    on_input_queue_created: Option<extern "C" fn(Act, Ptr)>,
    on_input_queue_destroyed: Option<extern "C" fn(Act, Ptr)>,
    on_content_rect_changed: Option<extern "C" fn(Act, Ptr)>,
    on_configuration_changed: Option<extern "C" fn(Act)>,
    on_low_memory: Option<extern "C" fn(Act)>,
}

#[repr(C)]
struct WindowBuffer {
    width: i32,
    height: i32,
    stride: i32,
    format: i32,
    bits: *mut u8,
    reserved: [u32; 6],
}

const WINDOW_FORMAT_RGBX_8888: i32 = 2;

#[link(name = "android")]
extern "C" {
    fn ANativeActivity_finish(a: Act);
    fn ANativeWindow_acquire(w: Ptr);
    fn ANativeWindow_release(w: Ptr);
    fn ANativeWindow_getWidth(w: Ptr) -> i32;
    fn ANativeWindow_getHeight(w: Ptr) -> i32;
    fn ANativeWindow_setBuffersGeometry(w: Ptr, width: i32, height: i32, format: i32) -> i32;
    fn ANativeWindow_lock(w: Ptr, out: *mut WindowBuffer, dirty: Ptr) -> i32;
    fn ANativeWindow_unlockAndPost(w: Ptr) -> i32;
    fn ALooper_prepare(opts: i32) -> Ptr;
    fn ALooper_pollOnce(timeout_ms: i32, fd: *mut i32, events: *mut i32, data: *mut Ptr) -> i32;
    fn ALooper_wake(l: Ptr);
    fn AInputQueue_attachLooper(q: Ptr, l: Ptr, ident: i32, cb: Ptr, data: Ptr);
    fn AInputQueue_detachLooper(q: Ptr);
    fn AInputQueue_getEvent(q: Ptr, out: *mut Ptr) -> i32;
    fn AInputQueue_preDispatchEvent(q: Ptr, e: Ptr) -> i32;
    fn AInputQueue_finishEvent(q: Ptr, e: Ptr, handled: i32);
    fn AInputEvent_getType(e: Ptr) -> i32;
    fn AMotionEvent_getAction(e: Ptr) -> i32;
    fn AMotionEvent_getX(e: Ptr, i: usize) -> f32;
    fn AMotionEvent_getY(e: Ptr, i: usize) -> f32;
    fn AKeyEvent_getAction(e: Ptr) -> i32;
    fn AKeyEvent_getKeyCode(e: Ptr) -> i32;
    fn AKeyEvent_getScanCode(e: Ptr) -> i32;
    fn AMotionEvent_getPointerCount(e: Ptr) -> usize;
}

#[link(name = "log")]
extern "C" {
    fn __android_log_write(prio: i32, tag: *const c_char, text: *const c_char) -> i32;
}

extern "C" {
    fn dup2(old: i32, new: i32) -> i32;
}

fn alog(msg: &str) {
    let text = std::ffi::CString::new(msg.replace('\0', " ")).unwrap_or_default();
    // SAFETY: valid NUL-terminated strings.
    unsafe { __android_log_write(4, c"switch-lle".as_ptr(), text.as_ptr()) };
}

// ---------------------------------------------------------------- JNI

/// JNIEnv* and JavaVM*: pointers to function tables.
type Env = *mut *const Ptr;

/// Entry `i` of a JNI function table, as the function type `T`.
unsafe fn jf<T>(table: Env, i: usize) -> T {
    std::mem::transmute_copy(&*(*table).add(i))
}

/// Run `f` with a JNIEnv for this thread (attached for the call if it is
/// not a Java thread), the activity object and the Android version.
/// None if an exception was thrown (it is cleared).
fn with_env<R>(f: impl FnOnce(&Jni) -> Option<R>) -> Option<R> {
    let a = ACTIVITY.load(Ordering::SeqCst);
    if a.is_null() {
        return None;
    }
    // SAFETY: the JNI invocation interface, entries by their jni.h index.
    unsafe {
        let vm = (*a).vm as Env;
        let get_env: unsafe extern "C" fn(Env, *mut Env, i32) -> i32 = jf(vm, 6);
        let mut env: Env = std::ptr::null_mut();
        let attached = if get_env(vm, &mut env, 0x10006) != 0 {
            let attach: unsafe extern "C" fn(Env, *mut Env, Ptr) -> i32 = jf(vm, 4);
            if attach(vm, &mut env, std::ptr::null_mut()) != 0 {
                return None;
            }
            true
        } else {
            false
        };
        let push: unsafe extern "C" fn(Env, i32) -> i32 = jf(env, 19);
        let pop: unsafe extern "C" fn(Env, Ptr) -> Ptr = jf(env, 20);
        push(env, 32);
        let j = Jni { env, act: (*a).clazz, sdk: (*a).sdk_version };
        let r = f(&j);
        j.failed();
        pop(env, std::ptr::null_mut());
        if attached {
            let detach: unsafe extern "C" fn(Env) -> i32 = jf(vm, 5);
            detach(vm);
        }
        r
    }
}

struct Jni {
    env: Env,
    act: Ptr,
    sdk: i32,
}

impl Jni {
    /// Whether an exception is pending (then cleared).
    unsafe fn failed(&self) -> bool {
        let check: unsafe extern "C" fn(Env) -> u8 = jf(self.env, 228);
        if check(self.env) != 0 {
            let clear: unsafe extern "C" fn(Env) = jf(self.env, 17);
            clear(self.env);
            return true;
        }
        false
    }

    /// Some(v) unless v is null or an exception is pending.
    unsafe fn ok(&self, v: Ptr) -> Option<Ptr> {
        if self.failed() || v.is_null() {
            None
        } else {
            Some(v)
        }
    }

    unsafe fn class(&self, name: &CStr) -> Option<Ptr> {
        let f: unsafe extern "C" fn(Env, *const c_char) -> Ptr = jf(self.env, 6);
        self.ok(f(self.env, name.as_ptr()))
    }

    unsafe fn class_of(&self, obj: Ptr) -> Option<Ptr> {
        let f: unsafe extern "C" fn(Env, Ptr) -> Ptr = jf(self.env, 31);
        self.ok(f(self.env, obj))
    }

    unsafe fn method(&self, cls: Ptr, name: &CStr, sig: &CStr, is_static: bool) -> Option<Ptr> {
        let f: unsafe extern "C" fn(Env, Ptr, *const c_char, *const c_char) -> Ptr = jf(self.env, if is_static { 113 } else { 33 });
        self.ok(f(self.env, cls, name.as_ptr(), sig.as_ptr()))
    }

    unsafe fn string(&self, s: &CStr) -> Option<Ptr> {
        let f: unsafe extern "C" fn(Env, *const c_char) -> Ptr = jf(self.env, 167);
        self.ok(f(self.env, s.as_ptr()))
    }

    /// Whether the app may read the phone's files.
    unsafe fn storage_allowed(&self) -> Option<bool> {
        if self.sdk >= 30 {
            let cls = self.class(c"android/os/Environment")?;
            let m = self.method(cls, c"isExternalStorageManager", c"()Z", true)?;
            let call: unsafe extern "C" fn(Env, Ptr, Ptr, ...) -> u8 = jf(self.env, 117);
            let r = call(self.env, cls, m);
            (!self.failed()).then_some(r != 0)
        } else {
            let cls = self.class_of(self.act)?;
            let m = self.method(cls, c"checkSelfPermission", c"(Ljava/lang/String;)I", false)?;
            let p = self.string(c"android.permission.READ_EXTERNAL_STORAGE")?;
            let call: unsafe extern "C" fn(Env, Ptr, Ptr, ...) -> i32 = jf(self.env, 49);
            let r = call(self.env, self.act, m, p);
            (!self.failed()).then_some(r == 0)
        }
    }

    /// Ask for access to all files: Android 11 and later in the system's
    /// settings ("Access to all files"), earlier with the usual question.
    unsafe fn request_storage(&self) -> Option<()> {
        let act_cls = self.class_of(self.act)?;
        let call_void: unsafe extern "C" fn(Env, Ptr, Ptr, ...) = jf(self.env, 61);
        if self.sdk >= 30 {
            let start = self.method(act_cls, c"startActivity", c"(Landroid/content/Intent;)V", false)?;
            let icls = self.class(c"android/content/Intent")?;
            let new_object: unsafe extern "C" fn(Env, Ptr, Ptr, ...) -> Ptr = jf(self.env, 28);
            // This app's own page; some phones only have the list of apps.
            let uri_cls = self.class(c"android/net/Uri")?;
            let parse = self.method(uri_cls, c"parse", c"(Ljava/lang/String;)Landroid/net/Uri;", true)?;
            let call_static_obj: unsafe extern "C" fn(Env, Ptr, Ptr, ...) -> Ptr = jf(self.env, 114);
            let uri = self.ok(call_static_obj(self.env, uri_cls, parse, self.string(c"package:org.switchlle")?))?;
            let ctor = self.method(icls, c"<init>", c"(Ljava/lang/String;Landroid/net/Uri;)V", false)?;
            let action = self.string(c"android.settings.MANAGE_APP_ALL_FILES_ACCESS_PERMISSION")?;
            let intent = self.ok(new_object(self.env, icls, ctor, action, uri))?;
            call_void(self.env, self.act, start, intent);
            if self.failed() {
                let ctor = self.method(icls, c"<init>", c"(Ljava/lang/String;)V", false)?;
                let action = self.string(c"android.settings.MANAGE_ALL_FILES_ACCESS_PERMISSION")?;
                let intent = self.ok(new_object(self.env, icls, ctor, action))?;
                call_void(self.env, self.act, start, intent);
                if self.failed() {
                    return None;
                }
            }
        } else {
            let m = self.method(act_cls, c"requestPermissions", c"([Ljava/lang/String;I)V", false)?;
            let scls = self.class(c"java/lang/String")?;
            let new_array: unsafe extern "C" fn(Env, i32, Ptr, Ptr) -> Ptr = jf(self.env, 172);
            let set: unsafe extern "C" fn(Env, Ptr, i32, Ptr) = jf(self.env, 174);
            let arr = self.ok(new_array(self.env, 2, scls, std::ptr::null_mut()))?;
            set(self.env, arr, 0, self.string(c"android.permission.READ_EXTERNAL_STORAGE")?);
            set(self.env, arr, 1, self.string(c"android.permission.WRITE_EXTERNAL_STORAGE")?);
            call_void(self.env, self.act, m, arr, 1i32);
            if self.failed() {
                return None;
            }
        }
        Some(())
    }
}

fn storage_allowed() -> bool {
    // SAFETY: JNI calls with a valid environment.
    with_env(|j| unsafe { j.storage_allowed() }).unwrap_or(false)
}

fn request_storage() {
    // SAFETY: as above.
    if with_env(|j| unsafe { j.request_storage() }).is_none() {
        alog("could not ask for storage access");
    }
}

// ---------------------------------------------------------------- screen

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Setup,
    Emulator,
}

/// Which part of the screen the finger went down on.
#[derive(Clone, Copy, PartialEq)]
enum Target {
    None,
    Picture,
    Keyboard,
    Toggle,
}

/// What was last drawn where, in buffer pixels; the buffer is stretched
/// over the window (it has the window's shape).
#[derive(Clone, Copy, Default)]
struct Layout {
    win_w: i32,
    win_h: i32,
    buf_w: usize,
    buf_h: usize,
    /// The emulator picture's left edge.
    x0: usize,
    /// The keyboard's top edge.
    kb_y: usize,
    /// The keyboard button.
    toggle: [f32; 4],
}

struct Ui {
    mode: Mode,
    setup: Setup,
    kb: Keyboard,
    kb_visible: bool,
    /// The emulator types on the serial console (--kbd).
    kbd: bool,
    /// The emulator's last picture.
    frame: Vec<u8>,
    fw: usize,
    fh: usize,
    lay: Layout,
    target: Target,
    back_down: bool,
    dir: std::path::PathBuf,
}

// Lock order: the emulator's surface (window::android), then UI, then WINDOW.
static UI: Mutex<Option<Ui>> = Mutex::new(None);

/// The window, its real size (ANativeWindow_getWidth reports the buffer
/// size once that is set) and the buffer size last set.
struct WinPtr {
    p: Ptr,
    w: i32,
    h: i32,
    geom: (usize, usize),
}

impl WinPtr {
    fn new(p: Ptr) -> WinPtr {
        // SAFETY: an acquired window; 0×0 goes back to the window's size.
        unsafe {
            ANativeWindow_setBuffersGeometry(p, 0, 0, WINDOW_FORMAT_RGBX_8888);
            let (w, h) = (ANativeWindow_getWidth(p).max(1), ANativeWindow_getHeight(p).max(1));
            WIN_SIZE.store((w as u64) << 32 | h as u32 as u64, Ordering::SeqCst);
            eprintln!("[app] window {}x{}", w, h);
            WinPtr { p, w, h, geom: (0, 0) }
        }
    }
}
// SAFETY: ANativeWindow may be used from any thread; WINDOW serialises it.
unsafe impl Send for WinPtr {}
static WINDOW: Mutex<Option<WinPtr>> = Mutex::new(None);

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Show an RGB image of `bw`×`bh`; Android scales it to the window.
fn blit(win: &mut WinPtr, bw: usize, bh: usize, rgb: &[u8]) {
    let w = win.p;
    // SAFETY: the window is acquired while it is in WINDOW (locked here).
    unsafe {
        if win.geom != (bw, bh) {
            ANativeWindow_setBuffersGeometry(w, bw as i32, bh as i32, WINDOW_FORMAT_RGBX_8888);
            win.geom = (bw, bh);
        }
        let mut b = WindowBuffer { width: 0, height: 0, stride: 0, format: 0, bits: std::ptr::null_mut(), reserved: [0; 6] };
        if ANativeWindow_lock(w, &mut b, std::ptr::null_mut()) != 0 {
            return; // not ready (being resized): skip this frame
        }
        let rows = (b.height.max(0) as usize).min(bh);
        let cols = (b.width.max(0) as usize).min(bw);
        for y in 0..rows {
            let line = std::slice::from_raw_parts_mut(b.bits.add(y * b.stride as usize * 4) as *mut u32, cols);
            let src = &rgb[y * bw * 3..(y * bw + cols) * 3];
            for (px, p) in line.iter_mut().zip(src.chunks_exact(3)) {
                // RGBX in memory: R first.
                *px = p[0] as u32 | (p[1] as u32) << 8 | (p[2] as u32) << 16 | 0xff00_0000;
            }
        }
        ANativeWindow_unlockAndPost(w);
    }
}

/// Draw the setup, or the emulator's last picture with the keyboard.
/// The window's real size (w << 32 | h), 0 without a window.
static WIN_SIZE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Log what took long (to log.txt): `what` took since `t`.
fn slow(what: &str, t: std::time::Instant) {
    let d = t.elapsed();
    if d.as_millis() >= 40 {
        eprintln!("[app] slow: {} took {} ms", what, d.as_millis());
    }
}

/// Picture the setup, or the emulator's last picture with the keyboard
/// (with the UI locked; shown by `show` after, without it).
fn render(ui: &mut Ui) -> Option<(Vec<u8>, Layout)> {
    let size = WIN_SIZE.load(Ordering::SeqCst);
    if size == 0 {
        return None;
    }
    let (ww, wh) = ((size >> 32) as i32, size as u32 as i32);
    let wide = |h: usize, min: usize| ((h as i64 * ww as i64 / wh as i64) as usize).max(min);
    let mut lay = Layout { win_w: ww, win_h: wh, ..Layout::default() };
    let buf = match ui.mode {
        Mode::Setup => {
            lay.buf_h = 720;
            lay.buf_w = wide(720, 960);
            let mut buf = vec![0u8; lay.buf_w * lay.buf_h * 3];
            ui.setup.draw(&mut buf, lay.buf_w, lay.buf_h);
            buf
        }
        Mode::Emulator => {
            if ui.fw == 0 {
                return None;
            }
            let (fw, fh) = (ui.fw, ui.fh);
            let kb_h = if ui.kb_visible { Keyboard::HEIGHT } else { 0 };
            lay.buf_h = fh + kb_h;
            lay.buf_w = wide(lay.buf_h, fw);
            lay.x0 = (lay.buf_w - fw) / 2;
            lay.kb_y = fh;
            let bw = lay.buf_w;
            let mut buf = vec![0u8; bw * lay.buf_h * 3];
            for y in 0..fh {
                buf[(y * bw + lay.x0) * 3..(y * bw + lay.x0 + fw) * 3].copy_from_slice(&ui.frame[y * fw * 3..(y + 1) * fw * 3]);
            }
            if ui.kb_visible {
                ui.kb.render(&mut buf[fh * bw * 3..], bw, kb_h);
            }
            if ui.kbd {
                // In the black band beside the picture if there is room,
                // else over the picture's bottom right corner.
                let (bw_, bh_) = (150.0, 56.0);
                let (cx, y1) = if lay.x0 >= 170 {
                    ((bw - lay.x0 / 2) as f32, fh as f32 - 16.0)
                } else {
                    ((lay.x0 + fw) as f32 - 16.0 - bw_ / 2.0, fh as f32 - 24.0)
                };
                lay.toggle = [cx - bw_ / 2.0, y1 - bh_, cx + bw_ / 2.0, y1];
                touchui::draw_button(&mut buf, bw, lay.toggle, "Keyboard", ui.kb_visible);
            }
            buf
        }
    };
    ui.lay = lay;
    Some((buf, lay))
}

/// Show a picture from `render`.
fn show(r: Option<(Vec<u8>, Layout)>) {
    let Some((buf, lay)) = r else { return };
    let t = std::time::Instant::now();
    if let Some(w) = lock(&WINDOW).as_mut() {
        blit(w, lay.buf_w, lay.buf_h, &buf);
    }
    slow("showing a picture", t);
}

static DIRTY: Mutex<bool> = Mutex::new(false);
static WAKE: std::sync::Condvar = std::sync::Condvar::new();

/// Draw soon, on the draw thread: input is handled at once and as many
/// changes as come in meanwhile are drawn together (drawing on the input
/// thread fell seconds behind a moving finger).
fn request_redraw() {
    *lock(&DIRTY) = true;
    WAKE.notify_one();
}

fn draw_thread() {
    loop {
        {
            let mut d = lock(&DIRTY);
            while !*d {
                d = WAKE.wait(d).unwrap_or_else(|e| e.into_inner());
            }
            *d = false;
        }
        let t = std::time::Instant::now();
        let r = lock(&UI).as_mut().and_then(render);
        slow("drawing", t);
        show(r);
    }
}

fn redraw() {
    request_redraw();
}

/// The emulator's window: keeps the picture and draws it with the rest.
struct Forward;

impl win::Surface for Forward {
    fn present(&mut self, width: u32, height: u32, rgb: &[u8]) -> Result<(), String> {
        let r = lock(&UI).as_mut().and_then(|ui| {
            ui.frame.clear();
            ui.frame.extend_from_slice(rgb);
            (ui.fw, ui.fh) = (width as usize, height as usize);
            if ui.mode == Mode::Emulator {
                render(ui)
            } else {
                None
            }
        });
        show(r);
        Ok(())
    }
}

extern "C" fn on_window_created(_a: Act, w: Ptr) {
    // SAFETY: Android passes a valid window.
    unsafe { ANativeWindow_acquire(w) };
    if let Some(old) = lock(&WINDOW).replace(WinPtr::new(w)) {
        // SAFETY: acquired when it was stored.
        unsafe { ANativeWindow_release(old.p) };
    }
    redraw();
}

extern "C" fn on_window_destroyed(_a: Act, _w: Ptr) {
    // Waits for a frame being drawn; the window must not be used after.
    WIN_SIZE.store(0, Ordering::SeqCst);
    if let Some(old) = lock(&WINDOW).take() {
        // SAFETY: acquired when it was stored.
        unsafe { ANativeWindow_release(old.p) };
    }
}

extern "C" fn on_window_resized(_a: Act, w: Ptr) {
    if let Some(win) = lock(&WINDOW).as_mut().filter(|x| x.p == w) {
        let p = win.p;
        *win = WinPtr::new(p);
    }
    redraw();
}

extern "C" fn on_window_changed(_a: Act, _w: Ptr) {
    redraw();
}

extern "C" fn on_focus_changed(_a: Act, focused: i32) {
    if focused == 0 {
        return;
    }
    // Back from the settings: access may have been granted.
    let t = std::time::Instant::now();
    let ok = storage_allowed();
    slow("asking for storage access", t);
    if let Some(ui) = lock(&UI).as_mut() {
        ui.setup.storage_ok = ok;
    }
    request_redraw();
}

// ---------------------------------------------------------------- input

fn touch(action: i32, x: f32, y: f32) {
    let t = std::time::Instant::now();
    let mut g = lock(&UI);
    slow("waiting to handle a touch", t);
    let Some(ui) = g.as_mut() else { return };
    let l = ui.lay;
    if l.win_w == 0 || l.win_h == 0 {
        return;
    }
    let bx = (x as f64 * l.buf_w as f64 / l.win_w as f64) as i32;
    let by = (y as f64 * l.buf_h as f64 / l.win_h as f64) as i32;
    let t = match action {
        0 => Touch::Down(bx, by),
        2 => Touch::Move(bx, by),
        1 | 3 => Touch::Up(bx, by),
        _ => return,
    };
    match ui.mode {
        Mode::Setup => match ui.setup.touch(t, l.buf_w, l.buf_h) {
            Action::None => {}
            Action::Redraw => request_redraw(),
            Action::RequestStorage => {
                // Not with the UI locked: the draw thread waits for it.
                drop(g);
                request_storage();
            }
            Action::Start(args) => {
                let _ = std::fs::write(ui.dir.join("machine.cfg"), ui.setup.machine.to_cfg());
                ui.kbd = args.iter().any(|a| a == "--kbd");
                ui.mode = Mode::Emulator;
                std::thread::spawn(move || run_emulator(args));
            }
        },
        Mode::Emulator => {
            if let Touch::Down(..) = t {
                let [x0, y0, x1, y1] = l.toggle;
                ui.target = if ui.kbd && (bx as f32) >= x0 && (bx as f32) < x1 && (by as f32) >= y0 && (by as f32) < y1 {
                    Target::Toggle
                } else if ui.kb_visible && by as usize >= l.kb_y {
                    Target::Keyboard
                } else {
                    Target::Picture
                };
            }
            match ui.target {
                Target::None => {}
                Target::Toggle => {
                    if let Touch::Up(..) = t {
                        ui.kb_visible = !ui.kb_visible;
                        request_redraw();
                    }
                }
                Target::Keyboard => {
                    let ky = l.kb_y as i32;
                    let kt = match t {
                        Touch::Down(x, y) => Touch::Down(x, y - ky),
                        Touch::Move(x, y) => Touch::Move(x, y - ky),
                        Touch::Up(x, y) => Touch::Up(x, y - ky),
                    };
                    match ui.kb.touch(kt, l.buf_w, Keyboard::HEIGHT) {
                        Some(KeyOut::Bytes(b)) => b.into_iter().for_each(|c| win::push_event(Event::Char(c as char))),
                        Some(KeyOut::Hide) => ui.kb_visible = false,
                        None => {}
                    }
                    request_redraw();
                }
                Target::Picture => {
                    let (px, py) = (bx - l.x0 as i32, by);
                    match t {
                        Touch::Down(..) => win::push_event(Event::Button { x: px, y: py, button: 1, pressed: true }),
                        Touch::Up(..) => win::push_event(Event::Button { x: px, y: py, button: 1, pressed: false }),
                        Touch::Move(..) => win::push_event(Event::Motion { x: px, y: py, buttons: 0x100 }),
                    }
                }
            }
            if let Touch::Up(..) = t {
                ui.target = Target::None;
            }
        }
    }
}

/// The back key: closes the chooser or the keyboard; else Android's
/// (leaves the app). Decided on press, the release goes the same way.
fn back(down: bool) -> bool {
    let mut g = lock(&UI);
    let Some(ui) = g.as_mut() else { return false };
    if !down {
        return std::mem::take(&mut ui.back_down);
    }
    let used = match ui.mode {
        Mode::Setup => ui.setup.back(),
        Mode::Emulator if ui.kb_visible => {
            ui.kb_visible = false;
            true
        }
        Mode::Emulator => false,
    };
    if used {
        request_redraw();
    }
    ui.back_down = used;
    used
}

/// Returns whether the event was used (else Android handles it: the
/// back key, volume keys).
fn handle(e: Ptr) -> bool {
    // SAFETY: a valid event from the queue.
    unsafe {
        match AInputEvent_getType(e) {
            2 => {
                // motion: the first finger
                if AMotionEvent_getPointerCount(e) > 0 {
                    touch(AMotionEvent_getAction(e) & 0xff, AMotionEvent_getX(e, 0), AMotionEvent_getY(e, 0));
                }
                true
            }
            1 => {
                let code = AKeyEvent_getKeyCode(e);
                let action = AKeyEvent_getAction(e);
                if code == 4 {
                    return back(action == 0);
                }
                if matches!(code, 24 | 25 | 164) {
                    return false; // volume up / down, mute
                }
                // A hardware or Bluetooth keyboard, in the emulator: evdev
                // scan code + 8 = the X11 key code the emulator uses.
                let emulating = lock(&UI).as_ref().is_some_and(|u| u.mode == Mode::Emulator);
                let scan = AKeyEvent_getScanCode(e);
                if emulating && scan > 0 && scan < 248 && action <= 1 {
                    win::push_event(Event::Key { keycode: (scan + 8) as u8, pressed: action == 0 });
                }
                true
            }
            _ => false,
        }
    }
}

struct InputThread {
    stop: std::sync::Arc<AtomicBool>,
    looper: std::sync::Arc<AtomicPtr<c_void>>,
    thread: std::thread::JoinHandle<()>,
}

static INPUT: Mutex<Option<InputThread>> = Mutex::new(None);

struct SendPtr(Ptr);
// SAFETY: the input queue is handed to the input thread only.
unsafe impl Send for SendPtr {}

extern "C" fn on_input_created(_a: Act, q: Ptr) {
    let stop = std::sync::Arc::new(AtomicBool::new(false));
    let looper = std::sync::Arc::new(AtomicPtr::new(std::ptr::null_mut()));
    let (s2, l2, qp) = (stop.clone(), looper.clone(), SendPtr(q));
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let thread = std::thread::spawn(move || {
        let q = qp;
        // SAFETY: the NDK input loop on this thread's looper.
        unsafe {
            let l = ALooper_prepare(0);
            AInputQueue_attachLooper(q.0, l, 1, std::ptr::null_mut(), std::ptr::null_mut());
            l2.store(l, Ordering::SeqCst);
            let _ = ready_tx.send(());
            while !s2.load(Ordering::SeqCst) {
                ALooper_pollOnce(-1, std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut());
                let mut e: Ptr = std::ptr::null_mut();
                while AInputQueue_getEvent(q.0, &mut e) >= 0 {
                    if AInputQueue_preDispatchEvent(q.0, e) != 0 {
                        continue;
                    }
                    let used = handle(e);
                    AInputQueue_finishEvent(q.0, e, used as i32);
                }
            }
            AInputQueue_detachLooper(q.0);
        }
    });
    let _ = ready_rx.recv();
    *lock(&INPUT) = Some(InputThread { stop, looper, thread });
}

extern "C" fn on_input_destroyed(_a: Act, _q: Ptr) {
    if let Some(t) = lock(&INPUT).take() {
        t.stop.store(true, Ordering::SeqCst);
        // SAFETY: the looper lives while its thread runs.
        unsafe { ALooper_wake(t.looper.load(Ordering::SeqCst)) };
        let _ = t.thread.join();
    }
}

// ---------------------------------------------------------------- start

/// The demo: lleix, built from os/.
static LLEIX: &[u8] = include_bytes!("../../os/build/lleix.bin");

static STARTED: AtomicBool = AtomicBool::new(false);
static ACTIVITY: AtomicPtr<ANativeActivity> = AtomicPtr::new(std::ptr::null_mut());

/// The places the file chooser starts from.
fn roots(dir: &std::path::Path) -> Vec<(String, std::path::PathBuf)> {
    let mut v = vec![("App folder".to_string(), dir.to_path_buf()), ("Phone storage".to_string(), "/storage/emulated/0".into())];
    // Memory cards: /storage/XXXX-XXXX.
    if let Ok(rd) = std::fs::read_dir("/storage") {
        for e in rd.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            if name != "emulated" && name != "self" && e.path().is_dir() {
                v.push((format!("Card {}", name), e.path()));
            }
        }
    }
    v
}

/// Set up the app's folder and the setup screen.
fn init(dir: std::path::PathBuf) {
    let _ = std::fs::create_dir_all(&dir);
    let _ = std::env::set_current_dir(&dir);
    // stdout and stderr to log.txt
    if let Ok(f) = std::fs::File::create(dir.join("log.txt")) {
        use std::os::fd::AsRawFd;
        // SAFETY: plain descriptor duplication.
        unsafe {
            dup2(f.as_raw_fd(), 1);
            dup2(f.as_raw_fd(), 2);
        }
    }
    let lleix = dir.join("lleix.bin");
    if std::fs::read(&lleix).map_or(true, |b| b != LLEIX) {
        let _ = std::fs::write(&lleix, LLEIX);
    }
    let machine = match std::fs::read_to_string(dir.join("machine.cfg")) {
        Ok(s) => Machine::from_cfg(&s),
        Err(_) => Machine { extra: "--kbd".into(), ..Machine::default() },
    };
    let mut setup = Setup::new(machine, roots(&dir));
    setup.demo = Some(vec!["rcm".into(), lleix.to_string_lossy().into_owned(), "--window".into(), "--kbd".into()]);
    setup.storage_ok = storage_allowed();
    *lock(&UI) = Some(Ui {
        mode: Mode::Setup,
        setup,
        kb: Keyboard::default(),
        kb_visible: false,
        kbd: false,
        frame: Vec::new(),
        fw: 0,
        fh: 0,
        lay: Layout::default(),
        target: Target::None,
        back_down: false,
        dir,
    });
    win::use_app_surface();
    win::set_surface(Some(Box::new(Forward)));
    std::thread::Builder::new().name("draw".into()).spawn(draw_thread).ok();
    request_redraw();
}

fn run_emulator(args: Vec<String>) {
    alog(&format!("starting: {:?}", args));
    println!("switch-lle {}", args.join(" "));
    let code = std::thread::Builder::new()
        .name("main".into())
        .stack_size(8 << 20)
        .spawn(move || app::run_with_args(args))
        .and_then(|t| t.join().map_err(|_| std::io::Error::other("panicked")));
    let _ = std::io::stdout().flush();
    alog(&format!("emulator stopped: {:?}", code.map(|_| ())));
    // Close the app with the emulator.
    let a = ACTIVITY.load(Ordering::SeqCst);
    if !a.is_null() {
        // SAFETY: the activity outlives this call (or onDestroy cleared it).
        unsafe { ANativeActivity_finish(a) };
    }
    std::thread::sleep(std::time::Duration::from_millis(500));
    std::process::exit(0);
}

extern "C" fn on_destroy(_a: Act) {
    ACTIVITY.store(std::ptr::null_mut(), Ordering::SeqCst);
}

/// Android's entry point for a NativeActivity.
///
/// # Safety
/// Called by Android with a valid activity.
#[no_mangle]
pub unsafe extern "C" fn ANativeActivity_onCreate(a: Act, _state: Ptr, _len: usize) {
    let cb = &mut *(*a).callbacks;
    cb.on_native_window_created = Some(on_window_created);
    cb.on_native_window_destroyed = Some(on_window_destroyed);
    cb.on_native_window_resized = Some(on_window_resized);
    cb.on_native_window_redraw_needed = Some(on_window_changed);
    cb.on_window_focus_changed = Some(on_focus_changed);
    cb.on_input_queue_created = Some(on_input_created);
    cb.on_input_queue_destroyed = Some(on_input_destroyed);
    cb.on_destroy = Some(on_destroy);
    ACTIVITY.store(a, Ordering::SeqCst);
    if !STARTED.swap(true, Ordering::SeqCst) {
        let p = (*a).external_data_path;
        let p = if p.is_null() { (*a).internal_data_path } else { p };
        init(std::path::PathBuf::from(CStr::from_ptr(p).to_string_lossy().into_owned()));
    }
}
