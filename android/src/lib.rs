//! switch-lle as an Android app: a NativeActivity (no Java code) whose
//! library is this one. Android calls `ANativeActivity_onCreate`; the
//! emulator then runs on its own thread with the arguments from
//! `args.txt` in the app's folder on the phone's storage
//! (Android/data/org.switchlle/files), and the window and input go
//! through `switch_lle::window::android`.

#![allow(dead_code)]
// The command line front end, unchanged: `run_with_args` is its entry.
#[path = "../../src/main.rs"]
mod app;

use std::ffi::{c_char, c_void, CStr};
use std::io::Write;
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};
use std::sync::Mutex;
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

// ---------------------------------------------------------------- the window

/// The picture is letterboxed into a buffer of the window's shape:
/// (buffer width, buffer height, x offset of the picture).
#[derive(Clone, Copy, Default)]
struct Layout {
    win_w: i32,
    win_h: i32,
    buf_w: i32,
    buf_h: i32,
    x0: i32,
}

static LAYOUT: Mutex<Layout> = Mutex::new(Layout { win_w: 0, win_h: 0, buf_w: 0, buf_h: 0, x0: 0 });

struct AppSurface(Ptr);
// SAFETY: ANativeWindow may be used from any thread; access is serialised
// by the surface mutex in switch_lle::window::android.
unsafe impl Send for AppSurface {}

impl win::Surface for AppSurface {
    fn present(&mut self, width: u32, height: u32, rgb: &[u8]) -> Result<(), String> {
        let w = self.0;
        // SAFETY: the window stays acquired while this surface exists.
        unsafe {
            let (ww, wh) = (ANativeWindow_getWidth(w).max(1), ANativeWindow_getHeight(w).max(1));
            let h = height as i32;
            let bw = ((h as i64 * ww as i64 + wh as i64 / 2) / wh as i64).max(width as i64) as i32;
            let l = Layout { win_w: ww, win_h: wh, buf_w: bw, buf_h: h, x0: (bw - width as i32) / 2 };
            *LAYOUT.lock().unwrap() = l;
            ANativeWindow_setBuffersGeometry(w, bw, h, WINDOW_FORMAT_RGBX_8888);
            let mut b = WindowBuffer { width: 0, height: 0, stride: 0, format: 0, bits: std::ptr::null_mut(), reserved: [0; 6] };
            if ANativeWindow_lock(w, &mut b, std::ptr::null_mut()) != 0 {
                return Ok(()); // not ready (being resized): skip this frame
            }
            let rows = (b.height.min(h)) as usize;
            let cols = (width as i32).min(b.width - l.x0).max(0) as usize;
            for y in 0..rows {
                let line = std::slice::from_raw_parts_mut(b.bits.add(y * b.stride as usize * 4) as *mut u32, b.width as usize);
                line.fill(0);
                let src = &rgb[y * width as usize * 3..];
                for x in 0..cols {
                    let p = &src[x * 3..x * 3 + 3];
                    // RGBX in memory: R first.
                    line[l.x0 as usize + x] = p[0] as u32 | (p[1] as u32) << 8 | (p[2] as u32) << 16 | 0xff00_0000;
                }
            }
            ANativeWindow_unlockAndPost(w);
        }
        Ok(())
    }
}

impl Drop for AppSurface {
    fn drop(&mut self) {
        // SAFETY: acquired in on_window_created.
        unsafe { ANativeWindow_release(self.0) };
    }
}

extern "C" fn on_window_created(_a: Act, w: Ptr) {
    // SAFETY: Android passes a valid window.
    unsafe { ANativeWindow_acquire(w) };
    win::set_surface(Some(Box::new(AppSurface(w))));
}

extern "C" fn on_window_destroyed(_a: Act, _w: Ptr) {
    // Waits for a frame being drawn; the window must not be used after.
    win::set_surface(None);
}

// ---------------------------------------------------------------- input

/// Window pixels to the emulator window's pixels.
fn to_picture(x: f32, y: f32) -> (i32, i32) {
    let l = *LAYOUT.lock().unwrap();
    if l.win_w == 0 || l.win_h == 0 {
        return (x as i32, y as i32);
    }
    let bx = (x as f64 * l.buf_w as f64 / l.win_w as f64) as i32 - l.x0;
    let by = (y as f64 * l.buf_h as f64 / l.win_h as f64) as i32;
    (bx, by)
}

/// Returns whether the event was used (else Android handles it: the
/// back key, volume keys).
fn handle(e: Ptr) -> bool {
    // SAFETY: a valid event from the queue.
    unsafe {
        match AInputEvent_getType(e) {
            2 => {
                // motion: the first pointer is the finger on the touchscreen
                let action = AMotionEvent_getAction(e) & 0xff;
                let (x, y) = to_picture(AMotionEvent_getX(e, 0), AMotionEvent_getY(e, 0));
                match action {
                    0 => win::push_event(Event::Button { x, y, button: 1, pressed: true }),
                    1 | 3 => win::push_event(Event::Button { x, y, button: 1, pressed: false }),
                    2 => win::push_event(Event::Motion { x, y, buttons: 0x100 }),
                    _ => {}
                }
                true
            }
            1 => {
                // key: a hardware or Bluetooth keyboard (evdev scan code
                // + 8 = the X11 key code the emulator uses)
                let code = AKeyEvent_getKeyCode(e);
                if matches!(code, 4 | 24 | 25 | 164) {
                    return false; // back, volume up / down, mute
                }
                let scan = AKeyEvent_getScanCode(e);
                let action = AKeyEvent_getAction(e);
                if scan > 0 && scan < 248 && action <= 1 {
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
    *INPUT.lock().unwrap() = Some(InputThread { stop, looper, thread });
}

extern "C" fn on_input_destroyed(_a: Act, _q: Ptr) {
    if let Some(t) = INPUT.lock().unwrap().take() {
        t.stop.store(true, Ordering::SeqCst);
        // SAFETY: the looper lives while its thread runs.
        unsafe { ALooper_wake(t.looper.load(Ordering::SeqCst)) };
        let _ = t.thread.join();
    }
}

// ---------------------------------------------------------------- start

/// The demo that runs when there is no args.txt yet: lleix, built from os/.
static LLEIX: &[u8] = include_bytes!("../../os/build/lleix.bin");

const ARGS_HELP: &str = "\
# switch-lle: the command line, one argument per line (no quotes needed).
# Lines starting with # are ignored. Paths are relative to this folder
# (Android/data/org.switchlle/files): copy your files here, e.g. over USB.
# The output goes to log.txt next to this file.
#
# What runs now: lleix, the demo operating system (lleix.bin is ours).
# Your own console instead, for example:
#   rcm
#   fusee.bin
#   --boot0
#   BOOT0
#   ...
rcm
lleix.bin
--window
--kbd
";

static STARTED: AtomicBool = AtomicBool::new(false);
static ACTIVITY: AtomicPtr<ANativeActivity> = AtomicPtr::new(std::ptr::null_mut());

fn start_emulator(dir: std::path::PathBuf) {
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
    let args_path = dir.join("args.txt");
    if !args_path.exists() {
        let _ = std::fs::write(&args_path, ARGS_HELP);
    }
    if !dir.join("lleix.bin").exists() {
        let _ = std::fs::write(dir.join("lleix.bin"), LLEIX);
    }
    let text = std::fs::read_to_string(&args_path).unwrap_or_default();
    let args: Vec<String> = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).map(String::from).collect();
    alog(&format!("starting in {}: {:?}", dir.display(), args));
    win::use_app_surface();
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
    cb.on_input_queue_created = Some(on_input_created);
    cb.on_input_queue_destroyed = Some(on_input_destroyed);
    cb.on_destroy = Some(on_destroy);
    ACTIVITY.store(a, Ordering::SeqCst);
    if !STARTED.swap(true, Ordering::SeqCst) {
        let p = (*a).external_data_path;
        let p = if p.is_null() { (*a).internal_data_path } else { p };
        let dir = std::path::PathBuf::from(CStr::from_ptr(p).to_string_lossy().into_owned());
        std::thread::spawn(move || start_emulator(dir));
    }
}
