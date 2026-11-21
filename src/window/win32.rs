//! The window on Windows: a plain Win32 window (user32 / gdi32 only, no
//! third-party crates). A thread of its own creates it and runs its
//! message loop; the window procedure queues `Event`s, which
//! `poll_events` hands out. `present` draws from the caller's thread with
//! SetDIBitsToDevice (GDI allows drawing to another thread's window).
//!
//! Keys are reported as X11 key codes (the evdev code + 8), the codes the
//! rest of the emulator uses: for keys without the E0 prefix that is the
//! set-1 scan code + 8, the extended ones (arrows, Home, keypad Enter ...)
//! are mapped by table. Auto-repeated key-downs are dropped.

use super::Event;
use std::ffi::c_void;
use std::sync::atomic::{AtomicIsize, Ordering};
use std::sync::Mutex;

type Hwnd = isize;
type Wparam = usize;
type Lparam = isize;
type Lresult = isize;

#[repr(C)]
struct WndClassExW {
    cb_size: u32,
    style: u32,
    wnd_proc: extern "system" fn(Hwnd, u32, Wparam, Lparam) -> Lresult,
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
struct Msg {
    hwnd: Hwnd,
    message: u32,
    wparam: Wparam,
    lparam: Lparam,
    time: u32,
    pt: [i32; 2],
    private: u32,
}

#[repr(C)]
struct Rect {
    left: i32,
    top: i32,
    right: i32,
    bottom: i32,
}

#[repr(C)]
struct BitmapInfoHeader {
    size: u32,
    width: i32,
    height: i32,
    planes: u16,
    bit_count: u16,
    compression: u32,
    size_image: u32,
    x_ppm: i32,
    y_ppm: i32,
    clr_used: u32,
    clr_important: u32,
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
        parent: Hwnd,
        menu: isize,
        instance: isize,
        param: *mut c_void,
    ) -> Hwnd;
    fn DefWindowProcW(h: Hwnd, msg: u32, w: Wparam, l: Lparam) -> Lresult;
    fn GetMessageW(msg: *mut Msg, h: Hwnd, min: u32, max: u32) -> i32;
    fn TranslateMessage(msg: *const Msg) -> i32;
    fn DispatchMessageW(msg: *const Msg) -> Lresult;
    fn ShowWindow(h: Hwnd, cmd: i32) -> i32;
    fn AdjustWindowRect(r: *mut Rect, style: u32, menu: i32) -> i32;
    fn GetDC(h: Hwnd) -> isize;
    fn ReleaseDC(h: Hwnd, dc: isize) -> i32;
    fn LoadCursorW(instance: isize, name: usize) -> isize;
    fn PostMessageW(h: Hwnd, msg: u32, w: Wparam, l: Lparam) -> i32;
    fn ValidateRect(h: Hwnd, r: *const Rect) -> i32;
}

#[link(name = "gdi32")]
extern "system" {
    fn SetDIBitsToDevice(
        dc: isize,
        x: i32,
        y: i32,
        w: u32,
        h: u32,
        sx: i32,
        sy: i32,
        start: u32,
        lines: u32,
        bits: *const c_void,
        info: *const BitmapInfoHeader,
        usage: u32,
    ) -> i32;
}

#[repr(C)]
struct OpenFileNameW {
    struct_size: u32,
    owner: Hwnd,
    instance: isize,
    filter: *const u16,
    custom_filter: *mut u16,
    max_cust_filter: u32,
    filter_index: u32,
    file: *mut u16,
    max_file: u32,
    file_title: *mut u16,
    max_file_title: u32,
    initial_dir: *const u16,
    title: *const u16,
    flags: u32,
    file_offset: u16,
    file_extension: u16,
    def_ext: *const u16,
    cust_data: isize,
    hook: usize,
    template_name: *const u16,
    reserved_ptr: *mut c_void,
    reserved: u32,
    flags_ex: u32,
}

#[link(name = "comdlg32")]
extern "system" {
    fn GetOpenFileNameW(ofn: *mut OpenFileNameW) -> i32;
}

#[link(name = "kernel32")]
extern "system" {
    fn GetModuleHandleW(name: *const u16) -> isize;
    fn GlobalLock(h: isize) -> *mut c_void;
    fn GlobalUnlock(h: isize) -> i32;
}

#[link(name = "user32")]
extern "system" {
    fn OpenClipboard(h: Hwnd) -> i32;
    fn CloseClipboard() -> i32;
    fn GetClipboardData(format: u32) -> isize;
}

const WM_DESTROY: u32 = 0x0002;
const WM_PAINT: u32 = 0x000f;
const WM_CLOSE: u32 = 0x0010;
const WM_KEYDOWN: u32 = 0x0100;
const WM_KEYUP: u32 = 0x0101;
const WM_CHAR: u32 = 0x0102;
const WM_SYSKEYDOWN: u32 = 0x0104;
const WM_SYSKEYUP: u32 = 0x0105;
const WM_MOUSEMOVE: u32 = 0x0200;
const WM_LBUTTONDOWN: u32 = 0x0201;
const WM_LBUTTONUP: u32 = 0x0202;
const WM_RBUTTONDOWN: u32 = 0x0204;
const WM_RBUTTONUP: u32 = 0x0205;
const WM_USER_QUIT: u32 = 0x0400 + 1;
/// WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX: fixed size.
const STYLE: u32 = 0x0000_0000 | 0x00c0_0000 | 0x0008_0000 | 0x0002_0000;
const CW_USEDEFAULT: i32 = i32::MIN;
const IDC_ARROW: usize = 32512;
const MK_LBUTTON: usize = 1;

/// Events the window procedure queued (one window per process).
static EVENTS: Mutex<Vec<Event>> = Mutex::new(Vec::new());
/// The window's handle once created (0 before).
static HWND: AtomicIsize = AtomicIsize::new(0);

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(Some(0)).collect()
}

/// X11 key code for a Windows key message's scan code (lParam bits 16-24).
pub fn x11_keycode(lparam: Lparam) -> Option<u8> {
    let scan = ((lparam >> 16) & 0xff) as u8;
    let extended = lparam & (1 << 24) != 0;
    if !extended {
        return (scan != 0 && scan < 0x80).then(|| scan + 8);
    }
    Some(match scan {
        0x48 => 111, // Up
        0x50 => 116, // Down
        0x4b => 113, // Left
        0x4d => 114, // Right
        0x47 => 110, // Home
        0x4f => 115, // End
        0x49 => 112, // Page Up
        0x51 => 117, // Page Down
        0x52 => 118, // Insert
        0x53 => 119, // Delete
        0x1c => 104, // keypad Enter
        0x35 => 106, // keypad /
        0x1d => 105, // right Ctrl
        0x38 => 108, // right Alt
        _ => return None,
    })
}

fn push(e: Event) {
    EVENTS.lock().unwrap_or_else(|p| p.into_inner()).push(e);
}

fn xy(l: Lparam) -> (i32, i32) {
    ((l & 0xffff) as i16 as i32, ((l >> 16) & 0xffff) as i16 as i32)
}

extern "system" fn wnd_proc(h: Hwnd, msg: u32, w: Wparam, l: Lparam) -> Lresult {
    match msg {
        WM_CLOSE => {
            // The emulator decides when to close (like X11's WM_DELETE_WINDOW).
            push(Event::Close);
            return 0;
        }
        WM_KEYDOWN | WM_SYSKEYDOWN | WM_KEYUP | WM_SYSKEYUP => {
            let down = msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
            // Bit 30: the key was already down (auto-repeat).
            let repeat = down && l & (1 << 30) != 0;
            if let (Some(keycode), false) = (x11_keycode(l), repeat) {
                push(Event::Key { keycode, pressed: down });
            }
            // Alt+F4 and friends still reach Windows.
            if msg == WM_SYSKEYDOWN || msg == WM_SYSKEYUP {
                // SAFETY: plain Win32 call with this message's arguments.
                return unsafe { DefWindowProcW(h, msg, w, l) };
            }
            return 0;
        }
        WM_CHAR => {
            // Printable characters only (Backspace, Enter ... come as keys).
            if let Some(c) = char::from_u32(w as u32).filter(|c| !c.is_control()) {
                push(Event::Char(c));
            }
            return 0;
        }
        WM_LBUTTONDOWN | WM_LBUTTONUP | WM_RBUTTONDOWN | WM_RBUTTONUP => {
            let (x, y) = xy(l);
            let button = if msg == WM_LBUTTONDOWN || msg == WM_LBUTTONUP { 1 } else { 3 };
            push(Event::Button { x, y, button, pressed: msg == WM_LBUTTONDOWN || msg == WM_RBUTTONDOWN });
            return 0;
        }
        WM_MOUSEMOVE => {
            let (x, y) = xy(l);
            // X11's Button1Mask for a held left button.
            push(Event::Motion { x, y, buttons: if w & MK_LBUTTON != 0 { 0x100 } else { 0 } });
            return 0;
        }
        WM_PAINT => {
            // The next `present` redraws; just mark the area valid.
            // SAFETY: plain Win32 call.
            unsafe { ValidateRect(h, std::ptr::null()) };
            return 0;
        }
        WM_DESTROY => return 0,
        _ => {}
    }
    // SAFETY: plain Win32 call with this message's arguments.
    unsafe { DefWindowProcW(h, msg, w, l) }
}

pub struct Window {
    hwnd: Hwnd,
    pub width: u32,
    pub height: u32,
    /// The frame as 32-bit BGRX, reused between presents.
    bgrx: Vec<u32>,
}

// SAFETY: the handle is only used with calls Windows allows from any thread
// (GetDC / SetDIBitsToDevice / ReleaseDC, PostMessage).
unsafe impl Send for Window {}

impl Window {
    /// Open a window whose drawing area is `width`×`height`.
    pub fn open(title: &str, width: u32, height: u32) -> Result<Window, String> {
        let title = title.to_string();
        let (tx, rx) = std::sync::mpsc::channel::<Result<Hwnd, String>>();
        std::thread::Builder::new()
            .name("win32 window".into())
            .spawn(move || {
                // SAFETY: Win32 window creation and message loop on this
                // thread; the structures outlive the calls.
                unsafe {
                    let instance = GetModuleHandleW(std::ptr::null());
                    let class = wide("switch-lle");
                    let wc = WndClassExW {
                        cb_size: std::mem::size_of::<WndClassExW>() as u32,
                        style: 0,
                        wnd_proc,
                        cls_extra: 0,
                        wnd_extra: 0,
                        instance,
                        icon: 0,
                        cursor: LoadCursorW(0, IDC_ARROW),
                        background: 0,
                        menu_name: std::ptr::null(),
                        class_name: class.as_ptr(),
                        icon_sm: 0,
                    };
                    RegisterClassExW(&wc);
                    let mut r = Rect { left: 0, top: 0, right: width as i32, bottom: height as i32 };
                    AdjustWindowRect(&mut r, STYLE, 0);
                    let name = wide(&title);
                    let h = CreateWindowExW(
                        0,
                        class.as_ptr(),
                        name.as_ptr(),
                        STYLE,
                        CW_USEDEFAULT,
                        CW_USEDEFAULT,
                        r.right - r.left,
                        r.bottom - r.top,
                        0,
                        0,
                        instance,
                        std::ptr::null_mut(),
                    );
                    if h == 0 {
                        let _ = tx.send(Err("CreateWindowExW failed".into()));
                        return;
                    }
                    ShowWindow(h, 5); // SW_SHOW
                    HWND.store(h, Ordering::Relaxed);
                    let _ = tx.send(Ok(h));
                    let mut msg = Msg::default();
                    while GetMessageW(&mut msg, 0, 0, 0) > 0 {
                        if msg.message == WM_USER_QUIT {
                            break;
                        }
                        TranslateMessage(&msg);
                        DispatchMessageW(&msg);
                    }
                }
            })
            .map_err(|e| e.to_string())?;
        let hwnd = rx.recv().map_err(|e| e.to_string())??;
        Ok(Window { hwnd, width, height, bgrx: vec![0; (width * height) as usize] })
    }

    /// Show an RGB image of exactly `width`×`height` pixels.
    pub fn present(&mut self, rgb: &[u8]) -> Result<(), String> {
        let n = (self.width * self.height) as usize;
        if rgb.len() < n * 3 {
            return Err(format!("frame of {} bytes, expected {}", rgb.len(), n * 3));
        }
        for (d, s) in self.bgrx.iter_mut().zip(rgb.chunks_exact(3)) {
            *d = (s[0] as u32) << 16 | (s[1] as u32) << 8 | s[2] as u32;
        }
        let info = BitmapInfoHeader {
            size: std::mem::size_of::<BitmapInfoHeader>() as u32,
            width: self.width as i32,
            height: -(self.height as i32), // top-down rows
            planes: 1,
            bit_count: 32,
            compression: 0, // BI_RGB
            size_image: 0,
            x_ppm: 0,
            y_ppm: 0,
            clr_used: 0,
            clr_important: 0,
        };
        // SAFETY: the bitmap and its header live for the call; the DC is
        // released again.
        unsafe {
            let dc = GetDC(self.hwnd);
            if dc == 0 {
                return Err("GetDC failed".into());
            }
            SetDIBitsToDevice(
                dc,
                0,
                0,
                self.width,
                self.height,
                0,
                0,
                0,
                self.height,
                self.bgrx.as_ptr() as *const c_void,
                &info,
                0, // DIB_RGB_COLORS
            );
            ReleaseDC(self.hwnd, dc);
        }
        Ok(())
    }

    /// Ask for an existing file with Windows' open dialog (blocks until it
    /// closes). None: cancelled.
    pub fn pick_file(&self, title: &str, start_dir: Option<&std::path::Path>) -> Option<std::path::PathBuf> {
        let mut buf = vec![0u16; 32768];
        let title = wide(title);
        let filter: Vec<u16> = "All files\0*.*\0\0".encode_utf16().collect();
        let dir = start_dir.map(|d| wide(&d.to_string_lossy()));
        let mut ofn = OpenFileNameW {
            struct_size: std::mem::size_of::<OpenFileNameW>() as u32,
            owner: self.hwnd,
            instance: 0,
            filter: filter.as_ptr(),
            custom_filter: std::ptr::null_mut(),
            max_cust_filter: 0,
            filter_index: 1,
            file: buf.as_mut_ptr(),
            max_file: buf.len() as u32,
            file_title: std::ptr::null_mut(),
            max_file_title: 0,
            initial_dir: dir.as_ref().map_or(std::ptr::null(), |d| d.as_ptr()),
            title: title.as_ptr(),
            // OFN_EXPLORER | OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR
            flags: 0x0008_0000 | 0x1000 | 0x0800 | 0x0008,
            file_offset: 0,
            file_extension: 0,
            def_ext: std::ptr::null(),
            cust_data: 0,
            hook: 0,
            template_name: std::ptr::null(),
            reserved_ptr: std::ptr::null_mut(),
            reserved: 0,
            flags_ex: 0,
        };
        // SAFETY: every pointer in the structure outlives the modal call.
        if unsafe { GetOpenFileNameW(&mut ofn) } == 0 {
            return None;
        }
        let n = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
        Some(std::path::PathBuf::from(String::from_utf16_lossy(&buf[..n])))
    }

    /// The clipboard's text, if it holds any.
    pub fn clipboard_text(&self) -> Option<String> {
        // SAFETY: the clipboard is opened and closed around the reads; the
        // locked memory is a NUL-terminated UTF-16 string (CF_UNICODETEXT).
        unsafe {
            if OpenClipboard(self.hwnd) == 0 {
                return None;
            }
            let h = GetClipboardData(13);
            let mut text = None;
            if h != 0 {
                let p = GlobalLock(h) as *const u16;
                if !p.is_null() {
                    let mut n = 0;
                    while *p.add(n) != 0 {
                        n += 1;
                    }
                    text = Some(String::from_utf16_lossy(std::slice::from_raw_parts(p, n)));
                    GlobalUnlock(h);
                }
            }
            CloseClipboard();
            text
        }
    }

    /// The events since the last call.
    pub fn poll_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut *EVENTS.lock().unwrap_or_else(|p| p.into_inner()))
    }
}

impl Drop for Window {
    fn drop(&mut self) {
        // SAFETY: posting to the window's own message loop ends it.
        unsafe { PostMessageW(self.hwnd, WM_USER_QUIT, 0, 0) };
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn scan_codes_become_x11_key_codes() {
        let k = |scan: isize, ext: bool| super::x11_keycode(scan << 16 | if ext { 1 << 24 } else { 0 });
        assert_eq!(k(0x23, false), Some(43)); // H
        assert_eq!(k(0x1c, false), Some(36)); // Enter
        assert_eq!(k(0x57, false), Some(95)); // F11
        assert_eq!(k(0x48, true), Some(111)); // Up
        assert_eq!(k(0x47, true), Some(110)); // Home
    }
}
