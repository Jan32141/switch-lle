//! The emulator's window: X11 (and XWayland) on Unix, Win32 on Windows,
//! the app's own surface in the Android app.
//! Both report the same events; key codes are X11 key codes (evdev + 8)
//! on either.

/// Input events reported by the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    Close,
    /// Mouse button pressed/released at window coordinates.
    Button {
        x: i32,
        y: i32,
        button: u8,
        pressed: bool,
    },
    /// Pointer moved (with any button state).
    Motion {
        x: i32,
        y: i32,
        buttons: u16,
    },
    Key {
        keycode: u8,
        pressed: bool,
    },
    /// A typed character (Windows only; on X11 text comes from `Key`).
    Char(char),
}

pub mod keymap;

#[cfg(unix)]
mod x11;
#[cfg(all(unix, not(target_os = "android")))]
pub use x11::*;

/// On Android: the app's own window (see android/), or X11 from Termux.
#[cfg(target_os = "android")]
pub mod android;
#[cfg(target_os = "android")]
pub use android::Window;

#[cfg(windows)]
mod win32;
#[cfg(windows)]
pub use win32::*;
