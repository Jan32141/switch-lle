//! The window on Android. Run from Termux it is an X11 window (Termux:X11);
//! in the Android app (android/) the app hands over its surface and its
//! touch and key events here, without this crate linking any Android
//! library itself.

use super::Event;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;

/// What the app draws on: its window, while it has one.
pub trait Surface: Send {
    /// Show an RGB image of `width`×`height` pixels.
    fn present(&mut self, width: u32, height: u32, rgb: &[u8]) -> Result<(), String>;
}

static NATIVE: AtomicBool = AtomicBool::new(false);
static SURFACE: Mutex<Option<Box<dyn Surface>>> = Mutex::new(None);
static EVENTS: Mutex<Vec<Event>> = Mutex::new(Vec::new());

/// The app: windows are its surface, not X11.
pub fn use_app_surface() {
    NATIVE.store(true, Ordering::Relaxed);
}

/// The app's surface appeared (Some) or went away (None, e.g. in the
/// background: frames are dropped until it is back).
pub fn set_surface(s: Option<Box<dyn Surface>>) {
    *SURFACE.lock().unwrap_or_else(|e| e.into_inner()) = s;
}

/// An input event from the app (coordinates in the window's pixels).
pub fn push_event(e: Event) {
    let mut q = EVENTS.lock().unwrap_or_else(|e| e.into_inner());
    if q.len() < 4096 {
        q.push(e);
    }
}

pub enum Window {
    X(super::x11::Window),
    App { width: u32, height: u32 },
}

impl Window {
    pub fn open(title: &str, width: u32, height: u32) -> Result<Window, String> {
        if NATIVE.load(Ordering::Relaxed) {
            Ok(Window::App { width, height })
        } else {
            super::x11::Window::open(title, width, height).map(Window::X)
        }
    }

    pub fn present(&mut self, rgb: &[u8]) -> Result<(), String> {
        match self {
            Window::X(w) => w.present(rgb),
            Window::App { width, height } => match SURFACE.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
                Some(s) => s.present(*width, *height, rgb),
                None => Ok(()),
            },
        }
    }

    pub fn poll_events(&mut self) -> Vec<Event> {
        match self {
            Window::X(w) => w.poll_events(),
            Window::App { .. } => std::mem::take(&mut *EVENTS.lock().unwrap_or_else(|e| e.into_inner())),
        }
    }
}
