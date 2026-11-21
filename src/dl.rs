//! Loading shared libraries at run time: dlopen / dlsym on Unix,
//! LoadLibraryA / GetProcAddress on Windows (same signatures, so the
//! callers need not care).

use std::ffi::{c_char, c_int, c_void};

#[cfg(unix)]
extern "C" {
    fn dlopen(file: *const c_char, mode: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn LoadLibraryA(file: *const c_char) -> *mut c_void;
    fn GetProcAddress(module: *mut c_void, name: *const c_char) -> *mut c_void;
}

/// Open a library (null if it is not there).
///
/// # Safety
/// `file` must be a NUL-terminated string.
pub unsafe fn open(file: *const c_char, mode: c_int) -> *mut c_void {
    #[cfg(unix)]
    return dlopen(file, mode);
    #[cfg(windows)]
    {
        let _ = mode;
        LoadLibraryA(file)
    }
}

/// A symbol of an opened library (null if missing).
///
/// # Safety
/// `handle` must come from `open`, `name` be NUL-terminated.
pub unsafe fn sym(handle: *mut c_void, name: *const c_char) -> *mut c_void {
    #[cfg(unix)]
    return dlsym(handle, name);
    #[cfg(windows)]
    GetProcAddress(handle, name)
}
