//! Executable memory for generated code (anonymous RWX mapping).

use std::ffi::c_void;

#[cfg(unix)]
extern "C" {
    fn mmap(addr: *mut c_void, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> i32;
}

#[cfg(unix)]
const PROT_READ: i32 = 1;
#[cfg(unix)]
const PROT_WRITE: i32 = 2;
#[cfg(unix)]
const PROT_EXEC: i32 = 4;
#[cfg(unix)]
const MAP_PRIVATE: i32 = 0x02;
#[cfg(unix)]
const MAP_ANONYMOUS: i32 = 0x20;

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn VirtualAlloc(addr: *mut c_void, len: usize, kind: u32, protect: u32) -> *mut c_void;
    fn VirtualFree(addr: *mut c_void, len: usize, kind: u32) -> i32;
}

/// An anonymous read-write-execute area (None if it cannot be had).
#[cfg(unix)]
fn map_rwx(len: usize) -> Option<*mut u8> {
    // SAFETY: plain anonymous mapping; checked for MAP_FAILED below.
    let p = unsafe { mmap(std::ptr::null_mut(), len, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0) };
    (!p.is_null() && p as isize != -1).then_some(p as *mut u8)
}

#[cfg(windows)]
fn map_rwx(len: usize) -> Option<*mut u8> {
    // MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE. Committed pages
    // only take memory once touched.
    // SAFETY: plain allocation; checked for null.
    let p = unsafe { VirtualAlloc(std::ptr::null_mut(), len, 0x1000 | 0x2000, 0x40) };
    (!p.is_null()).then_some(p as *mut u8)
}

#[cfg(unix)]
fn unmap(p: *mut u8, len: usize) {
    // SAFETY: the mapping made by `map_rwx`.
    unsafe { munmap(p as *mut c_void, len) };
}

#[cfg(windows)]
fn unmap(p: *mut u8, _len: usize) {
    // SAFETY: the allocation made by `map_rwx` (MEM_RELEASE, size 0).
    unsafe { VirtualFree(p as *mut c_void, 0, 0x8000) };
}

pub struct ExecMem {
    ptr: *mut u8,
    len: usize,
    used: usize,
}

impl ExecMem {
    pub fn new(len: usize) -> Option<ExecMem> {
        Some(ExecMem { ptr: map_rwx(len)?, len, used: 0 })
    }

    /// As `new`, naming the area for the host profile.
    pub fn named(len: usize, name: &'static str) -> Option<ExecMem> {
        let m = Self::new(len)?;
        crate::hostprof::name_region(m.ptr as usize, len, name);
        Some(m)
    }

    /// Copy `code` in; returns its address or None when full. The code may
    /// contain absolute addresses only (no rip-relative references).
    pub fn push(&mut self, code: &[u8]) -> Option<*const u8> {
        let start = (self.used + 15) & !15;
        if start + code.len() > self.len {
            return None;
        }
        // SAFETY: the range is inside our mapping and not executing.
        unsafe { std::ptr::copy_nonoverlapping(code.as_ptr(), self.ptr.add(start), code.len()) };
        self.used = start + code.len();
        // SAFETY: start is within the mapping.
        Some(unsafe { self.ptr.add(start) as *const u8 })
    }

    /// Forget all generated code.
    pub fn reset(&mut self) {
        self.used = 0;
    }

    pub fn used(&self) -> usize {
        self.used
    }
}

impl Drop for ExecMem {
    fn drop(&mut self) {
        unmap(self.ptr, self.len);
    }
}
