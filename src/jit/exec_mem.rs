//! Executable memory for generated code (anonymous RWX mapping).

use std::ffi::c_void;

extern "C" {
    fn mmap(addr: *mut c_void, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> i32;
}

const PROT_READ: i32 = 1;
const PROT_WRITE: i32 = 2;
const PROT_EXEC: i32 = 4;
const MAP_PRIVATE: i32 = 0x02;
const MAP_ANONYMOUS: i32 = 0x20;

pub struct ExecMem {
    ptr: *mut u8,
    len: usize,
    used: usize,
}

impl ExecMem {
    pub fn new(len: usize) -> Option<ExecMem> {
        // SAFETY: plain anonymous mapping; checked for MAP_FAILED below.
        let p = unsafe {
            mmap(std::ptr::null_mut(), len, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0)
        };
        if p.is_null() || p as isize == -1 {
            return None;
        }
        Some(ExecMem { ptr: p as *mut u8, len, used: 0 })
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
        // SAFETY: unmapping our own mapping.
        unsafe {
            munmap(self.ptr as *mut c_void, self.len);
        }
    }
}
