//! Tracks which 4 KiB physical pages contain translated code so that writes
//! to them (CPU stores or DMA) invalidate the affected blocks.
//!
//! The bitmap is atomic and the dirty list locked, so the GPU worker thread
//! may write memory (and mark pages) while the CPU thread does.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::Mutex;

/// Pages below 8 GiB (all of IRAM and DRAM).
const PAGES: usize = 1 << 21;

pub struct CodePages {
    bits: Vec<AtomicU64>,
    /// Watched pages written since the users last looked.
    dirty: Mutex<Vec<u32>>,
    /// Length of `dirty` (checked without taking the lock).
    dirty_len: AtomicUsize,
    /// Fast check: is any page marked at all?
    active: AtomicBool,
    /// Number of pages newly marked so far.
    marks: AtomicU64,
}

impl Default for CodePages {
    fn default() -> Self {
        let mut bits = Vec::with_capacity(PAGES / 64);
        bits.resize_with(PAGES / 64, || AtomicU64::new(0));
        CodePages {
            bits,
            dirty: Mutex::new(Vec::new()),
            dirty_len: AtomicUsize::new(0),
            active: AtomicBool::new(false),
            marks: AtomicU64::new(0),
        }
    }
}

impl CodePages {
    /// The bitmap (one bit per page), for generated code. It never moves.
    pub fn bits_ptr(&self) -> *const u64 {
        // AtomicU64 has the layout of u64.
        self.bits.as_ptr() as *const u64
    }

    /// Watch `page`. `marks` counts newly watched pages only: users flush
    /// fast paths when it changes, which a page already watched does not
    /// need.
    pub fn mark(&self, page: u32) {
        if (page as usize) < PAGES {
            let (w, bit) = (page as usize >> 6, 1u64 << (page & 63));
            if self.bits[w].load(Relaxed) & bit == 0 && self.bits[w].fetch_or(bit, Relaxed) & bit == 0 {
                self.marks.fetch_add(1, Relaxed);
            }
            self.active.store(true, Relaxed);
        }
    }

    pub fn marks(&self) -> u64 {
        self.marks.load(Relaxed)
    }

    pub fn is_marked(&self, page: u64) -> bool {
        (page as usize) < PAGES && self.bits[page as usize >> 6].load(Relaxed) & (1 << (page & 63)) != 0
    }

    pub fn clear(&self, page: u32) {
        if (page as usize) < PAGES {
            self.bits[page as usize >> 6].fetch_and(!(1 << (page & 63)), Relaxed);
        }
    }

    pub fn clear_all(&self) {
        self.bits.iter().for_each(|b| b.store(0, Relaxed));
        self.take_dirty();
        self.active.store(false, Relaxed);
    }

    /// Have watched pages been written since `take_dirty`?
    #[inline]
    pub fn has_dirty(&self) -> bool {
        self.dirty_len.load(Relaxed) != 0
    }

    /// The watched pages written since the last call (each is unwatched).
    pub fn take_dirty(&self) -> Vec<u32> {
        if !self.has_dirty() {
            return Vec::new();
        }
        let mut d = self.dirty.lock().unwrap();
        self.dirty_len.store(0, Relaxed);
        std::mem::take(&mut *d)
    }

    /// Note a write of `len` bytes at physical `addr`.
    #[inline]
    pub fn on_write(&self, addr: u64, len: usize) {
        if !self.active.load(Relaxed) {
            return;
        }
        let first = addr >> 12;
        let last = (addr + len.max(1) as u64 - 1) >> 12;
        for page in first..=last {
            if (page as usize) >= PAGES {
                continue;
            }
            let (w, bit) = (page as usize >> 6, 1u64 << (page & 63));
            if self.bits[w].load(Relaxed) & bit != 0 && self.bits[w].fetch_and(!bit, Relaxed) & bit != 0 {
                let mut d = self.dirty.lock().unwrap();
                d.push(page as u32);
                self.dirty_len.store(d.len(), Relaxed);
            }
        }
    }
}
