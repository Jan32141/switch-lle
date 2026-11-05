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

/// Pages that hold A64 translation tables (marked by table walks), and a
/// log of writes to them. A TLB entry stays valid while none of the
/// descriptors its walk read has been written, so an invalidate-by-ASID
/// (which Horizon issues after every mapping change of a process) only
/// needs to drop the entries built from descriptors that changed.
pub struct PtPages {
    bits: Vec<AtomicU64>,
    active: AtomicBool,
    marks: AtomicU64,
    /// Number of writes logged so far (checked without the lock).
    seq: AtomicU64,
    log: Mutex<PtLog>,
}

#[derive(Default)]
struct PtLog {
    /// Sequence number of `writes[0]`.
    first: u64,
    /// (physical address, length) of each write to a table page.
    writes: Vec<(u64, u32)>,
}

/// Writes kept in the log; a reader further behind gets `None`.
const PT_LOG_MAX: usize = 1 << 16;

impl Default for PtPages {
    fn default() -> Self {
        let mut bits = Vec::with_capacity(PAGES / 64);
        bits.resize_with(PAGES / 64, || AtomicU64::new(0));
        PtPages { bits, active: AtomicBool::new(false), marks: AtomicU64::new(0), seq: AtomicU64::new(0), log: Mutex::new(PtLog::default()) }
    }
}

impl PtPages {
    /// `page` holds a translation table. Pages stay marked: tables are
    /// rarely freed, and unmarking on a write would make the next walk
    /// mark the page again and flush the JIT's write entries each time.
    #[inline]
    pub fn mark(&self, page: u32) {
        if (page as usize) < PAGES {
            let (w, bit) = (page as usize >> 6, 1u64 << (page & 63));
            if self.bits[w].load(Relaxed) & bit == 0 && self.bits[w].fetch_or(bit, Relaxed) & bit == 0 {
                self.marks.fetch_add(1, Relaxed);
                self.active.store(true, Relaxed);
            }
        }
    }

    pub fn marks(&self) -> u64 {
        self.marks.load(Relaxed)
    }

    #[inline]
    pub fn is_marked(&self, page: u64) -> bool {
        (page as usize) < PAGES && self.bits[page as usize >> 6].load(Relaxed) & (1 << (page & 63)) != 0
    }

    /// Note a write of `len` bytes at physical `addr`.
    #[inline]
    pub fn on_write(&self, addr: u64, len: usize) {
        if !self.active.load(Relaxed) {
            return;
        }
        let first = addr >> 12;
        let last = (addr + len.max(1) as u64 - 1) >> 12;
        if (first..=last).any(|p| self.is_marked(p)) {
            let mut l = self.log.lock().unwrap();
            l.writes.push((addr, len.max(1) as u32));
            if l.writes.len() > PT_LOG_MAX {
                l.writes.drain(..PT_LOG_MAX / 2);
                l.first += (PT_LOG_MAX / 2) as u64;
            }
            self.seq.store(l.first + l.writes.len() as u64, Relaxed);
        }
    }

    /// The byte ranges [start, end) of translation tables written since
    /// `cursor` (sorted, merged), moving `cursor` to now; `None` when the
    /// log no longer goes back that far.
    pub fn written_since(&self, cursor: &mut u64) -> Option<Vec<(u64, u64)>> {
        if self.seq.load(Relaxed) == *cursor {
            return Some(Vec::new());
        }
        let l = self.log.lock().unwrap();
        let end = l.first + l.writes.len() as u64;
        let from = std::mem::replace(cursor, end);
        if from < l.first {
            return None;
        }
        let mut v: Vec<(u64, u64)> = l.writes[(from - l.first) as usize..].iter().map(|&(a, n)| (a, a + n as u64)).collect();
        drop(l);
        v.sort_unstable();
        let mut out: Vec<(u64, u64)> = Vec::with_capacity(v.len());
        for (a, b) in v {
            match out.last_mut() {
                Some(last) if a <= last.1 => last.1 = last.1.max(b),
                _ => out.push((a, b)),
            }
        }
        Some(out)
    }
}
