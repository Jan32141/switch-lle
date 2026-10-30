//! Tracks which 4 KiB physical pages contain translated code so that writes
//! to them (CPU stores or DMA) invalidate the affected blocks.

/// Pages below 8 GiB (all of IRAM and DRAM).
const PAGES: usize = 1 << 21;

pub struct CodePages {
    bits: Vec<u64>,
    /// Code pages written since the JIT last looked.
    pub dirty: Vec<u32>,
    /// Fast check: is any page marked at all?
    pub active: bool,
    /// Number of pages newly marked so far.
    pub marks: u64,
}

impl Default for CodePages {
    fn default() -> Self {
        CodePages { bits: vec![0; PAGES / 64], dirty: Vec::new(), active: false, marks: 0 }
    }
}

impl CodePages {
    /// The bitmap (one bit per page), for generated code. It never moves.
    pub fn bits_ptr(&self) -> *const u64 {
        self.bits.as_ptr()
    }

    /// Watch `page`. `marks` counts newly watched pages only: users flush
    /// fast paths when it changes, which a page already watched does not
    /// need.
    pub fn mark(&mut self, page: u32) {
        if (page as usize) < PAGES {
            let (w, bit) = (page as usize >> 6, 1u64 << (page & 63));
            if self.bits[w] & bit == 0 {
                self.marks += 1;
                self.bits[w] |= bit;
            }
            self.active = true;
        }
    }

    pub fn is_marked(&self, page: u64) -> bool {
        (page as usize) < PAGES && self.bits[page as usize >> 6] & (1 << (page & 63)) != 0
    }

    pub fn clear(&mut self, page: u32) {
        if (page as usize) < PAGES {
            self.bits[page as usize >> 6] &= !(1 << (page & 63));
        }
    }

    pub fn clear_all(&mut self) {
        self.bits.iter_mut().for_each(|b| *b = 0);
        self.dirty.clear();
        self.active = false;
    }

    /// Note a write of `len` bytes at physical `addr`.
    #[inline]
    pub fn on_write(&mut self, addr: u64, len: usize) {
        if !self.active {
            return;
        }
        let first = addr >> 12;
        let last = (addr + len.max(1) as u64 - 1) >> 12;
        for page in first..=last {
            if (page as usize) < PAGES && self.bits[page as usize >> 6] & (1 << (page & 63)) != 0 {
                self.bits[page as usize >> 6] &= !(1 << (page & 63));
                self.dirty.push(page as u32);
            }
        }
    }
}
