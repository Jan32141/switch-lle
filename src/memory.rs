//! Backing storage for RAM-like regions.

/// Load a little-endian value of 1, 2, 4 or 8 bytes without a memcpy call.
#[inline(always)]
fn load(b: &[u8], off: usize, size: usize) -> u64 {
    match size {
        1 => b[off] as u64,
        2 => u16::from_le_bytes([b[off], b[off + 1]]) as u64,
        4 => u32::from_le_bytes(b[off..off + 4].try_into().unwrap()) as u64,
        _ => u64::from_le_bytes(b[off..off + 8].try_into().unwrap()),
    }
}

#[inline(always)]
fn store(b: &mut [u8], off: usize, size: usize, val: u64) {
    match size {
        1 => b[off] = val as u8,
        2 => b[off..off + 2].copy_from_slice(&(val as u16).to_le_bytes()),
        4 => b[off..off + 4].copy_from_slice(&(val as u32).to_le_bytes()),
        _ => b[off..off + 8].copy_from_slice(&val.to_le_bytes()),
    }
}

/// Flat RAM (IRAM, IROM, small SRAMs).
pub struct Ram {
    pub data: Vec<u8>,
}

impl Ram {
    pub fn new(size: usize) -> Ram {
        Ram { data: vec![0; size] }
    }

    #[inline]
    pub fn read(&self, off: usize, size: usize) -> u64 {
        load(&self.data, off, size)
    }

    #[inline]
    pub fn write(&mut self, off: usize, size: usize, val: u64) {
        store(&mut self.data, off, size, val)
    }
}

pub const CHUNK_SHIFT: u32 = 16;
pub const CHUNK_SIZE: usize = 1 << CHUNK_SHIFT;

/// Lazily allocated RAM for DRAM: a 4 GiB console only costs host memory for
/// the 64 KiB chunks that are actually touched.
pub struct SparseRam {
    size: u64,
    chunks: Vec<Option<Box<[u8; CHUNK_SIZE]>>>,
}

impl SparseRam {
    pub fn new(size: u64) -> SparseRam {
        let n = size.div_ceil(CHUNK_SIZE as u64) as usize;
        let mut chunks = Vec::with_capacity(n);
        chunks.resize_with(n, || None);
        SparseRam { size, chunks }
    }

    pub fn size(&self) -> u64 {
        self.size
    }

    /// Table of chunk pointers (null = not allocated yet), for generated
    /// code. The table itself never moves.
    pub fn chunk_table(&self) -> *const *const u8 {
        // Option<Box<T>> has the layout of a nullable pointer.
        self.chunks.as_ptr() as *const *const u8
    }

    #[inline]
    /// Host address of the byte at `off` (allocating its chunk). Chunks are
    /// never freed or moved, so the pointer stays valid.
    pub fn host_ptr(&mut self, off: u64) -> *mut u8 {
        let idx = (off >> CHUNK_SHIFT) as usize;
        let co = (off as usize) & (CHUNK_SIZE - 1);
        // SAFETY: co < CHUNK_SIZE.
        unsafe { self.chunk_mut(idx).as_mut_ptr().add(co) }
    }

    fn chunk_mut(&mut self, idx: usize) -> &mut [u8; CHUNK_SIZE] {
        self.chunks[idx].get_or_insert_with(|| {
            // Box::new([0; N]) would build the array on the stack first.
            vec![0u8; CHUNK_SIZE].into_boxed_slice().try_into().unwrap()
        })
    }

    #[inline]
    pub fn read(&self, off: u64, size: usize) -> u64 {
        let idx = (off >> CHUNK_SHIFT) as usize;
        let co = (off as usize) & (CHUNK_SIZE - 1);
        if co + size <= CHUNK_SIZE {
            match &self.chunks[idx] {
                Some(c) => load(&c[..], co, size),
                None => 0,
            }
        } else {
            let mut b = [0u8; 8];
            self.read_bytes(off, &mut b[..size]);
            u64::from_le_bytes(b)
        }
    }

    #[inline]
    pub fn write(&mut self, off: u64, size: usize, val: u64) {
        let idx = (off >> CHUNK_SHIFT) as usize;
        let co = (off as usize) & (CHUNK_SIZE - 1);
        if co + size <= CHUNK_SIZE {
            store(&mut self.chunk_mut(idx)[..], co, size, val);
        } else {
            self.write_bytes(off, &val.to_le_bytes()[..size]);
        }
    }

    pub fn read_bytes(&self, mut off: u64, out: &mut [u8]) {
        let mut done = 0;
        while done < out.len() {
            let idx = (off >> CHUNK_SHIFT) as usize;
            let co = (off as usize) & (CHUNK_SIZE - 1);
            let n = (CHUNK_SIZE - co).min(out.len() - done);
            match &self.chunks[idx] {
                Some(c) => out[done..done + n].copy_from_slice(&c[co..co + n]),
                None => out[done..done + n].fill(0),
            }
            done += n;
            off += n as u64;
        }
    }

    pub fn write_bytes(&mut self, mut off: u64, data: &[u8]) {
        watch_hit(off, data.len(), "bulk", u64::from_le_bytes(data.iter().chain([0u8; 8].iter()).take(8).copied().collect::<Vec<_>>().try_into().unwrap()));
        let mut done = 0;
        while done < data.len() {
            let idx = (off >> CHUNK_SHIFT) as usize;
            let co = (off as usize) & (CHUNK_SIZE - 1);
            let n = (CHUNK_SIZE - co).min(data.len() - done);
            self.chunk_mut(idx)[co..co + n].copy_from_slice(&data[done..done + n]);
            done += n;
            off += n as u64;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_crossing() {
        let mut r = SparseRam::new(1 << 20);
        r.write(CHUNK_SIZE as u64 - 2, 4, 0xaabbccdd);
        assert_eq!(r.read(CHUNK_SIZE as u64 - 2, 4), 0xaabbccdd);
        assert_eq!(r.read(CHUNK_SIZE as u64, 1), 0xbb);
        assert_eq!(r.read(500_000, 8), 0);
    }
}

/// Debug write watch on one DRAM offset (+1; 0 = off).
pub static WATCH: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Log a write covering the watched DRAM offset.
#[inline]
pub fn watch_hit(off: u64, size: usize, who: &str, val: u64) {
    let w = WATCH.load(std::sync::atomic::Ordering::Relaxed);
    if w != 0 && (off..off + size as u64).contains(&(w - 1)) {
        crate::info!("WATCH: {} writes {:#x} bytes at DRAM+{:#x} (value {:#x})", who, size, off, val);
    }
}
