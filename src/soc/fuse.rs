//! FUSE controller at 0x7000F800.
//!
//! Offsets 0x000..0x0FF are the programming / sense interface, 0x100..0x3FF
//! is the fuse *cache* (shadow registers that firmware actually reads:
//! SKU info, ODM reserved words, public key hash, SBK, ...).
//!
//! A real console's cache can be supplied as a 0x300-byte dump of
//! 0x7000F900..0x7000FBFF (the format homebrew fuse dumpers produce).

use super::{Ctx, Mmio};

pub const FUSE_CTRL: u32 = 0x000;
pub const FUSE_REG_ADDR: u32 = 0x004;
pub const FUSE_REG_READ: u32 = 0x008;
pub const FUSE_REG_WRITE: u32 = 0x00c;

pub const CACHE_START: u32 = 0x100;
pub const CACHE_END: u32 = 0x400;

// Fuse cache register offsets (relative to FUSE_BASE).
pub const FUSE_PRODUCTION_MODE: u32 = 0x100;
pub const FUSE_SKU_INFO: u32 = 0x110;
pub const FUSE_PUBLIC_KEY0: u32 = 0x164;
pub const FUSE_SECURITY_MODE: u32 = 0x1a0;
pub const FUSE_PRIVATE_KEY0: u32 = 0x1a4;
pub const FUSE_BOOT_DEVICE_INFO: u32 = 0x1bc;
pub const FUSE_RESERVED_SW: u32 = 0x1c0;
pub const FUSE_RESERVED_ODM0: u32 = 0x1c8;
/// RESERVED_ODM4: Nintendo stores the hardware type (bits 2, 8, 16..19;
/// bit 2 alone = Icosa, the original Erista Switch) and the hardware state
/// (bits 0, 1, 9; only bit 9 set = retail) here.
pub const FUSE_RESERVED_ODM4: u32 = 0x1d8;

const CTRL_STATE_IDLE: u32 = 4 << 16;
const CTRL_CMD_READ: u32 = 1;

pub struct Fuse {
    ctrl: u32,
    addr: u32,
    rdata: u32,
    wdata: u32,
    misc: [u32; 0x40],
    pub cache: [u32; ((CACHE_END - CACHE_START) / 4) as usize],
    /// Raw fuse array as seen through the FUSE_REG_ADDR/READ interface.
    pub array: Vec<u32>,
}

impl Fuse {
    pub fn new() -> Fuse {
        let mut f = Fuse {
            ctrl: 0,
            addr: 0,
            rdata: 0,
            wdata: 0,
            misc: [0; 0x40],
            cache: [0; ((CACHE_END - CACHE_START) / 4) as usize],
            array: vec![0; 0x100],
        };
        // Plausible retail Erista defaults.
        f.set_cache(FUSE_PRODUCTION_MODE, 1);
        f.set_cache(FUSE_SKU_INFO, 0x83);
        f.set_cache(FUSE_SECURITY_MODE, 1);
        f.set_cache(FUSE_RESERVED_ODM4, (1 << 9) | (1 << 2));
        f
    }

    pub fn set_cache(&mut self, off: u32, v: u32) {
        self.cache[((off - CACHE_START) / 4) as usize] = v;
    }

    pub fn get_cache(&self, off: u32) -> u32 {
        self.cache[((off - CACHE_START) / 4) as usize]
    }

    /// Load a dump of the fuse cache (0x7000F900.., little-endian words).
    pub fn load_cache_dump(&mut self, data: &[u8]) {
        for (i, w) in data.chunks_exact(4).take(self.cache.len()).enumerate() {
            self.cache[i] = u32::from_le_bytes(w.try_into().unwrap());
        }
    }

    /// The Secure Boot Key as burned in FUSE_PRIVATE_KEY0..3.
    pub fn sbk(&self) -> [u8; 16] {
        let mut k = [0u8; 16];
        for i in 0..4 {
            k[4 * i..4 * i + 4].copy_from_slice(&self.get_cache(FUSE_PRIVATE_KEY0 + 4 * i as u32).to_le_bytes());
        }
        k
    }
}

impl Default for Fuse {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Fuse {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        match off {
            FUSE_CTRL => {
                self.ctrl = val & !(0x1f << 16);
                match val & 3 {
                    CTRL_CMD_READ => {
                        self.rdata = self.array.get(self.addr as usize).copied().unwrap_or(0);
                    }
                    2 => {
                        crate::warn!("FUSE: program request for word {:#x} = {:#x} ignored", self.addr, self.wdata);
                    }
                    _ => {}
                }
                self.ctrl &= !3;
            }
            FUSE_REG_ADDR => self.addr = val,
            FUSE_REG_WRITE => self.wdata = val,
            o if o < CACHE_START => self.misc[(o / 4) as usize] = val,
            // The cache is read-only (writes only have effect after a re-sense).
            _ => crate::debug!("FUSE: write to cache {:#x} ignored", off),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            FUSE_CTRL => self.ctrl | CTRL_STATE_IDLE,
            FUSE_REG_ADDR => self.addr,
            FUSE_REG_READ => self.rdata,
            FUSE_REG_WRITE => self.wdata,
            o if o < CACHE_START => self.misc[(o / 4) as usize],
            o if o < CACHE_END => self.get_cache(o),
            _ => 0,
        }
    }
}
