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
/// SOC_SPEEDO_1_CALIB: the low bits are the chip's patch version, which
/// exosphère compares against Odnx02-A2 (0x7f on Erista). Retail units are
/// at or past it, and it selects how the PRODINFO (BIS 0) key is derived.
pub const FUSE_SOC_SPEEDO_1_CALIB: u32 = 0x138;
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
/// RESERVED_ODM7: Nintendo's anti-downgrade fuses (one burnt per firmware
/// generation). Atmosphère disables game cards ("nogc") when a firmware
/// of 4.0.0 or later runs on a console burnt for 3.0.2 or older.
pub const FUSE_RESERVED_ODM7: u32 = 0x1e4;
/// Burnt anti-downgrade fuses of the emulated console: those of a recent
/// firmware.
const BURNT_FUSES: u32 = 20;

/// Plausible characterisation fuses of an Erista (cache offsets): CPU
/// speedo 0..2 (2 is the GPU's), SoC speedo 0 and 2, CPU / SoC / GPU
/// IDDQ, and spare bits 2 and 3 (speedo fusing revision 3).
const SPEEDO_DEFAULTS: [(u32, u32); 10] = [
    (0x114, 2000), // CPU_SPEEDO_0
    (0x12c, 2000), // CPU_SPEEDO_1
    (0x130, 2000), // CPU_SPEEDO_2 (GPU)
    (0x134, 2000), // SOC_SPEEDO_0
    (0x13c, 2000), // SOC_SPEEDO_2
    (0x118, 300),  // CPU_IDDQ (x4 mA)
    (0x140, 200),  // SOC_IDDQ (x4 mA)
    (0x228, 300),  // GPU_IDDQ (x5 mA)
    (0x388, 1),    // SPARE_BIT_2
    (0x38c, 1),    // SPARE_BIT_3
];
/// Chip id (ECID) parts that the device id is derived from.
pub const FUSE_OPT_FAB_CODE: u32 = 0x204;
pub const FUSE_OPT_LOT_CODE_0: u32 = 0x208;
pub const FUSE_OPT_WAFER_ID: u32 = 0x210;
pub const FUSE_OPT_X_COORDINATE: u32 = 0x214;
pub const FUSE_OPT_Y_COORDINATE: u32 = 0x218;
/// RESERVED_ODM4 hardware state bits: [1:0] and [9] together read as
/// 4 = production (retail), 3 = development.
const ODM4_STATE_MASK: u32 = 0b11 | (1 << 9);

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
        f.set_cache(FUSE_SOC_SPEEDO_1_CALIB, 0x7f);
        // Speedo / IDDQ characterisation (Linux picks its DVFS tables
        // from these and BUGs without them): speedo fusing revision 3
        // (spare bits 2 and 3), so the values below are used as they are.
        for (off, v) in SPEEDO_DEFAULTS.into_iter().filter(|_| !crate::legacy!("FUSES")) {
            f.set_cache(off, v);
        }
        f.set_cache(FUSE_SECURITY_MODE, 1);
        f.set_cache(FUSE_RESERVED_ODM4, (1 << 9) | (1 << 2));
        f.set_cache(FUSE_RESERVED_ODM7, (1 << BURNT_FUSES) - 1);
        f
    }

    pub fn set_cache(&mut self, off: u32, v: u32) {
        self.cache[((off - CACHE_START) / 4) as usize] = v;
    }

    /// Fuse the chip id so that the device id derived from it (as
    /// exosphère's fuse::GetDeviceId does) is `id`:
    /// y[8:0] | x[17:9] | wafer[23:18] | lot0 in base 36 [49:24] | fab[55:50].
    pub fn set_device_id(&mut self, id: u64) {
        let mut clot = ((id >> 24) & ((1 << 26) - 1)) as u32;
        let mut lot0 = 0;
        for i in 0..5 {
            lot0 |= (clot % 36) << (6 * i);
            clot /= 36;
        }
        self.set_cache(FUSE_OPT_Y_COORDINATE, (id & 0x1ff) as u32);
        self.set_cache(FUSE_OPT_X_COORDINATE, ((id >> 9) & 0x1ff) as u32);
        self.set_cache(FUSE_OPT_WAFER_ID, ((id >> 18) & 0x3f) as u32);
        self.set_cache(FUSE_OPT_LOT_CODE_0, lot0);
        self.set_cache(FUSE_OPT_FAB_CODE, ((id >> 50) & 0x3f) as u32);
    }

    /// The device id the chip id fuses encode.
    pub fn device_id(&self) -> u64 {
        let lot0 = self.get_cache(FUSE_OPT_LOT_CODE_0);
        let clot = (0..5).rev().fold(0u64, |c, i| c * 36 + ((lot0 >> (6 * i)) & 0x3f) as u64) & ((1 << 26) - 1);
        (self.get_cache(FUSE_OPT_Y_COORDINATE) as u64 & 0x1ff)
            | ((self.get_cache(FUSE_OPT_X_COORDINATE) as u64 & 0x1ff) << 9)
            | ((self.get_cache(FUSE_OPT_WAFER_ID) as u64 & 0x3f) << 18)
            | (clot << 24)
            | ((self.get_cache(FUSE_OPT_FAB_CODE) as u64 & 0x3f) << 50)
    }

    /// Hardware state in RESERVED_ODM4: development (dev kits such as an
    /// EDEV, which use the dev key set) or production (retail).
    pub fn set_development(&mut self, dev: bool) {
        let state = if dev { 0b11 } else { 1 << 9 };
        let odm4 = self.get_cache(FUSE_RESERVED_ODM4);
        self.set_cache(FUSE_RESERVED_ODM4, (odm4 & !ODM4_STATE_MASK) | state);
    }

    /// Whether the hardware state reads as development (as Atmosphère's
    /// fuse::GetHardwareState: ODM4 bit 9 and bits 1:0 together, 3).
    pub fn is_development(&self) -> bool {
        let odm4 = self.get_cache(FUSE_RESERVED_ODM4);
        (((odm4 >> 7) & 4) | (odm4 & 3)) == 3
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_id_round_trips_through_chip_id_fuses() {
        let mut f = Fuse::new();
        for id in [0x0065_1DB3_3410_1014u64, 0, 0x00ff_ffff_ffff_ffff & !(0b11 << 56)] {
            // lot0 holds 5 base-36 digits: compressed values stay below 36^5.
            let id = id & !(((1u64 << 26) - 1) << 24) | ((((id >> 24) & ((1 << 26) - 1)) % 60_466_176) << 24);
            f.set_device_id(id);
            assert_eq!(f.device_id(), id);
        }
    }

    #[test]
    fn hardware_state_bits() {
        let mut f = Fuse::new();
        f.set_development(true);
        assert!(f.is_development());
        assert_eq!(f.get_cache(FUSE_RESERVED_ODM4), 0b111); // dev, Icosa
        f.set_development(false);
        assert!(!f.is_development());
        assert_eq!(f.get_cache(FUSE_RESERVED_ODM4), (1 << 9) | (1 << 2));
    }
}
