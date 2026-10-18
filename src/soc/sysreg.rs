//! System registers block at 0x6000C000: AHB arbitration / gizmo control
//! (0x000..0x1FF, storage) and the Secure Boot (SB) registers at 0x200:
//!
//!   0x200 SB_CSR            0x204 SB_PIROM_START (IROM protection boundary)
//!   0x208 SB_PFCFG          0x20C..0x21C SB_SECURE_SPAREREG_0..4
//!   0x230 SB_AA64_RESET_LOW (bit 0: AArch64 select) 0x234 SB_AA64_RESET_HIGH
//!
//! SB_CSR bit 4 (PIROM_DISABLE) hides the BootROM once it has finished.

use super::{Ctx, Mmio, RegFile};

pub const SB_CSR: u32 = 0x200;
pub const SB_PIROM_START: u32 = 0x204;
pub const SB_AA64_RESET_LOW: u32 = 0x230;
pub const SB_AA64_RESET_HIGH: u32 = 0x234;

pub struct Sysreg {
    regs: RegFile,
}

impl Sysreg {
    pub fn new() -> Sysreg {
        Sysreg { regs: RegFile::default() }
    }

    /// The AArch64 cold-boot entry point programmed by the BPMP.
    pub fn aa64_reset_vector(&self) -> u64 {
        ((self.regs.get(SB_AA64_RESET_HIGH) as u64) << 32) | (self.regs.get(SB_AA64_RESET_LOW) & !1) as u64
    }

    pub fn set(&mut self, off: u32, v: u32) {
        self.regs.set(off, v);
    }

    pub fn get(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}

impl Default for Sysreg {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Sysreg {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.regs.get(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if off == SB_CSR && val & (1 << 4) != 0 && ctx.mem.irom_enabled {
            crate::info!("SB: BootROM (IROM) access disabled");
            ctx.mem.irom_enabled = false;
        }
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
