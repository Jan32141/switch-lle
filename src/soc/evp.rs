//! Exception Vector Processor block at 0x6000F000.
//!
//! The BPMP (an ARM7TDMI) does not take exceptions through a vector table in
//! memory. Instead its exception entry points are read from these
//! registers:
//!
//!   0x100 CPU_RESET_VECTOR (legacy 32-bit CCPLEX boot)
//!   0x200 COP_RESET_VECTOR 0x204 COP_UNDEF 0x208 COP_SWI
//!   0x20C COP_PREFETCH_ABORT 0x210 COP_DATA_ABORT 0x214 COP_RSVD
//!   0x218 COP_IRQ 0x21C COP_FIQ

use super::{Ctx, Mmio, RegFile};

pub const CPU_RESET_VECTOR: u32 = 0x100;
pub const COP_RESET_VECTOR: u32 = 0x200;

pub struct Evp {
    regs: RegFile,
}

impl Evp {
    pub fn new() -> Evp {
        Evp { regs: RegFile::default() }
    }

    /// Handler address for an ARM exception vector offset (0x00..0x1C).
    pub fn cop_vector(&self, arm_vector_offset: u32) -> u32 {
        self.regs.get(COP_RESET_VECTOR + arm_vector_offset)
    }

    pub fn set(&mut self, off: u32, v: u32) {
        self.regs.set(off, v);
    }

    pub fn get(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}

impl Default for Evp {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Evp {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.regs.get(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
