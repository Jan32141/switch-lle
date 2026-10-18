//! Memory controller (MC, 0x70019000) and external memory controller
//! (EMC, 0x7001B000).
//!
//! DRAM is always "trained" in the emulator, so these are storage with the
//! handful of read-only / self-clearing registers boot code waits on.
//! Carveout registers are kept so firmware can read them back; the CPU side
//! does not enforce them.

use super::{Ctx, Mmio, RegFile};

pub const MC_EMEM_CFG: u32 = 0x050;
pub const MC_SMMU_TLB_FLUSH: u32 = 0x030;
pub const MC_SMMU_PTC_FLUSH: u32 = 0x034;

pub struct Mc {
    regs: RegFile,
}

impl Mc {
    pub fn new(dram_mb: u32) -> Mc {
        let mut regs = RegFile::default();
        regs.set(MC_EMEM_CFG, dram_mb);
        Mc { regs }
    }
}

impl Mmio for Mc {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        match off {
            MC_SMMU_TLB_FLUSH | MC_SMMU_PTC_FLUSH => {}
            MC_EMEM_CFG => {}
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}

const EMC_INTSTATUS: u32 = 0x000;
const EMC_INTSTATUS_CLKCHANGE_COMPLETE: u32 = 1 << 4;
const EMC_INTSTATUS_MRR_DIVLD: u32 = 1 << 5;
const EMC_TIMING_CONTROL: u32 = 0x028;
const EMC_EMC_STATUS: u32 = 0x2b4;
const EMC_CFG_DIG_DLL: u32 = 0x2bc;
const EMC_MRR: u32 = 0x0ec;

const EMC_DIG_DLL_STATUS: u32 = 0x2c4;
/// EMC_STATUS bit 20: mode register read data valid.
const EMC_STATUS_MRR_DIVLD: u32 = 1 << 20;
/// DLL locked / private settings updated.
const DIG_DLL_STATUS_READY: u32 = (1 << 15) | (1 << 17);

/// EMC broadcast block (0x7001B000) or one of the per-channel blocks
/// (0x7001E000 / 0x7001F000).
pub struct Emc {
    pub name: &'static str,
    pub base: u64,
    regs: RegFile,
    polls: super::stub::PollBreaker,
    /// A mode register read completed and its data has not been read yet.
    mrr_valid: bool,
}

impl Emc {
    pub fn new() -> Emc {
        Self::channel("EMC", 0x7001_b000)
    }

    pub fn channel(name: &'static str, base: u64) -> Emc {
        Emc { name, base, regs: RegFile::default(), polls: Default::default(), mrr_valid: false }
    }
}

impl Default for Emc {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Emc {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        // DRAM training waits on many status bits with specific values; any
        // that are not modelled are released by the poll breaker.
        let v = self.peek(off);
        if off == EMC_MRR {
            self.mrr_valid = false;
        }
        self.polls.read(self.name, self.base, off, v)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.polls.write();
        match off {
            EMC_INTSTATUS => {
                let v = self.regs.get(off) & !val;
                self.regs.set(off, v);
            }
            EMC_TIMING_CONTROL => {}
            EMC_MRR => {
                // Issuing a mode register read: the DRAM answers at once.
                self.regs.set(off, val);
                self.mrr_valid = true;
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            // Clock change and mode register reads complete instantly.
            EMC_INTSTATUS => self.regs.get(off) | EMC_INTSTATUS_CLKCHANGE_COMPLETE | EMC_INTSTATUS_MRR_DIVLD,
            // Not busy, DRAM in self-refresh exit, timing update done.
            EMC_EMC_STATUS => {
                if self.mrr_valid {
                    EMC_STATUS_MRR_DIVLD
                } else {
                    0
                }
            }
            EMC_CFG_DIG_DLL => self.regs.get(off),
            EMC_DIG_DLL_STATUS => self.regs.get(off) | DIG_DLL_STATUS_READY,
            // Mode register read: report an LPDDR4 Samsung-like vendor ID.
            EMC_MRR => (self.regs.get(off) & 0xffff_0000) | 0x01,
            _ => self.regs.get(off),
        }
    }
}
