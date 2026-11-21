//! Memory controller (MC, 0x70019000) and external memory controller
//! (EMC, 0x7001B000).
//!
//! DRAM is always "trained" in the emulator, so these are storage with the
//! handful of read-only / self-clearing registers boot code waits on.
//! Carveout registers are kept so firmware can read them back; the CPU side
//! does not enforce them.

use super::{Ctx, Mmio, PhysMem, RegFile};

pub const MC_EMEM_CFG: u32 = 0x050;
pub const MC_SMMU_CONFIG: u32 = 0x010;
pub const MC_SMMU_PTB_ASID: u32 = 0x01c;
pub const MC_SMMU_PTB_DATA: u32 = 0x020;
pub const MC_SMMU_TLB_FLUSH: u32 = 0x030;
pub const MC_SMMU_PTC_FLUSH: u32 = 0x034;
/// MC_SMMU_SDMMC1A_ASID .. SDMMC4A_ASID: [31] translation enable, [6:0] ASID.
pub const MC_SMMU_SDMMC_ASID: [u32; 4] = [0xa94, 0xa98, 0xa9c, 0xaa0];
/// MC_SMMU_SE_ASID: the Security Engine's DMA client.
pub const MC_SMMU_SE_ASID: u32 = 0xabc;
/// MC_SMMU_AFI_ASID: the PCIe controller's DMA (AFI).
pub const MC_SMMU_AFI_ASID: u32 = 0x238;
/// MC_SMMU_PPCS_ASID: AHB/APB DMA (found by matching the Joy-Con rail DMA
/// buffers' contents).
pub const MC_SMMU_PPCS_ASID: u32 = 0x270;
/// MC_SMMU_APE_ASID: the audio processing engine (the ADSP's DMA).
pub const MC_SMMU_APE_ASID: u32 = 0xab8;
/// HDA (Linux tegra210 swgroups).
pub const MC_SMMU_HDA_ASID: u32 = 0x254;
/// MC_SMMU_HC_ASID: host1x (its command DMA and gathers).
pub const MC_SMMU_HC_ASID: u32 = 0x250;
/// MC_SMMU_NVENC_ASID: the video encoder (swgroup NVENC, once MSENC).
pub const MC_SMMU_NVENC_ASID: u32 = 0x264;
/// MC_SMMU_GPU_ASID: the GPU (swgroup "gpu", Horizon's device GPUB).
pub const MC_SMMU_GPU_ASID: u32 = 0xaac;
/// Memory client flush ("hot reset") requests and their status. A client
/// reports flushed once its outstanding requests drain; here none are ever
/// in flight, so each status register follows its control register.
pub const MC_CLIENT_HOTRESET_CTRL: u32 = 0x200;
pub const MC_CLIENT_HOTRESET_STATUS: u32 = 0x204;
pub const MC_CLIENT_HOTRESET_CTRL_1: u32 = 0x970;
pub const MC_CLIENT_HOTRESET_STATUS_1: u32 = 0x974;

const SMMU_ASIDS: usize = 128;
/// PTB_DATA / PDE / PTE attribute bits: [31] readable, [30] writable,
/// [29] non-secure; [21:0] page number (address >> 12).
const SMMU_ATTR_RW: u32 = 0b11 << 30;
const SMMU_PAGE_MASK: u32 = 0x3f_ffff;
/// PDE bit 28: entry points to a page table (else a 4 MB section).
const SMMU_PDE_NEXT: u32 = 1 << 28;

pub struct Mc {
    regs: RegFile,
    /// Page directory base (PTB_DATA value) per address space.
    ptb: Vec<u32>,
    /// Bumped whenever SMMU translations may have changed.
    pub smmu_gen: u64,
}

impl Mc {
    pub fn new(dram_mb: u32) -> Mc {
        let mut regs = RegFile::default();
        regs.set(MC_EMEM_CFG, dram_mb);
        Mc { regs, ptb: vec![0; SMMU_ASIDS], smmu_gen: 0 }
    }

    /// The page directories an SMMU client's DMA goes through, one per
    /// 4 GiB of IOVA, or None when its addresses are physical (SMMU off or
    /// not enabled for it). The ASID register holds [31] enable and the
    /// ASID in [6:0]; clients with 34-bit addresses (the GPU, display, ...)
    /// get one ASID per 4 GiB, byte `t` for IOVA bits 33:32 = t, as
    /// Horizon's kernel programs them.
    /// A register's current value (diagnostics).
    pub fn peek_reg(&self, off: u32) -> u32 {
        self.regs.get(off)
    }

    pub fn smmu_client_pd(&self, client_asid_reg: u32) -> Option<[u64; 4]> {
        if self.regs.get(MC_SMMU_CONFIG) & 1 == 0 {
            return None;
        }
        let asid = self.regs.get(client_asid_reg);
        if asid & (1 << 31) == 0 {
            return None;
        }
        let per_table = asid & 0x7f7f_7f00 != 0;
        Some(std::array::from_fn(|t| {
            let a = if per_table { asid >> (8 * t) } else { asid };
            ((self.ptb[(a & 0x7f) as usize] & SMMU_PAGE_MASK) as u64) << 12
        }))
    }
}

/// Translate a 32-bit device address through the page directory at `pd`.
pub fn smmu_translate(mem: &PhysMem, pd: u64, iova: u64) -> Option<u64> {
    let mut word = [0u8; 4];
    mem.read_bytes(pd + ((iova >> 22) & 0x3ff) * 4, &mut word);
    let pde = u32::from_le_bytes(word);
    if pde & SMMU_ATTR_RW == 0 {
        return None;
    }
    if pde & SMMU_PDE_NEXT == 0 {
        // 4 MB section.
        return Some((((pde & SMMU_PAGE_MASK) as u64) << 12 & !0x3f_ffff) | (iova & 0x3f_ffff));
    }
    let pt = ((pde & SMMU_PAGE_MASK) as u64) << 12;
    mem.read_bytes(pt + ((iova >> 12) & 0x3ff) * 4, &mut word);
    let pte = u32::from_le_bytes(word);
    if pte & SMMU_ATTR_RW == 0 {
        return None;
    }
    Some((((pte & SMMU_PAGE_MASK) as u64) << 12) | (iova & 0xfff))
}

impl Mmio for Mc {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        // Anything that can change a translation (flushes, page directory
        // pointers, client ASIDs, config) invalidates translation caches.
        if off < 0x40 || (0x200..0xb00).contains(&off) {
            self.smmu_gen = self.smmu_gen.wrapping_add(1);
            ctx.mem.gmmu_cache.invalidate();
        }
        match off {
            MC_SMMU_TLB_FLUSH | MC_SMMU_PTC_FLUSH => {}
            MC_SMMU_PTB_DATA => {
                let asid = (self.regs.get(MC_SMMU_PTB_ASID) & 0x7f) as usize;
                if self.ptb[asid] != val {
                    crate::debug!("SMMU: ASID {} page directory {:#x} -> {:#x}", asid, self.ptb[asid], val);
                }
                self.ptb[asid] = val;
            }
            MC_EMEM_CFG | MC_CLIENT_HOTRESET_STATUS | MC_CLIENT_HOTRESET_STATUS_1 => {}
            MC_SMMU_APE_ASID | MC_SMMU_HDA_ASID => {
                crate::debug!("SMMU: client {:#x} ASID {:#x} -> {:#x}", off, self.regs.get(off), val);
                self.regs.set(off, val)
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            MC_SMMU_PTB_DATA => self.ptb[(self.regs.get(MC_SMMU_PTB_ASID) & 0x7f) as usize],
            MC_CLIENT_HOTRESET_STATUS => self.regs.get(MC_CLIENT_HOTRESET_CTRL),
            MC_CLIENT_HOTRESET_STATUS_1 => self.regs.get(MC_CLIENT_HOTRESET_CTRL_1),
            _ => self.regs.get(off),
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asid_register_selects_a_page_directory_per_4gib() {
        let mut mc = Mc::new(4096);
        mc.regs.set(MC_SMMU_CONFIG, 1);
        for (asid, ptb) in [(1u32, 0x8_0000u32), (2, 0x8_0001), (3, 0x8_0002), (4, 0x8_0003)] {
            mc.ptb[asid as usize] = ptb | SMMU_ATTR_RW;
            mc.smmu_gen = mc.smmu_gen.wrapping_add(1);
        }
        // A 34-bit client: one ASID per 4 GiB.
        mc.regs.set(MC_SMMU_GPU_ASID, (1 << 31) | 0x0403_0201);
        let pds = mc.smmu_client_pd(MC_SMMU_GPU_ASID).unwrap();
        assert_eq!(pds, [0x8000_0000, 0x8000_1000, 0x8000_2000, 0x8000_3000]);
        // A 32-bit client: the low byte only.
        mc.regs.set(MC_SMMU_SE_ASID, (1 << 31) | 2);
        assert_eq!(mc.smmu_client_pd(MC_SMMU_SE_ASID).unwrap(), [0x8000_1000; 4]);
        mc.regs.set(MC_SMMU_SE_ASID, 2);
        assert_eq!(mc.smmu_client_pd(MC_SMMU_SE_ASID), None);
    }
}
