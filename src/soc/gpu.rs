//! GM20B GPU (the Tegra X1's Maxwell GPU), register aperture BAR0 at
//! 0x57000000 (16 MiB).
//!
//! Horizon's GPU driver lives in nvservices (derived from NVIDIA's nvgpu).
//! Its first step is reading NV_PMC_BOOT_0 to identify the chip; with an
//! unknown id it gives up and tears its host1x state down again. This model
//! starts there: it identifies as GM20B, keeps what the driver writes and
//! logs the first access to each register (with the nvgpu unit it belongs
//! to), so the model can grow along the sequence the driver really runs.

use super::stub::PollBreaker;
use super::{Ctx, Mmio, RegFile};
use std::collections::HashSet;

/// NV_PMC_BOOT_0: architecture [28:20] (0x12b = GM20B), revision [7:0] (A1).
pub const NV_PMC_BOOT_0: u32 = 0x0000;
pub const GM20B_BOOT_0: u32 = 0x12b0_00a1;

/// GPC PLL (TRIM): GPCPLL_CFG [0] enable, [17] lock; the PLL locks as soon
/// as it is enabled.
const GPCPLL_CFG: u32 = 0x13_7000;
const GPCPLL_CFG_ENABLE: u32 = 1 << 0;
const GPCPLL_CFG_LOCK: u32 = 1 << 17;
/// GPCPLL_DVFS1 [30] start DFS calibration, [31] calibration done (the
/// hardware takes < 2 us).
const GPCPLL_DVFS1: u32 = 0x13_7014;
const DVFS1_EN_DFS_CAL: u32 = 1 << 30;
const DVFS1_DFS_CAL_DONE: u32 = 1 << 31;
/// TOP: chip topology (read-only). The Tegra X1 has 1 GPC with 2 TPCs
/// (2 SMs), 1 FBP and 1 LTC with 2 slices.
const TOPOLOGY: &[(u32, u32)] = &[
    (0x2_2430, 1), // NUM_GPCS
    (0x2_2434, 2), // TPC_PER_GPC
    (0x2_2438, 1), // NUM_FBPS
    (0x2_2450, 1), // LTC_PER_FBP
    (0x2_2454, 1), // NUM_LTCS
    (0x2_245c, 2), // SLICES_PER_LTC
];

/// TOP_DEVICE_INFO (0x22700 + 4 * i, 64 entries): the engines, as chains
/// of entries ([31] chain, [1:0] kind: 2 = enum, 3 = engine type). Engine
/// type entry: type [30:2] (0 graphics, 3 copy2). Enum entry: engine [29:26],
/// runlist [24:21], interrupt bit [19:15], reset bit [13:9], valid flags
/// engine/runlist/intr/reset [5:2]. GM20B has one runlist with GR (MC
/// interrupt and reset bit 12) and the copy engine CE2 (interrupt bit 7,
/// reset bit 21).
const DEVICE_INFO: u32 = 0x2_2700;
const DEVICE_INFO_ENTRIES: u32 = 64;
const fn engine_type(ty: u32) -> u32 {
    (1 << 31) | (ty << 2) | 3
}
const fn engine_enum(engine: u32, runlist: u32, intr: u32, reset: u32) -> u32 {
    (engine << 26) | (runlist << 21) | (intr << 15) | (reset << 9) | (0b1111 << 2) | 2
}
const DEVICES: [u32; 4] = [engine_type(0), engine_enum(0, 0, 12, 12), engine_type(3), engine_enum(1, 0, 7, 21)];

/// FIFO_PBDMA_MAP(i): the runlists PBDMA i serves. GM20B's single PBDMA
/// serves runlist 0.
const FIFO_PBDMA_MAP0: u32 = 0x2390;

/// FB_MMU_CTRL: [15] PRI FIFO empty, [23:16] PRI FIFO space. TLB
/// invalidates take effect at once, so the FIFO is always empty.
const FB_MMU_CTRL: u32 = 0x10_0c80;
const MMU_CTRL_FIFO_IDLE: u32 = (1 << 15) | (0x10 << 16);
const MMU_CTRL_FIFO_MASK: u32 = (1 << 15) | (0xff << 16);

/// FB flush and L2 invalidate / clean / flush-dirty triggers (0x70000..
/// 0x70010): [0] pending, [1] outstanding. Memory is always coherent in the
/// emulator, so every operation has completed by the next read.
const FLUSH_FIRST: u32 = 0x07_0000;
const FLUSH_LAST: u32 = 0x07_0010;
const FLUSH_BUSY: u32 = 0b11;

/// nvgpu unit names by register offset, for the access log.
const UNITS: &[(u32, u32, &str)] = &[
    (0x00_0000, 0x00_1000, "PMC"),
    (0x00_1000, 0x00_2000, "PBUS"),
    (0x00_2000, 0x00_4000, "PFIFO"),
    (0x00_9000, 0x00_a000, "PTIMER"),
    (0x02_0000, 0x02_1000, "THERM"),
    (0x02_1000, 0x02_2000, "FUSE"),
    (0x02_2000, 0x02_3000, "TOP"),
    (0x04_0000, 0x05_0000, "PBDMA"),
    (0x07_0000, 0x07_1000, "FLUSH"),
    (0x10_0c00, 0x10_0e00, "FB MMU"),
    (0x10_0000, 0x10_1000, "PFB"),
    (0x10_a000, 0x10_b000, "PMU falcon"),
    (0x12_0000, 0x12_3000, "PRI ring"),
    (0x13_7000, 0x13_8000, "TRIM"),
    (0x14_0000, 0x18_0000, "LTC"),
    (0x40_9000, 0x40_a000, "FECS falcon"),
    (0x41_a000, 0x41_b000, "GPCCS falcon"),
    (0x40_0000, 0x60_0000, "PGRAPH"),
    (0x70_0000, 0x80_0000, "PRAMIN"),
    (0x80_0000, 0x81_0000, "PCCSR"),
];

fn unit(off: u32) -> &'static str {
    UNITS.iter().find(|(lo, hi, _)| (*lo..*hi).contains(&off)).map(|u| u.2).unwrap_or("?")
}

pub struct Gpu {
    regs: RegFile,
    polls: PollBreaker,
    /// Registers accessed so far (each is logged on its first access).
    seen: HashSet<u32>,
}

impl Gpu {
    pub const BASE: u64 = 0x5700_0000;

    pub fn new() -> Gpu {
        Gpu { regs: RegFile::default(), polls: PollBreaker::default(), seen: HashSet::new() }
    }

    fn note(&mut self, off: u32, what: &str, v: u32) {
        if self.seen.insert(off) {
            crate::debug!("GPU {} {:#08x} ({}) {:#x}", what, off, unit(off), v);
        } else {
            crate::trace!("GPU {} {:#08x} ({}) {:#x}", what, off, unit(off), v);
        }
    }
}

impl Default for Gpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Gpu {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        self.note(off, "r", v);
        self.polls.read("GPU", Self::BASE, off, v)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.note(off, "w", val);
        self.polls.write();
        let read_only = off == NV_PMC_BOOT_0
            || off == FIFO_PBDMA_MAP0
            || (DEVICE_INFO..DEVICE_INFO + 4 * DEVICE_INFO_ENTRIES).contains(&off)
            || TOPOLOGY.iter().any(|t| t.0 == off);
        if !read_only {
            self.regs.set(off, val);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            NV_PMC_BOOT_0 => GM20B_BOOT_0,
            GPCPLL_CFG => {
                let v = self.regs.get(off) & !GPCPLL_CFG_LOCK;
                if v & GPCPLL_CFG_ENABLE != 0 { v | GPCPLL_CFG_LOCK } else { v }
            }
            GPCPLL_DVFS1 => {
                let v = self.regs.get(off) & !DVFS1_DFS_CAL_DONE;
                if v & DVFS1_EN_DFS_CAL != 0 { v | DVFS1_DFS_CAL_DONE } else { v }
            }
            FIFO_PBDMA_MAP0 => 1,
            FB_MMU_CTRL => (self.regs.get(off) & !MMU_CTRL_FIFO_MASK) | MMU_CTRL_FIFO_IDLE,
            FLUSH_FIRST..=FLUSH_LAST => self.regs.get(off) & !FLUSH_BUSY,
            DEVICE_INFO..=0x2_27fc => DEVICES.get(((off - DEVICE_INFO) / 4) as usize).copied().unwrap_or(0),
            _ if TOPOLOGY.iter().any(|t| t.0 == off) => TOPOLOGY.iter().find(|t| t.0 == off).unwrap().1,
            _ => self.regs.get(off),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identifies_as_gm20b() {
        let g = Gpu::new();
        assert_eq!(g.peek(NV_PMC_BOOT_0), 0x12b0_00a1);
        assert_eq!(unit(0x40_9100), "FECS falcon");
        assert_eq!(unit(0x40_0100), "PGRAPH");
        assert_eq!(unit(0x10_0c80), "FB MMU");
    }

    #[test]
    fn gpc_pll_calibrates_and_locks() {
        let mut g = Gpu::new();
        g.regs.set(GPCPLL_DVFS1, 0x6000_0000);
        assert_ne!(g.peek(GPCPLL_DVFS1) & DVFS1_DFS_CAL_DONE, 0);
        g.regs.set(GPCPLL_CFG, 0x10);
        assert_eq!(g.peek(GPCPLL_CFG) & GPCPLL_CFG_LOCK, 0);
        g.regs.set(GPCPLL_CFG, 0x11);
        assert_ne!(g.peek(GPCPLL_CFG) & GPCPLL_CFG_LOCK, 0);
    }

    #[test]
    fn device_info_lists_gr_and_ce2() {
        let g = Gpu::new();
        // Parse the table the way nvgpu does.
        let (mut engines, mut ty) = (Vec::new(), None);
        let mut cur = (None, None, None, None);
        for i in 0..DEVICE_INFO_ENTRIES {
            let e = g.peek(DEVICE_INFO + 4 * i);
            match e & 3 {
                2 => cur = (Some(e >> 26 & 0xf), Some(e >> 21 & 0xf), Some(e >> 15 & 0x1f), Some(e >> 9 & 0x1f)),
                3 => ty = Some(e >> 2 & 0x1fff_ffff),
                _ => {}
            }
            if e >> 31 == 0 && e & 3 != 0 {
                engines.push((ty.take(), cur));
            }
        }
        assert_eq!(engines, vec![
            (Some(0), (Some(0), Some(0), Some(12), Some(12))),
            (Some(3), (Some(1), Some(0), Some(7), Some(21))),
        ]);
        assert_eq!(g.peek(0x2_2434), 2);
    }

    #[test]
    fn flushes_complete_immediately() {
        let mut g = Gpu::new();
        g.regs.set(FLUSH_FIRST, 1);
        assert_eq!(g.peek(FLUSH_FIRST), 0);
    }
}
