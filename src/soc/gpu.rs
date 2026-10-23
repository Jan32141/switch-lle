//! GM20B GPU (the Tegra X1's Maxwell GPU), register aperture BAR0 at
//! 0x57000000 (16 MiB).
//!
//! Horizon's GPU driver lives in nvservices (derived from NVIDIA's nvgpu).
//! Its first step is reading NV_PMC_BOOT_0 to identify the chip; with an
//! unknown id it gives up and tears its host1x state down again. This model
//! starts there: it identifies as GM20B, keeps what the driver writes and
//! logs the first access to each register (with the nvgpu unit it belongs
//! to), so the model can grow along the sequence the driver really runs.
//!
//! BAR1 (0x58000000, 16 MiB) is the CPU's window into GPU virtual memory:
//! an offset in it is translated by the GPU MMU (GMMU) page tables of the
//! BAR1 instance block, then by the SMMU (the GPU is an SMMU client), and
//! the access goes to that memory.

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
/// Chip topology (read-only), from TOP and from the PRI ring master's
/// enumeration. The Tegra X1 has 1 GPC with 2 TPCs (2 SMs), 1 FBP and 1 LTC
/// with 2 slices; the PRI ring has started with connectivity passed.
const TOPOLOGY: &[(u32, u32)] = &[
    (0x12_0050, 1), // PRI_RINGMASTER_START_RESULTS: connectivity pass
    (0x12_006c, 1), // PRI_RINGMASTER_ENUM_LTC
    (0x12_0074, 1), // PRI_RINGMASTER_ENUM_FBP
    (0x12_0078, 1), // PRI_RINGMASTER_ENUM_GPC
    (0x2_2430, 1),  // NUM_GPCS
    (0x2_2434, 2),  // TPC_PER_GPC
    (0x2_2438, 1),  // NUM_FBPS
    (0x2_2450, 1),  // LTC_PER_FBP
    (0x2_2454, 1),  // NUM_LTCS
    (0x2_245c, 2),  // SLICES_PER_LTC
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

/// PRI_RINGMASTER_COMMAND: [5:0] command, cleared once executed.
const PRI_RINGMASTER_COMMAND: u32 = 0x12_004c;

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

/// Falcon microcontrollers. Their firmware is not run; the model answers
/// the protocol nvgpu speaks with it instead.
/// CPUCTL: [1] start the CPU, [4] halted.
const FALCON_CPUCTL_START: u32 = 1 << 1;
const FALCON_CPUCTL_HALTED: u32 = 1 << 4;
/// PMU falcon: started to run the ACR secure-boot binary; it halts with
/// MAILBOX0 = 0 (no error) once done.
const PMU_CPUCTL: u32 = 0x10_a100;
/// FECS (graphics context switch) falcon: 16 mailboxes with set / clear
/// registers, the method interface (METHOD_DATA, then the method number
/// written to METHOD_PUSH) and the CPU start registers.
const FECS_CPUCTL: u32 = 0x40_9100;
const FECS_CPUCTL_ALIAS: u32 = 0x40_9130;
const FECS_METHOD_PUSH: u32 = 0x40_9504;
const FECS_MAILBOX: u32 = 0x40_9800;
const FECS_MAILBOX_CLEAR: u32 = 0x40_9840;
const FECS_MAILBOX_SET: u32 = 0x40_98c0;
/// Context image sizes the FECS firmware reports (discover_*_image_size):
/// generous enough for the context the driver allocates and patches.
const GOLDEN_IMAGE_SIZE: u32 = 0x2_0000;
const ZCULL_IMAGE_SIZE: u32 = 0x1000;
const PM_IMAGE_SIZE: u32 = 0x1000;
const REGLIST_IMAGE_SIZE: u32 = 0x1000;

/// BAR1 accesses arrive at offsets from 16 MiB up (BAR0 is 16 MiB).
pub const BAR1: u32 = 0x100_0000;

/// BUS_BAR1_BLOCK: [27:0] instance block address >> 12, [31] virtual mode.
const BUS_BAR1_BLOCK: u32 = 0x1704;

/// GMMU page directory / table walk (GM20B). The instance block's word 128
/// holds the page directory base ([31:12], high bits in word 129) and the
/// big page size ([11]: 64 KiB, else 128 KiB). A page directory entry
/// covers big page size * 1024 bytes and points to a big-page table (low
/// word) and a 4 KiB-page table (high word): aperture [1:0], address >> 12
/// in [31:4]. A page table entry: [0] valid, address >> 12 in [31:4].
fn gmmu_translate(ctx: &mut Ctx, inst_block: u64, va: u64) -> Option<u64> {
    let rd32 = |ctx: &mut Ctx, a: u64| {
        let mut b = [0u8; 4];
        dma_read(ctx, a, &mut b);
        u32::from_le_bytes(b)
    };
    let rd64 = |ctx: &mut Ctx, a: u64| rd32(ctx, a) as u64 | (rd32(ctx, a + 4) as u64) << 32;
    let w128 = rd32(ctx, inst_block + 128 * 4);
    let pdb = (w128 & 0xffff_f000) as u64 | ((rd32(ctx, inst_block + 129 * 4) & 0xff) as u64) << 32;
    let big: u64 = if w128 & (1 << 11) != 0 { 64 << 10 } else { 128 << 10 };
    let pde_span = big << 10;
    let pde = rd64(ctx, pdb + (va / pde_span) * 8);
    let table = |w: u32| (((w >> 4) & 0x0fff_ffff) as u64) << 12;
    let within = va % pde_span;
    let (pte_addr, page) = if (pde >> 32) & 3 != 0 {
        (table((pde >> 32) as u32) + (within >> 12) * 8, 0x1000)
    } else if pde & 3 != 0 {
        (table(pde as u32) + (within / big) * 8, big)
    } else {
        return None;
    };
    let pte = rd64(ctx, pte_addr);
    (pte & 1 != 0).then(|| table(pte as u32) + va % page)
}

/// GPU memory addresses have 34 bits; bit 34 set marks an SMMU address
/// (nvgpu's `gk20a_mm_smmu_vaddr_translate`), otherwise it is physical.
const SMMU_ADDRESS: u64 = 1 << 34;

fn dma_read(ctx: &mut Ctx, addr: u64, out: &mut [u8]) {
    if addr & SMMU_ADDRESS != 0 {
        ctx.dma_read(addr & (SMMU_ADDRESS - 1), out);
    } else {
        ctx.mem.read_bytes(addr, out);
    }
}

fn dma_write(ctx: &mut Ctx, addr: u64, data: &[u8]) {
    if addr & SMMU_ADDRESS != 0 {
        ctx.dma_write(addr & (SMMU_ADDRESS - 1), data);
    } else {
        ctx.mem.write_bytes(addr, data);
    }
}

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
    /// FECS methods seen so far (each is logged on its first use).
    fecs_methods: HashSet<u32>,
}

impl Gpu {
    pub const BASE: u64 = 0x5700_0000;

    pub fn new() -> Gpu {
        Gpu {
            regs: RegFile::default(),
            polls: PollBreaker::default(),
            seen: HashSet::new(),
            fecs_methods: HashSet::new(),
        }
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

impl Gpu {
    fn fecs_mailbox(&self, i: u32) -> u32 {
        self.regs.get(FECS_MAILBOX + 4 * i)
    }

    fn set_fecs_mailbox(&mut self, i: u32, v: u32) {
        self.regs.set(FECS_MAILBOX + 4 * i, v);
    }

    /// The FECS firmware's answer to a method (nvgpu's
    /// gr_gk20a_submit_fecs_method_op and the waits that follow it).
    fn fecs_method(&mut self, method: u32) {
        if self.fecs_methods.insert(method) {
            crate::debug!("GPU: FECS method {:#x} (data {:#x})", method, self.regs.get(FECS_METHOD_PUSH - 4));
        }
        match method {
            // discover golden / zcull / pm / reglist image size
            0x10 => self.set_fecs_mailbox(0, GOLDEN_IMAGE_SIZE),
            0x16 => self.set_fecs_mailbox(0, ZCULL_IMAGE_SIZE),
            0x25 => self.set_fecs_mailbox(0, PM_IMAGE_SIZE),
            0x30 => self.set_fecs_mailbox(0, REGLIST_IMAGE_SIZE),
            // set reglist bind instance / virtual address
            0x31 | 0x32 => self.set_fecs_mailbox(0, 1),
            // bind pointer: done
            0x03 => self.set_fecs_mailbox(0, self.fecs_mailbox(0) | 0x10),
            // golden context save / restore: pass
            0x09 | 0x15 => self.set_fecs_mailbox(0, self.fecs_mailbox(0) | 1),
            // stop / start context switching, halt pipeline: pass (mailbox 1)
            0x38 | 0x39 | 0x04 => self.set_fecs_mailbox(1, 1),
            // set watchdog timeout: no answer
            0x21 => {}
            _ => self.set_fecs_mailbox(0, 1),
        }
    }

    /// A BAR0 register write (no memory access needed).
    fn store(&mut self, off: u32, val: u32) {
        self.note(off, "w", val);
        self.polls.write();
        let read_only = off == NV_PMC_BOOT_0
            || off == FIFO_PBDMA_MAP0
            || (DEVICE_INFO..DEVICE_INFO + 4 * DEVICE_INFO_ENTRIES).contains(&off)
            || TOPOLOGY.iter().any(|t| t.0 == off);
        if !read_only {
            self.regs.set(off, val);
        }
        match off {
            FECS_CPUCTL | FECS_CPUCTL_ALIAS if val & FALCON_CPUCTL_START != 0 => {
                // The context switch firmware has initialised.
                crate::debug!("GPU: FECS started");
                self.set_fecs_mailbox(0, 1);
            }
            FECS_METHOD_PUSH => self.fecs_method(val & 0xfff),
            o if (FECS_MAILBOX_CLEAR..FECS_MAILBOX_CLEAR + 0x40).contains(&o) => {
                let i = (o - FECS_MAILBOX_CLEAR) / 4;
                self.set_fecs_mailbox(i, self.fecs_mailbox(i) & !val);
            }
            o if (FECS_MAILBOX_SET..FECS_MAILBOX_SET + 0x40).contains(&o) => {
                let i = (o - FECS_MAILBOX_SET) / 4;
                self.set_fecs_mailbox(i, self.fecs_mailbox(i) | val);
            }
            _ => {}
        }
    }

    /// The memory address behind BAR1 offset `off`, if mapped.
    fn bar1_address(&mut self, off: u32, ctx: &mut Ctx) -> Option<u64> {
        let block = self.regs.get(BUS_BAR1_BLOCK);
        if block & (1 << 31) == 0 {
            return None;
        }
        let inst = ((block & 0x0fff_ffff) as u64) << 12;
        let a = gmmu_translate(ctx, inst, off as u64);
        if a.is_none() && self.seen.insert(off & !0xfff) {
            crate::warn!("GPU: BAR1 offset {:#x} is not mapped", off);
        }
        a
    }
}

impl Mmio for Gpu {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        if off >= BAR1 {
            let mut b = [0u8; 4];
            if let Some(a) = self.bar1_address(off - BAR1, ctx) {
                dma_read(ctx, a, &mut b);
            }
            return u32::from_le_bytes(b);
        }
        let v = self.peek(off);
        self.note(off, "r", v);
        self.polls.read("GPU", Self::BASE, off, v)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if off >= BAR1 {
            if let Some(a) = self.bar1_address(off - BAR1, ctx) {
                dma_write(ctx, a, &val.to_le_bytes());
            }
            return;
        }
        self.store(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            NV_PMC_BOOT_0 => GM20B_BOOT_0,
            // The ACR binary has run to completion as soon as it starts.
            PMU_CPUCTL => {
                let v = self.regs.get(off);
                if v & FALCON_CPUCTL_START != 0 {
                    (v & !FALCON_CPUCTL_START) | FALCON_CPUCTL_HALTED
                } else {
                    v
                }
            }
            GPCPLL_CFG => {
                let v = self.regs.get(off) & !GPCPLL_CFG_LOCK;
                if v & GPCPLL_CFG_ENABLE != 0 {
                    v | GPCPLL_CFG_LOCK
                } else {
                    v
                }
            }
            GPCPLL_DVFS1 => {
                let v = self.regs.get(off) & !DVFS1_DFS_CAL_DONE;
                if v & DVFS1_EN_DFS_CAL != 0 {
                    v | DVFS1_DFS_CAL_DONE
                } else {
                    v
                }
            }
            FIFO_PBDMA_MAP0 => 1,
            PRI_RINGMASTER_COMMAND => self.regs.get(off) & !0x3f,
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
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    #[test]
    fn bar1_goes_through_the_gmmu() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x10_0000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
        };
        let (inst, pdb, pt, page) = (0x8001_0000u64, 0x8001_1000u64, 0x8001_2000u64, 0x8002_0000u64);
        let w32 = |mem: &mut PhysMem, a: u64, v: u32| assert!(mem.write_bytes(a, &v.to_le_bytes()));
        // Instance block: page directory base, 128 KiB big pages.
        w32(&mut mem, inst + 128 * 4, pdb as u32 | 2);
        // PDE 0: small-page table (aperture 2 = coherent system memory).
        w32(&mut mem, pdb + 4, ((pt >> 12) << 4) as u32 | 2);
        // PTE 3 (BAR1 offset 0x3000): valid, pointing at `page`.
        w32(&mut mem, pt + 3 * 8, ((page >> 12) << 4) as u32 | 1);
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        let mut g = Gpu::new();
        g.write(BUS_BAR1_BLOCK, (1 << 31) | (2 << 28) | (inst >> 12) as u32, &mut ctx);
        g.write(BAR1 + 0x3004, 0x33, &mut ctx);
        let mut b = [0u8; 4];
        ctx.mem.read_bytes(page + 4, &mut b);
        assert_eq!(u32::from_le_bytes(b), 0x33);
        ctx.mem.write_bytes(page + 4, &0x55u32.to_le_bytes());
        assert_eq!(g.read(BAR1 + 0x3004, &mut ctx), 0x55);
    }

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
        assert_eq!(
            engines,
            vec![(Some(0), (Some(0), Some(0), Some(12), Some(12))), (Some(3), (Some(1), Some(0), Some(7), Some(21))),]
        );
        assert_eq!(g.peek(0x2_2434), 2);
    }

    #[test]
    fn falcons_answer_the_driver() {
        let mut g = Gpu::new();
        // PMU: halts with mailbox 0 = 0 after being started.
        g.regs.set(PMU_CPUCTL, FALCON_CPUCTL_START);
        assert_eq!(g.peek(PMU_CPUCTL) & FALCON_CPUCTL_HALTED, FALCON_CPUCTL_HALTED);
        // FECS: ready after start, then answers a size query and a bind.
        let store = |g: &mut Gpu, off: u32, val: u32| g.store(off, val);
        store(&mut g, FECS_MAILBOX_CLEAR, !0);
        store(&mut g, FECS_CPUCTL_ALIAS, FALCON_CPUCTL_START);
        assert_eq!(g.fecs_mailbox(0), 1);
        store(&mut g, FECS_MAILBOX_CLEAR, !0);
        store(&mut g, FECS_METHOD_PUSH, 0x10);
        assert_eq!(g.fecs_mailbox(0), GOLDEN_IMAGE_SIZE);
        store(&mut g, FECS_MAILBOX_CLEAR, 0x30);
        store(&mut g, FECS_METHOD_PUSH, 0x03);
        assert_eq!(g.fecs_mailbox(0) & 0x30, 0x10);
    }

    #[test]
    fn flushes_complete_immediately() {
        let mut g = Gpu::new();
        g.regs.set(FLUSH_FIRST, 1);
        assert_eq!(g.peek(FLUSH_FIRST), 0);
    }
}
