//! Tegra X1 (T210 / "Erista", with notes for T210B01 / "Mariko") peripheral
//! models.
//!
//! Every device here is written from the publicly documented register
//! interface (NVIDIA Tegra X1 TRM, switchbrew wiki, Linux/U-Boot mainline
//! Tegra drivers) – no code from any existing emulator or firmware.

pub mod apb_misc;
pub mod apbdma;
pub mod ahub;
pub mod ape;
pub mod bcm4356;
pub mod bpmp_cache;
pub mod brcm_fw;
pub mod car;
pub mod cl_dvfs;
pub mod display;
pub mod dsi;
pub mod evp;
pub mod flow;
pub mod fuse;
pub mod gic;
pub mod gpio;
pub mod gpu;
pub mod hb_link;
pub mod hda;
pub mod host1x;
pub mod i2c;
pub mod ictlr;
pub mod kfuse;
pub mod map;
pub mod max77620_rtc;
pub mod compute;
pub mod gcasic;
pub mod gpu3d;
pub mod bthci;
pub mod joycon;
pub mod shader;
pub mod maxwell3d;
pub mod maxwell_ops;
pub mod mc;
pub mod pcie;
pub mod pmc;
pub mod sdmmc;
pub mod se;
pub mod spi;
pub mod stub;
pub mod sysctr;
pub mod sysreg;
pub mod timer;
pub mod touch;
pub mod tsec;
pub mod uart;
pub mod vic;
pub mod wifi_net;
pub mod xudc;
pub mod xhci;
pub mod xusb_padctl;
pub mod zeta;

use crate::memory::{Ram, SparseRam};

/// Emulated time base. One "tick" is one instruction slot of the scheduler.
#[derive(Clone, Debug)]
pub struct Clock {
    pub ticks: u64,
    pub ticks_per_us: u64,
}

impl Clock {
    pub fn us(&self) -> u64 {
        self.ticks / self.ticks_per_us
    }

    /// ARM generic timer counter (CNTPCT): 19.2 MHz oscillator on the Switch.
    pub fn cntpct(&self) -> u64 {
        // ticks * 19.2 / ticks_per_us, done in integers (64-bit while the
        // product fits: years of emulated time; a 128-bit division is slow).
        match self.ticks.checked_mul(192) {
            Some(t) => t / (self.ticks_per_us * 10),
            None => (self.ticks as u128 * 192 / (self.ticks_per_us as u128 * 10)) as u64,
        }
    }

    /// Number of ticks until CNTPCT reaches `target` (for WFI fast-forward).
    pub fn ticks_until_cnt(&self, target: u64) -> u64 {
        let target_ticks = (target as u128 * self.ticks_per_us as u128 * 10).div_ceil(192) as u64;
        target_ticks.saturating_sub(self.ticks)
    }
}

/// Requests from devices to the machine (CPU power/reset control, shutdown).
#[derive(Default, Debug)]
pub struct Signals {
    /// Per-CCPLEX-core "held in reset" flag (from CAR).
    pub ccplex_in_reset: [bool; 4],
    /// Set by CAR when a core's reset was just released; the machine
    /// consumes it and starts the core at the AArch64 reset vector.
    pub ccplex_reset_released: [bool; 4],
    /// BPMP (COP) held in reset by CAR.
    pub bpmp_in_reset: bool,
    pub bpmp_reset_released: bool,
    /// BPMP halted by the flow controller (until an event / reset).
    pub bpmp_halted: bool,
    /// A timed flow controller halt (HALT_USEC / HALT_MSEC count) ends at
    /// this clock tick.
    pub bpmp_wake_tick: Option<u64>,
    /// Flow controller halt requests for CCPLEX cores (CPUn_EVENTS).
    pub ccplex_halted: [bool; 4],
    /// SC7 entry detection: all four cores parked in WAITEVENT, logged
    /// once per entry (reset when any core resumes).
    pub sc7_cores_logged: bool,
    /// A core's exclusive monitor was cleared by another agent's write,
    /// which generates a wake-up event for WFE (bit n = core n).
    pub monitor_events: u8,
    /// Full system reboot / power off requested.
    pub reboot_requested: bool,
    /// The pending reboot is a watchdog reset (vs. a cold/MAIN_RST reboot):
    /// PMC state (scratch registers) is preserved and RST_STATUS reports a
    /// watchdog reset, so a multi-phase bootloader can resume its next phase.
    pub watchdog_reset: bool,
    pub poweroff_requested: bool,
    /// Pending IRQ lines for the BPMP coming out of the legacy ICTLR.
    pub bpmp_irq: bool,
    pub bpmp_fiq: bool,
    /// The audio DSP (ADSP) was just released from reset by CAR; the
    /// machine resets the Cortex-A9 at `adsp_reset_pc`.
    pub adsp_reset_released: bool,
    pub adsp_reset_pc: u32,
    /// CCPLEX cores (bit n = core n) seen spinning on a register that only
    /// time will change (see `Machine::skip_poll_wait`).
    pub poll_wait: u8,
    /// Set when a core sends an inter-core SGI: the running (master) core
    /// yields its slice so the target cores can acknowledge the SGI right
    /// away, as they would on hardware where all cores run concurrently.
    /// Without this a sender can run far enough in the same slice to change
    /// GIC state (e.g. disable a group) before the targets ever sample the
    /// interrupt, stalling the SMP boot handshake.
    pub yield_master: bool,
}

/// RAM-backed physical memory regions (everything that is not MMIO).
pub struct PhysMem {
    pub irom: Ram,
    pub iram: Ram,
    pub dram: SparseRam,
    pub tzram: Ram,
    /// When the BootROM disables IROM access (SB_PIROM_START) reads return 0.
    pub irom_enabled: bool,
    /// Pages holding JIT-translated code (writes invalidate them): BPMP
    /// and A64 translators.
    pub code_pages: crate::jit::code_pages::CodePages,
    pub code_pages_a64: crate::jit::code_pages::CodePages,
    /// Pages holding translated ADSP code.
    pub code_pages_a9: crate::jit::code_pages::CodePages,
    /// Pages the GPU renderer keeps decoded data for (textures): a write
    /// clears the page's bit, telling the renderer to check it again.
    pub gpu_pages: crate::jit::code_pages::CodePages,
    /// GPU MMU translations: (instance block, VA page) -> physical page.
    /// Invalidated when the GPU's TLB is invalidated or the SMMU changes.
    pub gmmu_cache: GmmuCache,
}

thread_local! {
    /// Set on the GPU worker thread (`gpu::Worker`).
    pub static ON_GPU_WORKER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// GPU MMU translation cache: one table for the CPU thread and one for the
/// GPU worker, so each only touches its own. Invalidating bumps a
/// generation both check before use.
#[derive(Default)]
pub struct GmmuCache {
    gen: std::sync::atomic::AtomicU64,
    tables: [(u64, FxMap<(u64, u64), u64>); 2],
}

impl GmmuCache {
    pub fn invalidate(&self) {
        self.gen.fetch_add(1, std::sync::atomic::Ordering::Release);
    }

    /// This thread's table (emptied if invalidated since last use).
    pub fn table(&mut self) -> &mut FxMap<(u64, u64), u64> {
        let i = ON_GPU_WORKER.with(|w| w.get()) as usize;
        let gen = self.gen.load(std::sync::atomic::Ordering::Acquire);
        let t = &mut self.tables[i];
        if t.0 != gen {
            t.1.clear();
            t.0 = gen;
        }
        &mut t.1
    }
}

impl PhysMem {
    /// Copy from RAM into `out`. Returns false if the range is not RAM.
    pub fn read_bytes(&self, addr: u64, out: &mut [u8]) -> bool {
        let len = out.len() as u64;
        if addr >= map::IRAM_BASE && addr + len <= map::IRAM_BASE + map::IRAM_SIZE {
            let o = (addr - map::IRAM_BASE) as usize;
            out.copy_from_slice(&self.iram.data[o..o + out.len()]);
            true
        } else if addr >= map::DRAM_BASE && addr + len <= map::DRAM_BASE + self.dram.size() {
            self.dram.read_bytes(addr - map::DRAM_BASE, out);
            true
        } else if addr >= map::IROM_BASE && addr + len <= map::IROM_BASE + map::IROM_SIZE {
            let o = (addr - map::IROM_BASE) as usize;
            out.copy_from_slice(&self.irom.data[o..o + out.len()]);
            true
        } else if addr >= map::TZRAM_BASE && addr + len <= map::TZRAM_BASE + map::TZRAM_SIZE {
            let o = (addr - map::TZRAM_BASE) as usize;
            out.copy_from_slice(&self.tzram.data[o..o + out.len()]);
            true
        } else {
            // A device stuck on a bad pointer repeats this endlessly: print
            // the first few and then every 10000th.
            static N: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
            let k = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if k < 20 || k % 10000 == 0 {
                crate::warn!("DMA read from non-RAM address {:#x} (+{:#x}) ({} so far)", addr, len, k + 1);
            }
            // A read near address 0 is a device following a null pointer:
            // show once who asked.
            static TRACED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
            if addr < 0x10000 && !TRACED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                crate::warn!("first DMA read near 0 from:\n{}", std::backtrace::Backtrace::force_capture());
            }
            out.fill(0);
            false
        }
    }

    pub fn write_bytes(&mut self, addr: u64, data: &[u8]) -> bool {
        let len = data.len() as u64;
        self.code_pages.on_write(addr, data.len());
        self.code_pages_a64.on_write(addr, data.len());
        self.code_pages_a9.on_write(addr, data.len());
        self.gpu_pages.on_write(addr, data.len());
        if addr >= map::IRAM_BASE && addr + len <= map::IRAM_BASE + map::IRAM_SIZE {
            crate::memory::pa_watch_hit(addr, data.len(), "dma/write_bytes", data.first().copied().unwrap_or(0) as u64);
            let o = (addr - map::IRAM_BASE) as usize;
            self.iram.data[o..o + data.len()].copy_from_slice(data);
            true
        } else if addr >= map::DRAM_BASE && addr + len <= map::DRAM_BASE + self.dram.size() {
            self.dram.write_bytes(addr - map::DRAM_BASE, data);
            true
        } else if addr >= map::TZRAM_BASE && addr + len <= map::TZRAM_BASE + map::TZRAM_SIZE {
            let o = (addr - map::TZRAM_BASE) as usize;
            self.tzram.data[o..o + data.len()].copy_from_slice(data);
            true
        } else {
            crate::warn!("DMA write to non-RAM address {:#x} (+{:#x})", addr, len);
            false
        }
    }
}

/// Everything a device may touch besides its own registers.
pub struct Ctx<'a> {
    pub mem: &'a mut PhysMem,
    pub clock: &'a Clock,
    pub sig: &'a mut Signals,
    /// Which processor issued the access: 0..3 = CCPLEX cores, 4 = BPMP,
    /// 5 = a DMA engine.
    pub cpu: usize,
    /// SMMU page directories for the device's DMA, one per 4 GiB of IOVA
    /// (None = physical addresses).
    pub iommu: Option<[u64; 4]>,
}

impl Ctx<'_> {
    /// Device DMA read: `addr` goes through the SMMU when the device is
    /// translated. Untranslatable pages read as zero.
    pub fn dma_read(&mut self, addr: u64, out: &mut [u8]) {
        let Some(pds) = self.iommu else {
            self.mem.read_bytes(addr, out);
            return;
        };
        let mut done = 0;
        while done < out.len() {
            let a = addr + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(out.len() - done);
            match mc::smmu_translate(self.mem, pds[(a >> 32) as usize & 3], a & 0xffff_ffff) {
                Some(pa) => {
                    self.mem.read_bytes(pa, &mut out[done..done + n]);
                }
                None => {
                    // These repeat for every page of an unmapped buffer on
                    // each use; print the first few and then every 10000th.
                    static N: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
                    let k = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if k < 20 || k % 10000 == 0 {
                        crate::warn!("SMMU: DMA read fault at IOVA {:#x} ({} so far)", a, k + 1);
                    }
                    out[done..done + n].fill(0);
                }
            }
            done += n;
        }
    }

    /// Device DMA write through the SMMU (see `dma_read`).
    pub fn dma_write(&mut self, addr: u64, data: &[u8]) {
        let Some(pds) = self.iommu else {
            self.mem.write_bytes(addr, data);
            return;
        };
        let mut done = 0;
        while done < data.len() {
            let a = addr + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(data.len() - done);
            match mc::smmu_translate(self.mem, pds[(a >> 32) as usize & 3], a & 0xffff_ffff) {
                Some(pa) => {
                    self.mem.write_bytes(pa, &data[done..done + n]);
                }
                None => crate::warn!("SMMU: DMA write fault at IOVA {:#x}", a),
            }
            done += n;
        }
    }
}

pub const REQ_BPMP: usize = 4;
pub const REQ_DMA: usize = 5;
/// The audio DSP (Cortex-A9 in the APE).
pub const REQ_ADSP: usize = 6;

/// Word-oriented MMIO device. Sub-word accesses are synthesised by the bus
/// (reads extract, writes merge with `peek`).
pub trait Mmio {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32;
    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx);
    /// Side-effect free read used for read-modify-write of narrow stores.
    fn peek(&self, _off: u32) -> u32 {
        0
    }
}

/// Fast hasher for small integer keys (register offsets).
#[derive(Default, Clone, Copy)]
pub struct IntHasher(u64);

impl std::hash::Hasher for IntHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ b as u64).wrapping_mul(0x51_7cc1_b727_220a_95);
        }
    }
    fn write_u32(&mut self, v: u32) {
        self.0 = (v as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = v.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
}

pub type IntMap<K, V> = std::collections::HashMap<K, V, std::hash::BuildHasherDefault<IntHasher>>;

/// Fast hasher for compound keys (rustc's FxHash): each word is mixed in.
#[derive(Default, Clone, Copy)]
pub struct FxHasher(u64);

impl FxHasher {
    #[inline]
    fn add(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7cc1_b727_220a_95);
    }
}

impl std::hash::Hasher for FxHasher {
    fn finish(&self) -> u64 {
        // The multiply in `add` only moves low bits up; mix high bits back
        // down (splitmix64 finaliser) since hashbrown picks buckets with
        // the low bits. Without this, keys differing only in their upper
        // bits (JIT blocks on different pages) share buckets.
        let mut h = self.0;
        h ^= h >> 30;
        h = h.wrapping_mul(0xbf58_476d_1ce4_e5b9);
        h ^= h >> 27;
        h = h.wrapping_mul(0x94d0_49bb_1331_11eb);
        h ^ (h >> 31)
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.add(b as u64);
        }
    }
    fn write_u8(&mut self, v: u8) {
        self.add(v as u64);
    }
    fn write_u32(&mut self, v: u32) {
        self.add(v as u64);
    }
    fn write_u64(&mut self, v: u64) {
        self.add(v);
    }
}

pub type FxMap<K, V> = std::collections::HashMap<K, V, std::hash::BuildHasherDefault<FxHasher>>;

/// Register storage used by many devices: a flat array for the first
/// 64 KiB of offsets (register blocks are small and dense), a map beyond.
#[derive(Default, Clone)]
pub struct RegFile {
    low: Vec<u32>,
    high: IntMap<u32, u32>,
}

const REGFILE_FLAT: usize = 0x4000;

impl RegFile {
    #[inline]
    pub fn get(&self, off: u32) -> u32 {
        let i = (off >> 2) as usize;
        if i < REGFILE_FLAT {
            self.low.get(i).copied().unwrap_or(0)
        } else {
            self.high.get(&(off & !3)).copied().unwrap_or(0)
        }
    }

    #[inline]
    pub fn set(&mut self, off: u32, v: u32) {
        let i = (off >> 2) as usize;
        if i < REGFILE_FLAT {
            if i >= self.low.len() {
                self.low.resize(i + 1, 0);
            }
            self.low[i] = v;
        } else {
            self.high.insert(off & !3, v);
        }
    }
}
