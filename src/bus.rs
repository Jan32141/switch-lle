//! The physical address space shared by the BPMP, the four CCPLEX cores and
//! DMA engines. RAM accesses take a fast path; everything else is routed to
//! the peripheral models.

use crate::memory::{Ram, SparseRam};
use crate::soc::gic::{Gic, GicPort, GicRegion};
use crate::soc::map::*;
use crate::soc::*;
use std::collections::BTreeMap;

pub struct Devices {
    pub car: car::Car,
    pub pmc: pmc::Pmc,
    pub flow: flow::Flow,
    pub timer: timer::Timer,
    pub uart: [uart::Uart; 5],
    pub apbdma: crate::soc::apbdma::ApbDma,
    pub fuse: fuse::Fuse,
    pub kfuse: kfuse::Kfuse,
    pub tsec: tsec::Tsec,
    pub gpio: gpio::Gpio,
    pub ictlr: ictlr::Ictlr,
    pub evp: evp::Evp,
    pub sysreg: sysreg::Sysreg,
    pub apb_misc: apb_misc::ApbMisc,
    pub sysctr: sysctr::SysCtr,
    pub mc: mc::Mc,
    pub emc: mc::Emc,
    pub emc_ch: [mc::Emc; 2],
    pub display: [display::Display; 2],
    pub dsi: [dsi::Dsi; 2],
    pub bpmp_cache: bpmp_cache::BpmpCache,
    pub vic: vic::Vic,
    pub gpu: gpu::Gpu,
    pub host1x: host1x::Host1x,
    /// Finger on the touchscreen (driven by the front end).
    pub touch: touch::SharedTouch,
    pub gic: Gic,
    pub i2c: [i2c::I2c; 6],
    pub se: se::SecurityEngine,
    pub se2: se::SecurityEngine,
    pub sdmmc: [sdmmc::Sdmmc; 4],
    pub spi: [spi::Spi; 4],
    pub pcie: pcie::Pcie,
    pub ape: ape::Shared,
    pub hda: hda::Hda,
    pub xusb_padctl: xusb_padctl::XusbPadctl,
    pub xudc: xudc::Xudc,
    /// The XUSB host controller, modelled with SL_USB_LAN=1 (a USB network
    /// adapter on it); else unmodelled as before.
    pub xhci: Option<Box<xhci::Xhci>>,
    pub cl_dvfs: cl_dvfs::ClDvfs,
    /// Catch-all for MMIO that has no model yet.
    pub unknown: stub::Stub,
}

const I2C_BASES: [u64; 6] = [I2C1_BASE, I2C2_BASE, I2C3_BASE, I2C4_BASE, I2C5_BASE, I2C6_BASE];
const SDMMC_BASES: [u64; 4] = [SDMMC1_BASE, SDMMC2_BASE, SDMMC3_BASE, SDMMC4_BASE];

impl Devices {
    pub fn new(mariko: bool, dram_mb: u32) -> Devices {
        let mut i2c = [0u8, 1, 2, 3, 4, 5].map(|i| i2c::I2c::new(i + 1));
        {
            let (a, b) = i2c.split_at_mut(4);
            i2c::attach_board_devices(&mut a[0], &mut b[0], mariko);
        }
        let touch: touch::SharedTouch = Default::default();
        i2c[2].attach(touch::STMFTS_ADDR, Box::new(touch::Stmfts::new(touch.clone())));
        Devices {
            car: car::Car::new(),
            pmc: pmc::Pmc::new(),
            flow: flow::Flow::new(),
            timer: timer::Timer::new(),
            uart: ['A', 'B', 'C', 'D', 'E'].map(uart::Uart::new),
            apbdma: Default::default(),
            fuse: fuse::Fuse::new(),
            kfuse: Default::default(),
            tsec: Default::default(),
            gpio: gpio::Gpio::new(),
            ictlr: ictlr::Ictlr::new(),
            evp: evp::Evp::new(),
            sysreg: sysreg::Sysreg::new(),
            apb_misc: apb_misc::ApbMisc::new(mariko),
            sysctr: sysctr::SysCtr::new(),
            mc: mc::Mc::new(dram_mb),
            emc: mc::Emc::new(),
            emc_ch: [mc::Emc::channel("EMC0", 0x7001_e000), mc::Emc::channel("EMC1", 0x7001_f000)],
            display: [display::Display::new(), display::Display::new()],
            dsi: Default::default(),
            bpmp_cache: Default::default(),
            vic: Default::default(),
            gpu: Default::default(),
            host1x: Default::default(),
            touch,
            gic: Gic::new(),
            i2c,
            se: se::SecurityEngine::new("SE"),
            se2: se::SecurityEngine::new("SE2"),
            sdmmc: [1u8, 2, 3, 4].map(sdmmc::Sdmmc::new),
            spi: Default::default(),
            pcie: Default::default(),
            ape: Default::default(),
            hda: Default::default(),
            xusb_padctl: xusb_padctl::XusbPadctl::new(),
            xudc: xudc::Xudc::new(),
            xhci: crate::log::flag("SL_USB_LAN", false).then(|| {
                let mut x = Box::new(xhci::Xhci::new());
                let port = std::env::var("SL_USB_LAN_PORT").ok().and_then(|v| v.parse().ok()).unwrap_or(5);
                x.attach(port, Box::new(xhci::Ax88179::new()));
                crate::info!("USB LAN: ASIX AX88179 adapter on xHCI port {} (network behind it as for Wi-Fi)", port);
                x
            }),
            cl_dvfs: cl_dvfs::ClDvfs::new(mariko),
            unknown: stub::Stub::new("unmodelled", 0),
        }
    }
}

/// Call `f` with the device covering `addr` and the offset into it.
fn route<R>(dev: &mut Devices, addr: u64, f: impl FnOnce(&mut dyn Mmio, u32) -> R) -> R {
    let a = addr;
    macro_rules! at {
        ($d:expr, $base:expr) => {
            return f($d, (a - $base) as u32)
        };
    }
    match a {
        0x5004_1000..=0x5004_1fff => {
            let mut p = GicPort { gic: &mut dev.gic, region: GicRegion::Distributor };
            return f(&mut p, (a - GICD_BASE) as u32);
        }
        0x5004_2000..=0x5004_3fff => {
            let mut p = GicPort { gic: &mut dev.gic, region: GicRegion::CpuInterface };
            return f(&mut p, (a - GICC_BASE) as u32);
        }
        0x5004_0000..=0x5004_0fff => at!(&mut dev.bpmp_cache, BPMP_CACHE_BASE),
        0x5434_0000..=0x5437_ffff => at!(&mut dev.vic, 0x5434_0000),
        0x5700_0000..=0x58ff_ffff => at!(&mut dev.gpu, gpu::Gpu::BASE),
        0x5430_0000..=0x5433_ffff => at!(&mut dev.dsi[0], 0x5430_0000),
        0x5440_0000..=0x5443_ffff => at!(&mut dev.dsi[1], 0x5440_0000),
        0x5000_0000..=0x5003_ffff => {
            // The engines host1x feeds reach memory through their own SMMU clients.
            dev.host1x.nvenc_pd = dev.mc.smmu_client_pd(mc::MC_SMMU_NVENC_ASID);
            at!(&mut dev.host1x, host1x::Host1x::BASE)
        }
        0x5420_0000..=0x5423_ffff => at!(&mut dev.display[0], DISPLAY_A_BASE),
        0x5424_0000..=0x5427_ffff => at!(&mut dev.display[1], DISPLAY_B_BASE),
        0x6000_4000..=0x6000_4fff => at!(&mut dev.ictlr, ICTLR_BASE),
        0x6000_5000..=0x6000_5fff => at!(&mut dev.timer, TMR_BASE),
        0x6000_6000..=0x6000_6fff => at!(&mut dev.car, CAR_BASE),
        0x6000_7000..=0x6000_7fff => at!(&mut dev.flow, FLOW_BASE),
        0x6000_c000..=0x6000_cfff => at!(&mut dev.sysreg, SYSREG_BASE),
        0x6000_d000..=0x6000_dfff => at!(&mut dev.gpio, GPIO_BASE),
        0x6000_f000..=0x6000_ffff => at!(&mut dev.evp, EVP_BASE),
        0x7000_0000..=0x7000_3fff => at!(&mut dev.apb_misc, APB_MISC_BASE),
        0x6002_0000..=0x6002_3fff => at!(&mut dev.apbdma, 0x6002_0000),
        0x7000_6000..=0x7000_64ff => {
            let off = a - UART_BASE;
            for (i, base) in UART_OFFSETS.iter().enumerate() {
                if off >= *base && off < base + 0x40 {
                    return f(&mut dev.uart[i], (off - base) as u32);
                }
            }
        }
        0x7000_c000..=0x7000_d1ff => {
            for (i, base) in I2C_BASES.iter().enumerate() {
                if a >= *base && a < base + 0x100 {
                    return f(&mut dev.i2c[i], (a - base) as u32);
                }
            }
        }
        0x7000_d400..=0x7000_dbff => {
            let i = ((a - spi::Spi::BASE) / spi::Spi::STRIDE) as usize;
            return f(&mut dev.spi[i], ((a - spi::Spi::BASE) % spi::Spi::STRIDE) as u32);
        }
        pcie::BASE..pcie::END => at!(&mut dev.pcie, pcie::BASE),
        ape::AMISC_BASE..ape::AGIC_END => at!(&mut dev.ape, ape::AMISC_BASE),
        ahub::AUDIO_BASE..ape::AMISC_BASE => {
            let mut p = ape::AudioPort(&dev.ape);
            return f(&mut p, (a - ahub::AUDIO_BASE) as u32);
        }
        hda::BASE..hda::END => at!(&mut dev.hda, hda::BASE),
        0x7000_e000..=0x7000_efff => at!(&mut dev.pmc, RTC_BASE),
        0x7000_f800..=0x7000_fbff => at!(&mut dev.fuse, FUSE_BASE),
        0x7000_fc00..=0x7000_fcff => at!(&mut dev.kfuse, 0x7000_fc00),
        0x5450_0000..=0x5453_ffff => at!(&mut dev.tsec, 0x5450_0000),
        0x7001_2000..=0x7001_3fff => at!(&mut dev.se, SE_BASE),
        0x7041_2000..=0x7041_3fff => at!(&mut dev.se2, SE2_BASE),
        0x7001_9000..=0x7001_9fff => at!(&mut dev.mc, MC_BASE),
        0x7001_b000..=0x7001_bfff => at!(&mut dev.emc, EMC_BASE),
        0x7001_e000..=0x7001_efff => at!(&mut dev.emc_ch[0], 0x7001_e000),
        0x7001_f000..=0x7001_ffff => at!(&mut dev.emc_ch[1], 0x7001_f000),
        0x700f_0000..=0x700f_0fff => at!(&mut dev.sysctr, SYSCTR0_BASE),
        0x7009_f000..=0x7009_ffff => at!(&mut dev.xusb_padctl, XUSB_PADCTL_BASE),
        0x700d_0000..=0x700d_9fff => at!(&mut dev.xudc, xudc::XUDC_BASE),
        xhci::XHCI_BASE..xhci::XHCI_END if dev.xhci.is_some() => at!(dev.xhci.as_deref_mut().unwrap(), xhci::XHCI_BASE),
        0x7011_0000..=0x7011_03ff => at!(&mut dev.cl_dvfs, CL_DVFS_BASE),
        _ => {}
    }
    f(&mut dev.unknown, a as u32)
}

/// The guest instruction the CCPLEX last ran through the interpreter path
/// (pc, asid), for device-access diagnostics.
static LAST_PC: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static LAST_ASID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

pub fn note_pc(pc: u64, asid: u16) {
    LAST_PC.store(pc, std::sync::atomic::Ordering::Relaxed);
    LAST_ASID.store(asid as u64, std::sync::atomic::Ordering::Relaxed);
    if PC_RING_ON.load(std::sync::atomic::Ordering::Relaxed) {
        use std::sync::atomic::Ordering::Relaxed;
        // Collapse loops: skip this PC if it appeared in the recent window, so
        // the ring keeps the *unique* control-flow path (a tight wipe/clear
        // loop that runs thousands of times contributes only its one cycle).
        let pos = PC_RING_POS.load(Relaxed);
        let look = 24usize.min(pos);
        let mut dup = false;
        for k in 1..=look {
            if PC_RING[(pos - k) % PC_RING_LEN].load(Relaxed) == pc {
                dup = true;
                break;
            }
        }
        if !dup {
            PC_RING[pos % PC_RING_LEN].store(pc, Relaxed);
            PC_RING_POS.store(pos + 1, Relaxed);
        }
    }
}

pub fn last_pc() -> (u64, u64) {
    (LAST_PC.load(std::sync::atomic::Ordering::Relaxed), LAST_ASID.load(std::sync::atomic::Ordering::Relaxed))
}

/// A small ring of recently executed PCs (interpreter only), enabled by the
/// `SL_PC_RING` env var. `pc_ring_dump()` returns them oldest-first so a halt
/// or fault handler can print the path that led there.
const PC_RING_LEN: usize = 8192;
#[allow(clippy::declare_interior_mutable_const)]
const PC_RING_INIT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static PC_RING: [std::sync::atomic::AtomicU64; PC_RING_LEN] = [PC_RING_INIT; PC_RING_LEN];
static PC_RING_POS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub static PC_RING_ON: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn pc_ring_dump() -> Vec<u64> {
    let pos = PC_RING_POS.load(std::sync::atomic::Ordering::Relaxed);
    let mut out = Vec::with_capacity(PC_RING_LEN);
    for k in 0..PC_RING_LEN {
        let i = (pos + k) % PC_RING_LEN;
        let v = PC_RING[i].load(std::sync::atomic::Ordering::Relaxed);
        if v != 0 {
            out.push(v);
        }
    }
    out
}

/// Tegra interrupt numbers of UART A..D.
const UART_IRQS: [usize; 4] = [36, 37, 46, 90];

/// `Bus::exclusive` value of a requester without a reservation.
pub const NO_EXCLUSIVE: u64 = u64::MAX;

/// Tegra interrupt number of the Security Engine.
const SE_IRQ: usize = 58;

/// Tegra interrupt numbers of SDMMC1..4.
const SDMMC_IRQS: [usize; 4] = [14, 15, 19, 31];

/// Tegra interrupt numbers of I2C1..6.
const I2C_IRQS: [usize; 6] = [38, 84, 92, 120, 53, 63];

impl Devices {
    /// The GPU's last render target as RGB (for --rt-dump).
    pub fn gpu_render_target(&mut self, mem: &mut crate::soc::PhysMem, clock: &crate::soc::Clock, sig: &mut crate::soc::Signals) -> Option<(u32, u32, Vec<u8>)> {
        let iommu = self.mc.smmu_client_pd(mc::MC_SMMU_GPU_ASID);
        let mut ctx = Ctx { mem, clock, sig, cpu: crate::soc::REQ_DMA, iommu };
        self.gpu.render_target_rgb(&mut ctx)
    }

    /// The GPU render target last drawn to, as RGB.
    pub fn gpu_draw_target(&mut self, mem: &mut crate::soc::PhysMem, clock: &crate::soc::Clock, sig: &mut crate::soc::Signals) -> Option<(u32, u32, Vec<u8>)> {
        let iommu = self.mc.smmu_client_pd(mc::MC_SMMU_GPU_ASID);
        let mut ctx = Ctx { mem, clock, sig, cpu: crate::soc::REQ_DMA, iommu };
        self.gpu.draw_target_rgb(&mut ctx)
    }

    /// Drive the interrupt controller line of SD/eMMC controller `i`.
    pub fn update_sdmmc_irq(&mut self, i: usize) {
        let level = self.sdmmc[i].interrupt_line();
        self.gic.set_spi(SDMMC_IRQS[i], level);
    }

    /// Pass the display controllers' syncpoint increments to host1x and
    /// drive the syncpoint interrupt.
    pub fn update_syncpts(&mut self) {
        for d in self.display.iter_mut() {
            for id in d.syncpt_incrs.drain(..) {
                self.host1x.incr_from(id, "display GENERAL_INCR_SYNCPT");
            }
        }
        self.gpu.poll();
        for id in self.gpu.syncpt_incrs.drain(..) {
            self.host1x.incr_from(id as usize, "gpu");
        }
        for (i, irq) in display::DC_IRQS.iter().enumerate() {
            self.gic.set_spi(*irq, self.display[i].interrupt_line());
        }
        self.gic.set_spi(host1x::SYNCPT_IRQ, self.host1x.interrupt_line());
        self.gic.set_spi(gpu::GPU_NONSTALL_IRQ, self.gpu.nonstall_line());
    }

    /// Vertical blank of both display controllers: increment their vsync
    /// syncpoints.
    pub fn vblank(&mut self) {
        for i in 0..self.display.len() {
            self.display[i].frame();
            if let Some(id) = self.display[i].vsync_syncpt() {
                self.host1x.incr_from(id, "display vsync");
            }
            for id in std::mem::take(&mut self.display[i].syncpt_incrs) {
                self.host1x.incr_from(id, "display window update");
            }
        }
        // Debug: extra syncpoints to increment at vblank (SL_VSYNC_EXTRA=5,..).
        static EXTRA: std::sync::OnceLock<Vec<usize>> = std::sync::OnceLock::new();
        let extra = EXTRA.get_or_init(|| {
            std::env::var("SL_VSYNC_EXTRA").map(|v| v.split(',').filter_map(|s| s.trim().parse().ok()).collect()).unwrap_or_default()
        });
        for &id in extra {
            self.host1x.incr_from(id, "SL_VSYNC_EXTRA");
        }
        self.update_syncpts();
    }

    /// Wire the USB-PD controller to its GPIOs: PdRstN (V5, driven high to
    /// hold the chip in reset) and its alert output CradleIrq (K4, low
    /// while an alert is pending).
    pub fn update_pd(&mut self) {
        const PD_RST: (usize, u32) = (21, 5);
        const CRADLE_IRQ: (usize, u32) = (10, 4);
        let held = self.gpio.output(PD_RST.0) & self.gpio.output_enable(PD_RST.0) & (1 << PD_RST.1) != 0;
        let Some(pd) = self.i2c[0].devices.get_mut(&i2c::BM92T_ADDR) else { return };
        pd.set_reset(held);
        let alert = pd.alert();
        self.gpio.set_input(CRADLE_IRQ.0, CRADLE_IRQ.1, !alert);
    }

    /// Drive the eight GPIO bank interrupt lines.
    pub fn update_gpio_irqs(&mut self) {
        const GPIO_IRQS: [usize; 8] = [32, 33, 34, 35, 55, 87, 89, 125];
        for (bank, &irq) in GPIO_IRQS.iter().enumerate() {
            let level = self.gpio.irq_line(bank);
            self.gic.set_spi(irq, level);
        }
    }

    /// Drive the interrupt line of the I2C controller at `addr`, if any.
    fn update_i2c_irq(&mut self, addr: u64) {
        if let Some(i) = I2C_BASES.iter().position(|&b| (b..b + 0x100).contains(&addr)) {
            let level = self.i2c[i].interrupt_line();
            self.gic.set_spi(I2C_IRQS[i], level);
        }
    }
}

fn sdmmc_index(addr: u64) -> Option<(usize, u32)> {
    if (SDMMC1_BASE..SDMMC4_BASE + 0x200).contains(&addr) {
        let i = SDMMC_BASES.iter().rposition(|&b| addr >= b)?;
        return Some((i, (addr - SDMMC_BASES[i]) as u32));
    }
    None
}

/// Default BPMP register access cost in ticks (about 100 ns at 408 MHz).
pub const DEFAULT_MMIO_LATENCY: u64 = 40;

impl Drop for Bus {
    fn drop(&mut self) {
        // The GPU thread uses guest memory (`mem`): end it first.
        self.dev.gpu.stop_worker();
    }
}

/// How often (emulated µs) the Wi-Fi network is polled for received traffic.
const NET_POLL_US: u64 = 1000;

pub struct Bus {
    /// When the Wi-Fi network is next polled (emulated µs).
    next_net_poll_us: u64,
    /// The line of ADSP OS log output being collected.
    adsp_log: Vec<u8>,
    /// SL_ADSP_IPA_WATCH: an ADSP address whose physical page writes are logged.
    adsp_ipa_watch: Option<u32>,
    /// Direct-mapped cache of the APE SMMU: (IPA page + 1, physical page).
    adsp_smmu_cache: Box<[(u32, u64); ADSP_SMMU_CACHE]>,
    /// `mc.smmu_gen` the cache is valid for.
    adsp_smmu_gen: u64,
    _phys_watch: (),
    /// 256-byte blocks of ADSP MMIO already logged.
    adsp_mmio_seen: std::collections::HashSet<u32>,
    pub mem: PhysMem,
    pub dev: Devices,
    pub clock: Clock,
    pub sig: Signals,
    /// Exclusive monitor reservation per requester (granule address, or
    /// `NO_EXCLUSIVE`). Plain u64s so translated code can test them.
    pub exclusive: [u64; 6],
    /// No exclusive monitor is armed (kept by `set_exclusive`), so stores
    /// need not clear any: translated code tests just this.
    pub exclusive_all_free: bool,
    pub trace_mmio: bool,
    /// An EL0 trace started by `--trace-el0-at`, for every core to pick up.
    pub trace_el0_on: Option<(u64, u64, u64)>,
    /// Only trace MMIO inside this physical range (inclusive start, exclusive end).
    pub trace_range: Option<(u64, u64)>,
    pub mmio_accesses: u64,
    /// Clock tick of the previous TIMERUS read (busy-wait detection).
    last_timer_read: u64,
    /// Fast-forward time while software spins on TIMERUS.
    pub skip_timer_polls: bool,
    /// Extra clock ticks charged for each BPMP register access: device
    /// registers sit behind slow peripheral buses, so MMIO-heavy loops
    /// (DRAM training, polling) take far longer than plain instructions.
    pub mmio_latency: u64,
    unmapped: BTreeMap<u64, u64>,
}

impl Bus {
    /// Read (or write, if `write`) memory as the APB DMA controller: its
    /// addresses go through the SMMU client PPCS (MC_SMMU_PPCS_ASID 0x270)
    /// when that is enabled, else they are physical.
    fn apbdma_access(&mut self, addr: u64, buf: &mut [u8], write: bool) {
        let pd = self.dev.mc.smmu_client_pd(mc::MC_SMMU_PPCS_ASID);
        let mut done = 0usize;
        while done < buf.len() {
            let a = addr + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(buf.len() - done);
            let pa = match pd {
                Some(pd) => mc::smmu_translate(&self.mem, pd[0], a),
                None => Some(a),
            };
            if let Some(pa) = pa {
                if write {
                    self.mem.write_bytes(pa, &buf[done..done + n]);
                } else {
                    self.mem.read_bytes(pa, &mut buf[done..done + n]);
                }
            }
            done += n;
        }
    }

    /// Move data for APB DMA channels serving the UARTs and update the
    /// UART and DMA interrupt lines.
    pub fn service_dma(&mut self) {
        use crate::soc::apbdma::{CSR_DIR, IRQ_BASE, NUM_CHANNELS};
        let now = self.clock.us();
        for u in self.dev.uart.iter_mut() {
            if u.interrupts_modelled() {
                u.tick(now);
            }
        }
        // The Wi-Fi network: hand the console what the host network sent;
        // the audio DMA plays on.
        if now >= self.next_net_poll_us {
            let iommu = self.dev.mc.smmu_client_pd(mc::MC_SMMU_APE_ASID);
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: crate::soc::REQ_DMA, iommu };
            self.dev.ape.lock().audio.step(&mut ctx);
            self.next_net_poll_us = now + NET_POLL_US;
            let iommu = self.dev.mc.smmu_client_pd(mc::MC_SMMU_AFI_ASID);
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: crate::soc::REQ_DMA, iommu };
            self.dev.pcie.poll_net(&mut ctx);
            let (intx, msi) = self.dev.pcie.interrupt_lines();
            self.dev.gic.set_spi(pcie::PCIE_IRQ, intx);
            self.dev.gic.set_spi(pcie::PCIE_MSI_IRQ, msi);
        }
        for n in 0..NUM_CHANNELS {
            let c = self.dev.apbdma.ch[n];
            if !c.active() {
                continue;
            }
            let u = match c.req_sel() {
                8 => 0,
                9 => 1,
                10 => 2,
                19 => 3,
                _ => continue,
            };
            // Only ports with something attached are serviced.
            if !self.dev.uart[u].attached() {
                continue;
            }
            let len = c.len();
            let addr = c.ahb_ptr as u64 + c.done as u64;
            if c.csr & CSR_DIR != 0 {
                // Memory -> UART: hand everything to the transmitter, then
                // complete once the line has sent it.
                if let Some(due) = c.tx_due {
                    if self.clock.us() >= due {
                        self.dev.apbdma.ch[n].tx_due = None;
                        self.dev.apbdma.ch[n].complete();
                    }
                    continue;
                }
                let mut buf = vec![0u8; (len - c.done) as usize];
                self.apbdma_access(addr, &mut buf, false);
                if self.dev.uart[u].bt.is_some() {
                    crate::soc::uart::bt_log(format_args!("apbdma: ch{} memory -> uartD {} bytes", n, buf.len()));
                }
                if std::env::var_os("SL_UART_LOG").is_some() {
                    crate::info!("apbdma: ch{} -> uart{} {:02x?}", n, u, &buf[..buf.len().min(48)]);
                }
                self.dev.uart[u].transmit(&buf);
                self.dev.apbdma.ch[n].tx_due = Some(self.dev.uart[u].tx_busy_until);
            } else {
                // UART -> memory, in whole words (a partial word stays in
                // the FIFO for the driver to read).
                let room = len - c.done;
                let take = (self.dev.uart[u].rx.len() as u32).min(room) & !3;
                if take == 0 {
                    continue;
                }
                let data: Vec<u8> = self.dev.uart[u].rx.drain(..take as usize).collect();
                if self.dev.uart[u].bt.is_some() {
                    crate::soc::uart::bt_log(format_args!("apbdma: ch{} uartD -> memory {} of {} bytes: {:02x?}", n, take, room, &data[..data.len().min(16)]));
                }
                let mut data = data;
                self.apbdma_access(addr, &mut data, true);
                let ch = &mut self.dev.apbdma.ch[n];
                ch.done += take;
                if ch.done >= len {
                    ch.complete();
                }
            }
        }
        for n in 0..NUM_CHANNELS {
            self.dev.gic.set_spi(IRQ_BASE + n, self.dev.apbdma.irq(n));
        }
        // Only ports with something attached (and the console) have
        // modelled interrupts.
        for (u, irq) in UART_IRQS.iter().enumerate() {
            if self.dev.uart[u].interrupts_modelled() {
                self.dev.gic.set_spi(*irq, self.dev.uart[u].interrupt_line());
            }
        }
    }

    pub fn new(mariko: bool, dram_size: u64) -> Bus {
        Bus {
            mem: PhysMem {
                irom: Ram::new(IROM_SIZE as usize),
                iram: Ram::new(IRAM_SIZE as usize),
                dram: SparseRam::new(dram_size),
                tzram: Ram::new(TZRAM_SIZE as usize),
                irom_enabled: true,
                code_pages: Default::default(),
                code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
                gpu_pages: Default::default(),
                gmmu_cache: Default::default(),
            },
            dev: Devices::new(mariko, (dram_size >> 20) as u32),
            clock: Clock { ticks: 0, ticks_per_us: 408 },
            sig: Signals::default(),
            exclusive: [NO_EXCLUSIVE; 6],
            exclusive_all_free: true,
            trace_mmio: false,
            trace_el0_on: None,
            trace_range: None,
            mmio_accesses: 0,
            last_timer_read: 0,
            skip_timer_polls: true,
            mmio_latency: DEFAULT_MMIO_LATENCY,
            unmapped: BTreeMap::new(),
            adsp_log: Vec::new(),
            next_net_poll_us: 0,
            adsp_smmu_cache: Box::new([(0, 0); ADSP_SMMU_CACHE]),
            adsp_smmu_gen: u64::MAX,
            _phys_watch: {
                // SL_PHYS_WATCH=pa: log every write to that DRAM byte.
                if let Some(pa) = std::env::var("SL_PHYS_WATCH").ok().and_then(|v| u64::from_str_radix(v.trim_start_matches("0x"), 16).ok()) {
                    crate::memory::WATCH.store(pa - DRAM_BASE + 1, std::sync::atomic::Ordering::Relaxed);
                }
                // SL_PA_WATCH=pa: log every write to that absolute physical byte
                // (IRAM/MMIO), with the writing core's PC.
                if let Some(pa) = std::env::var("SL_PA_WATCH").ok().and_then(|v| u64::from_str_radix(v.trim_start_matches("0x"), 16).ok()) {
                    crate::memory::PA_WATCH.store(pa + 1, std::sync::atomic::Ordering::Relaxed);
                }
            },
            adsp_ipa_watch: std::env::var("SL_ADSP_IPA_WATCH")
                .ok()
                .and_then(|v| u32::from_str_radix(v.trim_start_matches("0x"), 16).ok()),
            adsp_mmio_seen: Default::default(),
        }
    }

    /// SMMU page directory for DMA by the device whose registers are at
    /// `addr` (None = untranslated physical addresses).
    /// A USB cable to a PC plugged in or out: the device controller's
    /// port follows (connecting once the console runs the controller).
    pub fn usb_cable(&mut self, plugged: bool) {
        self.dev.xudc.cable = plugged;
        let iommu = self.dma_page_dir(xudc::XUDC_BASE);
        let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: 5, iommu };
        self.dev.xudc.service(&mut ctx);
        self.dev.gic.set_spi(xudc::XUDC_IRQ, self.dev.xudc.interrupt_line());
    }

    /// Let the emulated PC at the other end of a plugged-in USB cable do
    /// its part (enumeration).
    pub fn usb_poll(&mut self) {
        if self.dev.xhci.is_some() {
            let iommu = self.dma_page_dir(xhci::XHCI_BASE);
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: 5, iommu };
            let x = self.dev.xhci.as_mut().unwrap();
            x.poll(&mut ctx);
            let (l, mb) = (x.interrupt_line(), x.mbox_interrupt_line());
            self.dev.gic.set_spi(xhci::XHCI_IRQ, l);
            self.dev.gic.set_spi(xhci::XHCI_MBOX_IRQ, mb);
        }
        if !self.dev.xudc.cable {
            return;
        }
        let iommu = self.dma_page_dir(xudc::XUDC_BASE);
        let now = self.clock.us();
        let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: 5, iommu };
        self.dev.xudc.poll(&mut ctx, now);
        self.dev.gic.set_spi(xudc::XUDC_IRQ, self.dev.xudc.interrupt_line());
    }

    fn dma_page_dir(&self, addr: u64) -> Option<[u64; 4]> {
        if let Some((i, _)) = sdmmc_index(addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_SDMMC_ASID[i])
        } else if (SE_BASE..SE_BASE + 0x2000).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_SE_ASID)
        } else if (gpu::Gpu::BASE..gpu::Gpu::BASE + 0x200_0000).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_GPU_ASID)
        } else if (pcie::BASE..pcie::END).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_AFI_ASID)
        } else if (ape::AMISC_BASE..ape::AGIC_END).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_APE_ASID)
        } else if (xudc::XUDC_BASE..xudc::XUDC_END).contains(&addr) {
            self.dev.mc.smmu_client_pd(xudc::MC_SMMU_XUSB_DEV_ASID)
        } else if (xhci::XHCI_BASE..xhci::XHCI_END).contains(&addr) {
            self.dev.mc.smmu_client_pd(xhci::MC_SMMU_XUSB_HOST_ASID)
        } else if (hda::BASE..hda::END).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_HDA_ASID)
        } else if (host1x::Host1x::BASE..host1x::Host1x::BASE + 0x4_0000).contains(&addr) {
            self.dev.mc.smmu_client_pd(mc::MC_SMMU_HC_ASID)
        } else {
            None
        }
    }

    /// Record whether a CCPLEX core's following accesses are non-secure.
    #[inline]
    pub fn set_cpu_ns(&mut self, cpu: usize, ns: bool) {
        if let Some(v) = self.dev.gic.ns.get_mut(cpu) {
            *v = ns;
        }
    }

    /// Is `addr` normal RAM (cacheable memory, not MMIO)?
    #[inline]
    pub fn is_ram(&self, addr: u64) -> bool {
        (IRAM_BASE..IRAM_BASE + IRAM_SIZE).contains(&addr)
            || (addr >= DRAM_BASE && addr < DRAM_BASE + self.mem.dram.size())
    }

    #[inline]
    pub fn read(&mut self, addr: u64, size: usize, cpu: usize) -> u64 {
        if addr >= DRAM_BASE {
            let off = addr - DRAM_BASE;
            if off + size as u64 <= self.mem.dram.size() {
                return self.mem.dram.read(off, size);
            }
        } else if addr >= IRAM_BASE && addr + size as u64 <= IRAM_BASE + IRAM_SIZE {
            return self.mem.iram.read((addr - IRAM_BASE) as usize, size);
        } else if addr >= IROM_BASE && addr + size as u64 <= IROM_BASE + IROM_SIZE {
            if !self.mem.irom_enabled {
                return 0;
            }
            return self.mem.irom.read((addr - IROM_BASE) as usize, size);
        }
        self.read_slow(addr, size, cpu)
    }

    #[inline]
    pub fn write(&mut self, addr: u64, size: usize, val: u64, cpu: usize) {
        self.clear_exclusive_others(addr, cpu);
        self.mem.code_pages.on_write(addr, size);
        self.mem.code_pages_a64.on_write(addr, size);
        self.mem.code_pages_a9.on_write(addr, size);
        self.mem.gpu_pages.on_write(addr, size);
        if addr >= DRAM_BASE {
            let off = addr - DRAM_BASE;
            if off + size as u64 <= self.mem.dram.size() {
                crate::memory::watch_hit(off, size, ["core0", "core1", "core2", "core3", "bpmp", "dma", "adsp"].get(cpu).copied().unwrap_or("?"), val);
                return self.mem.dram.write(off, size, val);
            }
        } else if addr >= IRAM_BASE && addr + size as u64 <= IRAM_BASE + IRAM_SIZE {
            crate::memory::pa_watch_hit(addr, size, ["core0", "core1", "core2", "core3", "bpmp", "dma", "adsp"].get(cpu).copied().unwrap_or("?"), val);
            return self.mem.iram.write((addr - IRAM_BASE) as usize, size, val);
        }
        crate::memory::pa_watch_hit(addr, size, ["core0", "core1", "core2", "core3", "bpmp", "dma", "adsp"].get(cpu).copied().unwrap_or("?"), val);
        self.write_slow(addr, size, val, cpu)
    }

    /// Arm (`granule`) or clear (`NO_EXCLUSIVE`) processor `i`'s monitor.
    pub fn set_exclusive(&mut self, i: usize, granule: u64) {
        self.exclusive[i] = granule;
        self.exclusive_all_free = self.exclusive.iter().all(|&e| e == NO_EXCLUSIVE);
    }

    #[inline]
    pub fn clear_exclusive_others(&mut self, addr: u64, cpu: usize) {
        if self.exclusive_all_free {
            return;
        }
        let g = addr & !63;
        for (i, r) in self.exclusive.iter_mut().enumerate() {
            if i != cpu && *r == g {
                *r = NO_EXCLUSIVE;
                if i < 4 {
                    self.sig.monitor_events |= 1 << i;
                }
            }
        }
        self.exclusive_all_free = self.exclusive.iter().all(|&e| e == NO_EXCLUSIVE);
    }

    fn note_unmapped(&mut self, addr: u64) {
        let page = addr & !0xfff;
        let n = self.unmapped.entry(page).or_insert(0);
        if *n == 0 {
            let (pc, _) = last_pc();
            crate::warn!("access to unmapped physical address {:#x} (bpmp pc {:#x})", addr, pc);
        }
        *n += 1;
    }

    fn is_mmio(addr: u64) -> bool {
        // PCIe controller registers and apertures, then the peripheral space.
        (pcie::BASE..pcie::END).contains(&addr) || (0x5000_0000..0x8000_0000).contains(&addr)
    }

    fn read_slow(&mut self, addr: u64, size: usize, cpu: usize) -> u64 {
        if addr >= TZRAM_BASE && addr + size as u64 <= TZRAM_BASE + TZRAM_SIZE {
            return self.mem.tzram.read((addr - TZRAM_BASE) as usize, size);
        }
        if addr == TMR_BASE + timer::TIMERUS_CNTR_1US as u64 && self.skip_timer_polls {
            // Reading the microsecond counter again within a few
            // instructions means the CPU is busy-waiting on it: jump to the
            // next microsecond instead of emulating the whole spin.
            let now = self.clock.ticks;
            if now.wrapping_sub(self.last_timer_read) <= 16 + self.mmio_latency {
                let tpu = self.clock.ticks_per_us;
                self.clock.ticks = (now / tpu + 1) * tpu;
            }
            self.last_timer_read = self.clock.ticks;
        }
        if size == 8 {
            let lo = self.read_slow(addr, 4, cpu);
            let hi = self.read_slow(addr + 4, 4, cpu);
            return lo | (hi << 32);
        }
        if !Self::is_mmio(addr) {
            self.note_unmapped(addr);
            return 0;
        }
        self.mmio_accesses += 1;
        if cpu == REQ_BPMP {
            self.clock.ticks += self.mmio_latency;
        }
        let iommu = self.dma_page_dir(addr);
        let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu, iommu };
        let v = if let Some((i, off)) = sdmmc_index(addr) {
            let v = self.dev.sdmmc[i].read_sized(off, size, &mut ctx);
            self.dev.update_sdmmc_irq(i);
            v
        } else {
            let shift = (addr & 3) * 8;
            let word = route(&mut self.dev, addr & !3, |d, off| d.read(off, &mut ctx));
            self.dev.update_i2c_irq(addr);
            let mask = if size >= 4 { u32::MAX } else { (1u32 << (size * 8)) - 1 };
            (word >> shift) & mask
        };
        if self.trace_mmio && self.trace_range.is_none_or(|(lo, hi)| (lo..hi).contains(&addr)) {
            crate::info!("mmio r{} [{:#010x}] -> {:#x} (cpu {})", size * 8, addr, v, cpu);
        }
        v as u64
    }

    fn write_slow(&mut self, addr: u64, size: usize, val: u64, cpu: usize) {
        if addr >= TZRAM_BASE && addr + size as u64 <= TZRAM_BASE + TZRAM_SIZE {
            return self.mem.tzram.write((addr - TZRAM_BASE) as usize, size, val);
        }
        if size == 8 {
            self.write_slow(addr, 4, val & 0xffff_ffff, cpu);
            self.write_slow(addr + 4, 4, val >> 32, cpu);
            return;
        }
        if !Self::is_mmio(addr) {
            if !(IROM_BASE..IROM_BASE + IROM_SIZE).contains(&addr) {
                self.note_unmapped(addr);
            }
            return;
        }
        self.mmio_accesses += 1;
        if cpu == REQ_BPMP {
            self.clock.ticks += self.mmio_latency;
        }
        if self.trace_mmio && self.trace_range.is_none_or(|(lo, hi)| (lo..hi).contains(&addr)) {
            crate::info!("mmio w{} [{:#010x}] <- {:#x} (cpu {})", size * 8, addr, val, cpu);
        }
        let iommu = self.dma_page_dir(addr);
        let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu, iommu };
        if let Some((i, off)) = sdmmc_index(addr) {
            self.dev.sdmmc[i].write_sized(off, size, val as u32, &mut ctx);
            self.dev.update_sdmmc_irq(i);
            return;
        }
        let val = val as u32;
        // Writes to the EMC broadcast block reach both channel blocks.
        if (EMC_BASE..EMC_BASE + 0x1000).contains(&addr) && size >= 4 && addr & 3 == 0 {
            let off = (addr - EMC_BASE) as u32;
            for ch in self.dev.emc_ch.iter_mut() {
                ch.write(off, val, &mut ctx);
            }
        }
        if size >= 4 && addr & 3 == 0 {
            route(&mut self.dev, addr, |d, off| d.write(off, val, &mut ctx));
            self.dev.update_i2c_irq(addr);
            if (xudc::XUDC_BASE..xudc::XUDC_END).contains(&addr) {
                self.dev.gic.set_spi(xudc::XUDC_IRQ, self.dev.xudc.interrupt_line());
            }
            if let (true, Some(x)) = ((xhci::XHCI_BASE..xhci::XHCI_END).contains(&addr), self.dev.xhci.as_ref()) {
                let (l, mb) = (x.interrupt_line(), x.mbox_interrupt_line());
                self.dev.gic.set_spi(xhci::XHCI_IRQ, l);
                self.dev.gic.set_spi(xhci::XHCI_MBOX_IRQ, mb);
            }
            if (0x6000_d000..0x6000_e000).contains(&addr) {
                self.dev.update_gpio_irqs();
            }
            // A display controller's interrupt drops as soon as its status
            // is cleared (not only at the next frame: Linux' tegradc would
            // take it again and again until then).
            for (i, base) in [0x5420_0000u64, 0x5424_0000].into_iter().enumerate() {
                if (base..base + 0x4_0000).contains(&addr) && !crate::legacy!("DISPLAY_IRQ") {
                    self.dev.gic.set_spi(display::DC_IRQS[i], self.dev.display[i].interrupt_line());
                }
            }
            // CAR RST_DEV_Y_CLR bit 7 releases the audio DSP.
            if addr == CAR_BASE + 0x2ac && val & 0x80 != 0 {
                if self.dev.ape.lock().lle {
                    // Boot the real ADSP firmware: the machine resets the
                    // Cortex-A9 at the handler the host wrote to AMC_EVP.
                    if !self.dev.ape.lock().booted {
                        self.dev.ape.lock().booted = true;
                        self.sig.adsp_reset_released = true;
                        self.sig.adsp_reset_pc = self.dev.ape.lock().reset_addr();
                    }
                } else {
                    let iommu = self.dev.mc.smmu_client_pd(mc::MC_SMMU_APE_ASID);
                    let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu, iommu };
                    self.dev.ape.lock().adsp_released(&mut ctx);
                }
            }
            if (ape::AMISC_BASE..ape::AGIC_END).contains(&addr) || addr == CAR_BASE + 0x2ac {
                self.dev.gic.set_spi(ape::HOST_IRQ, self.dev.ape.lock().host_irq_line());
            }
            if (hda::BASE..hda::END).contains(&addr) {
                self.dev.gic.set_spi(hda::HDA_IRQ, self.dev.hda.irq_line());
            }
            if (pcie::BASE..pcie::END).contains(&addr) {
                let (intx, msi) = self.dev.pcie.interrupt_lines();
                self.dev.gic.set_spi(pcie::PCIE_IRQ, intx);
                self.dev.gic.set_spi(pcie::PCIE_MSI_IRQ, msi);
            }
            if (spi::Spi::BASE..spi::Spi::BASE + 4 * spi::Spi::STRIDE).contains(&addr) {
                let i = ((addr - spi::Spi::BASE) / spi::Spi::STRIDE) as usize;
                self.dev.gic.set_spi(spi::SPI_IRQS[i], self.dev.spi[i].interrupt_line());
            }
            if (GPIO_BASE..GPIO_BASE + 0x1000).contains(&addr) || (I2C_BASES[0]..I2C_BASES[0] + 0x100).contains(&addr) {
                self.dev.update_pd();
                // The PD alert (a finished command, a plug event) is a GPIO
                // interrupt: it has to reach the GIC now, not at the next
                // GPIO register write.
                self.dev.update_gpio_irqs();
            }
            if (0x5000_0000..0x5004_0000).contains(&addr)
                || (DISPLAY_A_BASE..DISPLAY_B_BASE + 0x40000).contains(&addr)
                || (gpu::Gpu::BASE..gpu::Gpu::BASE + 0x200_0000).contains(&addr)
            {
                self.dev.update_syncpts();
            }
            if (SE_BASE..SE_BASE + 0x2000).contains(&addr) {
                let level = self.dev.se.interrupt_line();
                self.dev.gic.set_spi(SE_IRQ, level);
            }
            // A finished TSEC run leaves its derived keys in the SE.
            if self.dev.tsec.pending_keys {
                self.dev.tsec.pending_keys = false;
                for (slot, key) in self.dev.tsec.results.clone() {
                    self.dev.se.set_aes_key(slot, &key);
                }
            }
        } else if (GICD_BASE..GICD_BASE + 0x1000).contains(&addr) {
            // Priority / target bytes must not clobber their neighbours.
            self.dev.gic.dist_write_sized(ctx.cpu.min(crate::soc::gic::NUM_CPUS - 1), (addr - GICD_BASE) as u32, size, val);
        } else {
            let shift = (addr & 3) * 8;
            let mask = ((1u64 << (size * 8)) - 1) as u32;
            route(&mut self.dev, addr & !3, |d, off| {
                let cur = d.peek(off);
                let merged = (cur & !(mask << shift)) | ((val & mask) << shift);
                d.write(off, merged, &mut ctx)
            });
        }
    }

    /// Copy bytes into physical memory (used by loaders).
    pub fn load(&mut self, addr: u64, data: &[u8]) {
        if addr >= IROM_BASE && addr + data.len() as u64 <= IROM_BASE + IROM_SIZE {
            let o = (addr - IROM_BASE) as usize;
            self.mem.irom.data[o..o + data.len()].copy_from_slice(data);
        } else if !self.mem.write_bytes(addr, data) {
            panic!("cannot load {:#x} bytes at {:#x}: not RAM", data.len(), addr);
        }
    }

    pub fn read_bytes(&self, addr: u64, out: &mut [u8]) {
        self.mem.read_bytes(addr, out);
    }

    /// Pages of MMIO/unmapped space that were touched without a model.
    pub fn unmapped_report(&self) -> &BTreeMap<u64, u64> {
        &self.unmapped
    }

    // ---- ADSP (Cortex-A9) memory view ----

    /// Translate an ADSP intermediate-physical address through the APE
    /// SMMU. The ADSP sees DRAM at 0x80000000+; APE MMIO is not translated.
    fn adsp_translate(&mut self, ipa: u32) -> Option<u64> {
        if self.adsp_smmu_gen != self.dev.mc.smmu_gen {
            self.adsp_smmu_gen = self.dev.mc.smmu_gen;
            self.adsp_smmu_cache.fill((0, 0));
        }
        let page = ipa >> 12;
        let slot = page as usize % ADSP_SMMU_CACHE;
        let (tag, base) = self.adsp_smmu_cache[slot];
        if tag == page + 1 {
            return Some(base | (ipa & 0xfff) as u64);
        }
        let pd = self.dev.mc.smmu_client_pd(mc::MC_SMMU_APE_ASID)?;
        let pa = mc::smmu_translate(&self.mem, pd[0], ipa as u64 & !0xfff)?;
        self.adsp_smmu_cache[slot] = (page + 1, pa);
        Some(pa | (ipa & 0xfff) as u64)
    }

    /// A read issued by the ADSP core (post its own ARM MMU).
    pub fn adsp_read(&mut self, ipa: u32, size: u32) -> u32 {
        if crate::log::enabled(crate::log::Level::Debug) {
            self.note_adsp_mmio(ipa, None);
        }
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&ipa) {
            return self.dev.ape.lock().dsp_priv_read(ipa - ape::ADSP_PERIPH_BASE, &self.clock);
        }
        if (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&ipa) {
            let off = ipa - ape::AMISC_BASE as u32;
            let iommu = None;
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: REQ_ADSP, iommu };
            return self.dev.ape.lock().read(off, &mut ctx);
        }
        if (ahub::AUDIO_BASE as u32..ape::AMISC_BASE as u32).contains(&ipa) {
            let off = ipa - ahub::AUDIO_BASE as u32;
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: REQ_ADSP, iommu: None };
            return self.dev.ape.lock().audio.read(off, &mut ctx);
        }
        match self.adsp_translate(ipa) {
            Some(pa) => self.read(pa, size as usize, REQ_ADSP) as u32,
            None => {
                self.note_adsp_unmapped(ipa);
                0
            }
        }
    }

    /// A write issued by the ADSP core.
    pub fn adsp_write(&mut self, ipa: u32, size: u32, val: u32) {
        if let Some(w) = self.adsp_ipa_watch {
            if ipa & !0xfff == w & !0xfff && crate::memory::WATCH.load(std::sync::atomic::Ordering::Relaxed) == 0 {
                if let Some(pa) = self.adsp_translate(w) {
                    crate::info!("WATCH: ADSP {:#x} is {:#x}", w, pa);
                    crate::memory::WATCH.store(pa - DRAM_BASE + 1, std::sync::atomic::Ordering::Relaxed);
                }
            }
        }
        if crate::log::enabled(crate::log::Level::Debug) {
            self.note_adsp_mmio(ipa, Some(val));
        }
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&ipa) {
            return self.dev.ape.lock().dsp_priv_write(ipa - ape::ADSP_PERIPH_BASE, val, &self.clock);
        }
        if (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&ipa) {
            let off = ipa - ape::AMISC_BASE as u32;
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: REQ_ADSP, iommu: None };
            self.dev.ape.lock().write(off, val, &mut ctx);
            self.dev.gic.set_spi(ape::HOST_IRQ, self.dev.ape.lock().host_irq_line());
            return;
        }
        if (ahub::AUDIO_BASE as u32..ape::AMISC_BASE as u32).contains(&ipa) {
            let off = ipa - ahub::AUDIO_BASE as u32;
            let mut ctx = Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: REQ_ADSP, iommu: None };
            self.dev.ape.lock().audio.write(off, val, &mut ctx);
            return;
        }
        if size == 1 && (ADSP_LOG_RING..ADSP_LOG_RING + 0x4000).contains(&ipa) {
            self.adsp_log_char(val as u8);
        }
        match self.adsp_translate(ipa) {
            Some(pa) => self.write(pa, size as usize, val as u64, REQ_ADSP),
            None => self.note_adsp_unmapped(ipa),
        }
    }

    /// The ADSP OS writes its log one character at a time into a ring in
    /// shared memory; print it line by line.
    fn adsp_log_char(&mut self, c: u8) {
        if c == b'\n' {
            let line = String::from_utf8_lossy(&self.adsp_log).into_owned();
            if !line.trim().is_empty() {
                crate::info!("[adsp] {}", line.trim_end());
            }
            self.adsp_log.clear();
        } else if self.adsp_log.len() < 512 {
            self.adsp_log.push(c);
        }
    }

    /// Bytes of ADSP memory (for diagnostics; unmapped pages read as zero).
    pub fn adsp_dump(&mut self, ipa: u32, len: u32) -> Vec<u8> {
        (0..len)
            .map(|i| match self.adsp_translate(ipa + i) {
                Some(pa) => self.read(pa, 1, REQ_ADSP) as u8,
                None => 0,
            })
            .collect()
    }

    /// Log the first ADSP access to each 256-byte block outside DRAM.
    fn note_adsp_mmio(&mut self, ipa: u32, write: Option<u32>) {
        if ipa >= 0x8000_0000 || !self.adsp_mmio_seen.insert(ipa >> 8) {
            return;
        }
        match write {
            Some(v) => crate::debug!("ADSP: first access to {:#x}: write {:#x}", ipa, v),
            None => crate::debug!("ADSP: first access to {:#x}: read", ipa),
        }
    }

    fn note_adsp_unmapped(&mut self, ipa: u32) {
        let page = ipa as u64 & !0xfff;
        let n = self.unmapped.entry(page).or_insert(0);
        if *n == 0 {
            let asid = self.dev.mc.peek_reg(mc::MC_SMMU_APE_ASID);
            let pd = self.dev.mc.smmu_client_pd(mc::MC_SMMU_APE_ASID).map(|p| p[0]);
            let pde = pd.map(|pd| {
                let mut w = [0u8; 4];
                self.mem.read_bytes(pd + ((ipa as u64 >> 22) & 0x3ff) * 4, &mut w);
                u32::from_le_bytes(w)
            });
            crate::warn!(
                "ADSP: access to unmapped IPA {:#x} (APE ASID reg {:#x}, pd {:x?}, pde {:x?})",
                ipa, asid, pd, pde
            );
        }
        *n += 1;
    }
}

const ADSP_SMMU_CACHE: usize = 1024;

/// The ADSP OS's log ring (ADSP address), 16 KiB.
const ADSP_LOG_RING: u32 = 0x8030_2004;

/// The ADSP core's memory, implementing `cpu::a9::A9Mem` over the bus.
pub struct AdspMem<'a>(pub &'a mut Bus);

#[cfg(target_arch = "x86_64")]
impl crate::jit::a9::AdspSys for AdspMem<'_> {
    fn code_pages(&self) -> &crate::jit::code_pages::CodePages {
        &self.0.mem.code_pages_a9
    }
    fn smmu_gen(&self) -> u64 {
        self.0.dev.mc.smmu_gen
    }
    fn exclusive_free(&self) -> *const bool {
        &self.0.exclusive_all_free
    }
}

impl crate::cpu::a9::A9Mem for AdspMem<'_> {
    fn read(&mut self, addr: u32, size: u32) -> u32 {
        self.0.adsp_read(addr, size)
    }
    fn host_page(&mut self, page: u32) -> Option<*const u8> {
        let b = &mut *self.0;
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&page) || (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&page) {
            return None;
        }
        let pa = b.adsp_translate(page)?;
        let off = pa.checked_sub(DRAM_BASE)?;
        (off + 0x1000 <= b.mem.dram.size()).then(|| b.mem.dram.host_ptr(off) as *const u8)
    }
    fn host_gen(&self) -> u64 {
        self.0.dev.mc.smmu_gen
    }
    fn host_page_w(&mut self, page: u32) -> Option<*mut u8> {
        let p = self.host_page(page)?;
        let b = &mut *self.0;
        let ppn = b.adsp_translate(page)? >> 12;
        let code = b.mem.code_pages.is_marked(ppn) || b.mem.code_pages_a64.is_marked(ppn) || b.mem.code_pages_a9.is_marked(ppn) || b.mem.gpu_pages.is_marked(ppn);
        (!code).then_some(p as *mut u8)
    }
    fn host_gen_w(&self) -> u64 {
        let m = &self.0.mem;
        self.0.dev.mc.smmu_gen << 40 ^ (m.code_pages.marks() + m.code_pages_a64.marks() + m.code_pages_a9.marks() + m.gpu_pages.marks())
    }
    fn exclusive_armed(&self) -> bool {
        !self.0.exclusive_all_free
    }
    fn code_page(&mut self, page: u32) -> Option<(u64, *const u8)> {
        let host = self.host_page(page)?;
        let pa = self.0.adsp_translate(page)?;
        Some((pa, host))
    }
    fn write(&mut self, addr: u32, size: u32, val: u32) {
        self.0.adsp_write(addr, size, val);
    }
}
