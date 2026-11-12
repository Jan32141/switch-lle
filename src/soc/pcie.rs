//! PCIe controller (0x01000000..0x3fffffff): two root ports (their config
//! space and vendor registers at +0x0000 / +0x1000), PADS (+0x3000), AFI
//! (+0x3800), then the configuration and BAR apertures.
//!
//! Root port 1 is where the Switch's Wi-Fi chip sits: its link trains as
//! soon as the driver looks, and the chip (a Broadcom BCM4356) answers
//! configuration cycles on the port's secondary bus. Port 0 has nothing
//! attached. Everything not modelled keeps what is written.
//!
//! Configuration space is a flat window at +0x0100_0000 (0x02000000):
//! bus << 16 | device << 11 | function << 8 | register[7:0], with
//! register[11:8] in bits 27:24.

use super::bcm4356::{self, Bcm4356};
use super::{Ctx, Mmio, RegFile};

pub const BASE: u64 = 0x0100_0000;
pub const END: u64 = 0x4000_0000;

const RP_SIZE: u32 = 0x1000;
/// Root port with a device behind it.
const LINKED_PORT: usize = 1;

// Root port registers.
const RP_ID: u32 = 0x00;
const RP_CLASS: u32 = 0x08;
const RP_HEADER: u32 = 0x0c;
const RP_LINK_CONTROL_STATUS: u32 = 0x90;
const RP_VEND_XP: u32 = 0xf00;
const RP_VEND_XP_DL_UP: u32 = 1 << 30;
/// Link active, x1 at 2.5 GT/s.
const LINK_UP_STATUS: u32 = 1 << 29 | 1 << 20 | 1 << 16;

const RP_BUS_NUMBERS: u32 = 0x18;

const CFG_WINDOW: u32 = 0x0100_0000;
const CFG_WINDOW_END: u32 = 0x1100_0000;

/// NVIDIA Tegra210 root ports.
const RP_DEVICE_IDS: [u32; 2] = [0x0e1c, 0x0e1d];
const NVIDIA: u32 = 0x10de;

/// Configuration space of a PCI endpoint with 64-bit memory BARs.
pub struct Endpoint {
    cfg: Vec<u32>,
    /// (BAR register, size) of each 64-bit BAR; the next register holds
    /// the upper half.
    bars: Vec<(u32, u32)>,
}

const BAR_MEM64: u32 = 0x4;

impl Endpoint {
    /// Broadcom BCM4356 802.11ac (PCIe): BAR0 = 32 KiB of backplane
    /// registers, BAR2 = 4 MiB window onto the chip's TCM.
    pub fn bcm4356() -> Endpoint {
        let mut cfg = vec![0u32; 0x400];
        cfg[0x00 / 4] = 0x43ec << 16 | 0x14e4;
        cfg[0x04 / 4] = 0x0010 << 16; // capability list
        cfg[0x08 / 4] = 0x0280_0000 | 0x02; // network controller, rev 2
        cfg[0x2c / 4] = 0x0000 << 16 | 0x14e4;
        cfg[0x34 / 4] = 0x48;
        cfg[0x3c / 4] = 1 << 8; // INTA
        cfg[0x48 / 4] = 0x0003 << 16 | 0x58 << 8 | 0x01; // power management
        cfg[0x58 / 4] = 0x0080 << 16 | 0xac << 8 | 0x05; // MSI, 64-bit
        cfg[0xac / 4] = 0x0002 << 16 | 0x10; // PCIe endpoint
        cfg[0xb8 / 4] = 0x0011 << 16; // link status: x1, 2.5 GT/s
        cfg[0x10 / 4] = BAR_MEM64;
        cfg[0x18 / 4] = BAR_MEM64;
        Endpoint { cfg, bars: vec![(0x10, 0x8000), (0x18, 0x40_0000)] }
    }

    pub fn read(&self, reg: u32) -> u32 {
        self.cfg.get(reg as usize / 4).copied().unwrap_or(0)
    }

    pub fn write(&mut self, reg: u32, val: u32) {
        let Some(slot) = self.cfg.get_mut(reg as usize / 4) else { return };
        match reg {
            // Identification and capability headers are read only.
            0x00 | 0x08 | 0x2c | 0x34 | 0x48 | 0xac | 0xb8 => {}
            0x04 => *slot = (*slot & 0xffff_0000) | (val & 0xffff),
            _ => match self.bars.iter().find(|b| b.0 == reg) {
                Some(&(_, size)) => *slot = (val & !(size - 1)) | BAR_MEM64,
                None => *slot = val,
            },
        }
    }

    /// Address of 64-bit BAR `reg` as assigned by the host.
    pub fn bar(&self, reg: u32) -> u64 {
        (self.read(reg) & !0xf) as u64 | (self.read(reg + 4) as u64) << 32
    }
}

pub struct Pcie {
    regs: RegFile,
    /// The Wi-Fi chip behind root port 1: its config space and silicon.
    pub wifi: Endpoint,
    pub chip: Bcm4356,
    /// The chip's interrupt level when last looked at (MSIs fire on its
    /// rising edge).
    chip_irq: bool,
}

impl Default for Pcie {
    fn default() -> Self {
        Pcie { regs: RegFile::default(), wifi: Endpoint::bcm4356(), chip: Bcm4356::new(), chip_irq: false }
    }
}

// AFI interrupt registers.
const AFI: u32 = 0x3800;
const AFI_MSI_VEC: u32 = AFI + 0x6c;
const AFI_MSI_EN_VEC: u32 = AFI + 0x8c;
const AFI_MSI_VECS: u32 = 8;
const AFI_INTR_MASK: u32 = AFI + 0xb4;
const AFI_INTR_MASK_INT: u32 = 1 << 0;
const AFI_INTR_MASK_MSI: u32 = 1 << 8;

/// Tegra interrupt numbers: legacy INTx/controller, MSI.
pub const PCIE_IRQ: usize = 98;
pub const PCIE_MSI_IRQ: usize = 99;

// Endpoint MSI capability (at 0x58): control, data.
const MSI_CTRL: u32 = 0x58;
const MSI_DATA: u32 = 0x64;
const MSI_ENABLE: u32 = 1 << 16;

/// BAR0 / BAR2 config registers and sizes of the Wi-Fi chip.
const WIFI_BAR0: (u32, u64) = (0x10, 0x8000);
const WIFI_BAR2: (u32, u64) = (0x18, 0x40_0000);

impl Pcie {
    /// Secondary bus number the host gave root port 1.
    fn wifi_bus(&self) -> u32 {
        self.regs.get(LINKED_PORT as u32 * RP_SIZE + RP_BUS_NUMBERS) >> 8 & 0xff
    }

    /// The endpoint register a configuration-window offset addresses, if a
    /// device answers there.
    fn config_target(&self, off: u32) -> Option<u32> {
        let w = off.checked_sub(CFG_WINDOW).filter(|_| off < CFG_WINDOW_END)?;
        let (bus, devfn) = (w >> 16 & 0xff, w >> 8 & 0xff);
        let reg = (w >> 24 & 0xf) << 8 | (w & 0xfc);
        (bus != 0 && bus == self.wifi_bus() && devfn == 0).then_some(reg)
    }

    fn msi_enabled(&self) -> bool {
        self.wifi.read(MSI_CTRL) & MSI_ENABLE != 0
    }

    /// Deliver network traffic the Wi-Fi chip received.
    pub fn poll_net(&mut self, ctx: &mut Ctx) {
        self.chip.poll_net(ctx);
        self.update_chip_irq();
    }

    /// Turn the chip's interrupt into an MSI (AFI vector bit) on its rising
    /// edge, or a legacy interrupt while MSI is off.
    fn update_chip_irq(&mut self) {
        let level = self.chip.interrupt_line();
        if level && !self.chip_irq && self.msi_enabled() {
            let v = self.wifi.read(MSI_DATA) & 0xff;
            if v < AFI_MSI_VECS * 32 {
                let reg = AFI_MSI_VEC + 4 * (v / 32);
                self.regs.set(reg, self.regs.get(reg) | 1 << (v % 32));
            }
        }
        self.chip_irq = level;
    }

    /// (legacy, MSI) interrupt lines to the GIC.
    pub fn interrupt_lines(&self) -> (bool, bool) {
        let mask = self.regs.get(AFI_INTR_MASK);
        let msi = (0..AFI_MSI_VECS)
            .any(|i| self.regs.get(AFI_MSI_VEC + 4 * i) & self.regs.get(AFI_MSI_EN_VEC + 4 * i) != 0);
        let intx = self.chip_irq && !self.msi_enabled();
        (intx && mask & AFI_INTR_MASK_INT != 0, msi && mask & AFI_INTR_MASK_MSI != 0)
    }

    /// Backplane address of the Wi-Fi chip a CPU access at `off` hits.
    fn wifi_target(&self, off: u32) -> Option<u32> {
        let addr = BASE + off as u64;
        // Memory decoding enabled?
        if self.wifi.read(0x04) & 2 == 0 {
            return None;
        }
        let in_bar = |(reg, size): (u32, u64)| {
            let base = self.wifi.bar(reg);
            (base != 0 && (base..base + size).contains(&addr)).then(|| (addr - base) as u32)
        };
        if let Some(o) = in_bar(WIFI_BAR0) {
            let w = self.wifi.read(bcm4356::CFG_BAR0_WINDOW);
            let w2 = self.wifi.read(bcm4356::CFG_BAR0_WINDOW2);
            return Some(Bcm4356::bar0_addr(o, w, w2));
        }
        in_bar(WIFI_BAR2)
    }

    fn root_port(off: u32) -> Option<(usize, u32)> {
        let port = (off / RP_SIZE) as usize;
        (port < 2).then_some((port, off % RP_SIZE))
    }
}

impl Mmio for Pcie {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if let Some(reg) = self.config_target(off) {
            self.wifi.write(reg, val);
        } else if let Some(a) = self.wifi_target(off) {
            self.chip.write(a, val);
            self.chip.service(ctx);
            self.update_chip_irq();
        } else if (AFI_MSI_VEC..AFI_MSI_VEC + 4 * AFI_MSI_VECS).contains(&off) {
            // Write 1 to clear.
            self.regs.set(off, self.regs.get(off) & !val);
        } else if !(CFG_WINDOW..CFG_WINDOW_END).contains(&off) {
            self.regs.set(off, val);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if (CFG_WINDOW..CFG_WINDOW_END).contains(&off) {
            // Nobody answers: master abort reads as all ones.
            return self.config_target(off).map_or(u32::MAX, |reg| self.wifi.read(reg));
        }
        if let Some(a) = self.wifi_target(off) {
            return self.chip.read(a);
        }
        let v = self.regs.get(off);
        let Some((port, reg)) = Self::root_port(off) else { return v };
        let linked = port == LINKED_PORT;
        match reg {
            RP_ID => RP_DEVICE_IDS[port] << 16 | NVIDIA,
            // PCI-to-PCI bridge.
            RP_CLASS => 0x0604_0000 | 0xa1,
            RP_HEADER => (v & !0x00ff_0000) | 0x0001_0000,
            RP_LINK_CONTROL_STATUS if linked => (v & 0xffff) | LINK_UP_STATUS,
            RP_VEND_XP if linked => v | RP_VEND_XP_DL_UP,
            _ => v,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn port_1_links_up() {
        let p = Pcie::default();
        assert_eq!(p.peek(RP_SIZE + RP_VEND_XP) & RP_VEND_XP_DL_UP, RP_VEND_XP_DL_UP);
        assert_eq!(p.peek(RP_VEND_XP) & RP_VEND_XP_DL_UP, 0);
        assert_eq!(p.peek(RP_SIZE + RP_LINK_CONTROL_STATUS) >> 29 & 1, 1);
        assert_eq!(p.peek(RP_ID), 0x0e1c_10de);
    }

    #[test]
    fn wifi_answers_on_port_1s_bus_and_sizes_its_bars() {
        use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x1000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        };
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        let mut p = Pcie::default();
        let cfg = |bus: u32, reg: u32| CFG_WINDOW + (bus << 16) + reg;
        // Port 1 gets secondary bus 2 (as pcie does), bus 1 stays empty.
        p.write(RP_SIZE + RP_BUS_NUMBERS, 0xff0200, &mut ctx);
        assert_eq!(p.peek(cfg(1, 0)), u32::MAX);
        assert_eq!(p.peek(cfg(2, 0)), 0x43ec_14e4);
        assert_eq!(p.peek(cfg(2, 0x800)), u32::MAX); // device 1
        p.write(cfg(2, 0x18), u32::MAX, &mut ctx);
        assert_eq!(p.peek(cfg(2, 0x18)), 0xffc0_0004);
        p.write(cfg(2, 0x18), 0x1300_0000, &mut ctx);
        assert_eq!(p.wifi.bar(0x18), 0x1300_0000);
    }
}
