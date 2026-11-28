//! PCIe controller (0x01000000..0x3fffffff): two root ports (their config
//! space and vendor registers at +0x0000 / +0x1000), PADS (+0x3000), AFI
//! (+0x3800), then the configuration and BAR apertures.
//!
//! Root port 1 is where the Switch's Wi-Fi chip sits: its link trains as
//! soon as the driver looks, and the chip (a Broadcom BCM4356) answers
//! configuration cycles on the port's secondary bus. Port 0 has nothing
//! attached, except on an SDEV development unit: there its PCIe host
//! bridge to the developer's PC (a Xilinx FPGA, 10ee:7021) sits behind
//! it (see [`HostBridge`]; SL_HB_PORT attaches a PC).
//! Everything not modelled keeps what is written.
//!
//! Configuration space is a flat window at +0x0100_0000 (0x02000000):
//! bus << 16 | device << 11 | function << 8 | register[7:0], with
//! register[11:8] in bits 27:24.

use super::bcm4356::{self, Bcm4356};
use super::hb_link::{HbHost, HbLink, REG_READY};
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
    /// Type bits of the BARs (64-bit memory, maybe prefetchable).
    bar_type: u32,
}

const BAR_MEM64: u32 = 0x4;
const BAR_PREFETCH: u32 = 0x8;

/// SDEV host bridge FPGA ids and its register BAR.
const HB_VENDOR: u32 = 0x10ee;
const HB_DEVICE: u32 = 0x7021;
const HB_BAR0: (u32, u64) = (0x10, 0x20_0000);
const HB_BAR0_SIZE: u64 = HB_BAR0.1;
/// Root port the host bridge sits behind.
const HB_PORT: usize = 0;

/// The SDEV host bridge ("TICSPlug", connection type "HBX"): config space
/// plus a BAR whose registers keep what is written. With no PC attached
/// tma maps it and then polls, sleeping between polls, for a PC that
/// never comes; without the device at all its transport polls without
/// sleeping and starves every other service on core 3. SL_HB_PORT plays
/// the PC (see [`hb_link`]).
pub struct HostBridge {
    pub ep: Endpoint,
    regs: Vec<u32>,
    /// What was reported already: found by a scan, BAR assigned, memory
    /// decoding on, first register access.
    seen: std::cell::Cell<u8>,
    pub link: HbLink,
    host: Option<HbHost>,
}

impl HostBridge {
    fn new() -> HostBridge {
        let host = HbHost::from_env();
        let log = crate::log::flag("SL_HB_LOG", false);
        let link = HbLink::new(host.is_some(), log);
        HostBridge { ep: Endpoint::sdev_hostbridge(), regs: vec![0; (HB_BAR0_SIZE / 4) as usize], seen: Default::default(), link, host }
    }

    /// Log a step of the bring-up once.
    fn note(&self, bit: u8, what: std::fmt::Arguments) {
        if self.seen.get() & bit == 0 {
            self.seen.set(self.seen.get() | bit);
            crate::info!("PCIe host bridge: {}", what);
        }
    }

    fn config_read(&self, reg: u32) -> u32 {
        if reg == 0 {
            self.note(1, format_args!("found by a bus scan (10ee:7021)"));
        }
        self.ep.read(reg)
    }

    fn config_write(&mut self, reg: u32, val: u32) {
        self.ep.write(reg, val);
        if crate::log::flag("SL_HB_LOG", false) {
            crate::info!("hostbridge: config {:#x} <- {:#x} (now {:#x})", reg, val, self.ep.read(reg));
        }
        if reg == HB_BAR0.0 + 4 || reg == HB_BAR0.0 && val != u32::MAX {
            let b = self.ep.bar(HB_BAR0.0);
            if (BASE..END).contains(&b) {
                self.note(2, format_args!("BAR0 at {:#x} ({} KiB)", b, HB_BAR0_SIZE >> 10));
            }
        }
        if reg == 0x04 && val & 2 != 0 {
            self.note(4, format_args!("memory decoding on (command {:#x})", val & 0xffff));
        }
    }

    fn read(&self, off: u32) -> u32 {
        self.note(8, format_args!("first register access (read {:#x})", off));
        let stored = self.regs.get(off as usize / 4).copied().unwrap_or(0);
        let v = self.link.read(off, stored).unwrap_or(stored);
        if off < 0x1000 && crate::log::flag("SL_HB_LOG", false) {
            crate::info!("hostbridge: read {:#x} -> {:#x}", off, v);
        }
        v
    }

    fn write(&mut self, off: u32, val: u32) {
        self.note(8, format_args!("first register access (write {:#x} <- {:#x})", off, val));
        if off < 0x1000 && crate::log::flag("SL_HB_LOG", false) {
            crate::info!("hostbridge: write {:#x} <- {:#x}", off, val);
        }
        let v = self.link.write(off, val);
        if let Some(r) = self.regs.get_mut(off as usize / 4) {
            *r = v;
        }
        if let Some(ready) = self.link.ready_after(off, val) {
            self.regs[REG_READY as usize / 4] = ready;
        }
    }

    /// Serve the link; true when the card raises its interrupt.
    fn poll(&mut self, ctx: &mut Ctx) -> bool {
        if let Some(h) = self.host.as_mut() {
            h.poll(&mut self.link);
        }
        // The queues live in the card's own BAR memory; payloads partly in
        // the console's buffer (through the SMMU).
        let irq = self.link.service(&mut BarMem(&mut self.regs), ctx);
        if let Some(h) = self.host.as_mut() {
            h.poll(&mut self.link);
        }
        irq
    }

    fn msi_data(&self) -> Option<u32> {
        (self.ep.read(MSI_CTRL) & MSI_ENABLE != 0).then(|| self.ep.read(MSI_DATA))
    }
}

/// The host bridge's BAR as memory for its link (byte addresses).
struct BarMem<'a>(&'a mut Vec<u32>);

impl super::hb_link::Dma for BarMem<'_> {
    fn read(&mut self, addr: u64, out: &mut [u8]) {
        for (k, b) in out.iter_mut().enumerate() {
            let a = addr as usize + k;
            *b = self.0.get(a / 4).map_or(0, |w| (w >> (8 * (a % 4))) as u8);
        }
    }

    fn write(&mut self, addr: u64, data: &[u8]) {
        for (k, &b) in data.iter().enumerate() {
            let a = addr as usize + k;
            if let Some(w) = self.0.get_mut(a / 4) {
                let sh = 8 * (a % 4);
                *w = (*w & !(0xff << sh)) | (b as u32) << sh;
            }
        }
    }
}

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
        Endpoint { cfg, bars: vec![(0x10, 0x8000), (0x18, 0x40_0000)], bar_type: BAR_MEM64 }
    }

    /// The SDEV host bridge FPGA (Xilinx 10ee:7021): one 64-bit
    /// prefetchable memory BAR. Its class code is what tma's class driver
    /// asks pcie for (programming interface 0x0c).
    pub fn sdev_hostbridge() -> Endpoint {
        let mut cfg = vec![0u32; 0x400];
        cfg[0x00 / 4] = HB_DEVICE << 16 | HB_VENDOR;
        cfg[0x04 / 4] = 0x0010 << 16; // capability list
        cfg[0x08 / 4] = 0x0000_0c00; // class 00:00, programming interface 0x0c, rev 0
        cfg[0x2c / 4] = HB_DEVICE << 16 | HB_VENDOR;
        cfg[0x34 / 4] = 0x48;
        cfg[0x3c / 4] = 1 << 8; // INTA
        cfg[0x48 / 4] = 0x0003 << 16 | 0x58 << 8 | 0x01; // power management
        cfg[0x58 / 4] = 0x0086 << 16 | 0xac << 8 | 0x05; // MSI, 64-bit, 8 vectors (tma asks for 8)
        cfg[0xac / 4] = 0x0002 << 16 | 0x10; // PCIe endpoint
        cfg[0xb8 / 4] = 0x0011 << 16; // link status: x1, 2.5 GT/s
        let bar_type = BAR_MEM64 | BAR_PREFETCH;
        cfg[0x10 / 4] = bar_type;
        Endpoint { cfg, bars: vec![(0x10, HB_BAR0_SIZE as u32)], bar_type }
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
            // MSI: only the enable bit and the vectors enabled are written.
            MSI_CTRL => *slot = (*slot & !MSI_WRITABLE) | (val & MSI_WRITABLE),
            _ => match self.bars.iter().find(|b| b.0 == reg) {
                Some(&(_, size)) => *slot = (val & !(size - 1)) | self.bar_type,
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
    /// An SDEV development unit's host bridge behind root port 0.
    pub hostbridge: Option<HostBridge>,
}

impl Default for Pcie {
    fn default() -> Self {
        Pcie { regs: RegFile::default(), wifi: Endpoint::bcm4356(), chip: Bcm4356::new(), chip_irq: false, hostbridge: None }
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
/// Enable and Multiple Message Enable (vectors enabled, log2) bits.
const MSI_WRITABLE: u32 = MSI_ENABLE | 7 << 20;

/// BAR0 / BAR2 config registers and sizes of the Wi-Fi chip.
const WIFI_BAR0: (u32, u64) = (0x10, 0x8000);
const WIFI_BAR2: (u32, u64) = (0x18, 0x40_0000);

impl Pcie {
    /// Put an SDEV host bridge behind root port 0.
    pub fn attach_sdev_hostbridge(&mut self) {
        self.hostbridge = Some(HostBridge::new());
    }

    /// Secondary bus number the host gave root port `port`.
    fn secondary_bus(&self, port: usize) -> u32 {
        self.regs.get(port as u32 * RP_SIZE + RP_BUS_NUMBERS) >> 8 & 0xff
    }

    fn wifi_bus(&self) -> u32 {
        self.secondary_bus(LINKED_PORT)
    }

    fn port_linked(&self, port: usize) -> bool {
        port == LINKED_PORT || port == HB_PORT && self.hostbridge.is_some()
    }

    /// The device (false: Wi-Fi, true: host bridge) and its register a
    /// configuration-window offset addresses, if a device answers there.
    fn config_target(&self, off: u32) -> Option<(bool, u32)> {
        let w = off.checked_sub(CFG_WINDOW).filter(|_| off < CFG_WINDOW_END)?;
        let (bus, devfn) = (w >> 16 & 0xff, w >> 8 & 0xff);
        let reg = (w >> 24 & 0xf) << 8 | (w & 0xfc);
        if bus == 0 || devfn != 0 {
            return None;
        }
        if bus == self.wifi_bus() {
            return Some((false, reg));
        }
        (self.hostbridge.is_some() && bus == self.secondary_bus(HB_PORT)).then_some((true, reg))
    }

    /// Register offset in the host bridge's BAR a CPU access at `off` hits.
    fn hostbridge_target(&self, off: u32) -> Option<u32> {
        let hb = self.hostbridge.as_ref()?;
        if hb.ep.read(0x04) & 2 == 0 {
            return None;
        }
        let addr = BASE + off as u64;
        let base = hb.ep.bar(HB_BAR0.0);
        (base != 0 && (base..base + HB_BAR0.1).contains(&addr)).then(|| (addr - base) as u32)
    }

    fn msi_enabled(&self) -> bool {
        self.wifi.read(MSI_CTRL) & MSI_ENABLE != 0
    }

    /// Deliver network traffic the Wi-Fi chip received.
    pub fn poll_net(&mut self, ctx: &mut Ctx) {
        self.chip.poll_net(ctx);
        self.update_chip_irq();
        let fire = self.hostbridge.as_mut().map_or(false, |h| h.poll(ctx));
        if fire {
            if let Some(v) = self.hostbridge.as_ref().and_then(|h| h.msi_data()) {
                self.raise_msi(v & 0xff);
            }
        }
    }

    /// Set the AFI vector bit of MSI `v`.
    fn raise_msi(&mut self, v: u32) {
        if v < AFI_MSI_VECS * 32 {
            let reg = AFI_MSI_VEC + 4 * (v / 32);
            self.regs.set(reg, self.regs.get(reg) | 1 << (v % 32));
        }
    }

    /// Turn the chip's interrupt into an MSI (AFI vector bit) on its rising
    /// edge, or a legacy interrupt while MSI is off.
    fn update_chip_irq(&mut self) {
        let level = self.chip.interrupt_line();
        if level && !self.chip_irq && self.msi_enabled() {
            self.raise_msi(self.wifi.read(MSI_DATA) & 0xff);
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
        if let Some((hb, reg)) = self.config_target(off) {
            match (hb, self.hostbridge.as_mut()) {
                (true, Some(h)) => h.config_write(reg, val),
                _ => self.wifi.write(reg, val),
            }
        } else if let Some(o) = self.hostbridge_target(off) {
            if let Some(h) = self.hostbridge.as_mut() {
                h.write(o, val);
            }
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
            return match self.config_target(off) {
                None => u32::MAX,
                Some((true, reg)) => self.hostbridge.as_ref().map_or(u32::MAX, |h| h.config_read(reg)),
                Some((false, reg)) => self.wifi.read(reg),
            };
        }
        if let Some(o) = self.hostbridge_target(off) {
            return self.hostbridge.as_ref().map_or(0, |h| h.read(o));
        }
        if let Some(a) = self.wifi_target(off) {
            return self.chip.read(a);
        }
        let v = self.regs.get(off);
        let Some((port, reg)) = Self::root_port(off) else { return v };
        let linked = self.port_linked(port);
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

    /// Memory from a base address (for the console's buffer in tests).
    struct Below<'a>(u64, &'a mut Vec<u32>);

    impl crate::soc::hb_link::Dma for Below<'_> {
        fn read(&mut self, addr: u64, out: &mut [u8]) {
            BarMem(self.1).read(addr - self.0, out)
        }

        fn write(&mut self, addr: u64, data: &[u8]) {
            BarMem(self.1).write(addr - self.0, data)
        }
    }

    /// tma's first connection as logged on an SDEV: its queues are in the
    /// card's BAR; it opens channel 1 and pings.
    #[test]
    fn the_card_reads_tmas_queues_in_its_bar() {
        use crate::soc::hb_link::Msg;
        let mut h = HostBridge::new();
        h.link.pc = true;
        let w = |h: &mut HostBridge, off: u32, v: u32| h.write(off, v);
        for (off, v) in [(0x4, 0), (0x118, 0x8000_0000), (0x11c, 0), (0xc, 0x10001), (0x0, 0xabcd_abcd)] {
            w(&mut h, off, v);
        }
        assert_eq!(h.read(0x0), 0xabcd_abcd);
        assert_eq!(h.read(0x4), 0xef05_ef05);
        assert_eq!(h.read(0x14) >> 16, 1);
        for (off, v) in [(0x1000, 0x1000), (0x1004, 0x1000), (0x2004, 0), (0x10c, 0x7604_023a), (0x3c, 1)] {
            w(&mut h, off, v);
        }
        let mut host = vec![0u32; 0x1000];
        let mut mem = BarMem(&mut h.regs);
        assert!(h.link.service(&mut mem, &mut Below(0x8000_0000, &mut host)));
        assert_eq!(h.read(0x110), 1);
        // The open message on channel 1 and a ping.
        for (off, v) in [
            (0x1300c, 0xffff_fffd),
            (0x13010, 0x0008_0001),
            (0x13008, 8),
            (0x13004, 0x2000_0001),
            (0x2000, 0x12000),
            (0x1004, 0x12000),
            (0x3c, 1),
            (0x24004, 0xffff_fffe),
            (0x13000, 0x23000),
            (0x1004, 0x23000),
            (0x3c, 1),
        ] {
            w(&mut h, off, v);
        }
        let mut mem = BarMem(&mut h.regs);
        assert!(h.link.service(&mut mem, &mut Below(0x8000_0000, &mut host)));
        assert_eq!(h.link.from_target.pop_front(), Some(Msg::Data(vec![0xfd, 0xff, 0xff, 0xff, 1, 0, 8, 0], vec![0])));
        assert_eq!(h.read(0x1000), 0x23000, "the card's position");
        // The pong in queue B (at 0x100000): slot 0 links slot 1.
        assert_eq!(h.read(0x10_1000), 0x12000);
        assert_eq!(h.read(0x10_0000 + 0x12000 + 4) as i32, -4);
        assert_eq!(h.read(0x10_0004), 0x12000);
    }

    #[test]
    fn port_1_links_up() {
        let p = Pcie::default();
        assert_eq!(p.peek(RP_SIZE + RP_VEND_XP) & RP_VEND_XP_DL_UP, RP_VEND_XP_DL_UP);
        assert_eq!(p.peek(RP_VEND_XP) & RP_VEND_XP_DL_UP, 0);
        assert_eq!(p.peek(RP_SIZE + RP_LINK_CONTROL_STATUS) >> 29 & 1, 1);
        assert_eq!(p.peek(RP_ID), 0x0e1c_10de);
    }

    #[test]
    fn sdev_hostbridge_answers_on_port_0s_bus() {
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
        // Without one, port 0 stays down and its bus empty.
        p.write(RP_BUS_NUMBERS, 0x010100, &mut ctx);
        assert_eq!(p.peek(RP_VEND_XP) & RP_VEND_XP_DL_UP, 0);
        assert_eq!(p.peek(cfg(1, 0)), u32::MAX);
        p.attach_sdev_hostbridge();
        p.write(RP_SIZE + RP_BUS_NUMBERS, 0x020200, &mut ctx);
        assert_eq!(p.peek(RP_VEND_XP) & RP_VEND_XP_DL_UP, RP_VEND_XP_DL_UP);
        assert_eq!(p.peek(cfg(1, 0)), 0x7021_10ee);
        // MSI: 64-bit, 8 vectors; the enable and vector count are writable.
        assert_eq!(p.peek(cfg(1, 0x58)) >> 16, 0x0086);
        p.write(cfg(1, 0x58), 0x0031_0000, &mut ctx);
        assert_eq!(p.peek(cfg(1, 0x58)), 0x00b7_ac05);
        assert_eq!(p.peek(cfg(1, 0x08)) >> 8, 0x0c);
        assert_eq!(p.peek(cfg(2, 0)), 0x43ec_14e4); // Wi-Fi still on port 1
        // BAR0: 2 MiB, 64-bit prefetchable; registers keep what is written.
        p.write(cfg(1, 0x10), u32::MAX, &mut ctx);
        assert_eq!(p.peek(cfg(1, 0x10)), 0xffe0_000c);
        p.write(cfg(1, 0x10), 0x1200_0000, &mut ctx);
        p.write(cfg(1, 0x04), 0x6, &mut ctx);
        let reg = (0x1200_0000 - BASE) as u32 + 0x104;
        p.write(reg, 0xff, &mut ctx);
        assert_eq!(p.peek(reg), 0xff);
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
