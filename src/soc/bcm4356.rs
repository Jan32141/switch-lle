//! Broadcom BCM4356 Wi-Fi chip (PCIe), the silicon side: its AXI backplane
//! as seen through the PCIe BARs.
//!   BAR0 +0x0000  4 KiB window onto the backplane at config register 0x80
//!   BAR0 +0x1000  second window (config 0x70), by default the wrapper of
//!                 the first window's core
//!   BAR0 +0x2000  the PCIe2 core's own registers
//!   BAR2          the backplane from 0, which puts the ARM's TCM (RAM at
//!                 0x180000) where the host downloads the firmware
//! Cores (ChipCommon, 802.11, ARM CR4, PCIe2) are listed in an EROM the
//! host walks to find their register and wrapper (reset/clock control)
//! bases. Core registers keep what is written except the ones modelled.
//!
//! The firmware the host downloads is not run. When the host releases the
//! ARM, a stand-in takes its place: it lays out the PCIe shared area that
//! Broadcom's msgbuf protocol starts from (protocol version 5, ring indices
//! in TCM) and posts its address in the last word of RAM, which is how
//! the real firmware tells the host it is up.

use super::brcm_fw::{self, Firmware, Layout, Tcm};
use super::{Ctx, RegFile};

/// Backplane addresses.
const ENUM_BASE: u32 = 0x1800_0000;
const WRAP_OFFSET: u32 = 0x10_0000;
const EROM_BASE: u32 = 0x1801_3000;
pub const RAM_BASE: u32 = 0x18_0000;
pub const RAM_SIZE: u32 = 0xc_0000;

/// (core id, register base); each core's wrapper is WRAP_OFFSET above.
const CORES: [(u32, u32); 4] = [
    (0x800, ENUM_BASE),          // ChipCommon
    (0x812, ENUM_BASE + 0x1000), // 802.11 MAC
    (0x83e, ENUM_BASE + 0x2000), // ARM Cortex-R4
    (0x83c, ENUM_BASE + 0x3000), // PCIe gen2
];
const ARM_CR4: u32 = ENUM_BASE + 0x2000;
const PCIE2: u32 = ENUM_BASE + 0x3000;

// ChipCommon.
const CC_CHIPID: u32 = 0x00;
const CC_CAPABILITIES: u32 = 0x04;
const CC_EROMPTR: u32 = 0xfc;
/// Chip 0x4356 rev 2, 4 cores, AI backplane.
const CHIPID: u32 = 1 << 28 | 4 << 24 | 2 << 16 | 0x4356;
/// PMU present.
const CC_CAP_PMU: u32 = 1 << 28;

// ARM CR4.
const ARMCR4_CAP: u32 = 0x04;
const ARMCR4_BANKIDX: u32 = 0x40;
const ARMCR4_BANKINFO: u32 = 0x44;
/// 12 banks of 64 KiB (8 KiB blocks): 768 KiB of TCM.
const ARMCR4_BANKS: u32 = 12;
const ARMCR4_BANK_SIZE: u32 = 0x1_0000;

// Wrapper (DMP) registers.
const WRAP_IOSTATUS: u32 = 0x500;
const WRAP_IOCTRL: u32 = 0x408;
const WRAP_RESETCTRL: u32 = 0x800;
const WRAP_RESETSTATUS: u32 = 0x804;
const ARMCR4_IOCTL_CPUHALT: u32 = 0x20;

// PCIe shared area (pciedev_shared_t) and ring info.
const SHARED_VERSION: u32 = 5;
const SHARED_MAX_RXBUFPOST: u32 = 34;
const SHARED_H2D_MB_DATA: u32 = 40;
const SHARED_D2H_MB_DATA: u32 = 44;
const SHARED_RING_INFO: u32 = 48;
const RINGINFO_RINGMEM: u32 = 0;
const RINGINFO_H2D_W_IDX: u32 = 4;
const RINGINFO_H2D_R_IDX: u32 = 8;
const RINGINFO_D2H_W_IDX: u32 = 12;
const RINGINFO_D2H_R_IDX: u32 = 16;
const RINGINFO_MAX_FLOWRINGS: u32 = 52;
/// Submission rings: the two common ones plus 40 flow rings.
const MAX_SUBMISSION_RINGS: u32 = 42;
const MAX_RXBUFPOST: u32 = 255;

// PCIe2 core: host-to-device doorbells and the device-to-host mailbox
// interrupt (status is write-1-to-clear).
const PCIE2_MAILBOXINT: u32 = 0x48;
const PCIE2_MAILBOXMASK: u32 = 0x4c;
const PCIE2_H2D_MAILBOX_0: u32 = 0x140;
const PCIE2_H2D_MAILBOX_1: u32 = 0x144;
/// Device-to-host doorbell (ring completions) and function 0 mailbox
/// data interrupts.
const MB_INT_D2H_DB: u32 = 0x10000;
const MB_INT_FN0: u32 = 0x100;
const H2D_HOST_D3_INFORM: u32 = 1;
const D2H_DEV_D3_ACK: u32 = 1;

// PCI config registers holding the BAR0 windows.
pub const CFG_BAR0_WINDOW: u32 = 0x80;
pub const CFG_BAR0_WINDOW2: u32 = 0x70;

pub struct Bcm4356 {
    regs: RegFile,
    pub ram: Vec<u8>,
    erom: Vec<u32>,
    /// Address of the shared area once the stand-in firmware is up.
    pub shared: Option<u32>,
    fw: Option<Firmware>,
    /// Host-to-device mailbox writes the firmware has not looked at yet.
    doorbell: bool,
    mailbox_data: bool,
}

impl Default for Bcm4356 {
    fn default() -> Self {
        Self::new()
    }
}

impl Bcm4356 {
    pub fn new() -> Bcm4356 {
        let mut erom = Vec::new();
        for &(id, base) in &CORES {
            // CompIdentA: designer (Broadcom 0x4bf), part number, valid.
            erom.push(0x4bf << 20 | id << 8 | 1);
            // CompIdentB: one slave port and one slave wrapper.
            erom.push(1 << 19 | 1 << 9 | 1);
            // Slave port 0: 4 KiB registers; then its 4 KiB slave wrapper.
            erom.push(base | 5);
            erom.push((base + WRAP_OFFSET) | 2 << 6 | 5);
        }
        erom.push(0xf); // end of table
        let mut regs = RegFile::default();
        for &(_, base) in &CORES {
            // Every core comes out of power-on reset held in reset.
            regs.set(base + WRAP_OFFSET + WRAP_RESETCTRL, 1);
        }
        Bcm4356 {
            regs,
            ram: vec![0; RAM_SIZE as usize],
            erom,
            shared: None,
            fw: None,
            doorbell: false,
            mailbox_data: false,
        }
    }

    /// Backplane read.
    pub fn read(&self, addr: u32) -> u32 {
        if let Some(i) = addr.checked_sub(EROM_BASE).filter(|o| *o < 0x1000) {
            return self.erom.get(i as usize / 4).copied().unwrap_or(0);
        }
        if let Some(o) = self.ram_offset(addr) {
            return u32::from_le_bytes(self.ram[o..o + 4].try_into().unwrap());
        }
        let v = self.regs.get(addr);
        match addr {
            a if a == ENUM_BASE + CC_CHIPID => CHIPID,
            a if a == ENUM_BASE + CC_CAPABILITIES => CC_CAP_PMU,
            a if a == ENUM_BASE + CC_EROMPTR => EROM_BASE,
            a if a == ARM_CR4 + ARMCR4_CAP => ARMCR4_BANKS,
            a if a == ARM_CR4 + ARMCR4_BANKINFO => ARMCR4_BANK_SIZE / 0x2000 - 1,
            a if a & 0xfff == WRAP_RESETSTATUS && a >= ENUM_BASE + WRAP_OFFSET => 0,
            a if a & 0xfff == WRAP_IOSTATUS && a >= ENUM_BASE + WRAP_OFFSET => 0,
            _ => v,
        }
    }

    /// Backplane write.
    pub fn write(&mut self, addr: u32, val: u32) {
        if let Some(o) = self.ram_offset(addr) {
            self.ram[o..o + 4].copy_from_slice(&val.to_le_bytes());
            return;
        }
        match addr {
            a if a == ARM_CR4 + ARMCR4_BANKIDX => return self.regs.set(addr, val % ARMCR4_BANKS),
            a if a == PCIE2 + PCIE2_MAILBOXINT => {
                return self.regs.set(addr, self.regs.get(addr) & !val);
            }
            a if a == PCIE2 + PCIE2_H2D_MAILBOX_0 => self.doorbell = true,
            a if a == PCIE2 + PCIE2_H2D_MAILBOX_1 => self.mailbox_data = true,
            _ => {}
        }
        self.regs.set(addr, val);
        if self.shared.is_none() && self.arm_running() {
            self.boot_firmware();
        }
    }

    /// Let the firmware act on the host's doorbells.
    pub fn service(&mut self, ctx: &mut Ctx) {
        let (Some(fw), Some(shared)) = (self.fw.as_mut(), self.shared) else { return };
        let mut raise = 0;
        if std::mem::take(&mut self.doorbell) {
            let mut tcm = Tcm { ram: &mut self.ram, base: RAM_BASE };
            if fw.doorbell(&mut tcm, ctx) {
                raise |= MB_INT_D2H_DB;
            }
        }
        if std::mem::take(&mut self.mailbox_data) {
            let mut tcm = Tcm { ram: &mut self.ram, base: RAM_BASE };
            let h2d = tcm.r32(tcm.r32(shared + SHARED_H2D_MB_DATA));
            if h2d & H2D_HOST_D3_INFORM != 0 {
                let d2h = tcm.r32(shared + SHARED_D2H_MB_DATA);
                tcm.w32(d2h, D2H_DEV_D3_ACK);
                raise |= MB_INT_FN0;
            }
        }
        let a = PCIE2 + PCIE2_MAILBOXINT;
        self.regs.set(a, self.regs.get(a) | raise);
    }

    /// Let the firmware hand over what the network received.
    pub fn poll_net(&mut self, ctx: &mut Ctx) {
        let Some(fw) = self.fw.as_mut() else { return };
        let mut tcm = Tcm { ram: &mut self.ram, base: RAM_BASE };
        if fw.poll(&mut tcm, ctx) {
            let a = PCIE2 + PCIE2_MAILBOXINT;
            self.regs.set(a, self.regs.get(a) | MB_INT_D2H_DB);
        }
    }

    /// The chip's interrupt to the host.
    pub fn interrupt_line(&self) -> bool {
        self.regs.get(PCIE2 + PCIE2_MAILBOXINT) & self.regs.get(PCIE2 + PCIE2_MAILBOXMASK) != 0
    }

    /// The ARM is out of reset and not halted.
    fn arm_running(&self) -> bool {
        let wrap = ARM_CR4 + WRAP_OFFSET;
        self.regs.get(wrap + WRAP_RESETCTRL) & 1 == 0 && self.regs.get(wrap + WRAP_IOCTRL) & ARMCR4_IOCTL_CPUHALT == 0
    }

    /// Lay out the shared area below the NVRAM and announce it.
    fn boot_firmware(&mut self) {
        let end = RAM_BASE + RAM_SIZE - 4;
        // The host leaves the NVRAM length (in words) and its complement
        // in the last word.
        let token = self.read(end);
        let nvram_words = if token >> 16 == !token & 0xffff { token & 0xffff } else { 0 };
        let shared = (end - nvram_words * 4 - 0x1000) & !0xff;
        let ring_info = shared + 0x80;
        let ringmem = shared + 0x100;
        let (h2d_w, h2d_r, d2h_w, d2h_r) = (shared + 0x200, shared + 0x300, shared + 0x400, shared + 0x440);
        for a in (shared..shared + 0x800).step_by(4) {
            self.write_ram(a, 0);
        }
        self.write_ram(shared, SHARED_VERSION);
        self.write_ram(shared + SHARED_MAX_RXBUFPOST - 2, MAX_RXBUFPOST << 16);
        self.write_ram(shared + SHARED_H2D_MB_DATA, shared + 0x480);
        self.write_ram(shared + SHARED_D2H_MB_DATA, shared + 0x484);
        self.write_ram(shared + SHARED_RING_INFO, ring_info);
        self.write_ram(ring_info + RINGINFO_RINGMEM, ringmem);
        self.write_ram(ring_info + RINGINFO_H2D_W_IDX, h2d_w);
        self.write_ram(ring_info + RINGINFO_H2D_R_IDX, h2d_r);
        self.write_ram(ring_info + RINGINFO_D2H_W_IDX, d2h_w);
        self.write_ram(ring_info + RINGINFO_D2H_R_IDX, d2h_r);
        self.write_ram(ring_info + RINGINFO_MAX_FLOWRINGS, MAX_SUBMISSION_RINGS);
        self.write_ram(end, shared);
        self.shared = Some(shared);
        let mut fw = Firmware::new(Layout { ringmem, h2d_w, h2d_r, d2h_w, d2h_r });
        if let Some(v) = brcm_fw::version_from_image(&self.ram) {
            crate::info!("BCM4356: {}", v.trim_end());
            fw.version = v;
        }
        self.fw = Some(fw);
        crate::info!("BCM4356: firmware stand-in up, shared area at {:#x}", shared);
    }

    fn write_ram(&mut self, addr: u32, val: u32) {
        if let Some(o) = self.ram_offset(addr) {
            self.ram[o..o + 4].copy_from_slice(&val.to_le_bytes());
        }
    }

    fn ram_offset(&self, addr: u32) -> Option<usize> {
        let o = addr.checked_sub(RAM_BASE)?;
        (o + 4 <= RAM_SIZE).then_some(o as usize)
    }

    /// BAR0 access at `off` with the windows from config space.
    pub fn bar0_addr(off: u32, window: u32, window2: u32) -> u32 {
        match off {
            0..0x1000 => window + off,
            0x1000..0x2000 if window2 != 0 => window2 + off - 0x1000,
            0x1000..0x2000 => window + WRAP_OFFSET + off - 0x1000,
            _ => PCIE2 + (off & 0xfff),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_finds_cores_and_ram() {
        let c = Bcm4356::new();
        assert_eq!(c.read(ENUM_BASE) & 0xffff, 0x4356);
        assert_eq!(c.read(ENUM_BASE) >> 28, 1); // AI backplane
        // Walk the EROM like brcmfmac: component, component, slave, wrapper.
        let erom = c.read(ENUM_BASE + CC_EROMPTR);
        let cores: Vec<(u32, u32, u32)> = (0..4)
            .map(|i| {
                let e = |n: u32| c.read(erom + 16 * i + 4 * n);
                (e(0) >> 8 & 0xfff, e(2) & !0xfff, e(3) & !0xfff)
            })
            .collect();
        assert_eq!(cores[2], (0x83e, ARM_CR4, ARM_CR4 + WRAP_OFFSET));
        assert_eq!(c.read(erom + 64), 0xf);
        // TCM size from the ARM's bank registers.
        let mut c = c;
        let banks = c.read(ARM_CR4 + ARMCR4_CAP) & 0xf;
        let size: u32 = (0..banks)
            .map(|i| {
                c.write(ARM_CR4 + ARMCR4_BANKIDX, i);
                ((c.read(ARM_CR4 + ARMCR4_BANKINFO) & 0x7f) + 1) * 8192
            })
            .sum();
        assert_eq!(size, RAM_SIZE);
        c.write(RAM_BASE + 0x10, 0xdead_beef);
        assert_eq!(c.read(RAM_BASE + 0x10), 0xdead_beef);
        assert_eq!(Bcm4356::bar0_addr(0x1004, ARM_CR4, 0), ARM_CR4 + WRAP_OFFSET + 4);
    }

    #[test]
    fn released_arm_posts_the_shared_area() {
        let mut c = Bcm4356::new();
        let wrap = ARM_CR4 + WRAP_OFFSET;
        let end = RAM_BASE + RAM_SIZE - 4;
        // Download: halt, NVRAM token of 0x2b2 words, release.
        c.write(wrap + WRAP_IOCTRL, 0x23);
        c.write(wrap + WRAP_RESETCTRL, 0);
        c.write(end, !0x2b2u32 << 16 | 0x2b2);
        assert_eq!(c.shared, None);
        c.write(wrap + WRAP_RESETCTRL, 1);
        c.write(wrap + WRAP_IOCTRL, 0x3);
        c.write(wrap + WRAP_RESETCTRL, 0);
        let shared = c.read(end);
        assert_eq!(c.shared, Some(shared));
        assert!(shared < end - 0x2b2 * 4 && shared >= RAM_BASE);
        assert_eq!(c.read(shared) & 0xff, SHARED_VERSION);
        let ring_info = c.read(shared + SHARED_RING_INFO);
        assert_ne!(c.read(ring_info + RINGINFO_RINGMEM), 0);
    }
}
