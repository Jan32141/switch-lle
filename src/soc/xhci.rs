//! XUSB host controller (xHCI) at 0x70090000, with a USB network adapter
//! on one of its ports (SL_USB_LAN=1).
//!
//! Three windows, as on the device side (`xudc`):
//!
//! * 0x0000..0x8000: the xHCI registers (capability, operational, runtime,
//!   doorbells),
//! * 0x8000..0x9000: FPCI configuration space, including the window onto
//!   the controller's internal bus (CSB) through which the driver loads and
//!   starts the controller's Falcon firmware, and the firmware mailbox,
//! * 0x9000..0xa000: IPFS.
//!
//! The firmware is not run: loading it completes at once, the Falcon
//! reports running, mailbox messages are acknowledged, and the xHCI itself
//! is modelled directly (command ring, event ring, slot and endpoint
//! contexts, control/bulk/interrupt transfer rings, port reset).
//!
//! The adapter is an ASIX AX88179 (0b95:1790), the USB gigabit Ethernet
//! chip the console supports, attached at high speed; its frames go to the
//! same small router as the Wi-Fi's (`wifi_net`).
//!
//! SL_XHCI_LOG=1 logs register accesses, commands and transfers.

use super::wifi_net::Net;
use super::{Ctx, Mmio, RegFile};
use std::collections::VecDeque;

pub const XHCI_BASE: u64 = 0x7009_0000;
pub const XHCI_END: u64 = 0x7009_a000;
/// GIC SPIs: the host controller and the firmware mailbox.
pub const XHCI_IRQ: usize = 39;
pub const XHCI_MBOX_IRQ: usize = 40;
/// MC_SMMU_XUSB_HOST_ASID: the SMMU client register for its DMA.
pub const MC_SMMU_XUSB_HOST_ASID: u32 = 0x288;

const FPCI: u32 = 0x8000;
const IPFS: u32 = 0x9000;

// ---- capability registers -------------------------------------------
const CAPLENGTH: u32 = 0x80;
const HCIVERSION: u32 = 0x0100;
const MAX_SLOTS: u32 = 32;
const MAX_INTRS: u32 = 1;
/// Ports 1-4 are USB 3, 5-8 USB 2.
const NUM_PORTS: usize = 8;
const FIRST_USB2_PORT: usize = 5;
const RTSOFF: u32 = 0x2000;
const DBOFF: u32 = 0x3000;
/// Extended capabilities (supported protocols), in dwords from BAR 0.
const XECP: u32 = 0x1000;

// ---- operational registers (offsets from CAPLENGTH) ------------------
const USBCMD: u32 = 0x00;
const USBSTS: u32 = 0x04;
const PAGESIZE: u32 = 0x08;
const CRCR_LO: u32 = 0x18;
const CRCR_HI: u32 = 0x1c;
const DCBAAP_LO: u32 = 0x30;
const DCBAAP_HI: u32 = 0x34;
const PORTSC0: u32 = 0x400;

const CMD_RS: u32 = 1 << 0;
const CMD_HCRST: u32 = 1 << 1;
const CMD_INTE: u32 = 1 << 2;
const STS_HCH: u32 = 1 << 0;
const STS_EINT: u32 = 1 << 3;
const STS_PCD: u32 = 1 << 4;
const STS_CNR: u32 = 1 << 11;

const PORT_CCS: u32 = 1 << 0;
const PORT_PED: u32 = 1 << 1;
const PORT_PR: u32 = 1 << 4;
const PORT_PLS_MASK: u32 = 0xf << 5;
const PORT_PP: u32 = 1 << 9;
const PORT_SPEED_SHIFT: u32 = 10;
const PORT_LWS: u32 = 1 << 16;
const PORT_CSC: u32 = 1 << 17;
const PORT_PRC: u32 = 1 << 21;
/// Write-1-to-clear change bits (CSC, PEC, WRC, OCC, PRC, PLC, CEC).
const PORT_CHANGES: u32 = 0x7f << 17;
const SPEED_HIGH: u32 = 3;
const SPEED_SUPER: u32 = 4;

// ---- runtime registers (interrupter 0) -------------------------------
const IMAN: u32 = 0x20;
const IMOD: u32 = 0x24;
const ERSTSZ: u32 = 0x28;
const ERSTBA_LO: u32 = 0x30;
const ERSTBA_HI: u32 = 0x34;
const ERDP_LO: u32 = 0x38;
const ERDP_HI: u32 = 0x3c;
const IMAN_IP: u32 = 1 << 0;
const IMAN_IE: u32 = 1 << 1;
const ERDP_EHB: u32 = 1 << 3;

// ---- TRBs ------------------------------------------------------------
const TRB_NORMAL: u32 = 1;
const TRB_SETUP: u32 = 2;
const TRB_DATA: u32 = 3;
const TRB_STATUS: u32 = 4;
const TRB_LINK: u32 = 6;
const TRB_EVENT_DATA: u32 = 7;
const TRB_NOOP: u32 = 8;
const TRB_ENABLE_SLOT: u32 = 9;
const TRB_DISABLE_SLOT: u32 = 10;
const TRB_ADDRESS_DEVICE: u32 = 11;
const TRB_CONFIGURE_EP: u32 = 12;
const TRB_EVALUATE_CTX: u32 = 13;
const TRB_RESET_EP: u32 = 14;
const TRB_STOP_EP: u32 = 15;
const TRB_SET_TR_DEQ: u32 = 16;
const TRB_RESET_DEVICE: u32 = 17;
const TRB_NOOP_CMD: u32 = 23;
const TRB_TRANSFER_EVENT: u32 = 32;
const TRB_CMD_COMPLETION: u32 = 33;
const TRB_PORT_STATUS: u32 = 34;

const CC_SUCCESS: u32 = 1;
const CC_STALL: u32 = 6;
const CC_TRB_ERROR: u32 = 5;
const CC_SLOTS_EXHAUSTED: u32 = 9;
const CC_SHORT_PACKET: u32 = 13;

const T_CYCLE: u32 = 1 << 0;
const T_TC: u32 = 1 << 1;
const T_ISP: u32 = 1 << 2;
const T_CH: u32 = 1 << 4;
const T_IOC: u32 = 1 << 5;
const T_IDT: u32 = 1 << 6;
#[cfg_attr(not(test), allow(dead_code))]
const T_DIR_IN: u32 = 1 << 16;

// ---- FPCI / CSB ------------------------------------------------------
/// FPCI configuration: IDs (NVIDIA, T210 XUSB host).
const CFG_0_IDS: u32 = 0x0fac_10de;
/// XUSB_CFG_ARU_MBOX_{CMD,DATA_IN,DATA_OUT,OWNER}.
const MBOX_CMD: u32 = 0xe4;
const MBOX_DATA_IN: u32 = 0xe8;
const MBOX_DATA_OUT: u32 = 0xec;
const MBOX_OWNER: u32 = 0xf0;
const MBOX_DEST_FALC: u32 = 1 << 27;
const MBOX_DEST_SMI: u32 = 1 << 28;
const MBOX_INT_EN: u32 = 1 << 31;
/// Mailbox message types: acknowledge, negative acknowledge.
/// XUSB_CFG_ARU_SMI_INTR: the mailbox interrupt's status; bit 3 is set
/// while the firmware's message waits, written back (1 clears) to
/// acknowledge, which drops the interrupt line. Bit 1: firmware hang.
const ARU_SMI_INTR: u32 = 0x428;
const SMI_INTR_EN: u32 = 1 << 3;
const MBOX_ACK: u32 = 128;
const MBOX_NAK: u32 = 129;
/// XUSB_CFG_ARU_C11_CSBRANGE (page) and the CSB window.
const CSBRANGE: u32 = 0x41c;
const CSB_WINDOW: u32 = 0x800;
/// CSB registers.
const FALC_CPUCTL: u32 = 0x100;
const CPUCTL_STARTCPU: u32 = 1 << 1;
const CPUCTL_HALTED: u32 = 1 << 4;
const L2IMEMOP_TRIG: u32 = 0x10_1a14;
const L2IMEMOP_RESULT: u32 = 0x10_1a18;
const L2IMEMOP_VLD: u32 = 1 << 31;

/// A USB device behind a root port.
pub trait UsbDevice: Send {
    /// A control transfer: the reply (IN) or empty (OUT); Err = stall.
    fn control(&mut self, setup: [u8; 8], data_out: &[u8]) -> Result<Vec<u8>, ()>;
    /// Data the host sent on OUT endpoint `ep`.
    fn bulk_out(&mut self, ep: u8, data: &[u8]);
    /// Data for IN endpoint `ep` (at most `max` bytes), if there is any.
    fn bulk_in(&mut self, ep: u8, max: usize) -> Option<Vec<u8>>;
    /// Time passes (network replies arrive).
    fn poll(&mut self) {}
}

#[derive(Clone, Copy, Default)]
struct Ring {
    deq: u64,
    cycle: bool,
}

#[derive(Default, Clone)]
struct Slot {
    port: usize,
    /// Transfer rings by device context index (1 = EP0).
    rings: [Option<Ring>; 32],
    /// An IN transfer waiting for data, per endpoint.
    waiting: [bool; 32],
}

pub struct Xhci {
    regs: RegFile,
    fpci: RegFile,
    ipfs: RegFile,
    csb: std::collections::HashMap<u32, u32>,
    log: bool,
    cmd_ring: Ring,
    /// Event ring: segment table index, enqueue pointer, cycle state, and
    /// slots left in the current segment.
    ev_seg: usize,
    ev_enq: u64,
    ev_cycle: bool,
    ev_left: u32,
    ports: [u32; NUM_PORTS],
    /// The device on each port.
    devices: Vec<Option<Box<dyn UsbDevice>>>,
    slots: Vec<Option<Slot>>,
    /// The firmware mailbox interrupt.
    mbox_irq: bool,
    /// Context size the driver uses (32 as HCCPARAMS1 says, or 64 bytes:
    /// seen in the first Address Device's input context).
    cs: u64,
}

impl Xhci {
    pub fn new() -> Xhci {
        let mut x = Xhci {
            regs: RegFile::default(),
            fpci: RegFile::default(),
            ipfs: RegFile::default(),
            csb: Default::default(),
            log: crate::log::flag("SL_XHCI_LOG", false),
            cmd_ring: Ring::default(),
            ev_seg: 0,
            ev_enq: 0,
            ev_cycle: true,
            ev_left: 0,
            ports: [PORT_PP; NUM_PORTS],
            devices: (0..NUM_PORTS).map(|_| None).collect(),
            slots: (0..=MAX_SLOTS).map(|_| None).collect(),
            mbox_irq: false,
            cs: 32,
        };
        x.reset();
        x
    }

    /// Plug `dev` into root port `port` (1-based).
    pub fn attach(&mut self, port: usize, dev: Box<dyn UsbDevice>) {
        self.devices[port - 1] = Some(dev);
        self.ports[port - 1] |= PORT_CCS | PORT_CSC;
        crate::info!("xHCI: USB device attached to port {}", port);
    }

    fn reset(&mut self) {
        let op = |r: u32| CAPLENGTH + r;
        self.regs = RegFile::default();
        self.regs.set(op(USBSTS), STS_HCH);
        self.regs.set(op(PAGESIZE), 1);
        self.cmd_ring = Ring::default();
        self.slots.iter_mut().for_each(|s| *s = None);
        self.ev_seg = 0;
        self.ev_enq = 0;
        self.ev_cycle = true;
        self.ev_left = 0;
        for (i, p) in self.ports.iter_mut().enumerate() {
            *p = PORT_PP | if self.devices[i].is_some() { PORT_CCS | PORT_CSC } else { 0 };
        }
    }

    /// The controller's interrupt line.
    pub fn interrupt_line(&self) -> bool {
        self.regs.get(RTSOFF + IMAN) & (IMAN_IP | IMAN_IE) == IMAN_IP | IMAN_IE && self.regs.get(CAPLENGTH + USBCMD) & CMD_INTE != 0
    }

    pub fn mbox_interrupt_line(&self) -> bool {
        self.mbox_irq
    }

    fn running(&self) -> bool {
        self.regs.get(CAPLENGTH + USBCMD) & CMD_RS != 0
    }

    /// Time passes: devices produce data, waiting IN transfers complete.
    pub fn poll(&mut self, ctx: &mut Ctx) {
        for d in self.devices.iter_mut().flatten() {
            d.poll();
        }
        if !self.running() {
            return;
        }
        for s in 1..self.slots.len() {
            for ep in 2..32 {
                if self.slots[s].as_ref().is_some_and(|sl| sl.waiting[ep]) {
                    self.run_ring(ctx, s, ep);
                }
            }
        }
    }

    // ---- capability registers ----

    fn cap_read(&self, off: u32) -> u32 {
        match off {
            0x00 => HCIVERSION << 16 | CAPLENGTH,
            0x04 => (NUM_PORTS as u32) << 24 | MAX_INTRS << 8 | MAX_SLOTS,
            // HCSPARAMS2: ERST max 2^4; HCSPARAMS3: no latencies.
            0x08 => 4 << 4,
            0x0c => 0,
            // HCCPARAMS1: 64-bit, 32-byte contexts, xECP.
            0x10 => (XECP / 4) << 16 | 1,
            0x14 => DBOFF,
            0x18 => RTSOFF,
            0x1c => 0,
            _ => 0,
        }
    }

    /// Extended capabilities: supported protocol USB 3.0 (ports 1-4) and
    /// USB 2.0 (ports 5-8).
    fn xecp_read(&self, off: u32) -> u32 {
        let o = off - XECP;
        let (base, major, first, count, next) = if o < 0x10 { (0, 3u32, 1u32, 4u32, 4u32) } else { (0x10, 2, FIRST_USB2_PORT as u32, 4, 0) };
        match o - base {
            0x0 => major << 24 | next << 8 | 2,
            0x4 => u32::from_le_bytes(*b"USB "),
            0x8 => count << 8 | first,
            _ => 0,
        }
    }

    // ---- event ring ----

    fn erst_entry(&self, ctx: &mut Ctx, i: usize) -> (u64, u32) {
        let base = (self.regs.get(RTSOFF + ERSTBA_LO) as u64 & !0x3f) | (self.regs.get(RTSOFF + ERSTBA_HI) as u64) << 32;
        let mut e = [0u8; 16];
        ctx.dma_read(base + 16 * i as u64, &mut e);
        (u64::from_le_bytes(e[0..8].try_into().unwrap()) & !0x3f, u32::from_le_bytes(e[8..12].try_into().unwrap()) & 0xffff)
    }

    fn post_event(&mut self, ctx: &mut Ctx, mut trb: [u32; 4]) {
        let segs = (self.regs.get(RTSOFF + ERSTSZ) & 0xffff).max(1) as usize;
        if self.ev_left == 0 {
            if self.ev_enq != 0 {
                self.ev_seg += 1;
                if self.ev_seg >= segs {
                    self.ev_seg = 0;
                    self.ev_cycle = !self.ev_cycle;
                }
            }
            let (base, size) = self.erst_entry(ctx, self.ev_seg);
            self.ev_enq = base;
            self.ev_left = size;
            if base == 0 || size == 0 {
                return;
            }
        }
        trb[3] = (trb[3] & !T_CYCLE) | self.ev_cycle as u32;
        let mut b = [0u8; 16];
        for (i, w) in trb.iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        ctx.dma_write(self.ev_enq, &b);
        if self.log {
            crate::info!("xHCI: event {:08x?} at {:#x}", trb, self.ev_enq);
        }
        self.ev_enq += 16;
        self.ev_left -= 1;
        let iman = self.regs.get(RTSOFF + IMAN) | IMAN_IP;
        self.regs.set(RTSOFF + IMAN, iman);
        let sts = self.regs.get(CAPLENGTH + USBSTS) | STS_EINT;
        self.regs.set(CAPLENGTH + USBSTS, sts);
        let erdp = self.regs.get(RTSOFF + ERDP_LO) | ERDP_EHB;
        self.regs.set(RTSOFF + ERDP_LO, erdp);
    }

    fn port_event(&mut self, ctx: &mut Ctx, port: usize) {
        let sts = self.regs.get(CAPLENGTH + USBSTS) | STS_PCD;
        self.regs.set(CAPLENGTH + USBSTS, sts);
        self.post_event(ctx, [(port as u32) << 24, 0, CC_SUCCESS << 24, TRB_PORT_STATUS << 10]);
    }

    // ---- command ring ----

    fn read_trb(ctx: &mut Ctx, addr: u64) -> [u32; 4] {
        let mut b = [0u8; 16];
        ctx.dma_read(addr, &mut b);
        std::array::from_fn(|i| u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap()))
    }

    fn run_commands(&mut self, ctx: &mut Ctx) {
        for _ in 0..256 {
            let at = self.cmd_ring.deq;
            let t = Self::read_trb(ctx, at);
            if (t[3] & T_CYCLE != 0) != self.cmd_ring.cycle {
                break;
            }
            let ty = (t[3] >> 10) & 0x3f;
            if ty == TRB_LINK {
                self.cmd_ring.deq = (t[0] as u64 | (t[1] as u64) << 32) & !0xf;
                if t[3] & T_TC != 0 {
                    self.cmd_ring.cycle = !self.cmd_ring.cycle;
                }
                continue;
            }
            self.cmd_ring.deq += 16;
            let slot_id = (t[3] >> 24) as usize;
            let (code, slot) = self.command(ctx, ty, &t, slot_id);
            if self.log {
                crate::info!("xHCI: command {} slot {} -> code {}", ty, slot_id, code);
            }
            self.post_event(ctx, [at as u32, (at >> 32) as u32, code << 24, TRB_CMD_COMPLETION << 10 | (slot as u32) << 24]);
        }
    }

    fn dcbaa_entry(&self, ctx: &mut Ctx, slot: usize) -> u64 {
        let base = (self.regs.get(CAPLENGTH + DCBAAP_LO) as u64 & !0x3f) | (self.regs.get(CAPLENGTH + DCBAAP_HI) as u64) << 32;
        let mut b = [0u8; 8];
        ctx.dma_read(base + 8 * slot as u64, &mut b);
        u64::from_le_bytes(b) & !0x3f
    }

    fn rd32(ctx: &mut Ctx, a: u64) -> u32 {
        let mut b = [0u8; 4];
        ctx.dma_read(a, &mut b);
        u32::from_le_bytes(b)
    }

    fn wr32(ctx: &mut Ctx, a: u64, v: u32) {
        ctx.dma_write(a, &v.to_le_bytes());
    }

    /// Execute a command: (completion code, slot id for the event).
    fn command(&mut self, ctx: &mut Ctx, ty: u32, t: &[u32; 4], slot_id: usize) -> (u32, usize) {
        let ptr = (t[0] as u64 | (t[1] as u64) << 32) & !0xf;
        let ok = |s| (CC_SUCCESS, s);
        match ty {
            TRB_ENABLE_SLOT => match (1..self.slots.len()).find(|&i| self.slots[i].is_none()) {
                Some(i) => {
                    self.slots[i] = Some(Slot::default());
                    ok(i)
                }
                None => (CC_SLOTS_EXHAUSTED, 0),
            },
            TRB_DISABLE_SLOT => {
                if let Some(s) = self.slots.get_mut(slot_id) {
                    *s = None;
                }
                ok(slot_id)
            }
            TRB_ADDRESS_DEVICE | TRB_CONFIGURE_EP | TRB_EVALUATE_CTX => {
                if self.slots.get(slot_id).is_none_or(|s| s.is_none()) {
                    return (CC_TRB_ERROR, slot_id);
                }
                let out = self.dcbaa_entry(ctx, slot_id);
                // Input context: control (drop, add), slot, endpoints.
                let drop = Self::rd32(ctx, ptr);
                let add = Self::rd32(ctx, ptr + 4);
                let deconfigure = ty == TRB_CONFIGURE_EP && t[3] & (1 << 9) != 0;
                if ty == TRB_ADDRESS_DEVICE {
                    // A driver using 64-byte contexts leaves the rest of the
                    // input control context zero and puts the slot context
                    // (with its root port) at +64.
                    let mut gap = [0u8; 32];
                    ctx.dma_read(ptr + 32, &mut gap);
                    let mut sc64 = [0u8; 32];
                    ctx.dma_read(ptr + 64, &mut sc64);
                    let cs = if gap.iter().all(|&b| b == 0) && (1..=NUM_PORTS as u8).contains(&sc64[6]) { 64 } else { 32 };
                    if cs != self.cs {
                        crate::info!("xHCI: the driver uses {}-byte contexts", cs);
                        self.cs = cs;
                    }
                }
                let cs = self.cs;
                let slot = self.slots[slot_id].as_mut().unwrap();
                if ty == TRB_ADDRESS_DEVICE || add & 1 != 0 {
                    let mut sc = [0u8; 32];
                    ctx.dma_read(ptr + cs, &mut sc);
                    if ty == TRB_ADDRESS_DEVICE {
                        slot.port = sc[6] as usize;
                    }
                    if out != 0 {
                        ctx.dma_write(out, &sc);
                    }
                }
                for dci in 1..32usize {
                    let dropped = deconfigure && dci >= 2 || drop >> dci & 1 != 0;
                    if dropped && ty == TRB_CONFIGURE_EP {
                        slot.rings[dci] = None;
                        slot.waiting[dci] = false;
                        if out != 0 {
                            ctx.dma_write(out + cs * dci as u64, &[0u8; 32]);
                        }
                    }
                    let added = add >> dci & 1 != 0 || ty == TRB_ADDRESS_DEVICE && dci == 1;
                    if !added || deconfigure {
                        continue;
                    }
                    let mut ec = [0u8; 32];
                    ctx.dma_read(ptr + cs + cs * dci as u64, &mut ec);
                    if ty != TRB_EVALUATE_CTX {
                        let lo = u64::from_le_bytes(ec[8..16].try_into().unwrap());
                        slot.rings[dci] = Some(Ring { deq: lo & !0xf, cycle: lo & 1 != 0 });
                        slot.waiting[dci] = false;
                        // Endpoint state: running.
                        ec[0] = (ec[0] & !7) | 1;
                    }
                    if out != 0 {
                        ctx.dma_write(out + cs * dci as u64, &ec);
                    }
                }
                if out != 0 {
                    // Slot state and address.
                    let w3 = Self::rd32(ctx, out + 12) & !0xf800_00ff;
                    let state = match ty {
                        TRB_ADDRESS_DEVICE => 2,
                        TRB_CONFIGURE_EP if deconfigure => 2,
                        TRB_CONFIGURE_EP => 3,
                        _ => Self::rd32(ctx, out + 12) >> 27,
                    };
                    Self::wr32(ctx, out + 12, w3 | state << 27 | slot_id as u32);
                }
                if ty == TRB_ADDRESS_DEVICE && t[3] & (1 << 9) == 0 {
                    // The SET_ADDRESS the controller sends itself.
                    let port = slot.port;
                    if let Some(Some(d)) = port.checked_sub(1).and_then(|p| self.devices.get_mut(p)) {
                        let _ = d.control([0, 5, slot_id as u8, 0, 0, 0, 0, 0], &[]);
                    }
                }
                ok(slot_id)
            }
            TRB_RESET_EP | TRB_STOP_EP => {
                let dci = ((t[3] >> 16) & 0x1f) as usize;
                if let Some(Some(s)) = self.slots.get_mut(slot_id) {
                    s.waiting[dci] = false;
                }
                // Endpoint state: stopped.
                let out = self.dcbaa_entry(ctx, slot_id);
                if out != 0 {
                    let a = out + self.cs * dci as u64;
                    let v = (Self::rd32(ctx, a) & !7) | 3;
                    Self::wr32(ctx, a, v);
                }
                ok(slot_id)
            }
            TRB_SET_TR_DEQ => {
                let dci = ((t[3] >> 16) & 0x1f) as usize;
                let raw = t[0] as u64 | (t[1] as u64) << 32;
                if let Some(Some(s)) = self.slots.get_mut(slot_id) {
                    s.rings[dci] = Some(Ring { deq: raw & !0xf, cycle: raw & 1 != 0 });
                    s.waiting[dci] = false;
                }
                let out = self.dcbaa_entry(ctx, slot_id);
                if out != 0 {
                    let a = out + self.cs * dci as u64;
                    ctx.dma_write(a + 8, &raw.to_le_bytes());
                }
                ok(slot_id)
            }
            TRB_RESET_DEVICE => {
                if let Some(Some(s)) = self.slots.get_mut(slot_id) {
                    let port = s.port;
                    *s = Slot { port, ..Default::default() };
                }
                ok(slot_id)
            }
            TRB_NOOP_CMD => ok(0),
            _ => (CC_TRB_ERROR, slot_id),
        }
    }

    // ---- transfer rings ----

    fn device_for(&mut self, slot: usize) -> Option<&mut Box<dyn UsbDevice>> {
        let port = self.slots.get(slot)?.as_ref()?.port;
        self.devices.get_mut(port.checked_sub(1)?)?.as_mut()
    }

    fn transfer_event(&mut self, ctx: &mut Ctx, trb_addr: u64, residual: u32, code: u32, slot: usize, dci: usize, event_data: bool) {
        self.post_event(
            ctx,
            [
                trb_addr as u32,
                (trb_addr >> 32) as u32,
                residual & 0xff_ffff | code << 24,
                TRB_TRANSFER_EVENT << 10 | (dci as u32) << 16 | (slot as u32) << 24 | if event_data { 1 << 2 } else { 0 },
            ],
        );
    }

    /// Process endpoint `dci` of `slot`: walk its transfer descriptors.
    fn run_ring(&mut self, ctx: &mut Ctx, slot: usize, dci: usize) {
        if dci == 1 {
            return self.run_control(ctx, slot);
        }
        for _ in 0..64 {
            let Some(Some(sl)) = self.slots.get_mut(slot) else { return };
            let Some(mut ring) = sl.rings[dci] else { return };
            // Gather one TD (chained TRBs).
            let mut trbs: Vec<(u64, [u32; 4])> = Vec::new();
            let mut at = ring.deq;
            let mut cycle = ring.cycle;
            loop {
                let t = Self::read_trb(ctx, at);
                if (t[3] & T_CYCLE != 0) != cycle {
                    break;
                }
                let ty = (t[3] >> 10) & 0x3f;
                if ty == TRB_LINK {
                    at = (t[0] as u64 | (t[1] as u64) << 32) & !0xf;
                    if t[3] & T_TC != 0 {
                        cycle = !cycle;
                    }
                    continue;
                }
                trbs.push((at, t));
                at += 16;
                if t[3] & T_CH == 0 {
                    break;
                }
            }
            if trbs.is_empty() || trbs.last().unwrap().1[3] & T_CH != 0 {
                // Nothing queued, or a TD the driver is still writing.
                self.slots[slot].as_mut().unwrap().waiting[dci] = false;
                return;
            }
            let total: usize = trbs.iter().filter(|(_, t)| (t[3] >> 10) & 0x3f == TRB_NORMAL).map(|(_, t)| (t[2] & 0x1ffff) as usize).sum();
            let ep_num = (dci / 2) as u8;
            let dir_in = dci % 2 == 1;
            let data: Vec<u8> = if dir_in {
                let dev = self.device_for(slot);
                match dev.and_then(|d| d.bulk_in(ep_num, total)) {
                    Some(d) => d,
                    None => {
                        // Wait for data (polled).
                        self.slots[slot].as_mut().unwrap().waiting[dci] = true;
                        return;
                    }
                }
            } else {
                let mut buf = Vec::with_capacity(total);
                for (_, t) in &trbs {
                    if (t[3] >> 10) & 0x3f != TRB_NORMAL {
                        continue;
                    }
                    let len = (t[2] & 0x1ffff) as usize;
                    if t[3] & T_IDT != 0 {
                        buf.extend_from_slice(&[t[0].to_le_bytes(), t[1].to_le_bytes()].concat()[..len.min(8)]);
                    } else {
                        let mut b = vec![0u8; len];
                        ctx.dma_read(t[0] as u64 | (t[1] as u64) << 32, &mut b);
                        buf.extend_from_slice(&b);
                    }
                }
                if let Some(d) = self.device_for(slot) {
                    d.bulk_out(ep_num, &buf);
                }
                buf
            };
            if self.log {
                crate::info!("xHCI: slot {} ep {:#04x} {} bytes", slot, ep_num | if dir_in { 0x80 } else { 0 }, data.len());
            }
            // Complete the TD: copy IN data, post events.
            let mut done = 0usize;
            let short = dir_in && data.len() < total;
            let mut short_reported = false;
            let mut transferred = 0u32;
            for (addr, t) in &trbs {
                let ty = (t[3] >> 10) & 0x3f;
                if ty == TRB_EVENT_DATA {
                    if t[3] & T_IOC != 0 {
                        let param = t[0] as u64 | (t[1] as u64) << 32;
                        let code = if short { CC_SHORT_PACKET } else { CC_SUCCESS };
                        self.transfer_event(ctx, param, transferred, code, slot, dci, true);
                    }
                    continue;
                }
                if ty != TRB_NORMAL {
                    continue;
                }
                let len = (t[2] & 0x1ffff) as usize;
                let n = if dir_in { data.len().saturating_sub(done).min(len) } else { len };
                if dir_in && n > 0 {
                    ctx.dma_write(t[0] as u64 | (t[1] as u64) << 32, &data[done..done + n]);
                }
                done += n;
                transferred += n as u32;
                let residual = (len - n) as u32;
                let is_short = residual > 0;
                if is_short && t[3] & T_ISP != 0 && !short_reported {
                    short_reported = true;
                    self.transfer_event(ctx, *addr, residual, CC_SHORT_PACKET, slot, dci, false);
                } else if t[3] & T_IOC != 0 {
                    let code = if short { CC_SHORT_PACKET } else { CC_SUCCESS };
                    self.transfer_event(ctx, *addr, residual, code, slot, dci, false);
                }
            }
            ring.deq = at;
            ring.cycle = cycle;
            let sl = self.slots[slot].as_mut().unwrap();
            sl.rings[dci] = Some(ring);
            sl.waiting[dci] = false;
        }
    }

    /// EP0: setup, optional data, status stages.
    fn run_control(&mut self, ctx: &mut Ctx, slot: usize) {
        for _ in 0..16 {
            let Some(Some(sl)) = self.slots.get(slot) else { return };
            let Some(mut ring) = sl.rings[1] else { return };
            let mut trbs: Vec<(u64, [u32; 4])> = Vec::new();
            let mut at = ring.deq;
            let mut cycle = ring.cycle;
            // A control TD runs from a setup TRB through the status TRB.
            loop {
                let t = Self::read_trb(ctx, at);
                if (t[3] & T_CYCLE != 0) != cycle {
                    break;
                }
                let ty = (t[3] >> 10) & 0x3f;
                if ty == TRB_LINK {
                    at = (t[0] as u64 | (t[1] as u64) << 32) & !0xf;
                    if t[3] & T_TC != 0 {
                        cycle = !cycle;
                    }
                    continue;
                }
                trbs.push((at, t));
                at += 16;
                if ty == TRB_STATUS || ty == TRB_NOOP && trbs.len() == 1 {
                    break;
                }
            }
            let complete = trbs.last().is_some_and(|(_, t)| matches!((t[3] >> 10) & 0x3f, TRB_STATUS | TRB_NOOP));
            if !complete {
                if self.log {
                    let t = Self::read_trb(ctx, ring.deq);
                    crate::info!(
                        "xHCI: slot {} EP0: no complete request at {:#x} (cycle {}, {} TRBs, first {:08x?})",
                        slot,
                        ring.deq,
                        ring.cycle as u8,
                        trbs.len(),
                        t
                    );
                }
                return;
            }
            let first = trbs[0].1;
            if (first[3] >> 10) & 0x3f != TRB_SETUP {
                // A no-op TD: complete it.
                if first[3] & T_IOC != 0 {
                    self.transfer_event(ctx, trbs[0].0, 0, CC_SUCCESS, slot, 1, false);
                }
                ring.deq = at;
                ring.cycle = cycle;
                self.slots[slot].as_mut().unwrap().rings[1] = Some(ring);
                continue;
            }
            let mut setup = [0u8; 8];
            setup[0..4].copy_from_slice(&first[0].to_le_bytes());
            setup[4..8].copy_from_slice(&first[1].to_le_bytes());
            let w_length = u16::from_le_bytes([setup[6], setup[7]]) as usize;
            let dir_in = setup[0] & 0x80 != 0;
            // OUT data from the data stage(s).
            let mut out = Vec::new();
            if !dir_in {
                for (_, t) in trbs.iter().filter(|(_, t)| matches!((t[3] >> 10) & 0x3f, TRB_DATA | TRB_NORMAL)) {
                    let len = (t[2] & 0x1ffff) as usize;
                    let mut b = vec![0u8; len];
                    if t[3] & T_IDT != 0 {
                        b.copy_from_slice(&[t[0].to_le_bytes(), t[1].to_le_bytes()].concat()[..len.min(8)]);
                    } else {
                        ctx.dma_read(t[0] as u64 | (t[1] as u64) << 32, &mut b);
                    }
                    out.extend_from_slice(&b);
                }
            }
            let reply = match self.device_for(slot) {
                Some(d) => d.control(setup, &out),
                None => Err(()),
            };
            if self.log {
                crate::info!("xHCI: slot {} control {:02x?} -> {:?}", slot, setup, reply.as_ref().map(|r| r.len()));
            }
            let mut stalled = reply.is_err();
            let data = reply.unwrap_or_default();
            let data = &data[..data.len().min(w_length)];
            let mut done = 0usize;
            for (addr, t) in &trbs {
                let ty = (t[3] >> 10) & 0x3f;
                match ty {
                    TRB_SETUP => {
                        if t[3] & T_IOC != 0 {
                            self.transfer_event(ctx, *addr, 0, CC_SUCCESS, slot, 1, false);
                        }
                    }
                    TRB_DATA | TRB_NORMAL => {
                        let len = (t[2] & 0x1ffff) as usize;
                        if stalled {
                            self.transfer_event(ctx, *addr, len as u32, CC_STALL, slot, 1, false);
                            break;
                        }
                        let n = if dir_in { data.len().saturating_sub(done).min(len) } else { len };
                        if dir_in && n > 0 {
                            ctx.dma_write(t[0] as u64 | (t[1] as u64) << 32, &data[done..done + n]);
                        }
                        done += n;
                        let residual = (len - n) as u32;
                        if residual > 0 && t[3] & T_ISP != 0 {
                            self.transfer_event(ctx, *addr, residual, CC_SHORT_PACKET, slot, 1, false);
                        } else if t[3] & T_IOC != 0 {
                            self.transfer_event(ctx, *addr, residual, CC_SUCCESS, slot, 1, false);
                        }
                    }
                    TRB_EVENT_DATA => {
                        if t[3] & T_IOC != 0 && !stalled {
                            let param = t[0] as u64 | (t[1] as u64) << 32;
                            self.transfer_event(ctx, param, done as u32, CC_SUCCESS, slot, 1, true);
                        }
                    }
                    TRB_STATUS => {
                        if stalled {
                            // A stall without a data stage ends here.
                            self.transfer_event(ctx, *addr, 0, CC_STALL, slot, 1, false);
                            stalled = false;
                        } else if t[3] & T_IOC != 0 {
                            self.transfer_event(ctx, *addr, 0, CC_SUCCESS, slot, 1, false);
                        }
                    }
                    _ => {}
                }
            }
            let _ = stalled;
            ring.deq = at;
            ring.cycle = cycle;
            self.slots[slot].as_mut().unwrap().rings[1] = Some(ring);
        }
    }

    // ---- register writes ----

    fn op_write(&mut self, ctx: &mut Ctx, off: u32, val: u32) {
        let r = CAPLENGTH + off;
        match off {
            USBCMD => {
                if val & CMD_HCRST != 0 {
                    self.reset();
                    if self.log {
                        crate::info!("xHCI: controller reset");
                    }
                    return;
                }
                let was = self.running();
                self.regs.set(r, val);
                let sts = self.regs.get(CAPLENGTH + USBSTS);
                if val & CMD_RS != 0 {
                    self.regs.set(CAPLENGTH + USBSTS, sts & !STS_HCH);
                    if !was {
                        // Connected ports report themselves.
                        for p in 0..NUM_PORTS {
                            if self.ports[p] & PORT_CSC != 0 {
                                self.port_event(ctx, p + 1);
                            }
                        }
                    }
                } else {
                    self.regs.set(CAPLENGTH + USBSTS, sts | STS_HCH);
                }
            }
            USBSTS => {
                let v = self.regs.get(r) & !(val & (STS_EINT | STS_PCD | (1 << 2) | (1 << 10)));
                self.regs.set(r, v);
            }
            CRCR_LO => {
                self.regs.set(r, val);
                let hi = self.regs.get(CAPLENGTH + CRCR_HI) as u64;
                self.cmd_ring = Ring { deq: (val as u64 & !0x3f) | hi << 32, cycle: val & 1 != 0 };
            }
            CRCR_HI => {
                self.regs.set(r, val);
                self.cmd_ring.deq = (self.cmd_ring.deq & 0xffff_ffff) | (val as u64) << 32;
            }
            o if (PORTSC0..PORTSC0 + 0x10 * NUM_PORTS as u32).contains(&o) && (o - PORTSC0) % 0x10 == 0 => {
                let p = ((o - PORTSC0) / 0x10) as usize;
                self.port_write(ctx, p, val);
            }
            _ => self.regs.set(r, val),
        }
    }

    fn port_write(&mut self, ctx: &mut Ctx, p: usize, val: u32) {
        let mut v = self.ports[p];
        // Change bits: write 1 to clear.
        v &= !(val & PORT_CHANGES);
        // PED: write 1 disables.
        if val & PORT_PED != 0 {
            v &= !PORT_PED;
        }
        v = (v & !PORT_PP) | (val & PORT_PP);
        if val & PORT_LWS != 0 {
            v = (v & !PORT_PLS_MASK) | (val & PORT_PLS_MASK);
        }
        let attached = self.devices[p].is_some();
        if val & PORT_PR != 0 && attached {
            // Reset done at once: enabled, U0, at the device's speed.
            let speed = if p + 1 >= FIRST_USB2_PORT { SPEED_HIGH } else { SPEED_SUPER };
            v = (v & !PORT_PLS_MASK & !(0xf << PORT_SPEED_SHIFT)) | PORT_PED | PORT_PRC | speed << PORT_SPEED_SHIFT;
            self.ports[p] = v;
            if self.log {
                crate::info!("xHCI: port {} reset", p + 1);
            }
            self.port_event(ctx, p + 1);
            return;
        }
        self.ports[p] = v;
    }

    fn rt_write(&mut self, off: u32, val: u32) {
        let r = RTSOFF + off;
        match off {
            IMAN => {
                let ip = self.regs.get(r) & IMAN_IP & !(val & IMAN_IP);
                self.regs.set(r, ip | (val & IMAN_IE));
            }
            ERDP_LO => {
                // EHB is write-1-to-clear.
                let ehb = self.regs.get(r) & ERDP_EHB & !(val & ERDP_EHB);
                self.regs.set(r, (val & !ERDP_EHB) | ehb);
            }
            ERSTBA_LO | ERSTBA_HI | ERSTSZ => {
                self.regs.set(r, val);
                // A new event ring starts at its first segment.
                self.ev_seg = 0;
                self.ev_enq = 0;
                self.ev_left = 0;
                self.ev_cycle = true;
            }
            IMOD | ERDP_HI => self.regs.set(r, val),
            _ => self.regs.set(r, val),
        }
    }

    fn doorbell(&mut self, ctx: &mut Ctx, n: u32, val: u32) {
        if !self.running() {
            return;
        }
        if n == 0 {
            self.run_commands(ctx);
        } else {
            let dci = (val & 0xff) as usize;
            if self.log {
                crate::info!("xHCI: doorbell slot {} endpoint {}", n, dci);
            }
            self.run_ring(ctx, n as usize, dci);
        }
    }

    // ---- FPCI: CSB window, mailbox ----

    fn csb_addr(&self, off: u32) -> u32 {
        (self.fpci.get(CSBRANGE) << 9) | (off - CSB_WINDOW)
    }

    fn csb_read(&self, addr: u32) -> u32 {
        let v = self.csb.get(&addr).copied().unwrap_or(0);
        match addr {
            FALC_CPUCTL => v & !CPUCTL_HALTED,
            L2IMEMOP_RESULT => v | L2IMEMOP_VLD,
            _ => v,
        }
    }

    fn csb_write(&mut self, addr: u32, val: u32) {
        if addr == FALC_CPUCTL && val & CPUCTL_STARTCPU != 0 && self.log {
            crate::info!("xHCI: firmware started (not run; the controller is modelled)");
        }
        if addr == L2IMEMOP_TRIG {
            self.csb.insert(L2IMEMOP_RESULT, L2IMEMOP_VLD);
        }
        self.csb.insert(addr, val);
    }

    fn mbox_write(&mut self, val: u32) {
        self.fpci.set(MBOX_CMD, val);
        if val & MBOX_DEST_FALC == 0 {
            if val & MBOX_DEST_SMI == 0 {
                self.mbox_irq = false;
            }
            return;
        }
        // The firmware answers: an ACK carrying the message's data.
        let msg = self.fpci.get(MBOX_DATA_IN);
        let ty = msg >> 24;
        if self.log {
            crate::info!("xHCI: mailbox message {} data {:#x}", ty, msg & 0xff_ffff);
        }
        if ty == MBOX_ACK || ty == MBOX_NAK {
            return;
        }
        self.fpci.set(MBOX_DATA_OUT, MBOX_ACK << 24 | (msg & 0xff_ffff));
        self.fpci.set(MBOX_CMD, (val & !MBOX_DEST_FALC) | MBOX_DEST_SMI | MBOX_INT_EN);
        self.fpci.set(ARU_SMI_INTR, self.fpci.get(ARU_SMI_INTR) | SMI_INTR_EN);
        self.mbox_irq = true;
    }

    fn name(off: u32) -> &'static str {
        match off {
            o if o >= IPFS => "ipfs",
            o if o >= FPCI => "fpci",
            _ => "xhci",
        }
    }
}

impl Default for Xhci {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Xhci {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        if self.log {
            crate::info!("xHCI: read {} {:#x} = {:#x}", Self::name(off), off, v);
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if self.log {
            crate::info!("xHCI: write {} {:#x} <- {:#x}", Self::name(off), off, val);
        }
        match off {
            o if o >= IPFS => self.ipfs.set(o - IPFS, val),
            o if o >= FPCI => {
                let c = o - FPCI;
                match c {
                    0 => {}
                    MBOX_CMD => self.mbox_write(val),
                    ARU_SMI_INTR => {
                        let v = self.fpci.get(c) & !val;
                        self.fpci.set(c, v);
                        if v & SMI_INTR_EN == 0 {
                            self.mbox_irq = false;
                        }
                    }
                    MBOX_OWNER => self.fpci.set(c, val),
                    c if (CSB_WINDOW..CSB_WINDOW + 0x200).contains(&c) => {
                        let a = self.csb_addr(c);
                        self.csb_write(a, val);
                    }
                    _ => self.fpci.set(c, val),
                }
            }
            o if o < CAPLENGTH => {}
            o if o < CAPLENGTH + 0x1000 => self.op_write(ctx, o - CAPLENGTH, val),
            o if (XECP..XECP + 0x100).contains(&o) => {}
            o if (RTSOFF..DBOFF).contains(&o) => self.rt_write(o - RTSOFF, val),
            o if (DBOFF..DBOFF + 4 * (MAX_SLOTS + 1)).contains(&o) => self.doorbell(ctx, (o - DBOFF) / 4, val),
            o => self.regs.set(o, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            o if o >= IPFS => self.ipfs.get(o - IPFS),
            o if o >= FPCI => {
                let c = o - FPCI;
                match c {
                    0 => CFG_0_IDS,
                    c if (CSB_WINDOW..CSB_WINDOW + 0x200).contains(&c) => self.csb_read(self.csb_addr(c)),
                    _ => self.fpci.get(c),
                }
            }
            o if o < CAPLENGTH => self.cap_read(o),
            o if (CAPLENGTH + PORTSC0..CAPLENGTH + PORTSC0 + 0x10 * NUM_PORTS as u32).contains(&o) => {
                let r = o - CAPLENGTH - PORTSC0;
                if r % 0x10 == 0 {
                    self.ports[(r / 0x10) as usize]
                } else {
                    0
                }
            }
            // The controller is ready at once (no CNR).
            o if o == CAPLENGTH + USBSTS => self.regs.get(o) & !STS_CNR,
            o if (XECP..XECP + 0x100).contains(&o) => self.xecp_read(o),
            o if (DBOFF..DBOFF + 0x1000).contains(&o) => 0,
            o => self.regs.get(o),
        }
    }
}

// ---------------------------------------------------------------------
// ASIX AX88179 USB 3.0 gigabit Ethernet adapter

const AX_ACCESS_MAC: u8 = 0x01;
const AX_ACCESS_PHY: u8 = 0x02;
const AX_ACCESS_EEPROM: u8 = 0x04;
const AX_ACCESS_EFUS: u8 = 0x05;
/// MAC registers.
const AX_PHYSICAL_LINK_STATUS: usize = 0x02;
const AX_NODE_ID: usize = 0x10;
const AX_RX_CTL: usize = 0x0b;
const AX_RX_CTL_IPE: u16 = 0x0200;
/// The adapter's address: locally administered, fixed.
const AX_MAC: [u8; 6] = [0x02, 0x53, 0x4c, 0x4c, 0x45, 0x01];

pub struct Ax88179 {
    mac: [u8; 256],
    /// PHY (MII) registers.
    phy: [u16; 32],
    configured: u8,
    net: Net,
    /// Frames for the host, and whether the link-up status went out.
    rx: VecDeque<Vec<u8>>,
    link_reported: bool,
    log: bool,
}

impl Ax88179 {
    pub fn new() -> Ax88179 {
        let mut mac = [0u8; 256];
        mac[AX_NODE_ID..AX_NODE_ID + 6].copy_from_slice(&AX_MAC);
        mac[AX_PHYSICAL_LINK_STATUS] = 0x02; // USB high speed
        let mut phy = [0u16; 32];
        phy[0] = 0x1140; // BMCR: autonegotiation, full duplex, 1000
        phy[1] = 0x796d; // BMSR: link up, autonegotiation complete
        phy[2] = 0x001c; // PHY id (Realtek RTL8211)
        phy[3] = 0xc916;
        phy[4] = 0x01e1; // advertise 10/100
        phy[5] = 0xc5e1; // link partner: 10/100 full, acknowledged
        phy[9] = 0x0300; // 1000 full/half advertised
        phy[10] = 0x3c00; // link partner 1000 full/half
        phy[0x11] = 0xa400; // PHYSR: 1000, full duplex, link
        Ax88179 { mac, phy, configured: 0, net: Net::new(), rx: VecDeque::new(), link_reported: false, log: crate::log::flag("SL_XHCI_LOG", false) }
    }

    fn device_descriptor() -> Vec<u8> {
        vec![18, 1, 0x10, 0x02, 0xff, 0xff, 0x00, 64, 0x95, 0x0b, 0x90, 0x17, 0x00, 0x01, 1, 2, 3, 1]
    }

    fn config_descriptor() -> Vec<u8> {
        let mut c = vec![9, 2, 39, 0, 1, 1, 0, 0xa0, 250];
        c.extend_from_slice(&[9, 4, 0, 0, 3, 0xff, 0xff, 0x00, 0]);
        c.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 11]); // interrupt IN (status)
        c.extend_from_slice(&[7, 5, 0x82, 2, 0x00, 0x02, 0]); // bulk IN 512
        c.extend_from_slice(&[7, 5, 0x03, 2, 0x00, 0x02, 0]); // bulk OUT 512
        c
    }

    fn string(i: u8) -> Option<Vec<u8>> {
        let s = match i {
            0 => return Some(vec![4, 3, 0x09, 0x04]),
            1 => "ASIX Elec. Corp.",
            2 => "AX88179",
            3 => "000000000001",
            _ => return None,
        };
        let mut v = vec![(2 + 2 * s.len()) as u8, 3];
        for c in s.encode_utf16() {
            v.extend_from_slice(&c.to_le_bytes());
        }
        Some(v)
    }

    /// An Ethernet frame from the console's network stack.
    fn transmit(&mut self, frame: &[u8]) {
        for r in self.net.handle_frame(frame) {
            self.rx.push_back(r);
        }
    }
}

impl Default for Ax88179 {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbDevice for Ax88179 {
    fn control(&mut self, setup: [u8; 8], data_out: &[u8]) -> Result<Vec<u8>, ()> {
        let (rt, req) = (setup[0], setup[1]);
        let value = u16::from_le_bytes([setup[2], setup[3]]);
        let index = u16::from_le_bytes([setup[4], setup[5]]);
        let length = u16::from_le_bytes([setup[6], setup[7]]) as usize;
        let r = match (rt, req) {
            // GET_DESCRIPTOR
            (0x80, 6) => match (value >> 8) as u8 {
                1 => Ok(Self::device_descriptor()),
                2 => Ok(Self::config_descriptor()),
                3 => Self::string(value as u8).ok_or(()),
                // Device qualifier: none at full speed either.
                _ => Err(()),
            },
            (0x80, 0) => Ok(vec![0, 0]),             // GET_STATUS
            (0x80, 8) => Ok(vec![self.configured]),  // GET_CONFIGURATION
            (0x00, 5) => Ok(Vec::new()),             // SET_ADDRESS
            (0x00, 9) => {
                self.configured = value as u8;
                Ok(Vec::new())
            }
            (0x01, 11) | (0x02, 1) | (0x00, 1) | (0x00, 3) => Ok(Vec::new()), // SET_INTERFACE, CLEAR/SET_FEATURE
            (0x81, 10) => Ok(vec![0]),                                         // GET_INTERFACE
            // Vendor: read registers.
            (0xc0, AX_ACCESS_MAC) => {
                let (reg, n) = (value as usize, length.min(256));
                Ok((0..n).map(|i| self.mac.get(reg + i).copied().unwrap_or(0)).collect())
            }
            (0xc0, AX_ACCESS_PHY) => {
                let v = self.phy.get(index as usize & 31).copied().unwrap_or(0);
                Ok(v.to_le_bytes()[..length.min(2)].to_vec())
            }
            (0xc0, AX_ACCESS_EEPROM | AX_ACCESS_EFUS) => Ok(vec![0xff; length]),
            (0xc0, _) => Ok(vec![0; length]),
            // Vendor: write registers.
            (0x40, AX_ACCESS_MAC) => {
                let reg = value as usize;
                for (i, &b) in data_out.iter().enumerate() {
                    // The node id stays (the console may write it back).
                    if let Some(m) = self.mac.get_mut(reg + i) {
                        *m = b;
                    }
                }
                Ok(Vec::new())
            }
            (0x40, AX_ACCESS_PHY) => {
                if data_out.len() >= 2 {
                    let v = u16::from_le_bytes([data_out[0], data_out[1]]);
                    let reg = index as usize & 31;
                    // Self-clearing reset / restart bits.
                    self.phy[reg] = if reg == 0 { v & !0x8200 } else { v };
                }
                Ok(Vec::new())
            }
            (0x40, _) => Ok(Vec::new()),
            _ => Err(()),
        };
        if self.log {
            crate::info!("AX88179: control {:02x?} -> {}", setup, if r.is_ok() { "ok" } else { "stall" });
        }
        r
    }

    fn bulk_out(&mut self, _ep: u8, data: &[u8]) {
        // Each frame: tx header 1 (length), tx header 2 (MSS), frame.
        let mut i = 0;
        while i + 8 <= data.len() {
            let len = (u32::from_le_bytes(data[i..i + 4].try_into().unwrap()) & 0x1_ffff) as usize;
            i += 8;
            if len == 0 || i + len > data.len() {
                break;
            }
            let frame = data[i..i + len].to_vec();
            if self.log {
                crate::info!("AX88179: tx {} bytes", len);
            }
            self.transmit(&frame);
            i += len;
            // Frames in one transfer start on 4-byte boundaries.
            i = (i + 3) & !3;
        }
    }

    fn bulk_in(&mut self, ep: u8, max: usize) -> Option<Vec<u8>> {
        match ep {
            1 => {
                // Interrupt endpoint: link up, once.
                if self.link_reported {
                    return None;
                }
                self.link_reported = true;
                // intdata1 bit 16: link up (AX_INT_PPLS_LINK).
                Some(vec![0xa1, 0x00, 0x01, 0x00, 0, 0, 0, 0][..max.min(8)].to_vec())
            }
            2 => {
                let frame = self.rx.pop_front()?;
                // Rx aggregation: [pad] frame, padded to 8; packet headers;
                // the rx header (packet count, header offset).
                let pad = if u16::from_le_bytes([self.mac[AX_RX_CTL], self.mac[AX_RX_CTL + 1]]) & AX_RX_CTL_IPE != 0 { 2 } else { 0 };
                let len = pad + frame.len();
                let mut v = vec![0u8; pad];
                v.extend_from_slice(&frame);
                v.resize((len + 7) & !7, 0);
                let hdr_off = v.len() as u32;
                v.extend_from_slice(&((len as u32) << 16).to_le_bytes());
                v.extend_from_slice(&(1u32 | hdr_off << 16).to_le_bytes());
                if v.len() > max {
                    // Too big for the transfer: drop it (a 1500-byte MTU fits 16 KiB).
                    return None;
                }
                if self.log {
                    crate::info!("AX88179: rx {} bytes", frame.len());
                }
                Some(v)
            }
            _ => None,
        }
    }

    fn poll(&mut self) {
        for f in self.net.poll() {
            self.rx.push_back(f);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::map::DRAM_BASE;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    fn mem() -> PhysMem {
        PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x10000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        }
    }

    fn rd(ctx: &mut Ctx, a: u64, n: usize) -> Vec<u8> {
        let mut b = vec![0u8; n];
        ctx.dma_read(a, &mut b);
        b
    }

    fn trb(p: u64, status: u32, ctrl: u32) -> [u8; 16] {
        let mut t = [0u8; 16];
        t[0..8].copy_from_slice(&p.to_le_bytes());
        t[8..12].copy_from_slice(&status.to_le_bytes());
        t[12..16].copy_from_slice(&(ctrl | T_CYCLE).to_le_bytes());
        t
    }

    struct Host {
        ev: u64,
        ev_idx: u64,
        cmd: u64,
        cmd_idx: u64,
    }

    impl Host {
        /// The next event TRB (dwords), if posted.
        fn event(&mut self, ctx: &mut Ctx) -> Option<[u32; 4]> {
            let t = Xhci::read_trb(ctx, self.ev + 16 * self.ev_idx);
            if t[3] & 1 == 0 {
                return None;
            }
            self.ev_idx += 1;
            Some(t)
        }

        fn command(&mut self, x: &mut Xhci, ctx: &mut Ctx, p: u64, ctrl: u32) -> [u32; 4] {
            ctx.dma_write(self.cmd + 16 * self.cmd_idx, &trb(p, 0, ctrl));
            self.cmd_idx += 1;
            x.write(DBOFF, 0, ctx);
            let e = self.event(ctx).expect("command completion");
            assert_eq!(e[3] >> 10 & 0x3f, TRB_CMD_COMPLETION);
            e
        }
    }

    /// A driver brings the controller up, resets the port, addresses and
    /// configures the adapter, reads its descriptor and MAC, sends a DHCP
    /// discover and receives the router's offer.
    #[test]
    fn a_driver_gets_a_dhcp_offer_through_the_usb_adapter() {
        dhcp_through_the_adapter(32);
    }

    #[test]
    fn a_driver_with_64_byte_contexts_works_too() {
        dhcp_through_the_adapter(64);
    }

    fn dhcp_through_the_adapter(cs: u64) {
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xhci::new();
        let port = FIRST_USB2_PORT;
        x.attach(port, Box::new(Ax88179::new()));
        let op = CAPLENGTH;
        assert_eq!(x.read(0, &mut ctx) & 0xff, CAPLENGTH);
        assert_eq!(x.read(4, &mut ctx) >> 24, NUM_PORTS as u32);

        let dcbaa = DRAM_BASE + 0x1000;
        let cmd = DRAM_BASE + 0x2000;
        let erst = DRAM_BASE + 0x3000;
        let ev = DRAM_BASE + 0x4000;
        let out_ctx = DRAM_BASE + 0x5000;
        let in_ctx = DRAM_BASE + 0x6000;
        let ep0 = DRAM_BASE + 0x7000;
        let bin = DRAM_BASE + 0x8000;
        let bout = DRAM_BASE + 0x9000;
        let buf = DRAM_BASE + 0xa000;
        x.write(op + DCBAAP_LO, dcbaa as u32, &mut ctx);
        x.write(op + CRCR_LO, cmd as u32 | 1, &mut ctx);
        ctx.dma_write(erst, &[ev.to_le_bytes().as_slice(), &64u32.to_le_bytes(), &[0; 4]].concat());
        x.write(RTSOFF + ERSTSZ, 1, &mut ctx);
        x.write(RTSOFF + ERSTBA_LO, erst as u32, &mut ctx);
        x.write(RTSOFF + IMAN, IMAN_IE, &mut ctx);
        x.write(op + USBCMD, CMD_RS | CMD_INTE, &mut ctx);
        let mut h = Host { ev, ev_idx: 0, cmd, cmd_idx: 0 };

        // The connected port reports itself; reset it.
        let e = h.event(&mut ctx).unwrap();
        assert_eq!((e[3] >> 10 & 0x3f, e[0] >> 24), (TRB_PORT_STATUS, port as u32));
        assert!(x.interrupt_line());
        let ps = op + PORTSC0 + 0x10 * (port as u32 - 1);
        x.write(ps, PORT_PP | PORT_PR, &mut ctx);
        h.event(&mut ctx).unwrap();
        assert_ne!(x.read(ps, &mut ctx) & PORT_PED, 0);
        assert_eq!(x.read(ps, &mut ctx) >> PORT_SPEED_SHIFT & 0xf, SPEED_HIGH);

        // Enable slot, address device.
        let e = h.command(&mut x, &mut ctx, 0, TRB_ENABLE_SLOT << 10);
        let slot = e[3] >> 24;
        assert_eq!((e[2] >> 24, slot), (CC_SUCCESS, 1));
        ctx.dma_write(dcbaa + 8, &out_ctx.to_le_bytes());
        // Input: add slot + EP0; slot ctx root port; EP0 ring.
        ctx.dma_write(in_ctx + 4, &3u32.to_le_bytes());
        ctx.dma_write(in_ctx + cs + 4, &((port as u32) << 16).to_le_bytes());
        ctx.dma_write(in_ctx + 2 * cs + 8, &(ep0 | 1).to_le_bytes());
        let e = h.command(&mut x, &mut ctx, in_ctx, TRB_ADDRESS_DEVICE << 10 | slot << 24);
        assert_eq!(e[2] >> 24, CC_SUCCESS);
        assert_eq!(rd(&mut ctx, out_ctx + 12, 4)[3] >> 3, 2, "slot addressed");

        // GET_DESCRIPTOR(device) on EP0.
        let mut ep0_idx = 0u64;
        let mut control = |x: &mut Xhci, ctx: &mut Ctx, h: &mut Host, setup: [u8; 8], len: u32| -> Vec<u8> {
            let s = u64::from_le_bytes(setup);
            ctx.dma_write(ep0 + 16 * ep0_idx, &trb(s, 8, TRB_SETUP << 10 | T_IDT | 3 << 16));
            ctx.dma_write(ep0 + 16 * (ep0_idx + 1), &trb(buf, len, TRB_DATA << 10 | T_DIR_IN));
            ctx.dma_write(ep0 + 16 * (ep0_idx + 2), &trb(0, 0, TRB_STATUS << 10 | T_IOC));
            ep0_idx += 3;
            x.write(DBOFF + 4 * slot, 1, ctx);
            let e = h.event(ctx).expect("transfer event");
            assert_eq!((e[3] >> 10 & 0x3f, e[2] >> 24), (TRB_TRANSFER_EVENT, CC_SUCCESS));
            rd(ctx, buf, len as usize)
        };
        let d = control(&mut x, &mut ctx, &mut h, [0x80, 6, 0, 1, 0, 0, 18, 0], 18);
        assert_eq!(&d[8..12], &[0x95, 0x0b, 0x90, 0x17]);
        // The MAC address (AX_NODE_ID).
        let mac = control(&mut x, &mut ctx, &mut h, [0xc0, AX_ACCESS_MAC, 0x10, 0, 6, 0, 6, 0], 6);
        assert_eq!(mac, AX_MAC);

        // Configure the bulk endpoints (IN 0x82 = DCI 5, OUT 0x03 = DCI 6).
        ctx.dma_write(in_ctx + 4, &((1u32 << 5) | (1 << 6) | 1).to_le_bytes());
        ctx.dma_write(in_ctx + cs + cs * 5 + 8, &(bin | 1).to_le_bytes());
        ctx.dma_write(in_ctx + cs + cs * 6 + 8, &(bout | 1).to_le_bytes());
        let e = h.command(&mut x, &mut ctx, in_ctx, TRB_CONFIGURE_EP << 10 | slot << 24);
        assert_eq!(e[2] >> 24, CC_SUCCESS);

        // A receive transfer waits for data.
        ctx.dma_write(bin, &trb(buf + 0x800, 0x4000, TRB_NORMAL << 10 | T_IOC | T_ISP));
        x.write(DBOFF + 4 * slot, 5, &mut ctx);
        assert!(h.event(&mut ctx).is_none());

        // DHCP DISCOVER from the console, framed for the adapter.
        let mut frame = vec![0xffu8; 6];
        frame.extend_from_slice(&[2, 0, 0, 0, 0, 0x10, 0x08, 0x00]);
        let mut ip = vec![0x45, 0, 0, 0, 0, 0, 0, 0, 64, 17, 0, 0, 0, 0, 0, 0, 255, 255, 255, 255];
        let mut udp = vec![0, 68, 0, 67, 0, 0, 0, 0];
        let mut dhcp = vec![0u8; 240];
        dhcp[0] = 1;
        dhcp[1] = 1;
        dhcp[2] = 6;
        dhcp[4..8].copy_from_slice(&[1, 2, 3, 4]);
        dhcp[28..34].copy_from_slice(&[2, 0, 0, 0, 0, 0x10]);
        dhcp[236..240].copy_from_slice(&[99, 130, 83, 99]);
        dhcp.extend_from_slice(&[53, 1, 1, 255]);
        udp.extend_from_slice(&dhcp);
        let ul = udp.len() as u16;
        udp[4..6].copy_from_slice(&ul.to_be_bytes());
        ip.extend_from_slice(&udp);
        let il = ip.len() as u16;
        ip[2..4].copy_from_slice(&il.to_be_bytes());
        frame.extend_from_slice(&ip);
        let mut tx = (frame.len() as u32).to_le_bytes().to_vec();
        tx.extend_from_slice(&[0; 4]);
        tx.extend_from_slice(&frame);
        ctx.dma_write(buf + 0x2000, &tx);
        ctx.dma_write(bout, &trb(buf + 0x2000, tx.len() as u32, TRB_NORMAL << 10 | T_IOC));
        x.write(DBOFF + 4 * slot, 6, &mut ctx);
        let e = h.event(&mut ctx).unwrap();
        assert_eq!((e[2] >> 24, e[3] >> 16 & 0x1f), (CC_SUCCESS, 6));

        // The offer arrives on the waiting receive transfer.
        x.poll(&mut ctx);
        let e = h.event(&mut ctx).expect("rx completion");
        assert_eq!((e[3] >> 16 & 0x1f, e[2] >> 24), (5, CC_SHORT_PACKET));
        let got = 0x4000 - (e[2] & 0xff_ffff) as usize;
        let rx = rd(&mut ctx, buf + 0x800, got);
        let hdr = u32::from_le_bytes(rx[got - 4..].try_into().unwrap());
        assert_eq!(hdr & 0xffff, 1, "one packet");
        // An IPv4 UDP frame from the gateway to port 68 (DHCP client).
        assert_eq!(&rx[12..14], &[0x08, 0x00]);
        assert_eq!(&rx[14 + 20 + 2..14 + 20 + 4], &68u16.to_be_bytes());
    }

    #[test]
    fn the_firmware_loads_and_the_mailbox_acknowledges() {
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xhci::new();
        let csb = |x: &mut Xhci, ctx: &mut Ctx, a: u32| {
            x.write(FPCI + CSBRANGE, a >> 9, ctx);
            FPCI + CSB_WINDOW + (a & 0x1ff)
        };
        let r = csb(&mut x, &mut ctx, L2IMEMOP_TRIG);
        x.write(r, 1 << 24, &mut ctx);
        let r = csb(&mut x, &mut ctx, L2IMEMOP_RESULT);
        assert_ne!(x.read(r, &mut ctx) & L2IMEMOP_VLD, 0);
        let r = csb(&mut x, &mut ctx, FALC_CPUCTL);
        x.write(r, CPUCTL_STARTCPU, &mut ctx);
        assert_eq!(x.read(r, &mut ctx) & CPUCTL_HALTED, 0);
        x.write(FPCI + MBOX_DATA_IN, 3 << 24 | 0x1234, &mut ctx);
        x.write(FPCI + MBOX_CMD, MBOX_INT_EN | MBOX_DEST_FALC, &mut ctx);
        assert!(x.mbox_interrupt_line());
        assert_eq!(x.read(FPCI + MBOX_DATA_OUT, &mut ctx), MBOX_ACK << 24 | 0x1234);
        // The interrupt handler acknowledges by writing the status back.
        let st = x.read(FPCI + ARU_SMI_INTR, &mut ctx);
        assert_eq!(st & SMI_INTR_EN, SMI_INTR_EN);
        x.write(FPCI + ARU_SMI_INTR, st, &mut ctx);
        assert!(!x.mbox_interrupt_line());
    }
}
