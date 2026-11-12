//! XUSB device controller (XUDC): the Switch as a USB device on the USB-C
//! port. Three windows at 0x700d0000:
//!
//! * 0x0000..0x8000: the controller registers (an xHCI-like device
//!   controller, see Linux drivers/usb/gadget/udc/tegra-xudc.c),
//! * 0x8000..0x9000: its FPCI configuration space (IDs, command, BAR0),
//! * 0x9000..0xa000: IPFS (FPCI enable, interrupt mask).
//!
//! Modelled so far: the status registers' write-1-to-clear bits, endpoint
//! reloads and state changes completing at once, and the port: with a
//! cable to a PC plugged in (`cable`) and the controller enabled and
//! running, the port connects at high speed (connect and reset done) and a
//! port status change event goes to the event ring, with the interrupt.
//! SL_XUDC_LOG=1 logs every register access and event.

use super::{Ctx, Mmio, RegFile};

pub const XUDC_BASE: u64 = 0x700d_0000;
pub const XUDC_END: u64 = 0x700d_a000;
/// GIC SPI of the device controller.
pub const XUDC_IRQ: usize = 44;
/// MC_SMMU_XUSB_DEV_ASID: the SMMU client register for its DMA.
pub const MC_SMMU_XUSB_DEV_ASID: u32 = 0x28c;

const FPCI: u32 = 0x8000;
const IPFS: u32 = 0x9000;

/// FPCI CFG_0: NVIDIA's vendor id and the T210 XUDC device id.
const CFG_0_IDS: u32 = 0x0fad_10de;

const DB: u32 = 0x004;
const ERSTSZ: u32 = 0x008;
const ERST0BALO: u32 = 0x010;
const ERST0BAHI: u32 = 0x014;
const ERST1BALO: u32 = 0x018;
const ERST1BAHI: u32 = 0x01c;
const EREPLO: u32 = 0x028;
const EREPHI: u32 = 0x02c;
const EREPLO_ECS: u32 = 1 << 0;
const EREPLO_SEGI: u32 = 1 << 1;
const CTRL: u32 = 0x030;
const CTRL_RUN: u32 = 1 << 0;
const CTRL_IE: u32 = 1 << 4;
const CTRL_ENABLE: u32 = 1 << 31;
const ST: u32 = 0x034;
const ST_RC: u32 = 1 << 0;
const ST_IP: u32 = 1 << 4;
const PORTSC: u32 = 0x03c;
const PORTSC_CCS: u32 = 1 << 0;
const PORTSC_PED: u32 = 1 << 1;
const PORTSC_PR: u32 = 1 << 4;
const PORTSC_PLS_MASK: u32 = 0xf << 5;
const PORTSC_PS_MASK: u32 = 0xf << 10;
const PORTSC_PS_HS: u32 = 3 << 10;
const PORTSC_CSC: u32 = 1 << 17;
const PORTSC_PRC: u32 = 1 << 21;
const PORTSC_CHANGE: u32 = (1 << 17) | (1 << 19) | (1 << 21) | (1 << 22) | (1 << 23);
/// Bits only the controller sets.
const PORTSC_STATUS: u32 = PORTSC_CCS | PORTSC_PED | PORTSC_PR | PORTSC_PLS_MASK | PORTSC_PS_MASK;
const EP_HALT: u32 = 0x050;
const EP_PAUSE: u32 = 0x054;
const EP_RELOAD: u32 = 0x058;
const EP_STCHG: u32 = 0x05c;

/// Event TRB types.
const TRB_PORT_STATUS_CHANGE: u32 = 34;
const COMP_SUCCESS: u32 = 1;

#[derive(Default)]
pub struct Xudc {
    regs: RegFile,
    log: bool,
    /// A USB cable to a PC is plugged in.
    pub cable: bool,
    /// The port reported the connection to the driver.
    connected: bool,
}

impl Xudc {
    pub fn new() -> Xudc {
        Xudc { log: std::env::var_os("SL_XUDC_LOG").is_some(), ..Default::default() }
    }

    fn name(off: u32) -> &'static str {
        match off {
            o if o >= IPFS => "ipfs",
            o if o >= FPCI => "fpci",
            _ => "xudc",
        }
    }

    /// The interrupt line: an event is pending and interrupts are on.
    pub fn interrupt_line(&self) -> bool {
        self.regs.get(ST) & ST_IP != 0 && self.regs.get(CTRL) & CTRL_IE != 0
    }

    /// Bring the port in line with the cable and the controller state,
    /// posting port status change events.
    pub fn service(&mut self, ctx: &mut Ctx) {
        let ctrl = self.regs.get(CTRL);
        let running = ctrl & CTRL_ENABLE != 0 && ctrl & CTRL_RUN != 0;
        if self.cable && running && !self.connected {
            // The host saw the pull-up, reset the port and runs it at
            // high speed: connected, enabled, link in U0.
            let p = (self.regs.get(PORTSC) & !PORTSC_STATUS & !PORTSC_PLS_MASK)
                | PORTSC_CCS
                | PORTSC_PED
                | PORTSC_PS_HS
                | PORTSC_CSC
                | PORTSC_PRC;
            self.regs.set(PORTSC, p);
            self.connected = true;
            if self.log {
                crate::info!("XUDC: port connected (high speed)");
            }
            self.port_event(ctx);
        } else if self.connected && !(self.cable && ctrl & CTRL_ENABLE != 0) {
            let p = (self.regs.get(PORTSC) & !PORTSC_STATUS) | PORTSC_CSC;
            self.regs.set(PORTSC, p);
            self.connected = false;
            if self.log {
                crate::info!("XUDC: port disconnected");
            }
            self.port_event(ctx);
        }
    }

    fn port_event(&mut self, ctx: &mut Ctx) {
        // Port 1; completion code; type.
        self.post_event(ctx, [1 << 24, 0, COMP_SUCCESS << 24, TRB_PORT_STATUS_CHANGE << 10]);
    }

    /// Write an event TRB at the event ring's enqueue pointer (with the
    /// current cycle bit), advance it across the two segments and raise
    /// the interrupt.
    fn post_event(&mut self, ctx: &mut Ctx, mut trb: [u32; 4]) {
        let lo = self.regs.get(EREPLO);
        let addr = (lo & !0xf) as u64 | (self.regs.get(EREPHI) as u64) << 32;
        let cycle = lo & EREPLO_ECS;
        trb[3] = (trb[3] & !1) | cycle;
        let mut bytes = [0u8; 16];
        for (i, w) in trb.iter().enumerate() {
            bytes[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        ctx.dma_write(addr, &bytes);
        if self.log {
            crate::info!("XUDC: event at {:#x}: {:08x?}", addr, trb);
        }
        // Advance; at a segment's end go to the other one, toggling the
        // cycle bit when wrapping back to segment 0.
        let seg = (lo & EREPLO_SEGI != 0) as u32;
        let (base_lo, base_hi) = if seg == 0 { (ERST0BALO, ERST0BAHI) } else { (ERST1BALO, ERST1BAHI) };
        let base = (self.regs.get(base_lo) & !0xf) as u64 | (self.regs.get(base_hi) as u64) << 32;
        let size = ((self.regs.get(ERSTSZ) >> (16 * seg)) & 0xffff) as u64;
        let mut next = addr + 16;
        let (mut nseg, mut ncycle) = (seg, cycle);
        if size == 0 || next >= base + 16 * size {
            nseg = seg ^ 1;
            if nseg == 0 {
                ncycle ^= 1;
            }
            let (blo, bhi) = if nseg == 0 { (ERST0BALO, ERST0BAHI) } else { (ERST1BALO, ERST1BAHI) };
            next = (self.regs.get(blo) & !0xf) as u64 | (self.regs.get(bhi) as u64) << 32;
        }
        self.regs.set(EREPLO, (next as u32 & !0xf) | if nseg == 1 { EREPLO_SEGI } else { 0 } | ncycle);
        self.regs.set(EREPHI, (next >> 32) as u32);
        self.regs.set(ST, self.regs.get(ST) | ST_IP);
    }
}

impl Mmio for Xudc {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        if self.log && off != EP_RELOAD {
            crate::info!("XUDC: read {} {:#x} = {:#x}", Self::name(off), off, v);
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if self.log {
            crate::info!("XUDC: write {} {:#x} <- {:#x}", Self::name(off), off, val);
        }
        match off {
            FPCI => {} // ids are read-only
            ST => self.regs.set(ST, self.regs.get(ST) & !(val & (ST_RC | ST_IP))),
            PORTSC => {
                let old = self.regs.get(PORTSC);
                let changes = old & PORTSC_CHANGE & !val;
                let v = (old & PORTSC_STATUS) | (val & !PORTSC_STATUS & !PORTSC_CHANGE) | changes;
                self.regs.set(PORTSC, v);
            }
            // Reloading endpoint contexts finishes at once.
            EP_RELOAD => {}
            EP_STCHG => self.regs.set(EP_STCHG, self.regs.get(EP_STCHG) & !val),
            EP_HALT | EP_PAUSE => {
                // A halt or pause takes effect at once and reports the
                // state change of every endpoint whose bit changed.
                let changed = self.regs.get(off) ^ val;
                self.regs.set(off, val);
                self.regs.set(EP_STCHG, self.regs.get(EP_STCHG) | changed);
            }
            DB => {
                self.regs.set(DB, val);
                if self.log {
                    crate::info!("XUDC: doorbell endpoint {} stream {}", (val >> 8) & 0xff, val >> 16);
                }
            }
            _ => self.regs.set(off, val),
        }
        if off == CTRL || off == PORTSC {
            self.service(ctx);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            FPCI => CFG_0_IDS,
            EP_RELOAD => 0,
            _ => self.regs.get(off),
        }
    }
}
