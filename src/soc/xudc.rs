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
//! cable to a PC plugged in (`cable`) and the controller enabled (the
//! pull-up; RUN is not needed), the port connects at high speed (connect and reset done) and a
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
/// Endpoint context array pointer (bits 4+ of the low word, high word).
const ECPLO: u32 = 0x040;
const ECPHI: u32 = 0x044;

/// TRB types (`control` bits 15:10).
const TRB_NORMAL: u32 = 1;
const TRB_DATA_STAGE: u32 = 3;
const TRB_STATUS_STAGE: u32 = 4;
const TRB_LINK: u32 = 6;
/// Event Data TRB: its completion event carries the TRB's parameter (the
/// driver's cookie), the bytes moved since the last one, and the ED flag.
const TRB_EVENT_DATA: u32 = 7;
const EVENT_ED: u32 = 1 << 2;
const TRB_TRANSFER_EVENT: u32 = 32;
const TRB_PORT_STATUS_CHANGE: u32 = 34;
const TRB_SETUP_PACKET_EVENT: u32 = 63;
const COMP_SUCCESS: u32 = 1;

/// Endpoint context size and the `info0` endpoint-state field.
const EP_CTX_SIZE: u64 = 0x40;
const EP_STATE_RUNNING: u32 = 1;

#[derive(Default)]
pub struct Xudc {
    regs: RegFile,
    log: bool,
    /// A USB cable to a PC is plugged in.
    pub cable: bool,
    /// The port reported the connection to the driver.
    connected: bool,
    /// The sequence number of the last SETUP packet handed to the guest
    /// (the data and status stage TRBs echo it back).
    setup_seq: u32,
    /// Bytes the device sent on its IN data endpoints (not EP0), waiting
    /// for the PC side (the TM bridge) to take them.
    pub in_data: Vec<u8>,
    /// SL_TM_PORT: the PC side of the data endpoints as a TCP server.
    bridge: Option<TmBridge>,
    /// Bytes a host sent, waiting for the device's next OUT transfer.
    pub out_data: std::collections::VecDeque<u8>,
    /// OUT endpoints whose next receive waits for host data (bit = index).
    out_waiting: u32,
    /// EP0: the bytes of the current control transfer's IN data stage,
    /// whether its status stage has run, whether the guest stalled it.
    ep0_in: Vec<u8>,
    ep0_done: bool,
    ep0_stalled: bool,
    /// The PC side of enumeration (None: SL_USB_HOST=0).
    host: Option<HostEnum>,
    /// A USB Recovery Mode host: when the BootROM drops into RCM, this
    /// holds the message bytes (680-byte header + payload) and feeds them
    /// into the device's bulk OUT endpoint 1 once enumeration is done,
    /// the same way a PC running Fusee or hekate_toolbox would. Set from
    /// the loader's RCM boot mode.
    rcm: Option<RcmHost>,
}

/// Feed an RCM message (680-byte header + payload) into the device's bulk
/// OUT endpoint 1 once USB enumeration is complete. Modeled on `TmBridge`
/// but drives the transfer from an in-memory buffer rather than a TCP
/// client.
pub struct RcmHost {
    /// The whole RCM message (header + payload), bytes not yet handed to
    /// the device.
    pending: std::collections::VecDeque<u8>,
    /// Whether all of it has been handed to `host_send`.
    sent: bool,
}

impl RcmHost {
    /// Build an RCM host with a message carrying `payload` after a minimal
    /// 680-byte header whose first word is the total message length.
    pub fn new(payload: &[u8]) -> RcmHost {
        let header_size = 0x2a8usize;
        let total = header_size + payload.len();
        let mut msg = Vec::with_capacity(total);
        msg.extend_from_slice(&(total as u32).to_le_bytes());
        msg.resize(header_size, 0);
        msg.extend_from_slice(payload);
        RcmHost { pending: msg.into(), sent: false }
    }
}

/// SL_TM_PORT=<port>: the PC end of the console's USB data endpoints as a
/// TCP server on 127.0.0.1:<port> (one client at a time): what the console
/// sends on its bulk IN endpoints goes to the client, what the client
/// sends goes to the bulk OUT endpoints. SL_TM_LOG=1 logs both directions.
pub struct TmBridge {
    listener: std::net::TcpListener,
    client: Option<std::net::TcpStream>,
    log: bool,
}

impl TmBridge {
    fn from_env() -> Option<TmBridge> {
        let port: u16 = std::env::var("SL_TM_PORT").ok()?.trim().parse().ok()?;
        let listener = match std::net::TcpListener::bind(("127.0.0.1", port)) {
            Ok(l) => l,
            Err(e) => {
                crate::warn!("TM bridge: cannot listen on 127.0.0.1:{}: {}", port, e);
                return None;
            }
        };
        listener.set_nonblocking(true).ok()?;
        crate::info!("TM bridge: listening on 127.0.0.1:{} for the console's USB data endpoints", port);
        Some(TmBridge { listener, client: None, log: crate::log::flag("SL_TM_LOG", false) })
    }

    fn dump(what: &str, b: &[u8]) -> String {
        let hex: Vec<String> = b.iter().take(64).map(|x| format!("{:02x}", x)).collect();
        format!("{} {} bytes: {}{}", what, b.len(), hex.join(" "), if b.len() > 64 { " ..." } else { "" })
    }

    fn poll(&mut self, x: &mut Xudc, ctx: &mut Ctx) {
        use std::io::{ErrorKind, Read, Write};
        if self.client.is_none() {
            if let Ok((c, addr)) = self.listener.accept() {
                let _ = c.set_nonblocking(true);
                let _ = c.set_nodelay(true);
                crate::info!("TM bridge: {} connected", addr);
                self.client = Some(c);
            }
        }
        let Some(c) = self.client.as_mut() else {
            // Nobody listens: keep the latest output only.
            if x.in_data.len() > 1 << 20 {
                let cut = x.in_data.len() - (1 << 20);
                x.in_data.drain(..cut);
            }
            return;
        };
        let mut gone = false;
        let mut buf = [0u8; 65536];
        match c.read(&mut buf) {
            Ok(0) => gone = true,
            Ok(n) => {
                if self.log {
                    crate::info!("{}", Self::dump("TM bridge: PC -> console", &buf[..n]));
                }
                x.host_send(ctx, &buf[..n]);
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {}
            Err(_) => gone = true,
        }
        if !x.in_data.is_empty() && !gone {
            match c.write(&x.in_data) {
                Ok(n) => {
                    if self.log {
                        crate::info!("{}", Self::dump("TM bridge: console -> PC", &x.in_data[..n]));
                    }
                    x.in_data.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => gone = true,
            }
        }
        if gone {
            crate::info!("TM bridge: the client disconnected");
            self.client = None;
        }
    }
}

impl Xudc {
    pub fn new() -> Xudc {
        Xudc {
            log: std::env::var_os("SL_XUDC_LOG").is_some(),
            host: crate::log::flag("SL_USB_HOST", true).then(HostEnum::default),
            bridge: TmBridge::from_env(),
            ..Default::default()
        }
    }

    /// Act as the PC the cable goes to: once the port is connected,
    /// enumerate the device (descriptors, address, configuration) as a USB
    /// host would and log what it offers. `now` in emulated microseconds.
    pub fn poll(&mut self, ctx: &mut Ctx, now: u64) {
        // Nothing left to do once the host has enumerated the device, the
        // RCM message (if any) is handed over and no TM bridge is open:
        // this runs every scheduler slice, so keep that case cheap.
        if self.connected
            && self.bridge.is_none()
            && self.host.as_ref().is_none_or(|h| h.finished)
            && self.rcm.as_ref().is_none_or(|r| r.sent)
        {
            return;
        }
        if let Some(mut b) = self.bridge.take() {
            b.poll(self, ctx);
            self.bridge = Some(b);
        }
        let Some(mut h) = self.host.take() else { return };
        if !self.connected {
            if h.step != 0 || h.since != 0 {
                h = HostEnum::default();
            }
            self.host = Some(h);
            return;
        }
        if h.since == 0 {
            h.since = now;
        }
        if !h.finished {
            if h.waiting {
                if self.ep0_done || self.ep0_stalled {
                    let data = std::mem::take(&mut self.ep0_in);
                    h.answer(if self.ep0_stalled { None } else { Some(data) });
                    h.waiting = false;
                    h.since = now;
                } else if now.saturating_sub(h.since) > 3_000_000 {
                    crate::warn!("USB host: the console did not answer request {:02x?}; enumeration stopped", h.last);
                    h.finished = true;
                }
            } else if now.saturating_sub(h.since) >= if h.step == 0 { 300_000 } else { 5_000 } {
                match h.next_request() {
                    Some(setup) => {
                        self.ep0_in.clear();
                        self.ep0_done = false;
                        self.ep0_stalled = false;
                        h.last = setup;
                        h.waiting = true;
                        h.since = now;
                        self.host_setup(ctx, setup);
                    }
                    None => {
                        h.finished = true;
                        h.report();
                    }
                }
            }
        }
        let host_done = h.finished && h.configured;
        self.host = Some(h);
        if host_done {
            if let Some(mut r) = self.rcm.take() {
                if !r.sent {
                    let bytes: Vec<u8> = r.pending.drain(..).collect();
                    if self.log {
                        crate::info!("USB RCM host: sending {} bytes on bulk OUT", bytes.len());
                    }
                    self.host_send(ctx, &bytes);
                    r.sent = true;
                }
                self.rcm = Some(r);
            }
        }
    }

    /// Attach an RCM host that feeds `payload` into the device over bulk
    /// OUT endpoint 1 once USB enumeration completes. See `RcmHost::new`.
    pub fn attach_rcm_host(&mut self, payload: &[u8]) {
        self.rcm = Some(RcmHost::new(payload));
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
        // ENABLE is the pull-up (what makes the PC see a device, as in
        // Linux' tegra-xudc); Horizon sets it without RUN.
        let running = ctrl & CTRL_ENABLE != 0;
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

    /// The endpoint context array (ECP), one 0x40-byte context per
    /// endpoint, indexed by the "device context index" (EP0 = 1).
    fn ep_ctx_addr(&self, ep: u32) -> u64 {
        let base = (self.regs.get(ECPLO) & !0xf) as u64 | (self.regs.get(ECPHI) as u64) << 32;
        base + ep as u64 * EP_CTX_SIZE
    }

    /// Read the transfer ring dequeue pointer and cycle (DCS) from
    /// endpoint `ep`'s context.
    fn ep_deq(&self, ctx: &mut Ctx, ep: u32) -> (u64, u32) {
        let a = self.ep_ctx_addr(ep);
        let mut b = [0u8; 8];
        ctx.dma_read(a + 8, &mut b); // deq_lo, deq_hi
        let lo = u32::from_le_bytes(b[0..4].try_into().unwrap());
        let hi = u32::from_le_bytes(b[4..8].try_into().unwrap());
        let deq = (lo & !0xf) as u64 | (hi as u64) << 32;
        (deq, lo & 1)
    }

    /// Write the dequeue pointer and cycle back to the context, keeping
    /// the endpoint running.
    fn set_ep_deq(&self, ctx: &mut Ctx, ep: u32, deq: u64, dcs: u32) {
        let a = self.ep_ctx_addr(ep);
        let lo = (deq as u32 & !0xf) | dcs;
        ctx.dma_write(a + 8, &lo.to_le_bytes());
        ctx.dma_write(a + 12, &((deq >> 32) as u32).to_le_bytes());
        // Keep the state field RUNNING.
        let mut info0 = [0u8; 4];
        ctx.dma_read(a, &mut info0);
        let v = (u32::from_le_bytes(info0) & !0x7) | EP_STATE_RUNNING;
        ctx.dma_write(a, &v.to_le_bytes());
    }

    /// A SETUP packet arrived from the host: hand it to the guest as a
    /// setup-packet event (the 8 bytes in data_lo/hi, a fresh sequence
    /// number the following stage TRBs echo).
    pub fn host_setup(&mut self, ctx: &mut Ctx, setup: [u8; 8]) {
        self.setup_seq = self.setup_seq.wrapping_add(1);
        let lo = u32::from_le_bytes(setup[0..4].try_into().unwrap());
        let hi = u32::from_le_bytes(setup[4..8].try_into().unwrap());
        if self.log {
            crate::info!("XUDC: host SETUP {:02x?} seq {}", setup, self.setup_seq);
        }
        self.post_event(ctx, [lo, hi, self.setup_seq & 0xffff, TRB_SETUP_PACKET_EVENT << 10]);
    }

    /// The PC sends `data` on the OUT endpoints: queue it and complete the
    /// receives that waited for it.
    pub fn host_send(&mut self, ctx: &mut Ctx, data: &[u8]) {
        self.out_data.extend(data.iter().copied());
        let waiting = std::mem::take(&mut self.out_waiting);
        for ep in 0..32 {
            if waiting & (1 << ep) != 0 {
                self.run_ring(ctx, ep);
            }
        }
    }

    /// Process endpoint `ep`'s transfer ring after its doorbell: walk the
    /// TRBs the controller owns, move their data, and post a transfer
    /// event for each that asks for one (IOC).
    fn run_ring(&mut self, ctx: &mut Ctx, ep: u32) {
        let (mut deq, mut dcs) = self.ep_deq(ctx, ep);
        // Bytes moved since the last Event Data TRB.
        let mut ed_bytes = 0usize;
        // The endpoint index is (endpoint << 1) | dir_in, EP0 being index 0
        // (as in Linux' tegra-xudc); the low bit is the direction for
        // dedicated endpoints. EP0 uses each data-stage TRB's own direction.
        for _ in 0..256 {
            let mut raw = [0u8; 16];
            ctx.dma_read(deq, &mut raw);
            let w = |i: usize| u32::from_le_bytes(raw[4 * i..4 * i + 4].try_into().unwrap());
            let (control, status) = (w(3), w(2));
            if control & 1 != dcs {
                break; // owned by the guest: nothing more to do
            }
            let ty = (control >> 10) & 0x3f;
            if ty == TRB_LINK {
                deq = (w(0) & !0xf) as u64 | (w(1) as u64) << 32;
                if control & (1 << 1) != 0 {
                    dcs ^= 1;
                }
                continue;
            }
            let ptr = (w(0) as u64) | (w(1) as u64) << 32;
            // Bits 16:0; TD size above them.
            let len = (status & 0x1_ffff) as usize;
            let dir_in = match ty {
                TRB_DATA_STAGE => control & (1 << 16) != 0, // data_stage_dir
                _ => ep & 1 != 0,                           // dedicated endpoint parity
            };
            // A receive on a data endpoint waits for the PC to send
            // something (completing it empty makes the driver post the next
            // one at once, without end): stop here, it stays pending.
            if ty == TRB_NORMAL && !dir_in && ep != 0 && self.out_data.is_empty() {
                self.out_waiting |= 1 << ep;
                break;
            }
            let mut residual = 0u32;
            if ty == TRB_NORMAL || ty == TRB_DATA_STAGE {
                if dir_in {
                    // Device -> host: collect the bytes for a host bridge.
                    let mut buf = vec![0u8; len];
                    ctx.dma_read(ptr, &mut buf);
                    if ep == 0 {
                        self.ep0_in.extend_from_slice(&buf);
                    } else {
                        self.in_data.extend_from_slice(&buf);
                    }
                } else {
                    // Host -> device: fill the buffer from queued host data.
                    let mut buf = vec![0u8; len];
                    let n = buf.iter_mut().filter_map(|b| self.out_data.pop_front().map(|h| *b = h)).count();
                    ctx.dma_write(ptr, &buf);
                    residual = (len - n) as u32;
                }
            }
            if self.log {
                crate::info!(
                    "XUDC: ep{} TRB {:#x} type {} len {} {} residual {}",
                    ep, deq, ty, len, if dir_in { "IN" } else { "OUT" }, residual
                );
            }
            if ep == 0 && ty == TRB_STATUS_STAGE {
                self.ep0_done = true;
            }
            if ty == TRB_EVENT_DATA {
                if control & (1 << 5) != 0 {
                    // The cookie, the bytes since the last event data TRB.
                    let moved = std::mem::take(&mut ed_bytes) as u32 & 0xff_ffff;
                    self.post_event(ctx, [w(0), w(1), moved | COMP_SUCCESS << 24, TRB_TRANSFER_EVENT << 10 | ep << 16 | EVENT_ED]);
                }
            } else if control & (1 << 5) != 0 {
                // IOC: transfer event (TRB pointer, residual | code, ep).
                self.post_event(
                    ctx,
                    [deq as u32, (deq >> 32) as u32, residual | COMP_SUCCESS << 24, TRB_TRANSFER_EVENT << 10 | ep << 16],
                );
            }
            if ty == TRB_NORMAL || ty == TRB_DATA_STAGE {
                ed_bytes += len - residual as usize;
            }
            deq += 16;
        }
        self.set_ep_deq(ctx, ep, deq, dcs);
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

/// The enumeration a PC does when the console is plugged in, one control
/// request at a time.
#[derive(Default)]
struct HostEnum {
    step: usize,
    /// When the current request went out (or the port connected).
    since: u64,
    waiting: bool,
    finished: bool,
    last: [u8; 8],
    device: Vec<u8>,
    config: Vec<u8>,
    langid: u16,
    /// String descriptor indices still to read, and the ones read.
    string_queue: Vec<u8>,
    strings: Vec<(u8, String)>,
    configured: bool,
}

/// USB descriptor types.
const DESC_DEVICE: u8 = 1;
const DESC_CONFIG: u8 = 2;
const DESC_STRING: u8 = 3;
const DESC_INTERFACE: u8 = 4;
const DESC_ENDPOINT: u8 = 5;

fn get_descriptor(ty: u8, index: u8, langid: u16, len: u16) -> [u8; 8] {
    let l = langid.to_le_bytes();
    let n = len.to_le_bytes();
    [0x80, 6, index, ty, l[0], l[1], n[0], n[1]]
}

impl HostEnum {
    /// The next SETUP packet, or None when enumeration is complete.
    fn next_request(&mut self) -> Option<[u8; 8]> {
        loop {
            let r = match self.step {
                0 => Some(get_descriptor(DESC_DEVICE, 0, 0, 18)),
                // SET_ADDRESS 1.
                1 => Some([0, 5, 1, 0, 0, 0, 0, 0]),
                2 => Some(get_descriptor(DESC_CONFIG, 0, 0, 9)),
                3 => {
                    let total = self.config.get(2..4).map_or(9, |b| u16::from_le_bytes([b[0], b[1]]));
                    Some(get_descriptor(DESC_CONFIG, 0, 0, total))
                }
                4 => Some(get_descriptor(DESC_STRING, 0, 0, 255)),
                5 => match self.string_queue.first() {
                    Some(&i) => Some(get_descriptor(DESC_STRING, i, self.langid, 255)),
                    None => {
                        self.step += 1;
                        continue;
                    }
                },
                6 => {
                    // SET_CONFIGURATION with the first configuration's value.
                    let v = self.config.get(5).copied().unwrap_or(1);
                    Some([0, 9, v, 0, 0, 0, 0, 0])
                }
                _ => None,
            };
            return r;
        }
    }

    /// The console's answer to the last request (None: it stalled).
    fn answer(&mut self, data: Option<Vec<u8>>) {
        match self.step {
            0 => match data {
                Some(d) if d.len() >= 18 => {
                    self.device = d[..18].to_vec();
                    self.step += 1;
                }
                _ => {
                    crate::warn!("USB host: no device descriptor ({:02x?})", data);
                    self.step = 99;
                }
            },
            2 | 3 => match data {
                Some(d) if d.len() >= 9 => {
                    self.config = d;
                    self.step += 1;
                    if self.step == 4 {
                        // Strings of the device and of its interfaces.
                        let mut q: Vec<u8> = self.device.get(14..17).map(|s| s.to_vec()).unwrap_or_default();
                        for desc in descriptors(&self.config) {
                            if desc.get(1) == Some(&DESC_INTERFACE) {
                                q.extend(desc.get(8).copied());
                            }
                        }
                        q.retain(|&i| i != 0);
                        q.sort_unstable();
                        q.dedup();
                        self.string_queue = q;
                    }
                }
                _ => {
                    crate::warn!("USB host: no configuration descriptor ({:02x?})", data);
                    self.step = 99;
                }
            },
            4 => {
                self.langid = data.as_ref().and_then(|d| d.get(2..4)).map_or(0x0409, |b| u16::from_le_bytes([b[0], b[1]]));
                self.step += 1;
            }
            5 => {
                let i = self.string_queue.remove(0);
                if let Some(d) = data {
                    let units: Vec<u16> = d.get(2..).unwrap_or(&[]).chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
                    self.strings.push((i, String::from_utf16_lossy(&units)));
                }
            }
            6 => {
                self.configured = data.is_some();
                self.step += 1;
            }
            _ => self.step += 1,
        }
    }

    fn string(&self, i: u8) -> String {
        self.strings.iter().find(|s| s.0 == i).map_or(String::new(), |s| format!(" \"{}\"", s.1))
    }

    /// Log what the console offers.
    fn report(&self) {
        let d = &self.device;
        if d.len() < 18 {
            return;
        }
        let w = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        crate::info!(
            "USB host: device {:04x}:{:04x} (USB {:x}.{:02x}, class {:02x}/{:02x}/{:02x}, version {:x}){}{}{}",
            w(8), w(10), d[3], d[2], d[4], d[5], d[6], w(12), self.string(d[14]), self.string(d[15]), self.string(d[16])
        );
        for desc in descriptors(&self.config) {
            match desc.get(1).copied() {
                Some(DESC_CONFIG) if desc.len() >= 9 => crate::info!("USB host:   configuration {} with {} interface(s), attributes {:#x}, {} mA", desc[5], desc[4], desc[7], desc[8] as u32 * 2),
                Some(DESC_INTERFACE) if desc.len() >= 9 => crate::info!(
                    "USB host:   interface {} alt {}: class {:02x}/{:02x}/{:02x}, {} endpoint(s){}",
                    desc[2], desc[3], desc[5], desc[6], desc[7], desc[4], self.string(desc[8])
                ),
                Some(DESC_ENDPOINT) if desc.len() >= 7 => crate::info!(
                    "USB host:     endpoint {:#04x} {} {}, max packet {}",
                    desc[2],
                    if desc[2] & 0x80 != 0 { "IN" } else { "OUT" },
                    ["control", "isochronous", "bulk", "interrupt"][(desc[3] & 3) as usize],
                    u16::from_le_bytes([desc[4], desc[5]]) & 0x7ff
                ),
                _ => {}
            }
        }
        crate::info!("USB host: {}", if self.configured { "configured" } else { "SET_CONFIGURATION was refused" });
    }
}

/// The descriptors in a configuration descriptor set.
fn descriptors(set: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 2 <= set.len() {
        let n = set[i] as usize;
        if n < 2 || i + n > set.len() {
            break;
        }
        out.push(&set[i..i + n]);
        i += n;
    }
    out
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
                // Halting EP0 (device context index 1) stalls the
                // control transfer.
                // EP0 (index 0) halted: the console stalls the request.
                if off == EP_HALT && val & 1 != 0 && self.regs.get(EP_HALT) & 1 == 0 {
                    self.ep0_stalled = true;
                }
                // A halt or pause takes effect at once and reports the
                // state change of every endpoint whose bit changed.
                let changed = self.regs.get(off) ^ val;
                self.regs.set(off, val);
                self.regs.set(EP_STCHG, self.regs.get(EP_STCHG) | changed);
            }
            DB => {
                self.regs.set(DB, val);
                let ep = (val >> 8) & 0xff;
                if self.log {
                    crate::info!("XUDC: doorbell endpoint {} stream {}", ep, val >> 16);
                }
                self.run_ring(ctx, ep);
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};
    use crate::soc::map::DRAM_BASE;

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

    /// A GET_DESCRIPTOR control transfer: the host sends SETUP, the device
    /// queues a data-stage IN TRB (its descriptor) and a status TRB; the
    /// bytes reach the host and each stage posts a transfer event.
    #[test]
    fn ep0_control_transfer_in() {
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xudc::new();

        // Event ring: one segment of 16 TRBs at 0x80001000.
        let erst = DRAM_BASE + 0x1000;
        x.regs.set(ERST0BALO, erst as u32);
        x.regs.set(ERSTSZ, 16);
        x.regs.set(EREPLO, erst as u32 | EREPLO_ECS);
        // Endpoint context array at 0x80002000; EP0 = index 0.
        let ecp = DRAM_BASE + 0x2000;
        x.regs.set(ECPLO, ecp as u32);
        // EP0's transfer ring at 0x80003000, cycle 1.
        let ring = DRAM_BASE + 0x3000;
        ctx.dma_write(ecp + 8, &(ring as u32 | 1).to_le_bytes());

        // Host SETUP: GET_DESCRIPTOR(device), wLength 18.
        x.host_setup(&mut ctx, [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00]);
        // The setup event carries the packet and sequence number.
        let ev = rd(&mut ctx, erst, 16);
        assert_eq!(&ev[0..8], &[0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00]);
        assert_eq!(u32::from_le_bytes(ev[12..16].try_into().unwrap()) >> 10 & 0x3f, TRB_SETUP_PACKET_EVENT);

        // The device puts its 18-byte descriptor at 0x80004000 and queues a
        // data-stage IN TRB (IOC) then a status TRB (IOC).
        let desc: Vec<u8> = (0..18u8).collect();
        let dbuf = DRAM_BASE + 0x4000;
        ctx.dma_write(dbuf, &desc);
        let trb = |data: u64, len: u32, ty: u32, dir_in: bool| {
            let mut t = [0u8; 16];
            t[0..4].copy_from_slice(&(data as u32).to_le_bytes());
            t[4..8].copy_from_slice(&((data >> 32) as u32).to_le_bytes());
            t[8..12].copy_from_slice(&len.to_le_bytes());
            let ctrl = 1 | 1 << 5 | ty << 10 | if dir_in { 1 << 16 } else { 0 };
            t[12..16].copy_from_slice(&ctrl.to_le_bytes());
            t
        };
        ctx.dma_write(ring, &trb(dbuf, 18, TRB_DATA_STAGE, true));
        ctx.dma_write(ring + 16, &trb(0, 0, TRB_STATUS_STAGE, false));

        // Ring EP0's doorbell (device context index 1).
        x.write(DB, 1 << 16, &mut ctx);

        // The device's descriptor reached the host-facing buffer.
        assert_eq!(x.ep0_in, desc);
        // Two transfer events followed the setup event, pointing at the TRBs.
        let e1 = rd(&mut ctx, erst + 16, 16);
        let e2 = rd(&mut ctx, erst + 32, 16);
        assert_eq!(u32::from_le_bytes(e1[12..16].try_into().unwrap()) >> 10 & 0x3f, TRB_TRANSFER_EVENT);
        assert_eq!(u64::from_le_bytes([e1[0], e1[1], e1[2], e1[3], e1[4], e1[5], e1[6], e1[7]]), ring);
        assert_eq!(u64::from_le_bytes([e2[0], e2[1], e2[2], e2[3], e2[4], e2[5], e2[6], e2[7]]), ring + 16);
        // The interrupt line is asserted (event pending).
        assert_ne!(x.regs.get(ST) & ST_IP, 0);

        // As Horizon does it: a data stage whose length word carries a TD
        // size (bits 21:17), then an Event Data TRB with the driver's
        // cookie; the status stage comes later, on its own doorbell.
        x.in_data.clear();
        x.ep0_in.clear();
        x.ep0_done = false;
        x.host_setup(&mut ctx, [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00]);
        let ring2 = ring + 32;
        ctx.dma_write(ring2, &trb(dbuf, 1 << 17 | 18, TRB_DATA_STAGE, true));
        let mut ed = trb(0x1234_5678_9abc, 0, TRB_EVENT_DATA, false);
        ed[12] |= 1 << 5; // IOC
        ctx.dma_write(ring2 + 16, &ed);
        x.write(DB, 2 << 16, &mut ctx);
        assert_eq!(x.ep0_in, desc, "the TD size is not part of the length");
        // (The data stage's own IOC event at +64, then the Event Data one.)
        let ev = rd(&mut ctx, erst + 80, 16);
        assert_eq!(&ev[0..8], &0x1234_5678_9abcu64.to_le_bytes(), "the event carries the cookie");
        let w2 = u32::from_le_bytes(ev[8..12].try_into().unwrap());
        let w3 = u32::from_le_bytes(ev[12..16].try_into().unwrap());
        assert_eq!((w2 & 0xff_ffff, w3 >> 10 & 0x3f, w3 & EVENT_ED), (18, TRB_TRANSFER_EVENT, EVENT_ED));
        assert!(!x.ep0_done, "done only with the status stage");
    }

    /// The host side walks device descriptor, address, configuration,
    /// strings and SET_CONFIGURATION, and parses what it got.
    #[test]
    fn host_enumeration_sequence() {
        let mut h = HostEnum::default();
        let dev = [18u8, 1, 0, 2, 0, 0, 0, 64, 0x7e, 0x05, 0x00, 0x30, 0x00, 0x01, 1, 2, 0, 1];
        assert_eq!(h.next_request(), Some(get_descriptor(DESC_DEVICE, 0, 0, 18)));
        h.answer(Some(dev.to_vec()));
        assert_eq!(h.next_request(), Some([0, 5, 1, 0, 0, 0, 0, 0]));
        h.answer(Some(vec![]));
        let config = [9u8, 2, 32, 0, 1, 1, 0, 0x80, 250, 9, 4, 0, 0, 2, 0xff, 0xff, 0xff, 3, 7, 5, 0x81, 2, 0, 2, 0, 7, 5, 0x01, 2, 0, 2, 0];
        assert_eq!(h.next_request(), Some(get_descriptor(DESC_CONFIG, 0, 0, 9)));
        h.answer(Some(config[..9].to_vec()));
        assert_eq!(h.next_request(), Some(get_descriptor(DESC_CONFIG, 0, 0, 32)));
        h.answer(Some(config.to_vec()));
        assert_eq!(h.next_request(), Some(get_descriptor(DESC_STRING, 0, 0, 255)));
        h.answer(Some(vec![4, 3, 0x09, 0x04]));
        // Manufacturer, product and the interface's string.
        for i in [1u8, 2, 3] {
            assert_eq!(h.next_request(), Some(get_descriptor(DESC_STRING, i, 0x0409, 255)));
            h.answer(Some(vec![4, 3, b'A' + i, 0]));
        }
        assert_eq!(h.next_request(), Some([0, 9, 1, 0, 0, 0, 0, 0]));
        h.answer(Some(vec![]));
        assert!(h.configured);
        assert_eq!(h.next_request(), None);
        assert_eq!(h.string(3), " \"D\"");
    }

    /// The TM bridge passes the data endpoints' bytes to a TCP client and
    /// back.
    #[test]
    fn the_tm_bridge_passes_bytes_both_ways() {
        use std::io::{Read, Write};
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xudc::new();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let port = listener.local_addr().unwrap().port();
        let mut b = TmBridge { listener, client: None, log: false };
        let mut pc = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        pc.set_read_timeout(Some(std::time::Duration::from_secs(5))).unwrap();
        // The console sent something on its IN endpoint.
        x.in_data.extend_from_slice(b"hello");
        for _ in 0..100 {
            b.poll(&mut x, &mut ctx);
            if x.in_data.is_empty() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let mut got = [0u8; 5];
        pc.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"hello");
        // The PC answers: it reaches the OUT side.
        pc.write_all(&[9, 8, 7]).unwrap();
        for _ in 0..100 {
            b.poll(&mut x, &mut ctx);
            if !x.out_data.is_empty() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert_eq!(x.out_data.iter().copied().collect::<Vec<_>>(), vec![9, 8, 7]);
    }

    /// A receive on a data endpoint stays pending until the PC sends.
    #[test]
    fn a_bulk_receive_waits_for_the_pc() {
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xudc::new();
        let erst = DRAM_BASE + 0x1000;
        x.regs.set(ERST0BALO, erst as u32);
        x.regs.set(ERSTSZ, 16);
        x.regs.set(EREPLO, erst as u32 | EREPLO_ECS);
        let ecp = DRAM_BASE + 0x2000;
        x.regs.set(ECPLO, ecp as u32);
        // EP1 OUT = index 2: its ring holds one 32-byte receive (IOC).
        let ring = DRAM_BASE + 0x3000;
        ctx.dma_write(ecp + 2 * EP_CTX_SIZE + 8, &(ring as u32 | 1).to_le_bytes());
        let buf = DRAM_BASE + 0x4000;
        let mut t = [0u8; 16];
        t[0..4].copy_from_slice(&(buf as u32).to_le_bytes());
        t[8..12].copy_from_slice(&32u32.to_le_bytes());
        t[12..16].copy_from_slice(&(1u32 | 1 << 5 | TRB_NORMAL << 10).to_le_bytes());
        ctx.dma_write(ring, &t);
        x.write(DB, 2 << 8, &mut ctx);
        // Nothing sent yet: no event, the receive stays pending.
        assert_eq!(x.regs.get(ST) & ST_IP, 0);
        assert_eq!(rd(&mut ctx, erst, 16), vec![0; 16]);
        // The PC sends 5 bytes: they land and the receive completes.
        x.host_send(&mut ctx, &[1, 2, 3, 4, 5]);
        assert_eq!(rd(&mut ctx, buf, 5), vec![1, 2, 3, 4, 5]);
        let e = rd(&mut ctx, erst, 16);
        assert_eq!(u32::from_le_bytes(e[8..12].try_into().unwrap()) & 0xff_ffff, 27, "residual");
        assert_ne!(x.regs.get(ST) & ST_IP, 0);
    }

    /// An OUT transfer: queued host data is written into the TRB buffer,
    /// and the residual counts what the host did not supply.
    #[test]
    fn ep0_control_transfer_out() {
        let mut m = mem();
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut m, clock: &clock, sig: &mut sig, cpu: 5, iommu: None };
        let mut x = Xudc::new();
        let erst = DRAM_BASE + 0x1000;
        x.regs.set(ERST0BALO, erst as u32);
        x.regs.set(ERSTSZ, 16);
        x.regs.set(EREPLO, erst as u32 | EREPLO_ECS);
        let ecp = DRAM_BASE + 0x2000;
        x.regs.set(ECPLO, ecp as u32);
        let ring = DRAM_BASE + 0x3000;
        ctx.dma_write(ecp + 8, &(ring as u32 | 1).to_le_bytes());

        x.out_data.extend([0xaa, 0xbb, 0xcc]);
        let buf = DRAM_BASE + 0x4000;
        let mut t = [0u8; 16];
        t[0..4].copy_from_slice(&(buf as u32).to_le_bytes());
        t[8..12].copy_from_slice(&8u32.to_le_bytes());
        let ctrl: u32 = 1 | 1 << 5 | TRB_DATA_STAGE << 10; // OUT (dir bit clear)
        t[12..16].copy_from_slice(&ctrl.to_le_bytes());
        ctx.dma_write(ring, &t);
        x.write(DB, 1 << 16, &mut ctx);

        assert_eq!(rd(&mut ctx, buf, 3), vec![0xaa, 0xbb, 0xcc]);
        // Transfer event residual: 8 asked, 3 supplied -> 5.
        let e = rd(&mut ctx, erst, 16);
        assert_eq!(u32::from_le_bytes(e[8..12].try_into().unwrap()) & 0xff_ffff, 5);
    }
}
