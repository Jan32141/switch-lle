//! The PC end of an SDEV's PCIe host bridge (the Xilinx FPGA card,
//! 10ee:7021), as tma's bridge driver expects it. Learned from where the
//! console's tma reads and writes the card; no code from tma here.
//!
//! Registers (BAR0, 32-bit):
//!
//! | reg | |
//! |---|---|
//! | 0x000 | magic: tma writes 0xabcdabcd (0xbcdebcde in one mode) and wants it back |
//! | 0x004 | the PC's ready word: tma clears it, then waits for 0xef05ef05 |
//! | 0x00c | tma writes 0x10001 while setting up |
//! | 0x014 | protocol version: the upper half must be 1 |
//! | 0x03c..0x048 | doorbell of channels 0..3: 1 = look at the queues, 3 = reset |
//! | 0x104, 0x108 | written 0xff, 0x88 while setting up |
//! | 0x10c | a connection nonce tma writes before it rings the doorbell |
//! | 0x110 | nonzero once the PC accepted the connection |
//! | 0x118/0x11c | bus address of a 2 MiB buffer in the console's memory: payloads' 16-byte-aligned part is there |
//!
//! The card raises MSI vector 0 for channel 0 (tma waits on it, five
//! seconds at a time; on a timeout it pings).
//!
//! The card's 2 MiB BAR: the registers (a 4 KiB control page), then two
//! queues of equal size, which tma reads and writes directly; the
//! first tma's sending queue (A), the second its receiving one (B). A queue
//! is a 4 KiB header and 14 slots of 4 KiB + 64 KiB. Header: u32 +0 the
//! consumer's position, u32 +4 the producer's (offsets from the queue's
//! start; both start at the first slot, a dummy). A slot: u32 +0 the next
//! slot's offset (the producer links a slot in by writing it into the
//! slot at its position, then moves its position there), u32 +4 the
//! length and flags (bit 31: a control slot, the whole word a negative
//! code; bit 29: a header follows), u32 +8 the header's length, the
//! header from +0xc, the payload from +0x1000. The consumer clears a
//! slot's length word and moves its position to it once done.
//!
//! Control codes: -2 ping (answered with -4), -4 pong, -1 close, -3 reset,
//! -5 the peer went away.
//!
//! Messages: a header of at least 8 bytes (i32 kind, negative for channel
//! control; u16 channel at +4: 1 is tma's "Control" channel, 0x100 its
//! "tma_hb" one) and the payload.
//!
//! SL_HB_PORT=<port> plays the PC: the card answers the handshake and
//! pings itself and hands the messages to a TCP client on
//! 127.0.0.1:<port>, framed as u32 header length, u32 payload length,
//! header, payload (little endian); a header length of 0xffffffff sends a
//! control code (the second word) instead. SL_HB_LOG=1 logs the traffic.

use std::collections::VecDeque;

/// Device memory as the card sees it (through the SMMU).
pub trait Dma {
    fn read(&mut self, addr: u64, out: &mut [u8]);
    fn write(&mut self, addr: u64, data: &[u8]);

    fn r32(&mut self, addr: u64) -> u32 {
        let mut b = [0u8; 4];
        self.read(addr, &mut b);
        u32::from_le_bytes(b)
    }

    fn w32(&mut self, addr: u64, v: u32) {
        self.write(addr, &v.to_le_bytes());
    }
}

impl Dma for super::Ctx<'_> {
    fn read(&mut self, addr: u64, out: &mut [u8]) {
        self.dma_read(addr, out);
    }

    fn write(&mut self, addr: u64, data: &[u8]) {
        self.dma_write(addr, data);
    }
}

pub const REG_MAGIC: u32 = 0x000;
pub const REG_READY: u32 = 0x004;
pub const REG_SETUP: u32 = 0x00c;
pub const REG_VERSION: u32 = 0x014;
pub const REG_DOORBELL0: u32 = 0x03c;
pub const REG_DOORBELL3: u32 = 0x048;
pub const REG_NONCE: u32 = 0x10c;
pub const REG_ACCEPT: u32 = 0x110;
pub const REG_BUF_LO: u32 = 0x118;
pub const REG_BUF_HI: u32 = 0x11c;

pub const READY: u32 = 0xef05_ef05;
pub const VERSION: u32 = 0x0001_0000;

const BUF_SIZE: u64 = 2 << 20;
const QUEUE_HEADER: u32 = 0x1000;
const PAYLOAD: u32 = 0x10000;
const SLOT: u32 = PAYLOAD + 0x1000;
/// Each queue's size: half of the buffer after the control page, in
/// 8 KiB units.
const QUEUE: u32 = (((BUF_SIZE - 0x1000) & !0x1fff) / 2) as u32;
const SLOTS: u32 = (QUEUE - QUEUE_HEADER) / SLOT;
/// Positions above this are end markers, not slots.
const MARKER: u32 = 0xfffe_fcf0;
const CONTROL: u32 = 1 << 31;
const HAS_HEADER: u32 = 1 << 29;
const MAX_HEADER: u32 = 0x1000 - 0xc;

pub const PING: i32 = -2;
pub const PONG: i32 = -4;

/// A message on the link: data (header, payload) or a control code.
#[derive(Clone, Debug, PartialEq)]
pub enum Msg {
    Data(Vec<u8>, Vec<u8>),
    Control(i32),
}

/// The card's side of the link.
#[derive(Default)]
pub struct HbLink {
    /// Bus address of the DMA buffer.
    pub buf: u64,
    /// Where the queues' memory starts in the `Dma` address space: the
    /// card's own BAR (offset 0, the control page being its registers).
    pub base: u64,
    /// A PC is there (answers the handshake).
    pub pc: bool,
    pub connected: bool,
    nonce: bool,
    doorbell: bool,
    /// Messages for tma not yet in its receiving queue.
    pub to_target: VecDeque<Msg>,
    /// Messages tma sent.
    pub from_target: VecDeque<Msg>,
    pub log: bool,
}

impl HbLink {
    pub fn new(pc: bool, log: bool) -> HbLink {
        HbLink { pc, log, ..Default::default() }
    }

    fn queue_a(&self) -> u64 {
        self.base + 0x1000
    }

    fn queue_b(&self) -> u64 {
        self.base + 0x1000 + QUEUE as u64
    }

    /// A register read: Some(value) where the card answers itself.
    pub fn read(&self, reg: u32, stored: u32) -> Option<u32> {
        match reg {
            REG_VERSION if self.pc => Some(VERSION),
            REG_ACCEPT => Some(self.connected as u32),
            REG_READY | REG_MAGIC => Some(stored),
            _ => None,
        }
    }

    /// A register write; returns the value to store.
    pub fn write(&mut self, reg: u32, val: u32) -> u32 {
        match reg {
            REG_BUF_LO => self.buf = (self.buf & !0xffff_ffff) | val as u64,
            REG_BUF_HI => self.buf = (self.buf & 0xffff_ffff) | (val as u64) << 32,
            // A new connection: whatever was queued belongs to the old one
            // (tma reset its queues already).
            REG_NONCE => {
                if self.connected {
                    crate::info!("host bridge: tma reconnects");
                    self.connected = false;
                    self.to_target.clear();
                }
                self.nonce = true;
            }
            REG_DOORBELL0 => match val {
                1 => self.doorbell = true,
                3 => self.reset(),
                _ => {}
            },
            _ => {}
        }
        val
    }

    /// What register 4 reads after a write of `reg`: the PC answers the
    /// set-up with its ready word.
    pub fn ready_after(&self, reg: u32, val: u32) -> Option<u32> {
        (self.pc && reg == REG_SETUP && val == 0x10001).then_some(READY)
    }

    fn reset(&mut self) {
        if self.connected && self.log {
            crate::info!("host bridge: tma reset the link");
        }
        self.connected = false;
        self.nonce = false;
        self.doorbell = false;
        self.to_target.clear();
    }

    /// Do what the doorbell and the queues ask; true when the card should
    /// raise its interrupt.
    pub fn service(&mut self, mem: &mut dyn Dma, host: &mut dyn Dma) -> bool {
        if !self.pc {
            self.doorbell = false;
            return false;
        }
        let mut irq = false;
        if std::mem::take(&mut self.doorbell) {
            if !self.connected {
                if self.nonce {
                    self.accept(mem);
                    irq = true;
                }
            } else {
                irq |= self.take_sent(mem, host);
            }
        }
        if self.connected {
            irq |= self.post_pending(mem, host);
        }
        irq
    }

    /// Accept tma's connection: the receiving queue starts empty.
    fn accept(&mut self, mem: &mut dyn Dma) {
        let b = self.queue_b();
        mem.w32(b + QUEUE_HEADER as u64, 0);
        mem.w32(b, QUEUE_HEADER);
        mem.w32(b + 4, QUEUE_HEADER);
        self.connected = true;
        crate::info!("host bridge: tma connected (bus address {:#x})", self.buf);
    }

    /// Take what tma posted in its sending queue.
    fn take_sent(&mut self, mem: &mut dyn Dma, host: &mut dyn Dma) -> bool {
        let q = self.queue_a();
        let mut any = false;
        for _ in 0..SLOTS {
            let pos = mem.r32(q);
            if !valid_slot(pos) {
                break;
            }
            let x = mem.r32(q + pos as u64);
            if x == 0 {
                break;
            }
            if x > MARKER {
                crate::info!("host bridge: tma closed the connection ({:#x})", x);
                self.connected = false;
                self.nonce = false;
                self.to_target.clear();
                break;
            }
            if !valid_slot(x) {
                crate::warn!("host bridge: bad slot offset {:#x} in tma's queue", x);
                break;
            }
            let s = q + x as u64;
            let word = mem.r32(s + 4);
            let msg = if word & CONTROL != 0 {
                Msg::Control(word as i32)
            } else {
                let len = (word & !HAS_HEADER).min(PAYLOAD) as usize;
                let mut hdr = Vec::new();
                if word & HAS_HEADER != 0 {
                    hdr = vec![0; mem.r32(s + 8).min(MAX_HEADER) as usize];
                    mem.read(s + 0xc, &mut hdr);
                }
                let mut payload = vec![0; len];
                self.read_payload(mem, host, s + 0x1000, &mut payload);
                Msg::Data(hdr, payload)
            };
            mem.w32(s + 4, 0);
            mem.w32(q, x);
            any = true;
            if self.log {
                crate::info!("host bridge: tma -> PC {}", describe(&msg));
            }
            match msg {
                Msg::Control(PING) => self.to_target.push_back(Msg::Control(PONG)),
                Msg::Control(PONG) => {}
                Msg::Control(c) => {
                    crate::info!("host bridge: tma sent control code {}", c);
                    self.from_target.push_back(Msg::Control(c));
                }
                m => self.from_target.push_back(m),
            }
        }
        any
    }

    /// Put waiting messages into tma's receiving queue.
    fn post_pending(&mut self, mem: &mut dyn Dma, host: &mut dyn Dma) -> bool {
        let mut any = false;
        while let Some(m) = self.to_target.front() {
            if !self.post(mem, host, self.queue_b(), m) {
                break;
            }
            if self.log {
                crate::info!("host bridge: PC -> tma {}", describe(m));
            }
            self.to_target.pop_front();
            any = true;
        }
        any
    }

    /// Post one message into the queue at `q` as its producer; false when
    /// every slot is still in use.
    fn post(&self, mem: &mut dyn Dma, host: &mut dyn Dma, q: u64, m: &Msg) -> bool {
        let pos = mem.r32(q + 4);
        let held = mem.r32(q);
        if !valid_slot(pos) || !valid_slot(held) {
            return false;
        }
        let next = (pos - QUEUE_HEADER) / SLOT + 1;
        let x = QUEUE_HEADER + (next % SLOTS) * SLOT;
        if x == held {
            return false;
        }
        let s = q + x as u64;
        mem.w32(s, 0);
        let word = match m {
            Msg::Control(c) => *c as u32,
            Msg::Data(hdr, payload) => {
                let hdr = &hdr[..hdr.len().min(MAX_HEADER as usize)];
                let payload = &payload[..payload.len().min(PAYLOAD as usize)];
                mem.w32(s + 8, hdr.len() as u32);
                mem.write(s + 0xc, hdr);
                self.write_payload(mem, host, s + 0x1000, payload);
                payload.len() as u32 | if hdr.is_empty() { 0 } else { HAS_HEADER }
            }
        };
        mem.w32(s + 4, word);
        mem.w32(q + pos as u64, x);
        mem.w32(q + 4, x);
        true
    }

    /// Payloads: their 16-byte-aligned part is in the console's buffer at
    /// the bus address tma gave (at the same offset as in the BAR), the
    /// rest in the BAR.
    fn read_payload(&self, mem: &mut dyn Dma, host: &mut dyn Dma, at: u64, out: &mut [u8]) {
        let bulk = if self.buf != 0 { out.len() & !0xf } else { 0 };
        host.read(self.buf + (at - self.base), &mut out[..bulk]);
        mem.read(at + bulk as u64, &mut out[bulk..]);
    }

    fn write_payload(&self, mem: &mut dyn Dma, host: &mut dyn Dma, at: u64, data: &[u8]) {
        mem.write(at, data);
        if self.buf != 0 {
            let bulk = data.len() & !0xf;
            host.write(self.buf + (at - self.base), &data[..bulk]);
        }
    }
}

fn valid_slot(off: u32) -> bool {
    off >= QUEUE_HEADER && off < QUEUE_HEADER + SLOTS * SLOT && (off - QUEUE_HEADER) % SLOT == 0
}

pub fn describe(m: &Msg) -> String {
    match m {
        Msg::Control(c) => format!("control {}", c),
        Msg::Data(h, p) => {
            let hex = |b: &[u8], n: usize| {
                let s: Vec<String> = b.iter().take(n).map(|x| format!("{:02x}", x)).collect();
                s.join(" ") + if b.len() > n { " ..." } else { "" }
            };
            format!("header [{}] payload {} bytes [{}]", hex(h, 32), p.len(), hex(p, 48))
        }
    }
}

/// The TCP end for a client playing the PC (SL_HB_PORT).
pub struct HbHost {
    listener: std::net::TcpListener,
    client: Option<std::net::TcpStream>,
    inbuf: Vec<u8>,
    outbuf: Vec<u8>,
}

impl HbHost {
    pub fn from_env() -> Option<HbHost> {
        let port: u16 = std::env::var("SL_HB_PORT").ok()?.trim().parse().ok()?;
        let listener = match std::net::TcpListener::bind(("127.0.0.1", port)) {
            Ok(l) => l,
            Err(e) => {
                crate::warn!("host bridge: cannot listen on 127.0.0.1:{}: {}", port, e);
                return None;
            }
        };
        listener.set_nonblocking(true).ok()?;
        crate::info!("host bridge: playing the PC; clients on 127.0.0.1:{}", port);
        Some(HbHost { listener, client: None, inbuf: Vec::new(), outbuf: Vec::new() })
    }

    /// Exchange messages with the client.
    pub fn poll(&mut self, link: &mut HbLink) {
        use std::io::{ErrorKind, Read, Write};
        if self.client.is_none() {
            if let Ok((c, addr)) = self.listener.accept() {
                let _ = c.set_nonblocking(true);
                let _ = c.set_nodelay(true);
                crate::info!("host bridge: {} connected", addr);
                self.client = Some(c);
                self.inbuf.clear();
                self.outbuf.clear();
            }
        }
        let Some(c) = self.client.as_mut() else {
            // Nobody there: keep the latest messages only.
            while link.from_target.len() > 256 {
                link.from_target.pop_front();
            }
            return;
        };
        while let Some(m) = link.from_target.pop_front() {
            self.outbuf.extend(frame(&m));
        }
        let mut gone = false;
        let mut buf = [0u8; 65536];
        loop {
            match c.read(&mut buf) {
                Ok(0) => {
                    gone = true;
                    break;
                }
                Ok(n) => self.inbuf.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => {
                    gone = true;
                    break;
                }
            }
        }
        while let Some((m, n)) = unframe(&self.inbuf) {
            self.inbuf.drain(..n);
            link.to_target.push_back(m);
        }
        while !self.outbuf.is_empty() && !gone {
            match c.write(&self.outbuf) {
                Ok(n) => {
                    self.outbuf.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => gone = true,
            }
        }
        if gone {
            crate::info!("host bridge: the client disconnected");
            self.client = None;
        }
    }
}

/// The client framing: u32 header length (0xffffffff: a control code),
/// u32 payload length (or the code), header, payload.
pub fn frame(m: &Msg) -> Vec<u8> {
    let mut v = Vec::new();
    match m {
        Msg::Control(c) => {
            v.extend(u32::MAX.to_le_bytes());
            v.extend((*c as u32).to_le_bytes());
        }
        Msg::Data(h, p) => {
            v.extend((h.len() as u32).to_le_bytes());
            v.extend((p.len() as u32).to_le_bytes());
            v.extend(h);
            v.extend(p);
        }
    }
    v
}

/// One message from the front of `b` and its size in bytes, if complete.
pub fn unframe(b: &[u8]) -> Option<(Msg, usize)> {
    if b.len() < 8 {
        return None;
    }
    let h = u32::from_le_bytes(b[0..4].try_into().unwrap());
    let p = u32::from_le_bytes(b[4..8].try_into().unwrap());
    if h == u32::MAX {
        return Some((Msg::Control(p as i32), 8));
    }
    let (h, p) = (h.min(MAX_HEADER) as usize, p.min(PAYLOAD) as usize);
    let n = 8 + h + p;
    (b.len() >= n).then(|| (Msg::Data(b[8..8 + h].to_vec(), b[8 + h..n].to_vec()), n))
}

#[cfg(test)]
mod tests {
    use super::*;

    const BUF: u64 = 0x10_0000;
    /// Bus address of the console's buffer.
    const HOST: u64 = 0x8000_0000;

    /// The BAR (at BUF) or the console's buffer (at HOST).
    struct Mem(u64, Vec<u8>);

    impl Dma for Mem {
        fn read(&mut self, addr: u64, out: &mut [u8]) {
            let a = (addr - self.0) as usize;
            out.copy_from_slice(&self.1[a..a + out.len()]);
        }

        fn write(&mut self, addr: u64, data: &[u8]) {
            let a = (addr - self.0) as usize;
            self.1[a..a + data.len()].copy_from_slice(data);
        }
    }

    struct Both(Mem, Mem);

    impl Both {
        fn service(&mut self, l: &mut HbLink) -> bool {
            l.service(&mut self.0, &mut self.1)
        }

        fn r32(&mut self, a: u64) -> u32 {
            self.0.r32(a)
        }

        fn w32(&mut self, a: u64, v: u32) {
            self.0.w32(a, v)
        }

        /// A payload as tma lays it out: the aligned part in the console's
        /// buffer, the rest in the BAR.
        fn write_payload(&mut self, at: u64, p: &[u8]) {
            let bulk = p.len() & !0xf;
            self.1.write(HOST + (at - BUF), &p[..bulk]);
            self.0.write(at + bulk as u64, &p[bulk..]);
        }

        fn read_payload(&mut self, at: u64, p: &mut [u8]) {
            let bulk = p.len() & !0xf;
            self.1.read(HOST + (at - BUF), &mut p[..bulk]);
            self.0.read(at + bulk as u64, &mut p[bulk..]);
        }
    }

    fn linked() -> (HbLink, Both) {
        let mut l = HbLink::new(true, false);
        l.base = BUF;
        let mut m = Both(Mem(BUF, vec![0; BUF_SIZE as usize]), Mem(HOST, vec![0; BUF_SIZE as usize]));
        l.write(REG_BUF_LO, HOST as u32);
        l.write(REG_BUF_HI, 0);
        // tma's sending queue after its reset.
        let qa = BUF + 0x1000;
        m.w32(qa, QUEUE_HEADER);
        m.w32(qa + 4, QUEUE_HEADER);
        assert_eq!(l.ready_after(REG_SETUP, 0x10001), Some(READY));
        assert_eq!(l.read(REG_VERSION, 0), Some(VERSION));
        l.write(REG_NONCE, 0x1234);
        assert_eq!(l.read(REG_ACCEPT, 0), Some(0));
        l.write(REG_DOORBELL0, 1);
        assert!(m.service(&mut l));
        assert_eq!(l.read(REG_ACCEPT, 0), Some(1));
        (l, m)
    }

    /// tma's way of posting: the slot at its position links the new one.
    fn tma_post(m: &mut Both, slot: u32, word: u32, hdr: &[u8], payload: &[u8]) {
        let q = BUF + 0x1000;
        let s = q + slot as u64;
        m.w32(s, 0);
        m.write_payload(s + 0x1000, payload);
        if !hdr.is_empty() {
            m.w32(s + 8, hdr.len() as u32);
            m.0.write(s + 0xc, hdr);
        }
        m.w32(s + 4, word);
        let pos = m.r32(q + 4);
        m.w32(q + pos as u64, slot);
        m.w32(q + 4, slot);
    }

    /// tma's way of reading: follow the next offsets from its position.
    fn tma_read(m: &mut Both, cur: &mut u32) -> Option<(u32, Vec<u8>, Vec<u8>)> {
        let q = BUF + 0x1000 + QUEUE as u64;
        let x = m.r32(q + *cur as u64);
        if x == 0 {
            return None;
        }
        let s = q + x as u64;
        let w = m.r32(s + 4);
        let mut hdr = vec![0; if w & HAS_HEADER != 0 { m.r32(s + 8) as usize } else { 0 }];
        m.0.read(s + 0xc, &mut hdr);
        let mut p = vec![0; if w & CONTROL != 0 { 0 } else { (w & !HAS_HEADER) as usize }];
        m.read_payload(s + 0x1000, &mut p);
        m.w32(q, x);
        *cur = x;
        Some((w, hdr, p))
    }

    #[test]
    fn long_payloads_go_through_the_consoles_buffer() {
        let (mut l, mut m) = linked();
        let body: Vec<u8> = (0..40u8).collect();
        let s1 = QUEUE_HEADER + SLOT;
        tma_post(&mut m, s1, 40 | HAS_HEADER, &[0x30, 0, 0, 0, 1, 0, 8, 0], &body);
        l.write(REG_DOORBELL0, 1);
        m.service(&mut l);
        assert_eq!(l.from_target.pop_front(), Some(Msg::Data(vec![0x30, 0, 0, 0, 1, 0, 8, 0], body.clone())));
        l.to_target.push_back(Msg::Data(vec![0x30, 0, 0, 0, 1, 0, 8, 0], body.clone()));
        m.service(&mut l);
        let mut cur = QUEUE_HEADER;
        assert_eq!(tma_read(&mut m, &mut cur).unwrap().2, body);
    }

    #[test]
    fn the_queues_have_fourteen_slots() {
        assert_eq!(QUEUE, 0xff000);
        assert_eq!(SLOTS, 14);
    }

    #[test]
    fn tma_messages_reach_the_pc_and_pings_are_answered() {
        let (mut l, mut m) = linked();
        let s1 = QUEUE_HEADER + SLOT;
        tma_post(&mut m, s1, 5 | HAS_HEADER, &[1, 2, 3, 4, 1, 0, 8, 0], b"hello");
        tma_post(&mut m, s1 + SLOT, PING as u32, &[], &[]);
        l.write(REG_DOORBELL0, 1);
        assert!(m.service(&mut l));
        assert_eq!(l.from_target.pop_front(), Some(Msg::Data(vec![1, 2, 3, 4, 1, 0, 8, 0], b"hello".to_vec())));
        assert!(l.from_target.is_empty());
        // The card moved its position and cleared the length words.
        let qa = BUF + 0x1000;
        assert_eq!(m.r32(qa), s1 + SLOT);
        assert_eq!(m.r32(qa + s1 as u64 + 4), 0);
        // The pong is in tma's receiving queue.
        let mut cur = QUEUE_HEADER;
        let (w, _, _) = tma_read(&mut m, &mut cur).unwrap();
        assert_eq!(w as i32, PONG);
        assert!(tma_read(&mut m, &mut cur).is_none());
    }

    #[test]
    fn pc_messages_fill_the_receiving_queue_until_tma_frees_slots() {
        let (mut l, mut m) = linked();
        for k in 0..20u8 {
            l.to_target.push_back(Msg::Data(vec![0, 0, 0, 0, 0, 1, 8, 0], vec![k; 3]));
        }
        assert!(m.service(&mut l));
        // 14 slots, one always held by tma: 13 fit.
        assert_eq!(l.to_target.len(), 7);
        let mut cur = QUEUE_HEADER;
        for k in 0..13u8 {
            let (w, h, p) = tma_read(&mut m, &mut cur).expect("a message");
            assert_eq!(w, 3 | HAS_HEADER);
            assert_eq!(h, vec![0, 0, 0, 0, 0, 1, 8, 0]);
            assert_eq!(p, vec![k; 3]);
        }
        assert!(tma_read(&mut m, &mut cur).is_none());
        assert!(m.service(&mut l));
        assert!(l.to_target.is_empty());
        for k in 13..20u8 {
            assert_eq!(tma_read(&mut m, &mut cur).unwrap().2, vec![k; 3]);
        }
    }

    #[test]
    fn a_new_nonce_starts_a_new_connection() {
        let (mut l, mut m) = linked();
        // Some traffic moves the card's producer position.
        l.to_target.push_back(Msg::Control(PONG));
        assert!(m.service(&mut l));
        let qb = BUF + 0x1000 + QUEUE as u64;
        assert_ne!(m.r32(qb + 4), QUEUE_HEADER);
        // tma closes, resets its queues and connects again.
        let qa = BUF + 0x1000;
        let pos = m.r32(qa + 4);
        m.w32(qa + pos as u64, 0xfffe_fcf3);
        l.write(REG_DOORBELL0, 1);
        m.service(&mut l);
        assert_eq!(l.read(REG_ACCEPT, 0), Some(0));
        m.w32(qa, QUEUE_HEADER);
        m.w32(qa + 4, QUEUE_HEADER);
        m.w32(qa + QUEUE_HEADER as u64, 0);
        l.write(REG_NONCE, 0x55);
        l.write(REG_DOORBELL0, 1);
        assert!(m.service(&mut l));
        assert_eq!(l.read(REG_ACCEPT, 0), Some(1));
        assert_eq!(m.r32(qb + 4), QUEUE_HEADER, "the receiving queue starts over");
        // And a reconnect without a close in between also starts over.
        l.to_target.push_back(Msg::Control(PONG));
        m.service(&mut l);
        l.write(REG_NONCE, 0x66);
        l.write(REG_DOORBELL0, 1);
        assert!(m.service(&mut l));
        assert_eq!(m.r32(qb + 4), QUEUE_HEADER);
    }

    #[test]
    fn a_reset_drops_the_connection() {
        let (mut l, mut m) = linked();
        l.write(REG_DOORBELL0, 3);
        assert_eq!(l.read(REG_ACCEPT, 0), Some(0));
        l.write(REG_DOORBELL0, 1);
        assert!(!m.service(&mut l), "no nonce since the reset");
    }

    #[test]
    fn client_framing_round_trips() {
        for m in [Msg::Control(-1), Msg::Data(vec![1; 8], vec![2; 100])] {
            let f = frame(&m);
            assert_eq!(unframe(&f), Some((m, f.len())));
            assert!(unframe(&f[..f.len() - 1]).is_none());
        }
    }
}
