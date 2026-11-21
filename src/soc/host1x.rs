//! host1x (0x50000000): the hub that feeds command streams to the
//! multimedia engines, the display and the GPU, and owns the syncpoints
//! they signal completion with.
//!
//! Modelled so far: the syncpoint unit (host1x v5 as on the Tegra X1; the
//! sync registers start at 0x2100). 192 syncpoints are 32-bit counters;
//! the CPU and devices increment them, and each has a threshold that raises
//! the syncpoint interrupt (bitmask registers, one bit per syncpoint):
//!   SYNCPT(i)             0xf80 + 4 * i   counter value
//!   SYNCPT_CPU_INCR       0xf60 + 4 * w   write 1s to increment
//!   SYNCPT_INT_THRESH(i)  0x1380 + 4 * i  interrupt threshold
//!   THRESH_CPU0_INT_STATUS 0xe80 + 4 * w  reached thresholds (write 1 clears)
//!   THRESH_INT_DISABLE    0xf00 + 4 * w   write 1s to disable
//!   THRESH_INT_ENABLE_CPU0 0xf20 + 4 * w  write 1s to enable
//!
//! Channel command DMA (channel n's registers at 0x4000 * n): the CPU
//! fills a ring (DMASTART..DMAEND) with host1x opcodes and moves DMAPUT;
//! host1x runs them from DMAGET up to DMAPUT. Opcodes (top 4 bits):
//! SETCLASS, INCR, NONINCR, MASK, IMM, RESTART, GATHER (a command buffer
//! elsewhere), EXTEND (module locks). Method 0 of every class is
//! INCR_SYNCPT ([7:0] syncpoint, [15:8] condition): the engines' work is
//! not emulated yet, so their increments happen at once.
//! Everything else keeps what is written.

use super::{Ctx, Mmio, RegFile};

pub const NUM_SYNCPTS: usize = 192;
const WORDS: usize = NUM_SYNCPTS / 32;

const SYNC: u32 = 0x2100;
const INT_STATUS: u32 = SYNC + 0xe80;
const INT_DISABLE: u32 = SYNC + 0xf00;
const INT_ENABLE: u32 = SYNC + 0xf20;
const CPU_INCR: u32 = SYNC + 0xf60;
const SYNCPT: u32 = SYNC + 0xf80;
const INT_THRESH: u32 = SYNC + 0x1380;

/// Tegra interrupt number of the syncpoint threshold interrupt.
pub const SYNCPT_IRQ: usize = 65;

/// Channel registers (offsets within a channel's 0x4000 window).
const CH_STRIDE: u32 = 0x4000;
const NUM_CHANNELS: u32 = 9;
const CH_DMAPUT: u32 = 0x18;
const CH_DMAGET: u32 = 0x1c;
const CH_DMACTRL: u32 = 0x24;
/// DMACTRL: [0] stop, [1] reset GET to PUT, [2] init GET.
const DMACTRL_STOP: u32 = 1;
const DMACTRL_GETRST: u32 = 2;

#[derive(Default, Clone, Copy)]
struct Channel {
    get: u32,
    class: u32,
    /// Falcon engines' method interface: the method address (in words)
    /// set by method 0x10, its data written through method 0x11.
    falcon_addr: u32,
}

/// NVENC (class 0x21) falcon methods, in words (byte offset / 4): those of
/// NVIDIA's published NVENC classes (SET_APPLICATION_ID 0x200, EXECUTE
/// 0x300, SET_OUT_ENC_STATUS 0x718, SET_OUT_BITSTREAM 0x71c).
const NVENC_CLASS: u32 = 0x21;
const NVENC_EXECUTE: u32 = 0x300 / 4;
const NVENC_OUT_ENC_STATUS: u32 = 0x718 / 4;
/// Bytes of the encoder's status written per frame.
const NVENC_STATUS_BYTES: usize = 0x100;

pub struct Host1x {
    regs: RegFile,
    channels: [Channel; NUM_CHANNELS as usize],
    value: [u32; NUM_SYNCPTS],
    thresh: [u32; NUM_SYNCPTS],
    status: [u32; WORDS],
    enable: [u32; WORDS],
    /// The last syncpoint read (offset, value) and how many times in a row
    /// it returned the same: a processor spinning on a syncpoint.
    poll: (u32, u32, u32),
    /// NVENC's falcon method values (word address -> value).
    nvenc: std::collections::HashMap<u32, u32>,
    /// The page directories of the video encoder's DMA (its SMMU client),
    /// kept current by the bus.
    pub nvenc_pd: Option<[u64; 4]>,
    /// Frames "encoded" (see `nvenc_execute`).
    pub nvenc_frames: u64,
}

/// Same-value syncpoint reads in a row that count as a processor waiting.
const POLL_WAIT: u32 = 32;

impl Default for Host1x {
    fn default() -> Self {
        Self::new()
    }
}

/// `(base, index)` when `off` is in the per-syncpoint array at `base`.
fn index(off: u32, base: u32, count: usize) -> Option<usize> {
    let i = (off.checked_sub(base)? / 4) as usize;
    (i < count && off & 3 == 0).then_some(i)
}

impl Host1x {
    pub const BASE: u64 = 0x5000_0000;

    pub fn new() -> Host1x {
        Host1x {
            regs: RegFile::default(),
            channels: [Channel::default(); NUM_CHANNELS as usize],
            value: [0; NUM_SYNCPTS],
            thresh: [0; NUM_SYNCPTS],
            status: [0; WORDS],
            enable: [0; WORDS],
            poll: (0, 0, 0),
            nvenc: Default::default(),
            nvenc_pd: None,
            nvenc_frames: 0,
        }
    }

    pub fn syncpt(&self, id: usize) -> u32 {
        self.value.get(id).copied().unwrap_or(0)
    }

    /// Increment syncpoint `id` (from the CPU or a device); `source` names
    /// the requester for SL_SYNCPT_TRACE.
    pub fn incr_from(&mut self, id: usize, source: &str) {
        if traced(id) {
            crate::info!("host1x: syncpoint {:#x} {} -> {} (by {})", id, self.syncpt(id), self.syncpt(id).wrapping_add(1), source);
        }
        self.incr(id);
    }

    /// Increment syncpoint `id` (from the CPU or a device).
    pub fn incr(&mut self, id: usize) {
        if id < NUM_SYNCPTS && self.value[id] < 4 {
            crate::debug!("host1x: syncpoint {} incremented to {}", id, self.value[id] + 1);
        }
        if id < NUM_SYNCPTS {
            self.value[id] = self.value[id].wrapping_add(1);
            self.check(id);
        }
    }

    /// Flag the threshold interrupt once the value has reached it.
    fn check(&mut self, id: usize) {
        if self.value[id].wrapping_sub(self.thresh[id]) as i32 >= 0 {
            self.status[id / 32] |= 1 << (id % 32);
        }
    }

    /// A channel register write; `Some(ch)` when DMAPUT moved on a
    /// running channel.
    fn channel_write(&mut self, off: u32, val: u32) -> Option<usize> {
        let (ch, reg) = ((off / CH_STRIDE) as usize, off % CH_STRIDE);
        if ch >= NUM_CHANNELS as usize || off >= SYNC && ch == 0 || reg >= 0x40 {
            return None;
        }
        match reg {
            CH_DMACTRL if val & DMACTRL_GETRST != 0 => {
                self.channels[ch].get = self.regs.get(off - CH_DMACTRL + CH_DMAPUT);
            }
            CH_DMAPUT if self.regs.get(off - CH_DMAPUT + CH_DMACTRL) & DMACTRL_STOP == 0 => return Some(ch),
            _ => {}
        }
        None
    }

    /// Run channel `ch`'s commands from GET up to PUT.
    fn run_channel(&mut self, ch: usize, ctx: &mut Ctx) {
        let put = self.regs.get(ch as u32 * CH_STRIDE + CH_DMAPUT);
        let mut get = self.channels[ch].get;
        let words = put.wrapping_sub(get) / 4;
        if words == 0 || words > 0x10000 {
            self.channels[ch].get = put;
            return;
        }
        let mut buf = vec![0u8; words as usize * 4];
        ctx.dma_read(get as u64, &mut buf);
        let w: Vec<u32> = buf.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
        if std::env::var_os("SL_HOST1X_LOG").is_some() {
            crate::info!("host1x: channel {} runs {:#x}..{:#x}: {:x?}", ch, get, put, &w[..w.len().min(16)]);
        }
        if let Some(restart) = self.run_words(ch, &w, ctx, 0) {
            get = restart;
        } else {
            get = put;
        }
        self.channels[ch].get = get;
    }

    /// Execute host1x opcodes; returns a RESTART address if one was hit.
    fn run_words(&mut self, ch: usize, w: &[u32], ctx: &mut Ctx, depth: u32) -> Option<u32> {
        let mut i = 0;
        while i < w.len() {
            let op = w[i];
            i += 1;
            let offset = (op >> 16) & 0xfff;
            match op >> 28 {
                0 => {
                    // SETCLASS: offset, class [15:6], mask [5:0].
                    self.channels[ch].class = (op >> 6) & 0x3ff;
                    for b in 0..6 {
                        if op & (1 << b) != 0 {
                            let v = w.get(i).copied().unwrap_or(0);
                            i += 1;
                            self.method(ch, offset + b, v, ctx);
                        }
                    }
                }
                1 | 2 => {
                    // INCR / NONINCR: count [15:0] data words.
                    let n = (op & 0xffff) as usize;
                    for k in 0..n {
                        let v = w.get(i + k).copied().unwrap_or(0);
                        self.method(ch, if op >> 28 == 1 { offset + k as u32 } else { offset }, v, ctx);
                    }
                    i += n;
                }
                3 => {
                    // MASK: one data word per set bit of [15:0].
                    for b in 0..16 {
                        if op & (1 << b) != 0 {
                            let v = w.get(i).copied().unwrap_or(0);
                            i += 1;
                            self.method(ch, offset + b, v, ctx);
                        }
                    }
                }
                4 => self.method(ch, offset, op & 0xffff, ctx),
                5 => return Some((op & 0x0fff_ffff) << 4),
                6 => {
                    // GATHER: count [13:0] words at the next word's address;
                    // [15] insert them as data for offset ([14] incrementing).
                    let n = (op & 0x3fff) as usize;
                    let addr = w.get(i).copied().unwrap_or(0);
                    i += 1;
                    if n == 0 || n > 0x10000 || depth > 4 {
                        continue;
                    }
                    let mut buf = vec![0u8; n * 4];
                    ctx.dma_read(addr as u64, &mut buf);
                    let g: Vec<u32> = buf.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
                    if op & (1 << 15) != 0 {
                        for (k, &v) in g.iter().enumerate() {
                            self.method(ch, if op & (1 << 14) != 0 { offset + k as u32 } else { offset }, v, ctx);
                        }
                    } else {
                        if std::env::var_os("SL_HOST1X_LOG").is_some() {
                            crate::info!("host1x: channel {} gather {:#x} ({} words): {:x?}", ch, addr, n, &g[..g.len().min(24)]);
                        }
                        self.run_words(ch, &g, ctx, depth + 1);
                    }
                }
                _ => {} // EXTEND (module locks) and later opcodes
            }
        }
        None
    }

    /// A method written to the channel's current class.
    fn method(&mut self, ch: usize, offset: u32, v: u32, ctx: &mut Ctx) {
        // SL_HOST1X_LOG: every method with its engine class (0x21 NVENC,
        // 0xf0 NVDEC, 0xc0 NVJPG, 0x5d VIC, 0xe0 TSEC, 0x01 host1x).
        if std::env::var_os("SL_HOST1X_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 20000 {
                crate::info!("host1x: channel {} class {:#x} method {:#05x} = {:#010x}", ch, self.channels[ch].class, offset, v);
            }
        }
        // Falcon method interface of the multimedia engines.
        match offset {
            0x10 => self.channels[ch].falcon_addr = v,
            0x11 if self.channels[ch].class == NVENC_CLASS => {
                let addr = self.channels[ch].falcon_addr;
                self.nvenc.insert(addr, v);
                if addr == NVENC_EXECUTE {
                    self.nvenc_execute(ctx);
                }
            }
            _ => {}
        }
        if offset == 0 {
            // INCR_SYNCPT, in every class's register space.
            self.incr_from((v & 0xff) as usize, "host1x channel");
        }
    }

    /// NVENC EXECUTE. The encoder itself is not emulated: it reports an
    /// encoded frame of 0 bytes without errors (a zeroed status), so a
    /// recorder (grc) gets a valid result instead of whatever the status
    /// buffer held (Horizon fills fresh memory with 0x5a: a bitstream size
    /// of hundreds of MB, and grc crashes copying it).
    fn nvenc_execute(&mut self, ctx: &mut Ctx) {
        let status = (self.nvenc.get(&NVENC_OUT_ENC_STATUS).copied().unwrap_or(0) as u64) << 8;
        self.nvenc_frames += 1;
        if self.nvenc_frames == 1 {
            crate::info!("NVENC: frames are not encoded (status at {:#x} reports 0 bytes)", status);
        }
        if status == 0 {
            return;
        }
        let mut e = Ctx { mem: &mut *ctx.mem, clock: ctx.clock, sig: &mut *ctx.sig, cpu: ctx.cpu, iommu: self.nvenc_pd.or(ctx.iommu) };
        e.dma_write(status, &[0u8; NVENC_STATUS_BYTES]);
    }

    /// Level of the syncpoint interrupt (CPU0 = the CCPLEX).
    pub fn interrupt_line(&self) -> bool {
        self.status.iter().zip(&self.enable).any(|(s, e)| s & e != 0)
    }
}

impl Host1x {
    /// A register write (no device context needed).
    fn store(&mut self, off: u32, val: u32) {
        if let Some(i) = index(off, SYNCPT, NUM_SYNCPTS) {
            if traced(i) {
                crate::info!("host1x: syncpoint {:#x} set to {} (was {})", i, val, self.value[i]);
            }
            // Loading a value that reaches the threshold raises the
            // interrupt like an increment would (software mirrors some
            // syncpoints by writing them).
            let crossed = (self.value[i].wrapping_sub(self.thresh[i]) as i32) < 0 && (val.wrapping_sub(self.thresh[i]) as i32) >= 0;
            self.value[i] = val;
            if crossed {
                self.check(i);
            }
        } else if let Some(i) = index(off, INT_THRESH, NUM_SYNCPTS) {
            if traced(i) {
                crate::info!("host1x: syncpoint {:#x} threshold {} (now {})", i, val, self.value[i]);
            }
            crate::debug!("host1x: syncpoint {} threshold {} (now {})", i, val, self.value[i]);
            self.thresh[i] = val;
            // A threshold that is already reached does not fire by itself;
            // the status is re-evaluated on the next increment.
        } else if let Some(w) = index(off, CPU_INCR, WORDS) {
            for b in 0..32 {
                if val & (1 << b) != 0 {
                    self.incr_from(w * 32 + b, "cpu");
                }
            }
        } else if let Some(w) = index(off, INT_STATUS, WORDS) {
            self.status[w] &= !val;
        } else if let Some(w) = index(off, INT_ENABLE, WORDS) {
            self.enable[w] |= val;
        } else if let Some(w) = index(off, INT_DISABLE, WORDS) {
            self.enable[w] &= !val;
        } else {
            crate::debug!("host1x: w {:#x} <- {:#x}", off, val);
            self.regs.set(off, val);
        }
    }
}

impl Mmio for Host1x {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        // A CCPLEX core reading a syncpoint over and over with no change
        // is waiting for the GPU or the display: tell the machine, which
        // can move time on to the next event instead of running the loop.
        if index(off, SYNCPT, NUM_SYNCPTS).is_some() && ctx.cpu < 4 {
            if (self.poll.0, self.poll.1) == (off, v) {
                self.poll.2 += 1;
                if self.poll.2 >= POLL_WAIT {
                    self.poll.2 = 0;
                    ctx.sig.poll_wait |= 1 << ctx.cpu;
                }
            } else {
                self.poll = (off, v, 0);
            }
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        // SL_HOST1X_LOG=1: log writes outside the syncpoint unit
        // (channels, command DMA), the first few hundred.
        // SL_HOST1X_LOG=all: every write anywhere.
        let all = std::env::var("SL_HOST1X_LOG").is_ok_and(|v| v == "all");
        if (off < SYNC || all) && std::env::var_os("SL_HOST1X_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if all || N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 300 {
                crate::info!("host1x: write {:#x} <- {:#x}", off, val);
            }
        }
        self.store(off, val);
        if let Some(ch) = self.channel_write(off, val) {
            self.run_channel(ch, ctx);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        let (ch, reg) = ((off / CH_STRIDE) as usize, off % CH_STRIDE);
        if reg == CH_DMAGET && ch < NUM_CHANNELS as usize && !(ch == 0 && off >= SYNC) {
            return self.channels[ch].get;
        }
        if let Some(i) = index(off, SYNCPT, NUM_SYNCPTS) {
            self.value[i]
        } else if let Some(i) = index(off, INT_THRESH, NUM_SYNCPTS) {
            self.thresh[i]
        } else if let Some(w) = index(off, INT_STATUS, WORDS) {
            self.status[w]
        } else if let Some(w) = index(off, INT_ENABLE, WORDS) {
            self.enable[w]
        } else if index(off, CPU_INCR, WORDS).is_some() || index(off, INT_DISABLE, WORDS).is_some() {
            0
        } else {
            self.regs.get(off)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn syncpoint_increments_and_threshold_interrupt() {
        let mut h = Host1x::new();
        h.thresh[9] = 2;
        h.enable[0] = 1 << 9;
        h.incr(9);
        assert_eq!(h.peek(SYNCPT + 9 * 4), 1);
        assert!(!h.interrupt_line());
        h.incr(9);
        assert!(h.interrupt_line());
        assert_eq!(h.peek(INT_STATUS), 1 << 9);
        // 0x500030a4 is how nvservices reads syncpoint 9.
        assert_eq!(SYNCPT + 9 * 4, 0x30a4);
    }

    #[test]
    fn nvenc_execute_writes_a_clean_status() {
        // The submission grc makes (from a log): SETCLASS 0x21, then falcon
        // methods through 0x10 / 0x11, EXECUTE last.
        let mut bus = crate::bus::Bus::new(false, 256 << 20);
        let (ring, status) = (0x8100_0000u64, 0x8200_0000u64);
        bus.mem.write_bytes(status, &[0x5a; 0x100]);
        let mut cmds = vec![0x0000_0840u32]; // SETCLASS 0x21
        for (m, v) in [(0x1c0, 0x1200_1103), (0x080, 1), (0x1c6, (status >> 8) as u32), (0x0c0, 0x100)] {
            cmds.extend([0x1010_0002, m, v]); // INCR 0x10, 2 words: method, data
        }
        let bytes: Vec<u8> = cmds.iter().flat_map(|w| w.to_le_bytes()).collect();
        bus.mem.write_bytes(ring, &bytes);
        let base = Host1x::BASE;
        bus.write(base + CH_DMACTRL as u64, 4, 1, 4); // stop
        bus.write(base + CH_DMAPUT as u64, 4, ring, 4);
        bus.write(base + CH_DMACTRL as u64, 4, 7, 4); // reset GET to PUT
        bus.write(base + CH_DMACTRL as u64, 4, 0, 4);
        bus.write(base + CH_DMAPUT as u64, 4, ring + bytes.len() as u64, 4);
        let mut out = [0xffu8; 0x100];
        bus.mem.read_bytes(status, &mut out);
        assert_eq!(out, [0u8; 0x100]);
        assert_eq!(bus.dev.host1x.nvenc_frames, 1);
    }

    #[test]
    fn registers_increment_load_and_acknowledge() {
        let mut h = Host1x::new();
        h.store(SYNCPT + 33 * 4, 5);
        h.store(CPU_INCR + 4, 1 << 1); // syncpoint 33
        h.store(CPU_INCR, 1); // syncpoint 0
        assert_eq!((h.syncpt(33), h.syncpt(0)), (6, 1));
        h.store(INT_THRESH + 33 * 4, 7);
        h.store(INT_ENABLE + 4, 1 << 1);
        h.store(CPU_INCR + 4, 1 << 1);
        assert!(h.interrupt_line());
        h.store(INT_STATUS + 4, 1 << 1);
        assert!(!h.interrupt_line());
        h.store(INT_DISABLE + 4, 1 << 1);
        assert_eq!(h.peek(INT_ENABLE + 4), 0);
    }
}

/// SL_SYNCPT_TRACE=<id>[,<id>...] (hex with 0x or decimal) or `all`: log increments
/// and threshold writes of these syncpoints.
pub fn traced(id: usize) -> bool {
    static ALL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ALL.get_or_init(|| std::env::var("SL_SYNCPT_TRACE").is_ok_and(|v| v == "all")) {
        return true;
    }
    static IDS: std::sync::OnceLock<Vec<usize>> = std::sync::OnceLock::new();
    let ids = IDS.get_or_init(|| {
        std::env::var("SL_SYNCPT_TRACE")
            .map(|v| {
                v.split(',')
                    .filter_map(|s| {
                        let s = s.trim();
                        match s.strip_prefix("0x") {
                            Some(h) => usize::from_str_radix(h, 16).ok(),
                            None => s.parse().ok(),
                        }
                    })
                    .collect()
            })
            .unwrap_or_default()
    });
    ids.contains(&id)
}
