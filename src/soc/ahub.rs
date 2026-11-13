//! The APE's audio path below AMISC (0x702c0000..0x702ec000): the audio
//! hub (AHUB: ADMAIF, XBAR, I2S, ...) at 0x702d0000 and the audio DMA
//! (ADMA) at 0x702e2000. Both the CCPLEX and the ADSP reach it.
//!
//! How Horizon plays sound: the audio service sets up I2S1 (to the
//! ALC5639 codec), routes ADMAIF TX1 to it through the XBAR, and starts an
//! ADMA channel in continuous mode reading a ring buffer in memory towards
//! ADMAIF TX1. The ADSP then keeps that ring filled ahead of the DMA, whose
//! position it reads from TC_STATUS.
//!
//! Modelled: ADMA channels run at the 48 kHz frame rate in emulated time
//! (memory to AHUB reads the ring and plays it on the host through
//! `audio_out`; AHUB to memory writes silence), report their position and
//! raise their interrupt (AGIC SPI 24 + channel) at the end of each
//! period. Everything else in the AHUB is storage. SL_AUDIO_LOG logs every
//! distinct write and the first read of each register.
//!
//! ADMA channel registers (stride 0x80, 22 channels; as in Linux's
//! tegra210-adma): CMD 0x00 [0] enable, SOFT_RESET 0x04, STATUS 0x0c [0]
//! transfer enabled, INT_STATUS 0x10 [0] period done, INT_SET 0x18,
//! INT_CLEAR 0x1c, CTRL 0x24 (TX request [31:28], RX request [27:24],
//! direction [15:12]: 2 AHUB to memory, 4 memory to AHUB), CONFIG 0x28
//! (source / target buffer count - 1 at [30:28] / [26:24]), TC_STATUS 0x30
//! (bytes left in the period), source / target address 0x34 / 0x3c, TC
//! 0x44 (period bytes), XFER_STATUS 0x54 (periods done).

use super::{Ctx, RegFile, REQ_ADSP};
use crate::audio_out::{AudioOut, RATE};
use std::collections::HashSet;

pub const AUDIO_BASE: u64 = 0x702c_0000;

const ADMAIF: u32 = 0x1_0000; // 0x702d0000
const ADMAIF_TX_BASE: u32 = ADMAIF + 0x300;
const ADMAIF_STRIDE: u32 = 0x40;
const ADMAIF_CIF_CTRL: u32 = 0x20;
const ADMA: u32 = 0x2_2000; // 0x702e2000
const ADMA_STRIDE: u32 = 0x80;
pub const ADMA_CHANNELS: usize = 22;
const ADMA_GLOBAL: u32 = ADMA + 0xc00;

const CH_CMD: u32 = 0x00;
const CH_STATUS: u32 = 0x0c;
const CH_INT_STATUS: u32 = 0x10;
const CH_INT_SET: u32 = 0x18;
const CH_INT_CLEAR: u32 = 0x1c;
const CH_CTRL: u32 = 0x24;
const CH_CONFIG: u32 = 0x28;
const CH_TC_STATUS: u32 = 0x30;
const CH_SRC: u32 = 0x34;
const CH_TRG: u32 = 0x3c;
const CH_TC: u32 = 0x44;
const CH_XFER_STATUS: u32 = 0x54;

const DIR_AHUB2MEM: u32 = 2;
const DIR_MEM2AHUB: u32 = 4;

/// The first ADMA channel's interrupt in the AGIC (SPI 24).
pub const ADMA_IRQ_BASE: usize = 32 + 24;

/// At most this much audio is caught up in one step (after a pause).
const MAX_STEP_FRAMES: u64 = RATE as u64 / 10;

fn log_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SL_AUDIO_LOG").is_some())
}

/// Which block an offset (from `AUDIO_BASE`) belongs to, for logs.
fn block(off: u32) -> &'static str {
    match off + AUDIO_BASE as u32 {
        0x702d_0000..=0x702d_07ff => "ADMAIF",
        0x702d_0800..=0x702d_0fff => "XBAR",
        0x702d_1000..=0x702d_14ff => "I2S",
        0x702d_2000..=0x702d_23ff => "SFC",
        0x702d_3000..=0x702d_37ff => "AMX",
        0x702d_3800..=0x702d_3fff => "ADX",
        0x702d_4000..=0x702d_42ff => "DMIC",
        0x702d_8000..=0x702d_83ff => "AFC",
        0x702d_8800..=0x702d_88ff => "OPE",
        0x702d_8c00..=0x702d_8cff => "SPKPROT",
        0x702d_9000..=0x702d_93ff => "MVC",
        0x702d_a000..=0x702d_a3ff => "AMIXER",
        0x702e_2000..=0x702e_2bff => "ADMA ch",
        0x702e_2c00..=0x702e_2fff => "ADMA global",
        _ => "APE",
    }
}

#[derive(Default, Clone, Copy)]
struct Channel {
    running: bool,
    /// Bytes into the ring.
    pos: u32,
    periods: u32,
    irq: bool,
}

#[derive(Default)]
pub struct AudioHub {
    regs: RegFile,
    ch: [Channel; ADMA_CHANNELS],
    /// Emulated µs of the last step, and the frame-rate remainder.
    last_us: Option<u64>,
    frac: u64,
    out: Option<AudioOut>,
    seen_reads: HashSet<u32>,
    seen_writes: HashSet<(u32, u32)>,
}

/// The ADMA channel an offset belongs to, and the register in it.
fn adma_reg(off: u32) -> Option<(usize, u32)> {
    let rel = off.checked_sub(ADMA)?;
    let ch = (rel / ADMA_STRIDE) as usize;
    (ch < ADMA_CHANNELS).then_some((ch, rel % ADMA_STRIDE))
}

impl AudioHub {
    fn ch_reg(&self, ch: usize, reg: u32) -> u32 {
        self.regs.get(ADMA + ch as u32 * ADMA_STRIDE + reg)
    }

    fn period(&self, ch: usize) -> u32 {
        self.ch_reg(ch, CH_TC) & 0x3fff_fffc
    }

    fn dir(&self, ch: usize) -> u32 {
        (self.ch_reg(ch, CH_CTRL) >> 12) & 0xf
    }

    /// The ring: the period times the buffer count on the memory side.
    fn ring(&self, ch: usize) -> u32 {
        let cfg = self.ch_reg(ch, CH_CONFIG);
        let bufs = if self.dir(ch) == DIR_MEM2AHUB { (cfg >> 28) & 7 } else { (cfg >> 24) & 7 } + 1;
        self.period(ch) * bufs
    }

    /// Bytes per frame in memory: the ADMAIF client side of the channel's
    /// FIFO (client channels [19:16] + 1, client bits [11:8]).
    fn frame_format(&self, ch: usize) -> (u32, u32) {
        let ctrl = self.ch_reg(ch, CH_CTRL);
        let req = if self.dir(ch) == DIR_MEM2AHUB { ctrl >> 28 } else { (ctrl >> 24) & 0xf };
        let base = if self.dir(ch) == DIR_MEM2AHUB { ADMAIF_TX_BASE } else { ADMAIF };
        let cif = self.regs.get(base + req.saturating_sub(1) * ADMAIF_STRIDE + ADMAIF_CIF_CTRL);
        let channels = ((cif >> 16) & 0xf) + 1;
        let bits = match (cif >> 8) & 0xf {
            1 => 8,
            5 => 24,
            7 => 32,
            _ => 16,
        };
        (channels, bits)
    }

    pub fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let v = match adma_reg(off) {
            Some((ch, CH_STATUS)) => self.ch[ch].running as u32,
            Some((ch, CH_INT_STATUS)) => self.ch[ch].irq as u32,
            Some((ch, CH_TC_STATUS)) => {
                let p = self.period(ch);
                if self.ch[ch].running && p != 0 {
                    p - self.ch[ch].pos % p
                } else {
                    0
                }
            }
            Some((ch, CH_XFER_STATUS)) => self.ch[ch].periods,
            _ => self.regs.get(off),
        };
        if log_on() && self.seen_reads.insert(off) && self.seen_reads.len() < 4000 {
            crate::info!("AUDIO: {} read {:#x} by {} = {:#x}", block(off), AUDIO_BASE + off as u64, who(ctx), v);
        }
        v
    }

    pub fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if log_on() && self.seen_writes.insert((off, val)) && self.seen_writes.len() < 8000 {
            crate::info!("AUDIO: {} write {:#x} = {:#x} by {}", block(off), AUDIO_BASE + off as u64, val, who(ctx));
        }
        match adma_reg(off) {
            Some((ch, CH_CMD)) => {
                let on = val & 1 != 0;
                if on && !self.ch[ch].running {
                    self.ch[ch] = Channel { running: true, ..Default::default() };
                    if log_on() {
                        let (n, bits) = self.frame_format(ch);
                        crate::info!(
                            "AUDIO: ADMA channel {} starts: direction {}, ring {:#x} bytes at {:#x}, {} channels of {} bits",
                            ch,
                            self.dir(ch),
                            self.ring(ch),
                            self.ch_reg(ch, if self.dir(ch) == DIR_MEM2AHUB { CH_SRC } else { CH_TRG }),
                            n,
                            bits
                        );
                    }
                } else if !on {
                    self.ch[ch].running = false;
                }
            }
            Some((ch, CH_INT_SET)) => self.ch[ch].irq |= val & 1 != 0,
            Some((ch, CH_INT_CLEAR)) => {
                if val & 1 != 0 {
                    self.ch[ch].irq = false;
                }
            }
            _ => {}
        }
        self.regs.set(off, val);
    }

    pub fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }

    /// The interrupt line of ADMA channel `ch`.
    pub fn adma_irq(&self, ch: usize) -> bool {
        self.ch[ch].irq
    }

    /// Run the ADMA up to the current emulated time. `ctx.iommu` is the
    /// APE's address space. Returns whether an interrupt was raised.
    pub fn step(&mut self, ctx: &mut Ctx) -> bool {
        let now = ctx.clock.us();
        let last = self.last_us.replace(now).unwrap_or(now);
        if !self.ch.iter().any(|c| c.running) || self.regs.get(ADMA_GLOBAL) & 1 == 0 {
            self.frac = 0;
            return false;
        }
        self.frac += now.saturating_sub(last) * RATE as u64;
        let frames = (self.frac / 1_000_000).min(MAX_STEP_FRAMES);
        self.frac %= 1_000_000;
        if frames == 0 {
            return false;
        }
        let mut mix = vec![0i32; frames as usize * 2];
        let mut played = false;
        let mut raised = false;
        for ch in 0..ADMA_CHANNELS {
            if !self.ch[ch].running {
                continue;
            }
            let (period, ring) = (self.period(ch), self.ring(ch));
            if period == 0 || ring == 0 {
                continue;
            }
            let (n, bits) = self.frame_format(ch);
            let frame_bytes = n * bits / 8;
            let bytes = frames as u32 * frame_bytes;
            let dir = self.dir(ch);
            let base = self.ch_reg(ch, if dir == DIR_MEM2AHUB { CH_SRC } else { CH_TRG }) as u64;
            // The bytes this step covers, in ring order.
            let mut data = vec![0u8; bytes as usize];
            let mut done = 0u32;
            let mut pos = self.ch[ch].pos;
            while done < bytes {
                let n = (bytes - done).min(ring - pos);
                let span = &mut data[done as usize..(done + n) as usize];
                if dir == DIR_MEM2AHUB {
                    ctx.dma_read(base + pos as u64, span);
                } else if dir == DIR_AHUB2MEM {
                    // Nothing records: silence.
                    ctx.dma_write(base + pos as u64, span);
                }
                done += n;
                pos = (pos + n) % ring;
            }
            let old = self.ch[ch].pos;
            let crossed = (old % period + bytes) / period;
            if crossed > 0 {
                self.ch[ch].periods = self.ch[ch].periods.wrapping_add(crossed);
                self.ch[ch].irq = true;
                raised = true;
            }
            self.ch[ch].pos = pos;
            if dir == DIR_MEM2AHUB {
                played = true;
                mix_in(&mut mix, &data, n, bits);
            }
        }
        if played {
            let pcm: Vec<i16> = mix.iter().map(|&s| s.clamp(i16::MIN as i32, i16::MAX as i32) as i16).collect();
            self.out.get_or_insert_with(AudioOut::new).push(&pcm);
        }
        raised
    }
}

/// Add interleaved frames (`channels` × `bits`, little endian) to a stereo
/// mix: mono goes to both sides, extra channels are dropped.
fn mix_in(mix: &mut [i32], data: &[u8], channels: u32, bits: u32) {
    let bytes = (bits / 8) as usize;
    let frame = bytes * channels as usize;
    let sample = |f: &[u8], c: usize| -> i32 {
        let s = &f[c * bytes..c * bytes + bytes];
        match bytes {
            1 => (s[0] as i8 as i32) << 8,
            2 => i16::from_le_bytes([s[0], s[1]]) as i32,
            3 => (i32::from_le_bytes([0, s[0], s[1], s[2]])) >> 16,
            _ => i32::from_le_bytes([s[0], s[1], s[2], s[3]]) >> 16,
        }
    };
    for (i, f) in data.chunks_exact(frame).enumerate() {
        let l = sample(f, 0);
        let r = if channels > 1 { sample(f, 1) } else { l };
        mix[2 * i] += l;
        mix[2 * i + 1] += r;
    }
}

fn who(ctx: &Ctx) -> &'static str {
    match ctx.cpu {
        REQ_ADSP => "ADSP",
        4 => "BPMP",
        0..=3 => "CPU",
        _ => "DMA",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    fn mem() -> PhysMem {
        PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x1000_0000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        }
    }

    /// The set-up Horizon's audio service does (channel 0 playing a
    /// 0x800-byte ring through ADMAIF TX1, stereo 16-bit), then 5 ms.
    #[test]
    fn playback_channel_advances_and_interrupts() {
        let mut mem = mem();
        let mut sig = Signals::default();
        let mut hub = AudioHub { out: None, ..Default::default() };
        let mut run = |hub: &mut AudioHub, us: u64, f: &mut dyn FnMut(&mut AudioHub, &mut Ctx)| {
            let clock = Clock { ticks: us, ticks_per_us: 1 };
            let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
            f(hub, &mut ctx);
        };
        std::env::set_var("SL_AUDIO", "0");
        run(&mut hub, 0, &mut |h, c| {
            h.write(ADMAIF_TX_BASE + ADMAIF_CIF_CTRL, 0x4011_3300, c);
            h.write(ADMA_GLOBAL, 1, c);
            h.write(ADMA + CH_CTRL, 0x1000_4202, c);
            h.write(ADMA + CH_CONFIG, 0x0050_0001, c);
            h.write(ADMA + CH_SRC, 0x8082_b300, c);
            h.write(ADMA + CH_TC, 0x800, c);
            h.write(ADMA + CH_CMD, 1, c);
            h.step(c);
            assert_eq!(h.read(ADMA + CH_TC_STATUS, c), 0x800);
            assert_eq!(h.read(ADMA + CH_STATUS, c), 1);
        });
        // 5 ms at 48 kHz = 240 frames of 4 bytes.
        run(&mut hub, 5_000, &mut |h, c| {
            assert!(!h.step(c));
            assert_eq!(h.read(ADMA + CH_TC_STATUS, c), 0x800 - 240 * 4);
        });
        // Past the end of the 0x800-byte period: wraps and interrupts.
        run(&mut hub, 11_000, &mut |h, c| {
            assert!(h.step(c));
            assert!(h.adma_irq(0));
            assert_eq!(h.read(ADMA + CH_XFER_STATUS, c), 1);
            assert_eq!(h.read(ADMA + CH_TC_STATUS, c), 0x800 - (528 * 4 - 0x800));
            h.write(ADMA + CH_INT_CLEAR, 1, c);
            assert!(!h.adma_irq(0));
        });
    }

    #[test]
    fn mono_and_32_bit_frames_mix_to_stereo() {
        let mut mix = vec![0i32; 4];
        mix_in(&mut mix, &[0x00, 0x10, 0x00, 0x20], 1, 16);
        assert_eq!(mix, [0x1000, 0x1000, 0x2000, 0x2000]);
        let mut mix = vec![0i32; 2];
        mix_in(&mut mix, &[0, 0, 0x34, 0x12, 0, 0, 0xcd, 0xab], 2, 32);
        assert_eq!(mix, [0x1234, 0xabcd_u16 as i16 as i32]);
    }
}
