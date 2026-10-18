//! TMR block at 0x60005000: the free-running microsecond counter (TIMERUS),
//! the legacy one-shot/periodic timers TMR0..TMR9, and the watchdogs.
//!
//! Layout used by boot firmware:
//!   0x010 TIMERUS_CNTR_1US     – microseconds since reset (read only)
//!   0x014 TIMERUS_USEC_CFG     – oscillator divider (stored only)
//!   0x03C TIMERUS_CNTR_FREEZE
//!   TMR n: PTV (+0) and PCR (+4) at 0x000,0x008 (TMR0/1), 0x050,0x058 (TMR2/3),
//!          0x060.. (TMR4..9, 8 bytes apart)
//!   0x100.. watchdogs (stored only; a fired watchdog is reported, not acted on)

use super::{Ctx, Mmio, RegFile};

pub const TIMERUS_CNTR_1US: u32 = 0x10;
pub const TIMERUS_USEC_CFG: u32 = 0x14;

#[derive(Default, Clone, Copy)]
struct LegacyTimer {
    ptv: u32,
    start_us: u64,
    pending: bool,
}

pub struct Timer {
    regs: RegFile,
    timers: [LegacyTimer; 10],
}

/// Byte offset of TMRn's PTV register.
fn timer_offset(n: usize) -> u32 {
    match n {
        0 => 0x00,
        1 => 0x08,
        2 => 0x50,
        3 => 0x58,
        _ => 0x60 + (n as u32 - 4) * 8,
    }
}

fn timer_index(off: u32) -> Option<(usize, bool)> {
    (0..10).find_map(|n| {
        let b = timer_offset(n);
        if off == b {
            Some((n, false))
        } else if off == b + 4 {
            Some((n, true))
        } else {
            None
        }
    })
}

const PTV_EN: u32 = 1 << 31;
const PTV_PER: u32 = 1 << 30;
const PCR_INTR_CLR: u32 = 1 << 30;

impl Timer {
    pub fn new() -> Timer {
        let mut regs = RegFile::default();
        regs.set(TIMERUS_USEC_CFG, 0x000b); // 12 MHz / (11 + 1)
        Timer { regs, timers: [LegacyTimer::default(); 10] }
    }

    fn update(&mut self, now: u64) {
        for t in self.timers.iter_mut() {
            if t.ptv & PTV_EN == 0 {
                continue;
            }
            let period = (t.ptv & 0x1fff_ffff) as u64 + 1;
            if now >= t.start_us + period {
                t.pending = true;
                if t.ptv & PTV_PER != 0 {
                    t.start_us += period * ((now - t.start_us) / period);
                } else {
                    t.ptv &= !PTV_EN;
                }
            }
        }
    }

    /// Whether any legacy timer has an interrupt pending (bit n = TMRn).
    pub fn pending_mask(&mut self, now: u64) -> u32 {
        self.update(now);
        self.timers.iter().enumerate().fold(0, |m, (i, t)| m | ((t.pending as u32) << i))
    }
}

impl Default for Timer {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Timer {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let now = ctx.clock.us();
        if off == TIMERUS_CNTR_1US {
            return now as u32;
        }
        if let Some((n, is_pcr)) = timer_index(off) {
            self.update(now);
            let t = &self.timers[n];
            let period = (t.ptv & 0x1fff_ffff) as u64 + 1;
            let elapsed = now.saturating_sub(t.start_us);
            let remaining = if t.ptv & PTV_EN != 0 { period.saturating_sub(elapsed % period) } else { 0 };
            return if is_pcr { ((t.pending as u32) << 31) | (remaining as u32 & 0x1fff_ffff) } else { t.ptv };
        }
        self.regs.get(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if let Some((n, is_pcr)) = timer_index(off) {
            let t = &mut self.timers[n];
            if is_pcr {
                if val & PCR_INTR_CLR != 0 {
                    t.pending = false;
                }
            } else {
                t.ptv = val;
                t.start_us = ctx.clock.us();
            }
            return;
        }
        if (0x100..0x200).contains(&off) {
            crate::trace!("watchdog write {:#x} = {:#x}", off, val);
        }
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        if let Some((n, false)) = timer_index(off) {
            return self.timers[n].ptv;
        }
        self.regs.get(off)
    }
}
