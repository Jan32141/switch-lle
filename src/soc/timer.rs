//! TMR block at 0x60005000: the free-running microsecond counter (TIMERUS),
//! the legacy one-shot/periodic timers TMR0..TMR9, and the watchdogs.
//!
//! Layout used by boot firmware:
//!   0x010 TIMERUS_CNTR_1US     – microseconds since reset (read only)
//!   0x014 TIMERUS_USEC_CFG     – oscillator divider (stored only)
//!   0x03C TIMERUS_CNTR_FREEZE
//!   TMR n: PTV (+0) and PCR (+4) at 0x000,0x008 (TMR0/1), 0x050,0x058 (TMR2/3),
//!          0x060.. (TMR4..13, 8 bytes apart). TMR0..9 count microseconds,
//!          TMR10..13 (Linux' per-CPU clock event timers) the 19.2 MHz
//!          oscillator. Their interrupts are the GIC SPIs in `SPI`.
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

const TIMERS: usize = 14;

/// The Tegra interrupt (GIC SPI) of each timer (Linux' tegra210.dtsi).
pub const SPI: [usize; TIMERS] = [0, 1, 41, 42, 121, 122, 152, 153, 154, 155, 176, 177, 178, 179];

/// Whether timer `n` counts the oscillator (19.2 MHz) instead of microseconds.
fn counts_osc(n: usize) -> bool {
    n >= 10
}

/// Watchdogs WDT0..WDT4, at WDT_base = 0x100 + n*0x20.
const WDTS: usize = 5;
const WDT_COMMAND: u32 = 0x08;
const WDT_UNLOCK_PATTERN: u32 = 0x0c;
const WDT_UNLOCK: u32 = 0xc45a;
const WDT_CMD_START: u32 = 1 << 0;
const WDT_CMD_DISABLE: u32 = 1 << 1;
/// Emulated time a watchdog runs before it fires its system reset. The
/// hardware value (four ticks of a ~1 µs source) is far shorter, but the
/// emulator's notion of elapsed time between a bootloader arming the
/// watchdog and halting/spinning overruns that, so a faithful few-µs timeout
/// would preempt a phase mid-setup. This is a generous fallback: a phase that
/// arms the watchdog and then *halts* is rebooted the instant it goes idle
/// (see Machine::run_inner), well before this; the timeout only matters for a
/// phase that arms it and then *busy-spins* (`b .`), such as the secure
/// monitor rebooting itself.
const WDT_TIMEOUT_US: u64 = 100_000;

pub struct Timer {
    regs: RegFile,
    timers: [LegacyTimer; TIMERS],
    /// Emulated clock tick at which each armed watchdog fires its reset.
    wdt_deadline: [Option<u64>; WDTS],
    /// Whether the unlock pattern (0xC45A) has been written to each watchdog
    /// since its last disable; the hardware honours a disable only then, which
    /// also keeps stray writes (e.g. a bootloader running off into junk) from
    /// cancelling a pending reset.
    wdt_unlocked: [bool; WDTS],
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
    (0..TIMERS).find_map(|n| {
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
        Timer {
            regs,
            timers: [LegacyTimer::default(); TIMERS],
            wdt_deadline: [None; WDTS],
            wdt_unlocked: [false; WDTS],
        }
    }

    /// Timer `n`'s count now: microseconds or oscillator ticks.
    fn now(n: usize, clock: &super::Clock) -> u64 {
        if counts_osc(n) { clock.cntpct() } else { clock.us() }
    }

    fn update_all(&mut self, clock: &super::Clock) {
        let (us, osc) = (clock.us(), clock.cntpct());
        self.update(us, osc);
    }

    fn update(&mut self, now_us: u64, now_osc: u64) {
        for (n, t) in self.timers.iter_mut().enumerate() {
            let now = if counts_osc(n) { now_osc } else { now_us };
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

    /// Whether each timer has an interrupt pending (bit n = TMRn).
    pub fn pending_mask(&mut self, clock: &super::Clock) -> u32 {
        self.update_all(clock);
        self.timers.iter().enumerate().fold(0, |m, (i, t)| m | ((t.pending as u32) << i))
    }

    /// Whether any armed watchdog has reached its reset deadline.
    pub fn watchdog_reset_due(&self, clock: &super::Clock) -> bool {
        self.wdt_deadline.iter().any(|d| d.is_some_and(|dl| clock.ticks >= dl))
    }

    /// Whether any watchdog is armed (its reset is pending).
    pub fn any_watchdog_armed(&self) -> bool {
        self.wdt_deadline.iter().any(|d| d.is_some())
    }

    /// Cancel all pending watchdog resets (after one has fired / on reboot).
    pub fn disarm_watchdogs(&mut self) {
        self.wdt_deadline = [None; WDTS];
        self.wdt_unlocked = [false; WDTS];
    }

    /// Clock ticks until the next enabled timer expires.
    pub fn next_expiry(&self, clock: &super::Clock) -> Option<u64> {
        self.timers
            .iter()
            .enumerate()
            .filter(|(_, t)| t.ptv & PTV_EN != 0 && !t.pending)
            .map(|(n, t)| {
                let end = t.start_us + (t.ptv & 0x1fff_ffff) as u64 + 1;
                if counts_osc(n) {
                    clock.ticks_until_cnt(end)
                } else {
                    (end * clock.ticks_per_us).saturating_sub(clock.ticks)
                }
            })
            .min()
    }
}

impl Default for Timer {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Timer {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        if off == TIMERUS_CNTR_1US {
            return ctx.clock.us() as u32;
        }
        if let Some((n, is_pcr)) = timer_index(off) {
            self.update_all(ctx.clock);
            let now = Self::now(n, ctx.clock);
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
                t.start_us = Self::now(n, ctx.clock);
            }
            return;
        }
        if (0x100..0x200).contains(&off) {
            crate::trace!("watchdog write {:#x} = {:#x}", off, val);
            let n = ((off - 0x100) / 0x20) as usize;
            let reg = (off - 0x100) % 0x20;
            if n < WDTS {
                if reg == WDT_UNLOCK_PATTERN {
                    // The unlock pattern enables the next disable.
                    self.wdt_unlocked[n] = (val & 0xffff) == WDT_UNLOCK;
                } else if reg == WDT_COMMAND {
                    if val & WDT_CMD_START != 0 {
                        // A watchdog that fires a system reset was armed. A
                        // bootloader phase arms it and then halts or busy-spins,
                        // expecting the reset to re-enter it for its next phase.
                        let deadline = ctx.clock.ticks
                            .saturating_add(WDT_TIMEOUT_US.saturating_mul(ctx.clock.ticks_per_us));
                        if self.wdt_deadline[n].is_none() {
                            crate::info!(
                                "TMR: watchdog {} armed (WDT_COMMAND = {:#x}); system reset in \
                                 ~{} ms of emulated time, or sooner if the machine goes idle",
                                n, val, WDT_TIMEOUT_US / 1000
                            );
                        }
                        self.wdt_deadline[n] = Some(deadline);
                    }
                    if val & WDT_CMD_DISABLE != 0 && self.wdt_unlocked[n] {
                        // Honour a disable only after the unlock pattern, so a
                        // processor running off into junk can't cancel a reset.
                        self.wdt_deadline[n] = None;
                        self.wdt_unlocked[n] = false;
                    }
                }
            }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn per_cpu_timers_count_the_oscillator() {
        let mut t = Timer::new();
        let mut clock = crate::soc::Clock { ticks: 0, ticks_per_us: 100 };
        // TMR10 at 0x90: periodic, 19200 oscillator ticks (1 ms).
        assert_eq!(timer_index(0x90), Some((10, false)));
        t.timers[10] = LegacyTimer { ptv: PTV_EN | PTV_PER | 19199, start_us: Timer::now(10, &clock), pending: false };
        assert_eq!(t.pending_mask(&clock), 0);
        let wait = t.next_expiry(&clock).unwrap();
        assert!((99_000..=101_000).contains(&wait), "{}", wait);
        clock.ticks += wait;
        assert_eq!(t.pending_mask(&clock), 1 << 10);
        assert_eq!(SPI[10], 176);
    }
}
