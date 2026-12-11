//! Power Management Controller at 0x7000E400 (RTC block at 0x7000E000 shares
//! the window and is handled here too).
//!
//! Modelled behaviour:
//! * power partitions: writing PWRGATE_TOGGLE (START | id) flips the
//!   partition's bit in PWRGATE_STATUS immediately and START reads back 0,
//! * PMC_CNTRL.MAIN_RST requests a full reboot,
//! * the 32 kHz RTC counters (seconds / milliseconds, shadowed),
//! * everything else (scratch registers, IO pad control, DPD) is storage.

use super::{Ctx, Mmio, RegFile};

pub const PMC_CNTRL: u32 = 0x000;
pub const PWRGATE_TOGGLE: u32 = 0x030;
pub const PWRGATE_STATUS: u32 = 0x038;
pub const RST_STATUS: u32 = 0x1b4;
/// IO_DPD_REQ / IO_DPD2_REQ: [31:30] code (1 = pads out of deep power
/// down, 2 = into it), [29:0] pads; IO_DPD_STATUS / IO_DPD2_STATUS (the
/// next word) show which pads are in deep power down.
const IO_DPD_REQ: [u32; 2] = [0x1b8, 0x1c0];
const DPD_CODE_OFF: u32 = 1;
const DPD_CODE_ON: u32 = 2;
const CNTRL_MAIN_RST: u32 = 1 << 4;
const CNTRL_PWRREQ_OE: u32 = 1 << 1;
const CNTRL_PWRREQ_POLARITY: u32 = 1 << 2;
const TOGGLE_START: u32 = 1 << 8;

/// Scratch registers the warmboot path reads. The Secure Monitor leaves
/// the warmboot entry address in SCRATCH1 (bootloader code address) and
/// the warmboot config in SCRATCH0.
pub const SCRATCH0: u32 = 0x050;
pub const SCRATCH1: u32 = 0x054;
/// SCRATCH4 holds the warmboot payload's entry in DRAM.
pub const SCRATCH4: u32 = 0x060;
/// SCRATCH0 bits that Horizon / the Secure Monitor set to steer the
/// warmboot path: bit 0 = forced recovery, bit 1 = BOOTROM_FORCE_RCM,
/// bit 31 = Horizon's "we were asleep" marker on some paths.
const PMC_DPD_SAMPLE: u32 = 0x020;
const PMC_DPD_ENABLE: u32 = 0x024;
const PMC_PWR_DET_LATCH: u32 = 0x0a0;
/// CPUPWRGOOD_TIMER and friends — logged only on first write.
const PMC_CPUPWRGOOD_TIMER: u32 = 0x0c8;
const PMC_CPUPWROFF_TIMER: u32 = 0x0cc;
const PMC_SEC_DISABLE: u32 = 0x05c;
const PMC_OSC_EDPD_OVER: u32 = 0x1a4;
const PMC_CLAMP_STATUS: u32 = 0x02c;

/// Partitions powered on after the BootROM: CRAIL (0) is the CPU rail.
/// DISA (18) and DISB (19), the display controllers, come up unpowered:
/// whoever starts first powers them (PWRGATE_TOGGLE flips the state, so a
/// display that read as powered here was switched off by Horizon's boot
/// powering it: black screen after the logo). A bootloader that draws
/// without powering them still can (power gating is not modelled), and a
/// Linux started straight from a payload sees its display as unpowered,
/// as it would on the hardware.
const DEFAULT_POWERED: u32 = (1 << 0) | (1 << 14) | (1 << 15);

pub struct Pmc {
    regs: RegFile,
    pwrgate_status: u32,
    rtc: RegFile,
    rtc_shadow_seconds: u32,
    /// RTC value at emulator start. The Tegra RTC counts from 0 at cold
    /// boot; wall-clock time lives in the PMIC's RTC.
    pub rtc_base_seconds: u64,
}

const GPU_RG_CNTRL: u32 = 0x2d4;

impl Pmc {
    pub fn new() -> Pmc {
        let mut regs = RegFile::default();
        regs.set(0x0, 0);
        // GPU_RG_CNTRL [0]: GPU rail clamp, enabled at power-on (the GPU
        // rail is off); pcv only powers the GPU up from the clamped state.
        regs.set(GPU_RG_CNTRL, 1);
        Pmc {
            regs,
            pwrgate_status: DEFAULT_POWERED,
            rtc: RegFile::default(),
            rtc_shadow_seconds: 0,
            rtc_base_seconds: 0,
        }
    }

    /// Accessor for the scratch registers (used by the machine to emulate
    /// what earlier boot stages leave behind).
    pub fn set_reg(&mut self, off: u32, v: u32) {
        self.regs.set(off, v);
    }

    pub fn reg(&self, off: u32) -> u32 {
        self.regs.get(off)
    }

    pub fn partition_powered(&self, id: u32) -> bool {
        self.pwrgate_status & (1 << id) != 0
    }

    fn rtc_read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let us = ctx.clock.us();
        let secs = self.rtc_base_seconds + us / 1_000_000;
        match off {
            0x04 => 0,                       // RTC_BUSY
            0x08 => secs as u32,             // SECONDS
            0x0c => self.rtc_shadow_seconds, // SHADOW_SECONDS
            0x10 => {
                // MILLI_SECONDS: reading it latches SECONDS into
                // SHADOW_SECONDS so the pair can be read consistently.
                self.rtc_shadow_seconds = secs as u32;
                ((us / 1000) % 1000) as u32
            }
            _ => self.rtc.get(off),
        }
    }
}

impl Default for Pmc {
    fn default() -> Self {
        Self::new()
    }
}

/// A line about an SC7-related PMC write, logged the first time each
/// register changes to a non-zero value. Horizon pokes several of these
/// repeatedly; we only need to see the first setup write to know it hit.
fn sleep_log_once(off: u32, val: u32) {
    use std::sync::Mutex;
    static SEEN: Mutex<Option<std::collections::HashMap<u32, u32>>> = Mutex::new(None);
    let mut g = SEEN.lock().unwrap_or_else(|e| e.into_inner());
    let m = g.get_or_insert_with(Default::default);
    if m.get(&off).copied() == Some(val) || val == 0 {
        return;
    }
    m.insert(off, val);
    let name = match off {
        o if o == PMC_DPD_SAMPLE => "DPD_SAMPLE",
        o if o == PMC_DPD_ENABLE => "DPD_ENABLE",
        o if o == PMC_PWR_DET_LATCH => "PWR_DET_LATCH",
        o if o == PMC_SEC_DISABLE => "SEC_DISABLE",
        o if o == PMC_OSC_EDPD_OVER => "OSC_EDPD_OVER",
        o if o == PMC_CLAMP_STATUS => "CLAMP_STATUS",
        o if o == PMC_CPUPWRGOOD_TIMER => "CPUPWRGOOD_TIMER",
        o if o == PMC_CPUPWROFF_TIMER => "CPUPWROFF_TIMER",
        _ => "?",
    };
    crate::info!("PMC: {} = {:#010x} (SC7 setup)", name, val);
}

/// The device is mapped at RTC_BASE so offsets < 0x400 are RTC.
pub const PMC_OFFSET: u32 = 0x400;

impl Mmio for Pmc {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        if off < PMC_OFFSET {
            return self.rtc_read(off, ctx);
        }
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if off < PMC_OFFSET {
            self.rtc.set(off, val);
            return;
        }
        let o = off - PMC_OFFSET;
        match o {
            PWRGATE_TOGGLE => {
                if val & TOGGLE_START != 0 {
                    let id = val & 0x1f;
                    self.pwrgate_status ^= 1 << id;
                    crate::debug!(
                        "PMC: partition {} powered {}",
                        id,
                        if self.pwrgate_status & (1 << id) != 0 { "on" } else { "off" }
                    );
                }
            }
            o if IO_DPD_REQ.contains(&o) && !crate::legacy!("PMC") => {
                // Deep power down takes effect at once.
                let pads = val & 0x3fff_ffff;
                let status = self.regs.get(o + 4);
                match val >> 30 {
                    DPD_CODE_ON => self.regs.set(o + 4, status | pads),
                    DPD_CODE_OFF => self.regs.set(o + 4, status & !pads),
                    _ => {}
                }
                self.regs.set(o, val);
            }
            PMC_CNTRL => {
                if val & CNTRL_MAIN_RST != 0 {
                    crate::info!("PMC: MAIN_RST - system reboot requested");
                    ctx.sig.reboot_requested = true;
                }
                let changed = self.regs.get(o) ^ val;
                if changed & (CNTRL_PWRREQ_OE | CNTRL_PWRREQ_POLARITY) != 0 {
                    crate::info!(
                        "PMC: CNTRL = {:#010x} (PWRREQ_OE={}, POLARITY={}): SC7 signal to the PMIC",
                        val,
                        (val & CNTRL_PWRREQ_OE != 0) as u8,
                        (val & CNTRL_PWRREQ_POLARITY != 0) as u8
                    );
                }
                self.regs.set(o, val & !CNTRL_MAIN_RST);
            }
            PMC_DPD_SAMPLE | PMC_DPD_ENABLE | PMC_PWR_DET_LATCH
            | PMC_SEC_DISABLE | PMC_OSC_EDPD_OVER | PMC_CLAMP_STATUS
            | PMC_CPUPWRGOOD_TIMER | PMC_CPUPWROFF_TIMER => {
                sleep_log_once(o, val);
                self.regs.set(o, val);
            }
            SCRATCH0 => {
                if val != self.regs.get(o) {
                    crate::info!("PMC: SCRATCH0 = {:#010x} (warmboot flags)", val);
                }
                self.regs.set(o, val);
            }
            SCRATCH1 | SCRATCH4 => {
                if val != 0 && val != self.regs.get(o) {
                    crate::info!(
                        "PMC: SCRATCH{} = {:#010x} (warmboot entry address)",
                        (o - SCRATCH0) / 4,
                        val
                    );
                }
                self.regs.set(o, val);
            }
            _ => self.regs.set(o, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if off < PMC_OFFSET {
            return self.rtc.get(off);
        }
        match off - PMC_OFFSET {
            PWRGATE_TOGGLE => 0,
            PWRGATE_STATUS => self.pwrgate_status,
            o => self.regs.get(o),
        }
    }
}
