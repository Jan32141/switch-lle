//! The APE's audio path below AMISC (0x702c0000..0x702ec000): the audio
//! hub (AHUB: ADMAIF, XBAR, I2S, ...) at 0x702d0000 and the audio DMA
//! (ADMA) at 0x702e2000. Both the CCPLEX and the ADSP reach it.
//!
//! So far: storage, with every access logged under SL_AUDIO_LOG (writes by
//! value, reads once per register) to learn how the audio path is set up.

use super::{Ctx, RegFile, REQ_ADSP};
use std::collections::HashSet;

pub const AUDIO_BASE: u64 = 0x702c_0000;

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

#[derive(Default)]
pub struct AudioHub {
    regs: RegFile,
    seen_reads: HashSet<u32>,
    seen_writes: HashSet<(u32, u32)>,
}

impl AudioHub {
    pub fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let v = self.regs.get(off);
        if log_on() && self.seen_reads.insert(off) && self.seen_reads.len() < 4000 {
            crate::info!("AUDIO: {} read {:#x} by {} = {:#x}", block(off), AUDIO_BASE + off as u64, who(ctx), v);
        }
        v
    }

    pub fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if log_on() && self.seen_writes.insert((off, val)) && self.seen_writes.len() < 8000 {
            crate::info!("AUDIO: {} write {:#x} = {:#x} by {}", block(off), AUDIO_BASE + off as u64, val, who(ctx));
        }
        self.regs.set(off, val);
    }

    pub fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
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
