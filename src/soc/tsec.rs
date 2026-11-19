//! TSEC at 0x54500000: a Falcon microcontroller with a crypto unit, used by
//! boot software to derive keys.
//!
//! The Falcon CPU is not emulated. Firmware is "loaded" through the DMA
//! registers (the data is ignored) and, when the CPU is started, the run
//! completes at once: the core halts with the success value in MAILBOX1.
//! The keys the firmware would have derived are supplied by the user
//! (`--keys prod.keys`: `tsec_key`, `tsec_root_key_02`). Like the real
//! keygen firmware, a run leaves them in Security Engine key slots, which
//! the bus applies after the write that started the run.

use super::{Ctx, Mmio, RegFile};

pub const FALCON_MAILBOX0: u32 = 0x1040;
pub const FALCON_MAILBOX1: u32 = 0x1044;
pub const FALCON_CPUCTL: u32 = 0x1100;
pub const FALCON_DMATRFCMD: u32 = 0x1118;

const CPUCTL_STARTCPU: u32 = 1 << 1;
const CPUCTL_HALTED: u32 = 1 << 4;
const DMATRFCMD_IDLE: u32 = 1 << 1;

/// MAILBOX1 value Nintendo's and Atmosphère's TSEC firmware report on success.
pub const RESULT_SUCCESS: u32 = 0xB0B0_B0B0;

/// SE key slots the TSEC keygen firmware fills (as used by fusée on a
/// retail unit; development units use slot 11 for the root key).
pub const SE_SLOT_TSEC_ROOT_KEY: usize = 13;
/// Where the root key is on a development unit: fusee and exosphère read
/// the TSEC root key from slot 11 when the fuses say development.
pub const SE_SLOT_TSEC_ROOT_KEY_DEV: usize = 11;
pub const SE_SLOT_TSEC_KEY: usize = 12;

#[derive(Default)]
pub struct Tsec {
    regs: RegFile,
    /// (SE key slot, key) pairs a firmware run produces.
    pub results: Vec<(usize, [u8; 16])>,
    /// A run finished and `results` must be written to the SE.
    pub pending_keys: bool,
    /// Number of firmware runs (for diagnostics).
    pub runs: u32,
}

impl Tsec {
    fn finish(&mut self) {
        self.runs += 1;
        self.regs.set(FALCON_CPUCTL, CPUCTL_HALTED);
        self.regs.set(FALCON_MAILBOX1, RESULT_SUCCESS);
        self.pending_keys = !self.results.is_empty();
        crate::info!(
            "TSEC: firmware run #{} completed without emulation (mailbox0 = {:#x}){}",
            self.runs,
            self.regs.get(FALCON_MAILBOX0),
            if self.results.is_empty() { "; no keys given (--keys), key slots left empty" } else { "" }
        );
    }
}

impl Mmio for Tsec {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        match off {
            FALCON_CPUCTL if val & CPUCTL_STARTCPU != 0 => self.finish(),
            // DMA transfers complete instantly.
            FALCON_DMATRFCMD => self.regs.set(off, (val & !0x1) | DMATRFCMD_IDLE),
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            FALCON_DMATRFCMD => self.regs.get(off) | DMATRFCMD_IDLE,
            _ => self.regs.get(off),
        }
    }
}
