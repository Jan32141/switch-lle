//! SYSCTR0 at 0x700F0000: the system counter that feeds every core's ARM
//! generic timer (CNTPCT). Firmware enables it and programs the base
//! frequency (CNTFID0, 19.2 MHz on the Switch).
//!
//!   0x000 CNTCR (bit 0 EN, bit 1 HDBG)  0x004 CNTSR
//!   0x008 CNTCV0 (low)  0x00C CNTCV1 (high)  0x020 CNTFID0

use super::{Ctx, Mmio, RegFile};

pub struct SysCtr {
    regs: RegFile,
    /// Offset added to the clock-derived count (writes to CNTCV).
    offset: i128,
}

impl SysCtr {
    pub fn new() -> SysCtr {
        let mut regs = RegFile::default();
        regs.set(0x020, 19_200_000);
        regs.set(0x000, 1);
        SysCtr { regs, offset: 0 }
    }

    fn count(&self, ctx: &Ctx) -> u64 {
        (ctx.clock.cntpct() as i128 + self.offset) as u64
    }
}

impl Default for SysCtr {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for SysCtr {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        match off {
            0x008 => self.count(ctx) as u32,
            0x00c => (self.count(ctx) >> 32) as u32,
            _ => self.regs.get(off),
        }
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            0x008 => {
                let cur = self.count(ctx);
                let new = (cur & !0xffff_ffff) | val as u64;
                self.offset += new as i128 - cur as i128;
            }
            0x00c => {
                let cur = self.count(ctx);
                let new = (cur & 0xffff_ffff) | ((val as u64) << 32);
                self.offset += new as i128 - cur as i128;
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
