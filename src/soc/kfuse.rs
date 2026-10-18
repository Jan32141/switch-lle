//! KFUSE at 0x7000FC00: the HDCP key fuses. Software (TSEC loaders) only
//! waits for the block to finish loading and checks that the CRC passed.

use super::{Ctx, Mmio, RegFile};

pub const KFUSE_STATE: u32 = 0x80;
/// STATE: [16] DONE (fuses loaded), [17] CRCPASS.
pub const STATE_DONE: u32 = 1 << 16;
pub const STATE_CRCPASS: u32 = 1 << 17;

#[derive(Default)]
pub struct Kfuse {
    regs: RegFile,
}

impl Mmio for Kfuse {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            KFUSE_STATE => STATE_DONE | STATE_CRCPASS,
            _ => self.regs.get(off),
        }
    }
}
