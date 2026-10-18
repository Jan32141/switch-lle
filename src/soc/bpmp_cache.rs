//! BPMP (AVP) cache controller at 0x50040000.
//!
//! The emulator has no caches, so maintenance operations complete
//! instantly: writing the maintenance command register (0x028) raises
//! MAINT_DONE in INT_RAW_EVENT (0x048, bit 0); INT_CLEAR (0x04C) clears it.

use super::{Ctx, Mmio, RegFile};

const MAINT_CMD: u32 = 0x028;
const INT_RAW_EVENT: u32 = 0x048;
const INT_CLEAR: u32 = 0x04c;
const MAINT_DONE: u32 = 1 << 0;

#[derive(Default)]
pub struct BpmpCache {
    regs: RegFile,
    raw: u32,
}

impl Mmio for BpmpCache {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        match off {
            MAINT_CMD => {
                self.regs.set(off, val);
                self.raw |= MAINT_DONE;
            }
            INT_CLEAR => self.raw &= !val,
            INT_RAW_EVENT => {}
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            INT_RAW_EVENT => self.raw,
            _ => self.regs.get(off),
        }
    }
}
