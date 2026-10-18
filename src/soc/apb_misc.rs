//! APB_MISC at 0x70000000: strapping, chip identification, pad control and
//! the pinmux block (0x3000..). Mostly storage with identification values.

use super::{Ctx, Mmio, RegFile};

pub const PP_STRAPPING_OPT_A: u32 = 0x008;
pub const GP_HIDREV: u32 = 0x804;

/// HIDREV fields: [15:8] CHIPID (0x21 = T210), [7:4] MAJORREV
/// (1 = T210 "Erista", 2 = T210B01 "Mariko"), [19:16] MINORREV.
pub fn hidrev(mariko: bool) -> u32 {
    if mariko {
        0x0001_2120
    } else {
        0x0002_2110
    }
}

pub struct ApbMisc {
    regs: RegFile,
}

impl ApbMisc {
    pub fn new(mariko: bool) -> ApbMisc {
        let mut regs = RegFile::default();
        regs.set(GP_HIDREV, hidrev(mariko));
        ApbMisc { regs }
    }

    pub fn set(&mut self, off: u32, v: u32) {
        self.regs.set(off, v);
    }
}

impl Mmio for ApbMisc {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.regs.get(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        if off == GP_HIDREV {
            return;
        }
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
