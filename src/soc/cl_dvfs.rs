//! CL-DVFS (closed-loop DFLL controller for the CPU rail) at 0x70110000.
//!
//! Modelled behaviour:
//! * MONITOR_CTRL (0x28): selecting a signal (SELECT != 0) makes fresh
//!   data available, MONITOR_DATA (0x2c) bit 16 = NEW,
//! * MONITOR_DATA: the 16-bit sample is the forced output value when
//!   OUTPUT_FORCE (0x24) bit 6 is set, else a counter that advances on
//!   every read (the loop keeps adjusting),
//! * I2C_STS (0x48): the last voltage index sent to the regulator, i.e.
//!   the forced value or a nominal one, shifted left by one,
//! * the rest is storage with the documented reset values.

use super::{Ctx, Mmio, RegFile};

const OUTPUT_FORCE: u32 = 0x24;
const MONITOR_CTRL: u32 = 0x28;
const MONITOR_DATA: u32 = 0x2c;
const I2C_STS: u32 = 0x48;
const DATA_NEW: u32 = 1 << 16;
const FORCE_ENABLE: u32 = 1 << 6;

const RESET_VALUES: &[(u32, u32)] = &[
    (0x04, 0x0000_0006),  // CONFIG
    (0x08, 0x0000_00f0),  // PARAMS
    (0x14, 0x0000_ff40),  // FREQ_REQ
    (0x1c, 0x0000_0810),  // DROOP_CTRL
    (0x20, 0x5020_0000),  // OUTPUT_CFG
    (0x40, 0x0010_f000),  // I2C_CFG
    (0x64, 0x0000_0006),  // DFLL_THROTTLE_CTRL
    (0x68, 0xff40_2000),  // DFLL_THROTTLE_LIGHT
    (0x6c, 0xff40_2000),  // DFLL_THROTTLE_MEDIUM
    (0x70, 0xff40_2000),  // DFLL_THROTTLE_HEAVY
    (0x74, 0x0000_0101),  // CC4_HVC
    (0x16c, 0x0019_0001), // I2C_CLK_DIVISOR
];

pub struct ClDvfs {
    regs: RegFile,
    /// Nominal voltage index reported over I2C when the output is not forced.
    nominal: u32,
}

impl ClDvfs {
    pub fn new(mariko: bool) -> ClDvfs {
        let mut regs = RegFile::default();
        for &(off, v) in RESET_VALUES {
            regs.set(off, v);
        }
        ClDvfs { regs, nominal: if mariko { 0x14 } else { 0x0b } }
    }

    fn forced(&self) -> Option<u32> {
        let f = self.regs.get(OUTPUT_FORCE);
        (f & FORCE_ENABLE != 0).then_some(f & 0x3f)
    }
}

impl Mmio for ClDvfs {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        if off == MONITOR_DATA {
            let v = self.regs.get(off);
            if v & DATA_NEW != 0 {
                let sample = self.forced().unwrap_or((v + 1) & 0xffff);
                self.regs.set(off, DATA_NEW | sample);
            }
        }
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.regs.set(off, val);
        if off == MONITOR_CTRL {
            self.regs.set(MONITOR_DATA, if val & 3 != 0 { DATA_NEW } else { 0 });
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            I2C_STS => self.forced().unwrap_or(self.nominal) << 1,
            _ => self.regs.get(off),
        }
    }
}
