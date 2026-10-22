//! XUSB pad controller at 0x7009F000: USB2/HSIC pad configuration and the
//! UPHY PLLs that clock the PCIe, USB3 and SATA lanes.
//!
//! Modelled behaviour: the UPHY PLLs (P0 for PCIe/USB3, S0 for SATA)
//! settle at once. CTL_1 reports LOCKDET_STATUS [15] while ENABLE [3] is
//! set, CTL_2 reports CAL_DONE [1] while CAL_EN [0] is set and CTL_8
//! reports RCAL_DONE [31] while RCAL_EN [12] is set. Everything else is
//! storage.

use super::{Ctx, Mmio, RegFile};

/// (CTL_1, CTL_2, CTL_8) of the P0 and S0 UPHY PLLs.
const PLLS: [(u32, u32, u32); 2] = [(0x360, 0x364, 0x37c), (0x860, 0x864, 0x87c)];
const CTL1_ENABLE: u32 = 1 << 3;
const CTL1_LOCKDET_STATUS: u32 = 1 << 15;
const CTL2_CAL_EN: u32 = 1 << 0;
const CTL2_CAL_DONE: u32 = 1 << 1;
const CTL8_RCAL_EN: u32 = 1 << 12;
const CTL8_RCAL_DONE: u32 = 1 << 31;

#[derive(Default)]
pub struct XusbPadctl {
    regs: RegFile,
}

impl XusbPadctl {
    pub fn new() -> XusbPadctl {
        XusbPadctl::default()
    }
}

/// The read-only status bit that follows a control bit, if `off` has one.
fn status_bit(off: u32) -> Option<(u32, u32)> {
    PLLS.iter().find_map(|&(c1, c2, c8)| match off {
        o if o == c1 => Some((CTL1_ENABLE, CTL1_LOCKDET_STATUS)),
        o if o == c2 => Some((CTL2_CAL_EN, CTL2_CAL_DONE)),
        o if o == c8 => Some((CTL8_RCAL_EN, CTL8_RCAL_DONE)),
        _ => None,
    })
}

impl Mmio for XusbPadctl {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        let v = self.regs.get(off);
        match status_bit(off) {
            Some((ctl, status)) if v & ctl != 0 => v | status,
            Some((_, status)) => v & !status,
            None => v,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uphy_pll_reports_lock_and_calibration() {
        let mut p = XusbPadctl::new();
        p.regs.set(0x360, CTL1_ENABLE);
        p.regs.set(0x364, CTL2_CAL_EN);
        p.regs.set(0x87c, CTL8_RCAL_EN);
        assert_ne!(p.peek(0x360) & CTL1_LOCKDET_STATUS, 0);
        assert_ne!(p.peek(0x364) & CTL2_CAL_DONE, 0);
        assert_ne!(p.peek(0x87c) & CTL8_RCAL_DONE, 0);
        p.regs.set(0x364, 0);
        assert_eq!(p.peek(0x364) & CTL2_CAL_DONE, 0);
    }
}
