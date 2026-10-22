//! Clock and Reset controller (CAR, "CLK_RST_CONTROLLER") at 0x60006000.
//!
//! Modelled behaviour:
//! * device reset / clock-enable banks L,H,U,V,W,X,Y with their SET/CLR
//!   aliases,
//! * PLL lock bits always read as locked,
//! * CCPLEX (Cortex-A57 cluster) per-core reset via RST_CPU(G)_CMPLX_SET/CLR,
//!   which is how the BPMP starts the main CPU,
//! * the COP (BPMP) reset bit in RST_DEVICES_L.

use super::{Ctx, Mmio, RegFile};

/// (base register, SET alias, CLR alias)
const RST_BANKS: [(u32, u32, u32); 7] = [
    (0x004, 0x300, 0x304), // L
    (0x008, 0x308, 0x30c), // H
    (0x00c, 0x310, 0x314), // U
    (0x358, 0x430, 0x434), // V
    (0x35c, 0x438, 0x43c), // W
    (0x28c, 0x290, 0x294), // X
    (0x2a4, 0x2a8, 0x2ac), // Y
];
const CLK_BANKS: [(u32, u32, u32); 7] = [
    (0x010, 0x320, 0x324), // L
    (0x014, 0x328, 0x32c), // H
    (0x018, 0x330, 0x334), // U
    (0x360, 0x440, 0x444), // V
    (0x364, 0x448, 0x44c), // W
    (0x280, 0x284, 0x288), // X
    (0x298, 0x29c, 0x2a0), // Y
];

pub const RST_DEVICES_L: u32 = 0x004;
const RST_L_COP: u32 = 1 << 1;

const RST_CPU_CMPLX_SET: u32 = 0x340;
const RST_CPU_CMPLX_CLR: u32 = 0x344;
const RST_CPUG_CMPLX_SET: u32 = 0x450;
const RST_CPUG_CMPLX_CLR: u32 = 0x454;

/// PLL *_BASE registers whose bit 27 is the lock flag.
const PLL_BASES: [u32; 14] =
    [0x080, 0x090, 0x0a0, 0x0b0, 0x0c0, 0x0d0, 0x0e0, 0x4b8, 0x4c4, 0x4e8, 0x4fc, 0x590, 0x5a4, 0x5e8];
const PLL_LOCK: u32 = 1 << 27;
const PLLE_MISC: u32 = 0x0ec;
const PLLE_MISC_LOCK: u32 = 1 << 11;
const PLLE_BASE: u32 = 0x0e8;
const UTMIP_PLL_CFG1: u32 = 0x484;

pub struct Car {
    regs: RegFile,
    /// Bits 0..3 CPURESETn, 16..19 CORERESETn, 29 non-CPU reset.
    cpug_reset: u32,
}

impl Car {
    pub fn new() -> Car {
        let mut regs = RegFile::default();
        // Coming out of the BootROM: most devices in reset, COP running.
        regs.set(0x004, 0xffff_fffd); // L: everything but the COP
        regs.set(0x008, 0xffff_ffff);
        regs.set(0x00c, 0xffff_ffff);
        regs.set(0x358, 0xffff_ffff);
        regs.set(0x35c, 0xffff_ffff);
        regs.set(0x28c, 0xffff_ffff);
        regs.set(0x2a4, 0xffff_ffff);
        regs.set(0x010, 0x8000_0130); // CPU, COP, ... clocks
        regs.set(0x050, 0x5000_0071); // OSC_CTRL: 38.4 MHz class oscillator
        // PLLU set up for USB (480 MHz from 38.4 MHz: M 2, N 25, P 1),
        // enabled and locked; Horizon's boot checks this configuration.
        regs.set(0x0c0, 0x4801_1902);
        // UTMIP_PLL_CFG0 as the BootROM leaves it for USB: M 1, N 25.
        regs.set(0x480, 0x0019_0100);
        Car { regs, cpug_reset: 0x200f_000f }
    }

    fn set_cpu_reset(&mut self, new: u32, ctx: &mut Ctx) {
        let old = self.cpug_reset;
        self.cpug_reset = new;
        for core in 0..4 {
            let was = old & (1 << core) != 0;
            let now = new & (1 << core) != 0;
            ctx.sig.ccplex_in_reset[core] = now;
            if was && !now {
                crate::info!("CAR: CCPLEX core {} released from reset", core);
                ctx.sig.ccplex_reset_released[core] = true;
            } else if !was && now {
                crate::info!("CAR: CCPLEX core {} put into reset", core);
            }
        }
    }

    fn update_cop_reset(&mut self, old_l: u32, new_l: u32, ctx: &mut Ctx) {
        let was = old_l & RST_L_COP != 0;
        let now = new_l & RST_L_COP != 0;
        if was != now {
            ctx.sig.bpmp_in_reset = now;
            if !now {
                crate::info!("CAR: BPMP released from reset");
                ctx.sig.bpmp_reset_released = true;
            } else {
                crate::info!("CAR: BPMP put into reset");
            }
        }
    }
}

impl Default for Car {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Car {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        for (base, set, clr) in RST_BANKS.iter().chain(CLK_BANKS.iter()) {
            let new = if off == *set {
                self.regs.get(*base) | val
            } else if off == *clr {
                self.regs.get(*base) & !val
            } else if off == *base {
                val
            } else {
                continue;
            };
            let old = self.regs.get(*base);
            self.regs.set(*base, new);
            if *base == RST_DEVICES_L {
                self.update_cop_reset(old, new, ctx);
            }
            return;
        }
        match off {
            RST_CPU_CMPLX_SET | RST_CPUG_CMPLX_SET => self.set_cpu_reset(self.cpug_reset | val, ctx),
            RST_CPU_CMPLX_CLR | RST_CPUG_CMPLX_CLR => self.set_cpu_reset(self.cpug_reset & !val, ctx),
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        for (base, set, clr) in RST_BANKS.iter().chain(CLK_BANKS.iter()) {
            if off == *set || off == *clr {
                return self.regs.get(*base);
            }
        }
        let v = self.regs.get(off);
        match off {
            RST_CPU_CMPLX_SET | RST_CPU_CMPLX_CLR | RST_CPUG_CMPLX_SET | RST_CPUG_CMPLX_CLR => self.cpug_reset,
            PLLE_BASE => v | (1 << 31),
            PLLE_MISC => v | PLLE_MISC_LOCK,
            UTMIP_PLL_CFG1 => v,
            o if PLL_BASES.contains(&o) => v | PLL_LOCK,
            _ => v,
        }
    }
}
