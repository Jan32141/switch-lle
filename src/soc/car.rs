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
/// PLLC2 / PLLC3 (PLLCX) report their lock in bit 26 of the base.
const PLLCX_BASES: [u32; 2] = [0x4e8, 0x4fc];
const PLLCX_LOCK: u32 = 1 << 26;
/// PLLRE reports its lock in bit 27 of MISC0 (Linux' clk-tegra210).
const PLLRE_MISC0: u32 = 0x4c8;
const PLLRE_MISC_LOCK: u32 = 1 << 27;
const PLLE_BASE: u32 = 0x0e8;
const UTMIP_PLL_CFG1: u32 = 0x484;

/// Power-on reset values of plain configuration registers (clock source
/// dividers and parents, PLL misc/output controls) that drivers read back
/// before changing them.
const RESET_VALUES: &[(u32, u32)] = &[
    // Super clock burst policies come out of reset in the IDLE state (Linux'
    // clk-super BUGs on any state but IDLE or RUN).
    (0x028, 0x1000_0000), // SCLK_BURST_POLICY
    // PLL bases: dividers as they come out of reset (lock bits are synthesised).
    (0x080, 0x0010_8002), // PLLC_BASE
    (0x0a0, 0x0011_5408), // PLLP_BASE
    (0x0b0, 0x0080_3003), // PLLA_BASE
    (0x0d0, 0x0021_1001), // PLLD_BASE
    (0x0e0, 0x0000_2401), // PLLX_BASE
    (0x0e8, 0x0e00_7d02), // PLLE_BASE
    (0x0ec, 0x0000_6200), // PLLE_MISC
    (0x068, 0x0000_5c00), // PLLE_SS_CNTL
    (0x06c, 0x0000_0010), // PLLE_MISC1
    (0x48c, 0x0200_2070), // PLLE_AUX
    (0x524, 0x0000_0105), // PLLE_AUX1
    (0x51c, 0x0200_380d), // XUSBIO_PLL_CFG0
    (0x4b8, 0x0004_1401), // PLLD2_BASE
    (0x4c4, 0x0000_4104), // PLLREFE_BASE
    (0x4e8, 0x0010_8002), // PLLC2_BASE
    (0x4fc, 0x0010_8002), // PLLC3_BASE
    (0x590, 0x0004_1401), // PLLDP_BASE
    (0x5a4, 0x000c_2302), // PLLC4_BASE
    (0x5e8, 0x0000_2a02), // PLLMB_BASE
    (0x6a4, 0x0010_8002), // PLLA1_BASE
    (0x088, 0x4000_0000), // PLLC_MISC
    (0x08c, 0x0800_0000), // PLLC_MISC_1
    (0x0a8, 0x0002_0002), // PLLP_OUTB
    (0x0ac, 0x0004_0000), // PLLP_MISC
    (0x0b4, 0x0000_0002), // PLLA_OUT
    (0x0c4, 0x0002_0002), // PLLU_OUTA
    (0x100, 0xd000_0000), // CLK_SOURCE_I2S2
    (0x104, 0xd000_0000), // CLK_SOURCE_I2S3
    (0x108, 0xc000_0000), // CLK_SOURCE_SPDIF_OUT
    (0x110, 0xc000_0000), // CLK_SOURCE_PWM
    (0x118, 0xc000_0000), // CLK_SOURCE_SPI2
    (0x11c, 0xc000_0000), // CLK_SOURCE_SPI3
    (0x134, 0xc000_0000), // CLK_SOURCE_SPI1
    (0x13c, 0xc000_0000), // CLK_SOURCE_DISP2
    (0x148, 0x8000_0000), // CLK_SOURCE_VI
    (0x154, 0xc000_0000), // CLK_SOURCE_SDMMC2
    (0x17c, 0xc000_0002), // CLK_SOURCE_UARTB
    (0x180, 0x8000_0000), // CLK_SOURCE_HOST1X
    (0x198, 0xc000_0000), // CLK_SOURCE_I2C2
    (0x19c, 0x6018_0000), // CLK_SOURCE_EMC
    (0x1a0, 0xc000_0002), // CLK_SOURCE_UARTC
    (0x1b4, 0xc000_0000), // CLK_SOURCE_SPI4
    (0x1b8, 0xc000_0000), // CLK_SOURCE_I2C3
    (0x1bc, 0xc000_0000), // CLK_SOURCE_SDMMC3
    (0x1c0, 0xc000_0002), // CLK_SOURCE_UARTD
    (0x1cc, 0xc000_0000), // CLK_SOURCE_OWR
    (0x1d8, 0xd000_0000), // CLK_SOURCE_I2S1
    (0x368, 0x1000_0000), // CCLKG_BURST_POLICY
    (0x370, 0x1000_0000), // CCLKLP_BURST_POLICY
    (0x388, 0x0700_0200), // CPU_SOFTRST_CTRL2
    (0x3b4, 0xc000_0000), // CLK_SOURCE_MSELECT
    (0x3bc, 0xd000_0000), // CLK_SOURCE_I2S4
    (0x3c0, 0xd000_0000), // CLK_SOURCE_I2S5
    (0x3c4, 0xc000_0000), // CLK_SOURCE_I2C4
    (0x3d0, 0xd000_0000), // CLK_SOURCE_AHUB
    (0x3e4, 0xc000_0000), // CLK_SOURCE_HDA2CODEC_2X
    (0x3ec, 0x6000_0000), // CLK_SOURCE_EXTPERIPH1
    (0x3fc, 0xc000_0000), // CLK_SOURCE_I2C_SLOW
    (0x410, 0xc000_0000), // CLK_SOURCE_SOR1
    (0x428, 0xc000_0000), // CLK_SOURCE_HDA
    (0x488, 0x4131_8015), // UTMIP_PLL_CFG2
    (0x4c8, 0x4100_0000), // PLLREFE_MISC
    (0x4cc, 0x0002_0002), // PLLREFE_OUT
    (0x4ec, 0x4000_0000), // PLLC2_MISC_0
    (0x4f0, 0x0800_0000), // PLLC2_MISC_1
    (0x500, 0x4000_0000), // PLLC3_MISC_0
    (0x504, 0x0800_0000), // PLLC3_MISC_1
    (0x518, 0x0000_0008), // PLLX_MISC_3
    (0x52c, 0x0200_000f), // UTMIPLL_HW_PWRDN_CFG0
    (0x534, 0x8002_a80f), // XUSB_PLL_CFG0
    (0x548, 0x0000_0001), // PLLX_HW_CTRL_CFG
    (0x570, 0x1000_0000), // PLLD2_SS_CFG
    (0x598, 0x1000_0000), // PLLDP_SS_CFG
    (0x5d0, 0x1f72_0005), // PLLC_MISC_2
    (0x5e4, 0x0000_0002), // PLLC4_OUT
    (0x610, 0x0400_0000), // CLK_SOURCE_XUSB_SS
    (0x628, 0x4000_0000), // CLK_SOURCE_ENTROPY
    (0x62c, 0xd000_0000), // CLK_SOURCE_DVFS_REF
    (0x630, 0xd000_0000), // CLK_SOURCE_DVFS_SOC
    (0x644, 0x4000_0000), // CLK_SOURCE_SOC_THERM
    (0x65c, 0xc000_0000), // CLK_SOURCE_I2C6
    (0x678, 0xc000_0000), // CLK_SOURCE_VIC
    (0x67c, 0x0003_0000), // PLLP_OUTC
    (0x680, 0x3000_0000), // PLLP_MISC1
    (0x698, 0xe000_0000), // CLK_SOURCE_NVDEC
    (0x69c, 0xe000_0000), // CLK_SOURCE_NVJPG
    (0x6a0, 0x8000_0000), // CLK_SOURCE_NVENC
    (0x6a8, 0x4000_0000), // PLLA1_MISC_0
    (0x6ac, 0x0800_0000), // PLLA1_MISC_1
    (0x6c0, 0xc000_0000), // CLK_SOURCE_APE
    (0x6c4, 0xc000_0000), // CLK_SOURCE_QSPI
    (0x6d4, 0x4000_0000), // CLK_SOURCE_MAUD
    (0x6d8, 0xc000_0000), // CLK_SOURCE_TSECB
    (0x6e0, 0x1000_6666), // ACLK_BURST_POLICY
    (0x710, 0xc000_0002), // CLK_SOURCE_UARTAPE
];

pub struct Car {
    regs: RegFile,
    /// Bits 0..3 CPURESETn, 16..19 CORERESETn, 29 non-CPU reset.
    cpug_reset: u32,
}

impl Car {
    pub fn new() -> Car {
        let mut regs = RegFile::default();
        for &(off, v) in RESET_VALUES {
            if crate::legacy!("CAR") && (off == 0x028 || off == 0x370) {
                continue; // SCLK / CCLKLP burst policies: added for Linux
            }
            regs.set(off, v);
        }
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
            o if PLLCX_BASES.contains(&o) && !crate::legacy!("CAR") => v | PLL_LOCK | PLLCX_LOCK,
            o if PLL_BASES.contains(&o) => v | PLL_LOCK,
            PLLRE_MISC0 if !crate::legacy!("CAR") => v | PLLRE_MISC_LOCK,
            _ => v,
        }
    }
}
