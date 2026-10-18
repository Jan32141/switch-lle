//! VIC (Video Image Compositor) at 0x54340000 — high-level model.
//!
//! The real VIC is a Falcon microcontroller running microcode that drives
//! a fixed-function compositor. Instead of running the microcode, this
//! model implements the operation boot software uses VIC for: rotating a
//! 1280×720 landscape A8R8G8B8 surface into the 720×1280 portrait surface
//! the display controller scans out (the Switch panel is mounted rotated).
//!
//! Register protocol used by the software (offsets from the VIC base):
//!   0x1448 / 0x144C  microcode upload address / data (accepted, ignored)
//!   0x1500           config structure address >> 8 (kept)
//!   0x150C           source surface address >> 8
//!   0x1880           destination surface address >> 8
//!   0x1400           write 1: execute a composition
//!   0x104C           status, 0 = idle (operations complete instantly)

use super::{Ctx, Mmio, RegFile};

const EXECUTE: u32 = 0x1400;
const SRC_SURFACE: u32 = 0x150c;
const DST_SURFACE: u32 = 0x1880;
const STATUS: u32 = 0x104c;

pub const SRC_WIDTH: usize = 1280;
pub const SRC_HEIGHT: usize = 720;

#[derive(Default)]
pub struct Vic {
    regs: RegFile,
    pub compositions: u64,
}

impl Vic {
    /// Rotate the landscape source into the portrait destination:
    /// source pixel (x, y) lands at destination row 1279 - x, column y.
    fn compose(&mut self, ctx: &mut Ctx) {
        let src = (self.regs.get(SRC_SURFACE) as u64) << 8;
        let dst = (self.regs.get(DST_SURFACE) as u64) << 8;
        if src == 0 || dst == 0 {
            return;
        }
        let mut input = vec![0u8; SRC_WIDTH * SRC_HEIGHT * 4];
        ctx.mem.read_bytes(src, &mut input);
        let mut output = vec![0u8; SRC_WIDTH * SRC_HEIGHT * 4];
        for y in 0..SRC_HEIGHT {
            for x in 0..SRC_WIDTH {
                let s = (y * SRC_WIDTH + x) * 4;
                let d = ((SRC_WIDTH - 1 - x) * SRC_HEIGHT + y) * 4;
                output[d..d + 4].copy_from_slice(&input[s..s + 4]);
            }
        }
        ctx.mem.write_bytes(dst, &output);
        self.compositions += 1;
        if self.compositions == 1 {
            crate::debug!("VIC: first composition {:#x} -> {:#x}", src, dst);
        }
    }
}

impl Mmio for Vic {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            EXECUTE if val & 1 != 0 => self.compose(ctx),
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            STATUS => 0,
            _ => self.regs.get(off),
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::bus::Bus;

    #[test]
    fn rotates_landscape_into_portrait() {
        let mut bus = Bus::new(false, 256 << 20);
        let (src, dst) = (0x8100_0000u64, 0x8200_0000u64);
        let px = |x: u64, y: u64| src + (y * 1280 + x) * 4;
        bus.write(px(0, 0), 4, 0x11, 4);
        bus.write(px(1279, 0), 4, 0x22, 4);
        bus.write(px(5, 700), 4, 0x33, 4);
        bus.write(0x5434_150c, 4, src >> 8, 4);
        bus.write(0x5434_1880, 4, dst >> 8, 4);
        bus.write(0x5434_1400, 4, 1, 4);
        let at = |bus: &mut Bus, row: u64, col: u64| bus.read(dst + (row * 720 + col) * 4, 4, 4);
        assert_eq!(at(&mut bus, 1279, 0), 0x11);
        assert_eq!(at(&mut bus, 0, 0), 0x22);
        assert_eq!(at(&mut bus, 1279 - 5, 700), 0x33);
        assert_eq!(bus.dev.vic.compositions, 1);
    }
}
