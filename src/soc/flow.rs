//! Flow controller at 0x60007000: halts / wakes the BPMP and the CCPLEX cores.
//!
//!   0x000 HALT_CPU0_EVENTS   0x004 HALT_COP_EVENTS
//!   0x008 CPU0_CSR           0x014/0x01C/0x024 HALT_CPU1..3_EVENTS
//!   0x018/0x020/0x028 CPU1..3_CSR
//! HALT_*_EVENTS bits 31:29 select the mode; 0 = running, 2 = wait for
//! event (WAITEVENT), 4 = wait for interrupt, other = stop until reset.

use super::{Ctx, Mmio, RegFile};

const HALT_COP_EVENTS: u32 = 0x004;
const HALT_CPU_EVENTS: [u32; 4] = [0x000, 0x014, 0x01c, 0x024];

pub struct Flow {
    regs: RegFile,
}

impl Flow {
    pub fn new() -> Flow {
        Flow { regs: RegFile::default() }
    }
}

impl Default for Flow {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Flow {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.regs.get(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        self.regs.set(off, val);
        let mode = val >> 29;
        if off == HALT_COP_EVENTS {
            let halt = mode != 0;
            if halt != ctx.sig.bpmp_halted {
                crate::info!(
                    "FLOW: BPMP {} (HALT_COP_EVENTS = {:#010x})",
                    if halt { "halted" } else { "resumed" },
                    val
                );
            }
            ctx.sig.bpmp_halted = halt;
        } else if let Some(core) = HALT_CPU_EVENTS.iter().position(|&o| o == off) {
            // CCPLEX cores only actually halt when they execute WFI/WFE; we
            // record the request so power-gating code paths see it.
            ctx.sig.ccplex_halted[core] = mode != 0;
        }
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
