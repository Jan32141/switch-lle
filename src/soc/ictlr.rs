//! Legacy interrupt controller (ICTLR) at 0x60004000 – the BPMP's only
//! interrupt controller. Six banks of 32 lines, 0x100 apart:
//!
//!   0x10 ISR (raw level, read only)  0x14 FIR  0x18 FIR_SET  0x1C FIR_CLR
//!   0x20 CPU_IER 0x24 CPU_IER_SET 0x28 CPU_IER_CLR 0x2C CPU_IEP_CLASS
//!   0x30 COP_IER 0x34 COP_IER_SET 0x38 COP_IER_CLR 0x3C COP_IEP_CLASS
//!
//! Only the COP (BPMP) side drives an output; CCPLEX uses the GIC.

use super::{Ctx, Mmio};

pub const BANKS: usize = 6;

#[derive(Default, Clone, Copy)]
struct Bank {
    fir: u32,
    cpu_ier: u32,
    cpu_iep: u32,
    cop_ier: u32,
    cop_iep: u32,
}

pub struct Ictlr {
    banks: [Bank; BANKS],
    /// Hardware interrupt lines (level) per bank, fed by devices.
    pub lines: [u32; BANKS],
}

impl Ictlr {
    pub fn new() -> Ictlr {
        Ictlr { banks: [Bank::default(); BANKS], lines: [0; BANKS] }
    }

    fn pending(&self, b: usize) -> u32 {
        self.lines[b] | self.banks[b].fir
    }

    /// (irq, fiq) outputs towards the BPMP.
    pub fn cop_outputs(&self) -> (bool, bool) {
        let mut irq = false;
        let mut fiq = false;
        for b in 0..BANKS {
            let active = self.pending(b) & self.banks[b].cop_ier;
            irq |= active & !self.banks[b].cop_iep != 0;
            fiq |= active & self.banks[b].cop_iep != 0;
        }
        (irq, fiq)
    }
}

impl Default for Ictlr {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Ictlr {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        let b = (off >> 8) as usize;
        if b >= BANKS {
            return;
        }
        let bank = &mut self.banks[b];
        match off & 0xff {
            0x14 => bank.fir = val,
            0x18 => bank.fir |= val,
            0x1c => bank.fir &= !val,
            0x20 => bank.cpu_ier = val,
            0x24 => bank.cpu_ier |= val,
            0x28 => bank.cpu_ier &= !val,
            0x2c => bank.cpu_iep = val,
            0x30 => bank.cop_ier = val,
            0x34 => bank.cop_ier |= val,
            0x38 => bank.cop_ier &= !val,
            0x3c => bank.cop_iep = val,
            _ => {}
        }
        let (irq, fiq) = self.cop_outputs();
        ctx.sig.bpmp_irq = irq;
        ctx.sig.bpmp_fiq = fiq;
    }

    fn peek(&self, off: u32) -> u32 {
        let b = (off >> 8) as usize;
        if b >= BANKS {
            return 0;
        }
        let bank = &self.banks[b];
        let pend = self.pending(b);
        match off & 0xff {
            // VIRQ_CPU, VIRQ_COP, VFIQ_CPU, VFIQ_COP
            0x00 => pend & bank.cpu_ier & !bank.cpu_iep,
            0x04 => pend & bank.cop_ier & !bank.cop_iep,
            0x08 => pend & bank.cpu_ier & bank.cpu_iep,
            0x0c => pend & bank.cop_ier & bank.cop_iep,
            0x10 => self.lines[b],
            0x14 | 0x18 | 0x1c => bank.fir,
            0x20 | 0x24 | 0x28 => bank.cpu_ier,
            0x2c => bank.cpu_iep,
            0x30 | 0x34 | 0x38 => bank.cop_ier,
            0x3c => bank.cop_iep,
            _ => 0,
        }
    }
}
