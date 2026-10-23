//! Audio Processing Engine, the parts the host talks to when it boots the
//! audio DSP (ADSP, a Cortex-A9 in the APE):
//!   AMISC (0x702ec000): hardware mailboxes at 0x58/0x5c (bit 31 = valid;
//!     short messages carry a mailbox id in [29:20] and data in [19:0]).
//!     As in NVIDIA's nvadsp driver the host receives on mailbox 0 and
//!     sends on mailbox 1.
//!   AGIC (distributor 0x702f9000, CPU interface 0x702fa000): a GIC-400
//!     whose host output is the host's interrupt 0x86 (Tegra SPI 102).
//!     Mailbox interrupts: FULL0 = 32 (message for the host), EMPTY1 = 37
//!     (the DSP took the host's message). The host enables the ones it
//!     handles; target masks are kept but not used for routing.
//!
//! The DSP firmware is not run. When the host releases the ADSP from reset
//! a stand-in answers like NVIDIA's ADSP OS does once booted: a boot
//! complete message on the OS mailbox (id 2). Messages the host sends are
//! taken and acknowledged (mailbox empty). The audio service's setup
//! mailbox (id 70) gets three words (1, then the shared buffer's device
//! address high and low halves) and is answered with 0xb, the reply the
//! service expects; the shared buffer is left as the host wrote it.
//! Replies wait while the host has not yet taken the previous message
//! (it writes 0 to the receive mailbox once it has).

use super::{Ctx, Mmio, RegFile};
use std::collections::VecDeque;

pub const AMISC_BASE: u64 = 0x702e_c000;
pub const AMISC_END: u64 = 0x702e_e000;
pub const AGIC_DIST_BASE: u64 = 0x702f_9000;
pub const AGIC_CPU_BASE: u64 = 0x702f_a000;
pub const AGIC_END: u64 = 0x702f_b000;

/// Tegra interrupt number of the AGIC's host output.
pub const HOST_IRQ: usize = 102;

const MBOX_RECV: u32 = 0x58;
const MBOX_SEND: u32 = 0x5c;
const MBOX_VALID: u32 = 1 << 31;
const INT_MBOX_FULL0: usize = 32;
const INT_MBOX_EMPTY1: usize = 37;
/// NVIDIA ADSP OS: OS mailbox id and its boot complete message.
const ADSP_COM_MBOX_ID: u32 = 2;
const ADSP_OS_BOOT_COMPLETE: u32 = 0;
/// The audio service's setup mailbox and the reply it waits for.
const AUDIO_SETUP_MBOX_ID: u32 = 70;
const AUDIO_SETUP_WORDS: u32 = 3;
const AUDIO_SETUP_REPLY: u32 = 0xb;

const NUM_IRQS: usize = 192;
const SPURIOUS: u32 = 1023;

// Distributor registers.
const GICD_CTLR: u32 = 0x000;
const GICD_ISENABLER: u32 = 0x100;
const GICD_ICENABLER: u32 = 0x180;
const GICD_ISPENDR: u32 = 0x200;
const GICD_ICPENDR: u32 = 0x280;
const GICD_ITARGETSR: u32 = 0x800;
// CPU interface registers.
const GICC_CTLR: u32 = 0x00;
const GICC_IAR: u32 = 0x0c;
const GICC_EOIR: u32 = 0x10;

pub struct Ape {
    amisc: RegFile,
    dist: RegFile,
    cpu: RegFile,
    enabled: [bool; NUM_IRQS],
    /// Edge interrupts latched pending.
    pending: [bool; NUM_IRQS],
    active: [bool; NUM_IRQS],
    targets: [u8; NUM_IRQS],
    /// DSP messages waiting for the host to take the previous one.
    outbox: VecDeque<u32>,
    setup_words: u32,
    pub booted: bool,
}

impl Default for Ape {
    fn default() -> Self {
        Ape {
            amisc: RegFile::default(),
            dist: RegFile::default(),
            cpu: RegFile::default(),
            enabled: [false; NUM_IRQS],
            pending: [false; NUM_IRQS],
            active: [false; NUM_IRQS],
            targets: [0; NUM_IRQS],
            outbox: VecDeque::new(),
            setup_words: 0,
            booted: false,
        }
    }
}

impl Ape {
    /// The host released the ADSP from reset: its OS reports booted.
    pub fn adsp_released(&mut self) {
        if !self.booted {
            self.booted = true;
            crate::info!("ADSP: released from reset, stand-in reports boot complete");
        }
        self.post(ADSP_COM_MBOX_ID, ADSP_OS_BOOT_COMPLETE);
    }

    /// A short message from the DSP to the host.
    fn post(&mut self, mbox: u32, data: u32) {
        let msg = MBOX_VALID | mbox << 20 | data & 0xfffff;
        if self.amisc.get(MBOX_RECV) & MBOX_VALID == 0 {
            self.amisc.set(MBOX_RECV, msg);
        } else {
            self.outbox.push_back(msg);
        }
    }

    /// What the stand-in DSP does with a host message.
    fn handle(&mut self, mbox: u32, data: u32) {
        if mbox == AUDIO_SETUP_MBOX_ID {
            self.setup_words += 1;
            if self.setup_words == AUDIO_SETUP_WORDS {
                self.setup_words = 0;
                self.post(AUDIO_SETUP_MBOX_ID, AUDIO_SETUP_REPLY);
            }
        }
        let _ = data;
    }

    fn is_pending(&self, id: usize) -> bool {
        self.pending[id] || (id == INT_MBOX_FULL0 && self.amisc.get(MBOX_RECV) & MBOX_VALID != 0)
    }

    /// Highest priority (lowest numbered) interrupt for the host.
    fn host_pending(&self) -> Option<usize> {
        if self.dist.get(GICD_CTLR) & 1 == 0 || self.cpu.get(GICC_CTLR) & 1 == 0 {
            return None;
        }
        (0..NUM_IRQS)
            .find(|&id| self.enabled[id] && !self.active[id] && self.is_pending(id))
    }

    pub fn host_irq_line(&self) -> bool {
        self.host_pending().is_some()
    }

    fn amisc_write(&mut self, off: u32, val: u32) {
        self.amisc.set(off, val);
        if off == MBOX_SEND && val & MBOX_VALID != 0 {
            // The DSP takes the message at once.
            crate::info!("ADSP: host message {:#x} (mailbox {}, data {:#x})", val, val >> 20 & 0x3ff, val & 0xfffff);
            self.amisc.set(MBOX_SEND, 0);
            self.pending[INT_MBOX_EMPTY1] = true;
            self.handle(val >> 20 & 0x3ff, val & 0xfffff);
        } else if off == MBOX_RECV && val & MBOX_VALID == 0 {
            if let Some(next) = self.outbox.pop_front() {
                self.amisc.set(MBOX_RECV, next);
            }
        }
    }

    fn dist_write(&mut self, off: u32, val: u32) {
        let bits = |base: u32| ((off - base) / 4 * 32) as usize;
        match off {
            GICD_ISENABLER..0x180 => (0..32).filter(|b| val >> b & 1 != 0).for_each(|b| {
                if let Some(e) = self.enabled.get_mut(bits(GICD_ISENABLER) + b) {
                    *e = true;
                }
            }),
            GICD_ICENABLER..0x200 => (0..32).filter(|b| val >> b & 1 != 0).for_each(|b| {
                if let Some(e) = self.enabled.get_mut(bits(GICD_ICENABLER) + b) {
                    *e = false;
                }
            }),
            GICD_ISPENDR..0x280 => (0..32).filter(|b| val >> b & 1 != 0).for_each(|b| {
                if let Some(p) = self.pending.get_mut(bits(GICD_ISPENDR) + b) {
                    *p = true;
                }
            }),
            GICD_ICPENDR..0x300 => (0..32).filter(|b| val >> b & 1 != 0).for_each(|b| {
                if let Some(p) = self.pending.get_mut(bits(GICD_ICPENDR) + b) {
                    *p = false;
                }
            }),
            GICD_ITARGETSR..0xc00 => {
                for i in 0..4 {
                    if let Some(t) = self.targets.get_mut((off - GICD_ITARGETSR) as usize + i) {
                        *t = (val >> (8 * i)) as u8;
                    }
                }
            }
            _ => self.dist.set(off, val),
        }
    }

    fn dist_read(&self, off: u32) -> u32 {
        let word = |base: u32, f: &dyn Fn(usize) -> bool| {
            let first = ((off - base) / 4 * 32) as usize;
            (0..32).filter(|&b| first + b < NUM_IRQS && f(first + b)).fold(0, |v, b| v | 1 << b)
        };
        match off {
            GICD_ISENABLER..0x200 => word(off & !0x7f, &|id| self.enabled[id]),
            GICD_ISPENDR..0x300 => word(off & !0x7f, &|id| self.is_pending(id)),
            GICD_ITARGETSR..0xc00 => (0..4).fold(0, |v, i| {
                v | (*self.targets.get((off - GICD_ITARGETSR) as usize + i).unwrap_or(&0) as u32) << (8 * i)
            }),
            // GICD_TYPER: 192 interrupts, 2 CPUs.
            0x004 => (NUM_IRQS as u32 / 32 - 1) | 1 << 5,
            _ => self.dist.get(off),
        }
    }

    fn cpu_read(&mut self, off: u32) -> u32 {
        match off {
            GICC_IAR => match self.host_pending() {
                Some(id) => {
                    self.active[id] = true;
                    self.pending[id] = false;
                    id as u32
                }
                None => SPURIOUS,
            },
            _ => self.cpu.get(off),
        }
    }

    fn cpu_write(&mut self, off: u32, val: u32) {
        match off {
            GICC_EOIR => {
                if let Some(a) = self.active.get_mut((val & 0x3ff) as usize) {
                    *a = false;
                }
            }
            _ => self.cpu.set(off, val),
        }
    }
}

/// Register offsets are relative to AMISC_BASE; the AGIC lives further up.
const AGIC_DIST_OFF: u32 = (AGIC_DIST_BASE - AMISC_BASE) as u32;
const AGIC_CPU_OFF: u32 = (AGIC_CPU_BASE - AMISC_BASE) as u32;

impl Mmio for Ape {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            return self.cpu_read(off - AGIC_CPU_OFF);
        }
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            self.cpu_write(off - AGIC_CPU_OFF, val);
        } else if (AGIC_DIST_OFF..AGIC_CPU_OFF).contains(&off) {
            self.dist_write(off - AGIC_DIST_OFF, val);
        } else {
            self.amisc_write(off, val);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            let o = off - AGIC_CPU_OFF;
            return if o == GICC_IAR { self.host_pending().map_or(SPURIOUS, |id| id as u32) } else { self.cpu.get(o) };
        }
        if (AGIC_DIST_OFF..AGIC_CPU_OFF).contains(&off) {
            return self.dist_read(off - AGIC_DIST_OFF);
        }
        self.amisc.get(off)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boot_complete_reaches_the_host_and_messages_are_taken() {
        let mut a = Ape::default();
        let d = |a: &mut Ape, off: u32, v: u32| a.dist_write(off, v);
        // What audio enables: 32 and 37.
        d(&mut a, GICD_ISENABLER + 4, 1 << 5);
        d(&mut a, GICD_ISENABLER + 4, 1);
        d(&mut a, GICD_CTLR, 3);
        a.cpu_write(GICC_CTLR, 0x1f);
        assert!(!a.host_irq_line());
        a.adsp_released();
        assert!(a.host_irq_line());
        assert_eq!(a.cpu_read(GICC_IAR), 32);
        assert_eq!(a.amisc.get(MBOX_RECV), 0x8020_0000);
        a.amisc_write(MBOX_RECV, 0);
        a.cpu_write(GICC_EOIR, 32);
        assert!(!a.host_irq_line());
        a.amisc_write(MBOX_SEND, 0x8030_0001);
        assert_eq!(a.amisc.get(MBOX_SEND), 0);
        assert_eq!(a.cpu_read(GICC_IAR), 37);
        a.cpu_write(GICC_EOIR, 37);
        // Audio setup: three words on mailbox 70, answered with 0xb.
        for w in [1, 0xf020, 0] {
            a.amisc_write(MBOX_SEND, MBOX_VALID | 70 << 20 | w);
        }
        assert_eq!(a.amisc.get(MBOX_RECV), MBOX_VALID | 70 << 20 | 0xb);
    }
}
