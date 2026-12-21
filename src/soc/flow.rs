//! Flow controller at 0x60007000: halts / wakes the BPMP and the CCPLEX cores.
//!
//!   0x000 HALT_CPU0_EVENTS   0x004 HALT_COP_EVENTS
//!   0x008 CPU0_CSR           0x014/0x01C/0x024 HALT_CPU1..3_EVENTS
//!   0x018/0x020/0x028 CPU1..3_CSR
//!   0x040 RAM_REPAIR ([0] request, [1] done; repairs CPU cluster RAMs
//!   before power-up, completes at once here)
//! HALT_*_EVENTS bits 31:29 select the mode; 0 = running, 2 = wait for
//! event (WAITEVENT), 4 = wait for interrupt, other = stop until reset.
//! With bit 25 (µs) or bit 24 (ms) set, the low 8 bits count the time
//! after which the halt ends by itself (bpmp_usleep / bpmp_msleep).

use super::{Ctx, Mmio, RegFile};

const HALT_COP_EVENTS: u32 = 0x004;
const HALT_CPU_EVENTS: [u32; 4] = [0x000, 0x014, 0x01c, 0x024];
const RAM_REPAIR: u32 = 0x040;
const RAM_REPAIR_REQ: u32 = 1 << 0;
const RAM_REPAIR_STS: u32 = 1 << 1;
const HALT_MSEC: u32 = 1 << 24;
const HALT_USEC: u32 = 1 << 25;

/// The microseconds a timed halt lasts (None: until an event).
fn halt_us(val: u32) -> Option<u64> {
    let count = (val & 0xff) as u64;
    if val & HALT_USEC != 0 {
        Some(count)
    } else if val & HALT_MSEC != 0 {
        Some(count * 1000)
    } else {
        None
    }
}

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
        if off == RAM_REPAIR {
            let done = if val & RAM_REPAIR_REQ != 0 { RAM_REPAIR_STS } else { 0 };
            self.regs.set(off, val | done);
            return;
        }
        self.regs.set(off, val);
        let mode = val >> 29;
        if off == HALT_COP_EVENTS {
            let halt = mode != 0;
            let timed = if halt && !crate::legacy!("HALT") { halt_us(val) } else { None };
            ctx.sig.bpmp_wake_tick = timed.map(|us| ctx.clock.ticks + us.max(1) * ctx.clock.ticks_per_us);
            // Short timed sleeps come and go all the time: not worth a line.
            if halt != ctx.sig.bpmp_halted && halt_us(val).is_none() {
                crate::info!(
                    "FLOW: BPMP {} (HALT_COP_EVENTS = {:#010x})",
                    if halt { "halted" } else { "resumed" },
                    val
                );
                if halt {
                    let ring = crate::bus::pc_ring_dump();
                    if !ring.is_empty() {
                        let hex: Vec<String> = ring.iter().map(|p| format!("{:#x}", p)).collect();
                        crate::info!("FLOW: BPMP PC path into halt (oldest->newest): {}", hex.join(" "));
                    }
                }
            }
            ctx.sig.bpmp_halted = halt;
        } else if let Some(core) = HALT_CPU_EVENTS.iter().position(|&o| o == off) {
            // CCPLEX cores only actually halt when they execute WFI/WFE; we
            // record the request so power-gating code paths see it.
            ctx.sig.ccplex_halted[core] = mode != 0;
            // Mode 2 (WAITEVENT) on every core at once is the SC7 entry
            // path: the Secure Monitor shepherds cores off, then signals
            // SC7 via PMC. Logged once when the whole CCPLEX is parked.
            if mode == 2 && ctx.sig.ccplex_halted.iter().all(|&h| h) && !ctx.sig.sc7_cores_logged {
                ctx.sig.sc7_cores_logged = true;
                crate::info!(
                    "FLOW: all CCPLEX cores halted in WAITEVENT (CPU0..3_CSR / HALT_CPUn_EVENTS); SC7 entry path"
                );
            } else if mode == 0 && ctx.sig.ccplex_halted.iter().all(|&h| !h) {
                ctx.sig.sc7_cores_logged = false;
            }
        }
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn timed_halts() {
        assert_eq!(super::halt_us(0x420000ff), Some(255));
        assert_eq!(super::halt_us(0x41000002), Some(2000));
        assert_eq!(super::halt_us(0x50000000), None);
    }
}
