//! host1x (0x50000000): the hub that feeds command streams to the
//! multimedia engines, the display and the GPU, and owns the syncpoints
//! they signal completion with.
//!
//! Modelled so far: the syncpoint unit (host1x v5 as on the Tegra X1; the
//! sync registers start at 0x2100). 192 syncpoints are 32-bit counters;
//! the CPU and devices increment them, and each has a threshold that raises
//! the syncpoint interrupt (bitmask registers, one bit per syncpoint):
//!   SYNCPT(i)             0xf80 + 4 * i   counter value
//!   SYNCPT_CPU_INCR       0xf60 + 4 * w   write 1s to increment
//!   SYNCPT_INT_THRESH(i)  0x1380 + 4 * i  interrupt threshold
//!   THRESH_CPU0_INT_STATUS 0xe80 + 4 * w  reached thresholds (write 1 clears)
//!   THRESH_INT_DISABLE    0xf00 + 4 * w   write 1s to disable
//!   THRESH_INT_ENABLE_CPU0 0xf20 + 4 * w  write 1s to enable
//! Everything else (channels, command DMA, ...) keeps what is written.

use super::{Ctx, Mmio, RegFile};

pub const NUM_SYNCPTS: usize = 192;
const WORDS: usize = NUM_SYNCPTS / 32;

const SYNC: u32 = 0x2100;
const INT_STATUS: u32 = SYNC + 0xe80;
const INT_DISABLE: u32 = SYNC + 0xf00;
const INT_ENABLE: u32 = SYNC + 0xf20;
const CPU_INCR: u32 = SYNC + 0xf60;
const SYNCPT: u32 = SYNC + 0xf80;
const INT_THRESH: u32 = SYNC + 0x1380;

/// Tegra interrupt number of the syncpoint threshold interrupt.
pub const SYNCPT_IRQ: usize = 65;

pub struct Host1x {
    regs: RegFile,
    value: [u32; NUM_SYNCPTS],
    thresh: [u32; NUM_SYNCPTS],
    status: [u32; WORDS],
    enable: [u32; WORDS],
}

impl Default for Host1x {
    fn default() -> Self {
        Self::new()
    }
}

/// `(base, index)` when `off` is in the per-syncpoint array at `base`.
fn index(off: u32, base: u32, count: usize) -> Option<usize> {
    let i = (off.checked_sub(base)? / 4) as usize;
    (i < count && off & 3 == 0).then_some(i)
}

impl Host1x {
    pub const BASE: u64 = 0x5000_0000;

    pub fn new() -> Host1x {
        Host1x {
            regs: RegFile::default(),
            value: [0; NUM_SYNCPTS],
            thresh: [0; NUM_SYNCPTS],
            status: [0; WORDS],
            enable: [0; WORDS],
        }
    }

    pub fn syncpt(&self, id: usize) -> u32 {
        self.value.get(id).copied().unwrap_or(0)
    }

    /// Increment syncpoint `id` (from the CPU or a device); `source` names
    /// the requester for SL_SYNCPT_TRACE.
    pub fn incr_from(&mut self, id: usize, source: &str) {
        if traced(id) {
            crate::info!("host1x: syncpoint {:#x} {} -> {} (by {})", id, self.syncpt(id), self.syncpt(id).wrapping_add(1), source);
        }
        self.incr(id);
    }

    /// Increment syncpoint `id` (from the CPU or a device).
    pub fn incr(&mut self, id: usize) {
        if id < NUM_SYNCPTS && self.value[id] < 4 {
            crate::debug!("host1x: syncpoint {} incremented to {}", id, self.value[id] + 1);
        }
        if id < NUM_SYNCPTS {
            self.value[id] = self.value[id].wrapping_add(1);
            self.check(id);
        }
    }

    /// Flag the threshold interrupt once the value has reached it.
    fn check(&mut self, id: usize) {
        if self.value[id].wrapping_sub(self.thresh[id]) as i32 >= 0 {
            self.status[id / 32] |= 1 << (id % 32);
        }
    }

    /// Level of the syncpoint interrupt (CPU0 = the CCPLEX).
    pub fn interrupt_line(&self) -> bool {
        self.status.iter().zip(&self.enable).any(|(s, e)| s & e != 0)
    }
}

impl Host1x {
    /// A register write (no device context needed).
    fn store(&mut self, off: u32, val: u32) {
        if let Some(i) = index(off, SYNCPT, NUM_SYNCPTS) {
            if traced(i) {
                crate::info!("host1x: syncpoint {:#x} set to {} (was {})", i, val, self.value[i]);
            }
            self.value[i] = val;
        } else if let Some(i) = index(off, INT_THRESH, NUM_SYNCPTS) {
            if traced(i) {
                crate::info!("host1x: syncpoint {:#x} threshold {} (now {})", i, val, self.value[i]);
            }
            crate::debug!("host1x: syncpoint {} threshold {} (now {})", i, val, self.value[i]);
            self.thresh[i] = val;
            // A threshold that is already reached does not fire by itself;
            // the status is re-evaluated on the next increment.
        } else if let Some(w) = index(off, CPU_INCR, WORDS) {
            for b in 0..32 {
                if val & (1 << b) != 0 {
                    self.incr_from(w * 32 + b, "cpu");
                }
            }
        } else if let Some(w) = index(off, INT_STATUS, WORDS) {
            self.status[w] &= !val;
        } else if let Some(w) = index(off, INT_ENABLE, WORDS) {
            self.enable[w] |= val;
        } else if let Some(w) = index(off, INT_DISABLE, WORDS) {
            self.enable[w] &= !val;
        } else {
            crate::debug!("host1x: w {:#x} <- {:#x}", off, val);
            self.regs.set(off, val);
        }
    }
}

impl Mmio for Host1x {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        // SL_HOST1X_LOG=1: log writes outside the syncpoint unit
        // (channels, command DMA), the first few hundred.
        if off < SYNC && std::env::var_os("SL_HOST1X_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 300 {
                crate::info!("host1x: write {:#x} <- {:#x}", off, val);
            }
        }
        self.store(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        if let Some(i) = index(off, SYNCPT, NUM_SYNCPTS) {
            self.value[i]
        } else if let Some(i) = index(off, INT_THRESH, NUM_SYNCPTS) {
            self.thresh[i]
        } else if let Some(w) = index(off, INT_STATUS, WORDS) {
            self.status[w]
        } else if let Some(w) = index(off, INT_ENABLE, WORDS) {
            self.enable[w]
        } else if index(off, CPU_INCR, WORDS).is_some() || index(off, INT_DISABLE, WORDS).is_some() {
            0
        } else {
            self.regs.get(off)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn syncpoint_increments_and_threshold_interrupt() {
        let mut h = Host1x::new();
        h.thresh[9] = 2;
        h.enable[0] = 1 << 9;
        h.incr(9);
        assert_eq!(h.peek(SYNCPT + 9 * 4), 1);
        assert!(!h.interrupt_line());
        h.incr(9);
        assert!(h.interrupt_line());
        assert_eq!(h.peek(INT_STATUS), 1 << 9);
        // 0x500030a4 is how nvservices reads syncpoint 9.
        assert_eq!(SYNCPT + 9 * 4, 0x30a4);
    }

    #[test]
    fn registers_increment_load_and_acknowledge() {
        let mut h = Host1x::new();
        h.store(SYNCPT + 33 * 4, 5);
        h.store(CPU_INCR + 4, 1 << 1); // syncpoint 33
        h.store(CPU_INCR, 1); // syncpoint 0
        assert_eq!((h.syncpt(33), h.syncpt(0)), (6, 1));
        h.store(INT_THRESH + 33 * 4, 7);
        h.store(INT_ENABLE + 4, 1 << 1);
        h.store(CPU_INCR + 4, 1 << 1);
        assert!(h.interrupt_line());
        h.store(INT_STATUS + 4, 1 << 1);
        assert!(!h.interrupt_line());
        h.store(INT_DISABLE + 4, 1 << 1);
        assert_eq!(h.peek(INT_ENABLE + 4), 0);
    }
}

/// SL_SYNCPT_TRACE=<id>[,<id>...] (hex with 0x or decimal) or `all`: log increments
/// and threshold writes of these syncpoints.
pub fn traced(id: usize) -> bool {
    static ALL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ALL.get_or_init(|| std::env::var("SL_SYNCPT_TRACE").is_ok_and(|v| v == "all")) {
        return true;
    }
    static IDS: std::sync::OnceLock<Vec<usize>> = std::sync::OnceLock::new();
    let ids = IDS.get_or_init(|| {
        std::env::var("SL_SYNCPT_TRACE")
            .map(|v| {
                v.split(',')
                    .filter_map(|s| {
                        let s = s.trim();
                        match s.strip_prefix("0x") {
                            Some(h) => usize::from_str_radix(h, 16).ok(),
                            None => s.parse().ok(),
                        }
                    })
                    .collect()
            })
            .unwrap_or_default()
    });
    ids.contains(&id)
}
