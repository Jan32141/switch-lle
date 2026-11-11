//! GPIO controller at 0x6000D000.
//!
//! 8 banks of 0x100 bytes, each with 4 ports (stride 4) for
//! CNF(0x00) OE(0x10) OUT(0x20) IN(0x30) INT_STA(0x40) INT_ENB(0x50)
//! INT_LVL(0x60) INT_CLR(0x70). The 0x80..0xFF half holds the "masked write"
//! aliases: bits 15:8 select which of bits 7:0 are updated.
//!
//! Inputs read back as the configured output value for output pins, and
//! as externally driven levels otherwise (default high = idle / not pressed).

use super::{Ctx, Mmio};

pub const NUM_PORTS: usize = 32;

/// Port index from the conventional letter name ("A".."Z", "AA".."FF").
pub fn port_index(name: &str) -> usize {
    let b = name.as_bytes();
    if b.len() == 1 {
        (b[0] - b'A') as usize
    } else {
        26 + (b[0] - b'A') as usize
    }
}

pub struct Gpio {
    // [field][port]
    pub regs: [[u32; NUM_PORTS]; 8],
    /// Externally driven input levels (bit set = high).
    pub input_level: [u32; NUM_PORTS],
}

impl Gpio {
    pub fn new() -> Gpio {
        Gpio { regs: [[0; NUM_PORTS]; 8], input_level: [0xff; NUM_PORTS] }
    }

    pub fn set_input(&mut self, port: usize, pin: u32, high: bool) {
        let old = self.level(port);
        if high {
            self.input_level[port] |= 1 << pin;
        } else {
            self.input_level[port] &= !(1 << pin);
        }
        self.latch(port, old, self.level(port));
    }

    /// The pins' levels as IN reads them.
    fn level(&self, port: usize) -> u32 {
        let oe = self.regs[1][port];
        ((self.regs[2][port] & oe) | (self.input_level[port] & !oe)) & 0xff
    }

    /// Latch interrupt status for pins whose level went from `old` to
    /// `new`. INT_LVL per pin: bit n = high / rising, bit n+8 = edge,
    /// bit n+16 = both edges. Only enabled interrupts latch: a pin that
    /// sat at its trigger level while disabled (the SD card detect line,
    /// low from power-on) must not look like a fresh event once enabled.
    fn latch(&mut self, port: usize, old: u32, new: u32) {
        let lvl = self.regs[6][port];
        let enabled = self.regs[5][port];
        for pin in 0..8 {
            let bit = 1 << pin;
            if enabled & bit == 0 {
                continue;
            }
            let (o, n) = (old & bit != 0, new & bit != 0);
            let hit = if lvl & bit << 16 != 0 {
                o != n
            } else if lvl & bit << 8 != 0 {
                o != n && n == (lvl & bit != 0)
            } else {
                n == (lvl & bit != 0)
            };
            if hit {
                self.regs[4][port] |= bit;
            }
        }
    }

    /// Whether bank `bank` (ports 4*bank..4*bank+4) has an enabled,
    /// pending interrupt.
    pub fn irq_line(&self, bank: usize) -> bool {
        (bank * 4..bank * 4 + 4).any(|p| self.regs[4][p] & self.regs[5][p] & self.regs[0][p] != 0)
    }

    fn decode(off: u32) -> (usize, usize, bool) {
        let bank = (off >> 8) as usize & 7;
        let masked = off & 0x80 != 0;
        let field = ((off & 0x7f) >> 4) as usize;
        let port = bank * 4 + ((off >> 2) & 3) as usize;
        (field, port, masked)
    }

    pub fn output(&self, port: usize) -> u32 {
        self.regs[2][port]
    }

    pub fn output_enable(&self, port: usize) -> u32 {
        self.regs[1][port]
    }
}

/// SL_GPIO_LOG=<ports>: log accesses to those ports ("Z,E" or "all").
fn log_access(what: &str, off: u32, v: u32, ctx: &Ctx) {
    static PORTS: std::sync::OnceLock<Option<Vec<usize>>> = std::sync::OnceLock::new();
    let Some(ports) = PORTS.get_or_init(|| {
        let v = std::env::var("SL_GPIO_LOG").ok()?;
        Some(if v == "all" { (0..NUM_PORTS).collect() } else { v.split(',').map(|p| port_index(p.trim())).collect() })
    }) else {
        return;
    };
    let (field, port, masked) = Gpio::decode(off);
    if ports.contains(&port) {
        const FIELDS: [&str; 8] = ["CNF", "OE", "OUT", "IN", "INT_STA", "INT_ENB", "INT_LVL", "INT_CLR"];
        crate::info!(
            "GPIO {} port {} {}{} {:#x} (cpu {}, t {} ms)",
            what,
            port,
            FIELDS[field],
            if masked { " (masked)" } else { "" },
            v,
            ctx.cpu,
            ctx.clock.us() / 1000
        );
    }
}

impl Default for Gpio {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Gpio {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        log_access("r", off, v, ctx);
        v
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        log_access("w", off, val, ctx);
        let (field, port, masked) = Self::decode(off);
        if field == 3 {
            return; // IN is read only
        }
        let level = self.level(port);
        if field == 7 {
            // INT_CLR: write 1 to clear status; a level that still holds
            // sets it again.
            self.regs[4][port] &= !val;
            self.latch(port, level, level);
            return;
        }
        let r = &mut self.regs[field][port];
        if masked {
            let mask = (val >> 8) & 0xff;
            *r = (*r & !mask) | (val & mask);
        } else if field == 6 {
            // INT_LVL holds three bytes per port (level, edge, both edges).
            *r = val & 0xff_ffff;
        } else {
            *r = val & 0xff;
        }
        if field == 6 || field == 5 {
            self.latch(port, level, level);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        let (field, port, _) = Self::decode(off);
        if field == 3 {
            return self.level(port);
        }
        if field == 7 {
            return 0;
        }
        self.regs[field][port]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_interrupts_do_not_latch() {
        let mut g = Gpio::new();
        let z = port_index("Z");
        // The card detect line goes low while its interrupt is disabled
        // (INT_LVL 0 = low level).
        g.set_input(z, 1, false);
        assert_eq!(g.regs[4][z], 0);
        // Enabled for both edges: nothing pending until the pin moves.
        g.regs[6][z] = 1 << (1 + 16);
        g.regs[5][z] = 1 << 1;
        g.latch(z, g.level(z), g.level(z));
        assert_eq!(g.regs[4][z], 0);
        g.set_input(z, 1, true);
        assert_eq!(g.regs[4][z], 1 << 1);
    }

    #[test]
    fn detect_pin_change_raises_the_bank_interrupt() {
        let mut g = Gpio::new();
        let e = port_index("E");
        // GPIO mode, interrupt enabled, both edges, on pin 6.
        g.regs[0][e] = 1 << 6;
        g.regs[5][e] = 1 << 6;
        g.regs[6][e] = 1 << (6 + 16);
        assert!(!g.irq_line(1));
        g.set_input(e, 6, false);
        assert!(g.irq_line(1));
        // INT_CLR clears an edge interrupt for good.
        g.regs[4][e] &= !(1 << 6);
        g.latch(e, g.level(e), g.level(e));
        assert!(!g.irq_line(1));
        g.set_input(e, 6, true);
        assert!(g.irq_line(1));
    }
}
