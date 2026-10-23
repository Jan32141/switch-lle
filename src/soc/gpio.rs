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
    regs: [[u32; NUM_PORTS]; 8],
    /// Externally driven input levels (bit set = high).
    pub input_level: [u32; NUM_PORTS],
}

impl Gpio {
    pub fn new() -> Gpio {
        Gpio { regs: [[0; NUM_PORTS]; 8], input_level: [0xff; NUM_PORTS] }
    }

    pub fn set_input(&mut self, port: usize, pin: u32, high: bool) {
        if high {
            self.input_level[port] |= 1 << pin;
        } else {
            self.input_level[port] &= !(1 << pin);
        }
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

impl Default for Gpio {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmio for Gpio {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        let (field, port, masked) = Self::decode(off);
        if field == 3 {
            return; // IN is read only
        }
        if field == 7 {
            // INT_CLR: write 1 to clear status
            self.regs[4][port] &= !val;
            return;
        }
        let r = &mut self.regs[field][port];
        if masked {
            let mask = (val >> 8) & 0xff;
            *r = (*r & !mask) | (val & mask);
        } else {
            *r = val & 0xff;
        }
    }

    fn peek(&self, off: u32) -> u32 {
        let (field, port, _) = Self::decode(off);
        if field == 3 {
            let oe = self.regs[1][port];
            let out = self.regs[2][port];
            return ((out & oe) | (self.input_level[port] & !oe)) & 0xff;
        }
        if field == 7 {
            return 0;
        }
        self.regs[field][port]
    }
}
