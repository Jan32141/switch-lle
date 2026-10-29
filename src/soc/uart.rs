//! Tegra UART (16550-compatible register set, 32-bit stride).
//!
//! Transmitted bytes are line-buffered and printed on stdout tagged with the
//! port letter, and additionally collected so tests can inspect them.

use super::{Ctx, Mmio};
use std::collections::VecDeque;
use std::io::Write;

const THR_RBR_DLL: u32 = 0x00;
const IER_DLH: u32 = 0x04;
const IIR_FCR: u32 = 0x08;
const LCR: u32 = 0x0c;
const MCR: u32 = 0x10;
const LSR: u32 = 0x14;
const MSR: u32 = 0x18;
const SPR: u32 = 0x1c;

const LCR_DLAB: u32 = 1 << 7;
const LSR_DR: u32 = 1 << 0;
const LSR_THRE: u32 = 1 << 5;
const LSR_TEMT: u32 = 1 << 6;

pub struct Uart {
    pub port: char,
    ier: u32,
    lcr: u32,
    mcr: u32,
    spr: u32,
    dll: u32,
    dlh: u32,
    fcr: u32,
    line: Vec<u8>,
    pub output: Vec<u8>,
    pub rx: VecDeque<u8>,
    pub echo: bool,
}

impl Uart {
    pub fn new(port: char) -> Uart {
        Uart {
            port,
            ier: 0,
            lcr: 0,
            mcr: 0,
            spr: 0,
            dll: 0,
            dlh: 0,
            fcr: 0,
            line: Vec::new(),
            output: Vec::new(),
            rx: VecDeque::new(),
            echo: true,
        }
    }

    fn tx(&mut self, b: u8) {
        self.output.push(b);
        if b == b'\n' {
            self.flush_line();
        } else if b != b'\r' {
            self.line.push(b);
        }
    }

    pub fn flush_line(&mut self) {
        if self.line.is_empty() {
            return;
        }
        if self.echo {
            let mut out = std::io::stdout().lock();
            let _ = writeln!(out, "[uart{}] {}", self.port, String::from_utf8_lossy(&self.line));
            let _ = out.flush();
        }
        self.line.clear();
    }
}

impl Mmio for Uart {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        match off {
            THR_RBR_DLL if self.lcr & LCR_DLAB != 0 => self.dll,
            THR_RBR_DLL => self.rx.pop_front().unwrap_or(0) as u32,
            IER_DLH if self.lcr & LCR_DLAB != 0 => self.dlh,
            IER_DLH => self.ier,
            // No interrupt pending; FIFOs enabled if requested.
            IIR_FCR => 0x01 | if self.fcr & 1 != 0 { 0xc0 } else { 0 },
            LCR => self.lcr,
            MCR => self.mcr,
            LSR => LSR_THRE | LSR_TEMT | if self.rx.is_empty() { 0 } else { LSR_DR },
            MSR => 0xb0, // CTS, DSR, DCD asserted
            SPR => self.spr,
            _ => 0,
        }
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        // SL_UART_LOG=1: register writes and bytes sent on UARTs B-D
        // (the Joy-Con rails), the first few thousand.
        if self.port != 'A' && std::env::var_os("SL_UART_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 3000 {
                crate::info!("uart{}: reg {:#04x} <- {:#04x} (lcr {:#x})", self.port, off, val, self.lcr);
            }
        }
        match off {
            THR_RBR_DLL if self.lcr & LCR_DLAB != 0 => self.dll = val & 0xff,
            THR_RBR_DLL => self.tx(val as u8),
            IER_DLH if self.lcr & LCR_DLAB != 0 => self.dlh = val & 0xff,
            IER_DLH => self.ier = val & 0xff,
            IIR_FCR => self.fcr = val & 0xff,
            LCR => self.lcr = val & 0xff,
            MCR => self.mcr = val & 0xff,
            SPR => self.spr = val & 0xff,
            _ => {}
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            LCR => self.lcr,
            MCR => self.mcr,
            IER_DLH => self.ier,
            SPR => self.spr,
            _ => 0,
        }
    }
}
