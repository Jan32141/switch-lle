//! SPI controllers (SPI1..4 at 0x7000D400 + 0x200 * n), Tegra 114+ layout:
//!   COMMAND1     0x000  [31] PIO go, [12] RX_EN, [11] TX_EN, [4:0] bits-1
//!   TRANS_STATUS 0x010  [30] RDY (write 1 clears), [15:0] block count
//!   FIFO_STATUS  0x014  [0] RX empty, [2] TX empty, [15:14] RX/TX flush,
//!                       [21:16] TX empty count, [28:23] RX full count
//!   DMA_CTL      0x020  [29:28] RX/TX interrupt enable
//!   DMA_BLK      0x024  words per transfer - 1
//!   TX_FIFO      0x108, RX_FIFO 0x188
//!   INTR_MASK    0x18c  T210: [29] RDY masked (set from reset); the RDY
//!                       interrupt fires when unmasked here (Linux) or
//!                       enabled in DMA_CTL (Tegra 114 style)
//! No slave is attached: a PIO transfer completes at once, consumes the
//! TX FIFO and fills the RX FIFO with zeros.

use super::{Ctx, Mmio, RegFile};
use std::collections::VecDeque;

const COMMAND1: u32 = 0x000;
const TRANS_STATUS: u32 = 0x010;
const FIFO_STATUS: u32 = 0x014;
const DMA_CTL: u32 = 0x020;
const DMA_BLK: u32 = 0x024;
const TX_FIFO: u32 = 0x108;
const RX_FIFO: u32 = 0x188;
const INTR_MASK: u32 = 0x18c;
const INTR_RDY_MASK: u32 = 1 << 29;
const INTR_ALL_MASK: u32 = 0x1f << 25;

const CMD1_PIO: u32 = 1 << 31;
const CMD1_RX_EN: u32 = 1 << 12;
const CMD1_TX_EN: u32 = 1 << 11;
const STATUS_RDY: u32 = 1 << 30;
const FIFO_RX_EMPTY: u32 = 1 << 0;
const FIFO_TX_EMPTY: u32 = 1 << 2;
const FIFO_TX_FLUSH: u32 = 1 << 14;
const FIFO_RX_FLUSH: u32 = 1 << 15;
const FIFO_ERRORS: u32 = 0x1f0;
const DMA_CTL_IE: u32 = 3 << 28;
const FIFO_DEPTH: usize = 64;

/// Tegra interrupt numbers of SPI1..4.
pub const SPI_IRQS: [usize; 4] = [59, 82, 83, 93];

pub struct Spi {
    regs: RegFile,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    status: u32,
}

impl Default for Spi {
    fn default() -> Spi {
        let mut regs = RegFile::default();
        regs.set(INTR_MASK, INTR_ALL_MASK);
        Spi { regs, tx: VecDeque::new(), rx: VecDeque::new(), status: 0 }
    }
}

impl Spi {
    pub const BASE: u64 = 0x7000_d400;
    pub const STRIDE: u64 = 0x200;

    pub fn interrupt_line(&self) -> bool {
        let enabled = self.regs.get(DMA_CTL) & DMA_CTL_IE != 0
            || (self.regs.get(INTR_MASK) & INTR_RDY_MASK == 0 && !crate::legacy!("SPI"));
        self.status & STATUS_RDY != 0 && enabled
    }

    fn transfer(&mut self, cmd: u32) {
        let words = self.regs.get(DMA_BLK) as usize + 1;
        for _ in 0..words {
            if cmd & CMD1_TX_EN != 0 {
                self.tx.pop_front();
            }
            if cmd & CMD1_RX_EN != 0 && self.rx.len() < FIFO_DEPTH {
                self.rx.push_back(0);
            }
        }
        crate::trace!("SPI: {} word transfer (cmd {:#x})", words, cmd);
        self.status = STATUS_RDY | (words as u32 - 1);
    }

    /// A register write (no device context needed).
    fn store(&mut self, off: u32, val: u32) {
        match off {
            COMMAND1 => {
                if val & CMD1_PIO != 0 {
                    self.transfer(val);
                }
                self.regs.set(off, val & !CMD1_PIO);
            }
            TRANS_STATUS => self.status &= !(val & STATUS_RDY),
            FIFO_STATUS => {
                if val & FIFO_TX_FLUSH != 0 {
                    self.tx.clear();
                }
                if val & FIFO_RX_FLUSH != 0 {
                    self.rx.clear();
                }
            }
            TX_FIFO => {
                if self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(val);
                }
            }
            _ => self.regs.set(off, val),
        }
    }
}

impl Mmio for Spi {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        match off {
            RX_FIFO => self.rx.pop_front().unwrap_or(0),
            _ => self.peek(off),
        }
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.store(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            TRANS_STATUS => self.status,
            FIFO_STATUS => {
                let mut v = ((FIFO_DEPTH - self.tx.len()) as u32) << 16 | (self.rx.len() as u32) << 23;
                if self.rx.is_empty() {
                    v |= FIFO_RX_EMPTY;
                }
                if self.tx.is_empty() {
                    v |= FIFO_TX_EMPTY;
                }
                v & !FIFO_ERRORS
            }
            RX_FIFO => self.rx.front().copied().unwrap_or(0),
            _ => self.regs.get(off),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ready_interrupt_follows_the_t210_mask() {
        let mut s = Spi::default();
        s.store(DMA_BLK, 0);
        s.store(COMMAND1, CMD1_PIO | CMD1_RX_EN);
        // Masked from reset, DMA_CTL not enabled: no interrupt.
        assert!(!s.interrupt_line());
        s.store(INTR_MASK, 0);
        assert!(s.interrupt_line());
        s.store(TRANS_STATUS, STATUS_RDY);
        assert!(!s.interrupt_line());
    }

    #[test]
    fn flushes_and_completes_pio_transfers() {
        let mut s = Spi::default();
        s.store(FIFO_STATUS, FIFO_TX_FLUSH | FIFO_RX_FLUSH);
        // Flushes are done at once; both FIFOs are empty.
        assert_eq!(s.peek(FIFO_STATUS) & (FIFO_TX_FLUSH | FIFO_RX_FLUSH), 0);
        assert_eq!(s.peek(FIFO_STATUS) & 0xffff, FIFO_RX_EMPTY | FIFO_TX_EMPTY);
        s.store(TX_FIFO, 0xf5);
        assert_eq!(s.peek(FIFO_STATUS) >> 16 & 0x3f, 63);
        s.store(DMA_BLK, 1);
        s.store(DMA_CTL, DMA_CTL_IE);
        s.store(COMMAND1, CMD1_PIO | CMD1_TX_EN | CMD1_RX_EN | 7);
        assert_eq!(s.peek(COMMAND1) & CMD1_PIO, 0);
        assert_eq!(s.peek(TRANS_STATUS), STATUS_RDY | 1);
        assert!(s.interrupt_line());
        assert_eq!(s.peek(FIFO_STATUS) >> 23 & 0x3f, 2);
        s.store(TRANS_STATUS, STATUS_RDY);
        assert!(!s.interrupt_line());
    }
}
