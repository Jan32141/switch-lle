//! APB DMA controller (0x60020000): moves data between memory and APB
//! devices' FIFOs. Channel n's registers are at 0x1000 + 0x40 * n:
//!   CSR   0x00  [31] enable, [30] interrupt at end of transfer, [28]
//!               direction (1: memory -> device), [27] once (else
//!               continuous), [21] flow control, [20:16] request (device)
//!   STA   0x04  [31] busy, [30] end-of-transfer interrupt (write 1 clears)
//!   AHB_PTR 0x10 memory address, APB_PTR 0x18 device FIFO address
//!   WCOUNT  0x20 bytes to move minus 4, in [15:2] (whole words; Horizon's
//!               UART driver moves a packet's last 1-3 bytes by PIO)
//!   BYTE_STA 0x08 bytes transferred so far (counts up)
//!   WORD_TRANSFER 0x24 the hardware word counter: it counts down from
//!               WCOUNT, so bytes moved = length - 4 - value (as Linux's
//!               tegra20-apb-dma computes it); STA [15:2] mirrors it
//! Only device requests of the UARTs are serviced (see `Bus::service_dma`);
//! channel n interrupts on Tegra interrupt 104 + n.

use super::{Ctx, Mmio};

pub const NUM_CHANNELS: usize = 32;
pub const IRQ_BASE: usize = 104;
const CH_BASE: u32 = 0x1000;
const CH_STRIDE: u32 = 0x40;

pub const CSR_ENB: u32 = 1 << 31;
pub const CSR_IE_EOC: u32 = 1 << 30;
pub const CSR_DIR: u32 = 1 << 28;
pub const CSR_ONCE: u32 = 1 << 27;
pub const STA_BUSY: u32 = 1 << 31;
pub const STA_ISE_EOC: u32 = 1 << 30;

#[derive(Default, Clone, Copy)]
pub struct Channel {
    pub csr: u32,
    pub sta: u32,
    pub ahb_ptr: u32,
    pub ahb_seq: u32,
    pub apb_ptr: u32,
    pub apb_seq: u32,
    pub wcount: u32,
    /// Bytes moved in the current transfer.
    pub done: u32,
    /// Memory -> device: the data has been handed to the device, which
    /// finishes sending it at this time (microseconds).
    pub tx_due: Option<u64>,
}

impl Channel {
    /// Bytes per transfer. (Reading WCOUNT as words minus one moved four
    /// times the data: a 208-byte Bluetooth packet went out as 820 bytes.)
    pub fn len(&self) -> u32 {
        (self.wcount & 0xfffc) + 4
    }

    /// The down-counting word counter (WCOUNT encoding: bytes left - 4).
    pub fn count(&self) -> u32 {
        (self.len().saturating_sub(4).saturating_sub(self.done)) & 0xfffc
    }

    pub fn req_sel(&self) -> u32 {
        (self.csr >> 16) & 0x1f
    }

    pub fn active(&self) -> bool {
        self.csr & CSR_ENB != 0
    }

    /// The transfer completed: flag it, and stop (once) or restart.
    pub fn complete(&mut self) {
        self.sta |= STA_ISE_EOC;
        if self.csr & CSR_ONCE != 0 {
            // The counter stays at "nothing left" until the next start.
            self.done = self.len();
            self.csr &= !CSR_ENB;
            self.sta &= !STA_BUSY;
        } else {
            self.done = 0;
        }
    }
}

#[derive(Default)]
pub struct ApbDma {
    general: u32,
    pub ch: [Channel; NUM_CHANNELS],
    /// A channel was (re)started since the bus last looked.
    pub kicked: bool,
}

impl ApbDma {
    /// Interrupt output of channel `n`.
    pub fn irq(&self, n: usize) -> bool {
        let c = &self.ch[n];
        c.csr & CSR_IE_EOC != 0 && c.sta & STA_ISE_EOC != 0
    }
}

impl Mmio for ApbDma {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        let v = self.peek(off);
        if off >= CH_BASE && std::env::var_os("SL_UART_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < super::uart::log_limit() {
                let (pc, asid) = crate::bus::last_pc();
                crate::info!("apbdma: read ch{} {:#04x} -> {:#x} pc {:#x} asid {:#x}", (off - CH_BASE) / CH_STRIDE, (off - CH_BASE) % CH_STRIDE, v, pc, asid);
            }
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        if off < CH_BASE {
            if off == 0 {
                self.general = val;
            }
            return;
        }
        let n = ((off - CH_BASE) / CH_STRIDE) as usize;
        let Some(c) = self.ch.get_mut(n) else { return };
        match (off - CH_BASE) % CH_STRIDE {
            0x00 => {
                let starting = val & CSR_ENB != 0 && c.csr & CSR_ENB == 0;
                c.csr = val;
                if starting {
                    c.done = 0;
                    c.tx_due = None;
                    c.sta |= STA_BUSY;
                    self.kicked = true;
                } else if val & CSR_ENB == 0 {
                    c.sta &= !STA_BUSY;
                }
                if std::env::var_os("SL_UART_LOG").is_some() {
                    crate::info!(
                        "apbdma: ch{} csr {:#x} (req {}, {}, {} bytes, ahb {:#x})",
                        n,
                        val,
                        c.req_sel(),
                        if val & CSR_DIR != 0 { "to device" } else { "from device" },
                        c.len(),
                        c.ahb_ptr
                    );
                }
            }
            0x04 => c.sta &= !(val & STA_ISE_EOC),
            0x10 => c.ahb_ptr = val,
            0x14 => c.ahb_seq = val,
            0x18 => c.apb_ptr = val,
            0x1c => c.apb_seq = val,
            0x20 => c.wcount = val,
            _ => {}
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if off < CH_BASE {
            return if off == 0 { self.general } else { 0 };
        }
        let n = ((off - CH_BASE) / CH_STRIDE) as usize;
        let Some(c) = self.ch.get(n) else { return 0 };
        match (off - CH_BASE) % CH_STRIDE {
            0x00 => c.csr,
            0x04 => c.sta | c.count(),
            // Bytes transferred so far (Horizon's UART driver uses this
            // value directly as the received byte count).
            0x08 => c.done,
            0x10 => c.ahb_ptr,
            0x14 => c.ahb_seq,
            0x18 => c.apb_ptr,
            0x1c => c.apb_seq,
            0x20 => c.wcount,
            0x24 => c.count(),
            _ => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wcount_is_bytes_minus_four() {
        // Horizon's UART driver: a 208-byte packet, then 180 of 183 bytes
        // (the last 3 go by PIO), and a 4 KiB receive buffer.
        for (wcount, len) in [(204, 208), (176, 180), (4092, 4096)] {
            let c = Channel { wcount, ..Default::default() };
            assert_eq!(c.len(), len);
            assert_eq!(c.count(), wcount);
        }
    }
}
