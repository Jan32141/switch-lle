//! MIPI DSI host controller (DSI A at 0x54300000, DSI B at 0x54400000) with
//! a model of the panel attached to it.
//!
//! Registers are 32-bit words (TRM word index × 4):
//!   0x09 RD_DATA    0x0A WR_DATA    0x0F HOST_CONTROL ([3] IMM_BTA)
//!   0x10 CONTROL    0x13 TRIGGER (host/video triggers, self-clearing)
//!   0x15 STATUS ([7:0] RD_FIFO_COUNT)
//!
//! Host-triggered packets written to WR_DATA are decoded so that DCS read
//! requests (after a bus turn-around) return data from the panel model,
//! e.g. the display ID used by boot software to pick panel init sequences.

use super::{Ctx, Mmio, RegFile};
use std::collections::VecDeque;

const RD_DATA: u32 = 0x09 * 4;
const WR_DATA: u32 = 0x0a * 4;
const HOST_CONTROL: u32 = 0x0f * 4;
const TRIGGER: u32 = 0x13 * 4;
const STATUS: u32 = 0x15 * 4;

const HOST_CONTROL_IMM_BTA: u32 = 1 << 3;

// DSI data types
const DT_DCS_SHORT_WRITE: u8 = 0x05;
const DT_DCS_SHORT_WRITE_PARAM: u8 = 0x15;
const DT_DCS_READ: u8 = 0x06;
const DT_SET_MAX_RETURN: u8 = 0x37;
const DT_DCS_LONG_WRITE: u8 = 0x39;
// Peripheral-to-processor
const DT_ACK_ERR: u8 = 0x02;
const DT_DCS_LONG_READ_RESP: u8 = 0x1c;
const DT_DCS_SHORT_READ_RESP_1: u8 = 0x21;
const DT_DCS_SHORT_READ_RESP_2: u8 = 0x22;

/// The LCD panel behind DSI A.
pub struct Panel {
    /// DCS "get display ID" (0x04) answer: manufacturer, model, revision.
    pub id: [u8; 3],
    pub sleeping: bool,
    pub display_on: bool,
}

impl Default for Panel {
    fn default() -> Panel {
        // JDI-made panel, as in launch-era consoles.
        Panel { id: [0x10, 0x81, 0x10], sleeping: true, display_on: false }
    }
}

pub struct Dsi {
    regs: RegFile,
    /// Words queued by the CPU through WR_DATA for the next host trigger.
    tx: Vec<u32>,
    rx: VecDeque<u32>,
    max_return: usize,
    pending_read: Option<u8>,
    pub panel: Panel,
}

impl Default for Dsi {
    fn default() -> Self {
        Dsi {
            regs: RegFile::default(),
            tx: vec![],
            rx: VecDeque::new(),
            max_return: 1,
            pending_read: None,
            panel: Panel::default(),
        }
    }
}

/// ECC is not checked by the host model; responses carry a zero ECC byte.
fn header(dt: u8, b0: u8, b1: u8) -> u32 {
    dt as u32 | ((b0 as u32) << 8) | ((b1 as u32) << 16)
}

impl Dsi {
    fn dcs_read(&self, cmd: u8) -> Vec<u8> {
        match cmd {
            0x04 => self.panel.id.to_vec(),                                // get_display_id
            0x0a => vec![if self.panel.display_on { 0x9c } else { 0x08 }], // power mode
            0xda => vec![self.panel.id[0]],
            0xdb => vec![self.panel.id[1]],
            0xdc => vec![self.panel.id[2]],
            _ => vec![0],
        }
    }

    /// Process the packets queued in WR_DATA.
    fn transmit(&mut self) {
        let words = std::mem::take(&mut self.tx);
        let mut i = 0;
        while i < words.len() {
            let h = words[i];
            let dt = (h & 0x3f) as u8;
            let d0 = (h >> 8) as u8;
            let d1 = (h >> 16) as u8;
            i += 1;
            match dt {
                DT_DCS_SHORT_WRITE | DT_DCS_SHORT_WRITE_PARAM => match d0 {
                    0x11 => self.panel.sleeping = false,
                    0x10 => self.panel.sleeping = true,
                    0x29 => self.panel.display_on = true,
                    0x28 => self.panel.display_on = false,
                    _ => {}
                },
                DT_SET_MAX_RETURN => self.max_return = (d0 as usize | ((d1 as usize) << 8)).max(1),
                DT_DCS_READ => self.pending_read = Some(d0),
                DT_DCS_LONG_WRITE | 0x29 => {
                    // long packet: word count in d0/d1, payload follows
                    let wc = d0 as usize | ((d1 as usize) << 8);
                    i += wc.div_ceil(4);
                }
                _ => {}
            }
        }
    }

    /// Bus turn-around: the panel answers a pending read (or just ACKs).
    fn bta(&mut self) {
        self.rx.clear();
        match self.pending_read.take() {
            Some(cmd) => {
                let mut data = self.dcs_read(cmd);
                data.truncate(self.max_return);
                match data.len() {
                    1 => self.rx.push_back(header(DT_DCS_SHORT_READ_RESP_1, data[0], 0)),
                    2 => self.rx.push_back(header(DT_DCS_SHORT_READ_RESP_2, data[0], data[1])),
                    n => {
                        self.rx.push_back(header(DT_DCS_LONG_READ_RESP, n as u8, (n >> 8) as u8));
                        for c in data.chunks(4) {
                            let mut w = [0u8; 4];
                            w[..c.len()].copy_from_slice(c);
                            self.rx.push_back(u32::from_le_bytes(w));
                        }
                    }
                }
            }
            None => self.rx.push_back(header(DT_ACK_ERR, 0, 0) | 0x87),
        }
    }
}

impl Mmio for Dsi {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        match off {
            RD_DATA => self.rx.pop_front().unwrap_or(0),
            _ => self.peek(off),
        }
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        match off {
            WR_DATA => self.tx.push(val),
            TRIGGER => {
                if val != 0 {
                    self.transmit();
                }
            }
            HOST_CONTROL => {
                if val & HOST_CONTROL_IMM_BTA != 0 {
                    self.transmit();
                    self.bta();
                }
                self.regs.set(off, val & !HOST_CONTROL_IMM_BTA);
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            TRIGGER => 0,
            STATUS => self.rx.len() as u32 & 0xff,
            _ => self.regs.get(off),
        }
    }
}
