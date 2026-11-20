//! STMicroelectronics FingerTip (STMFTS, FTM4 family) touchscreen
//! controller on I2C3 (address 0x49), the Switch's built-in touch panel.
//!
//! Protocol (as used by boot software):
//! * one-byte commands: 0xA0 system reset (-> "controller ready" event),
//!   0xA1 clear event stack, 0x93 / 0x92 multi-touch sense on / off,
//!   0x91 / 0x90 sleep out / in, 0xA2..0xA5 calibration / tuning
//!   (-> status events), ...
//! * 0x85 READ_ONE_EVENT: pops one 8-byte event from the event FIFO,
//!   0x86 READ_ALL_EVENT, 0x87 LATEST_EVENT: the most recent touch event,
//! * 0xB6 <addr16> [data..]: hardware register access. Reads return a
//!   dummy byte followed by consecutive registers: 0x0004/0x0005 hold the
//!   chip ID (0x36 0x70 = FTM4CD60D), 0x0023 the pending event count << 1;
//!   writing 0x80 to 0x0028 resets the controller.
//!
//! * 0xD0 <addr16>: framebuffer read, again a dummy byte first. 0x0060
//!   holds a little-endian pointer to the firmware info block, which
//!   starts with the firmware version as a big-endian word followed by two
//!   16-bit config fields. hid reads this and aborts on versions it does
//!   not know (old-format words need byte 2 = 0x05, 0x12 or 0x1A).
//!
//! Event layout (8 bytes): [0] = touch id << 4 | type (3 enter, 4 leave,
//! 5 motion, 0x10 controller ready, 0x16 status), [1] x[11:4], [2] y[11:4],
//! [3] x[3:0] << 4 | y[3:0], [4..5] pressure, [6] area. Panel coordinates
//! run 15..1264 (x) and 15..704 (y) across the landscape screen.

use super::i2c::I2cDevice;
use super::Ctx;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

pub const STMFTS_ADDR: u8 = 0x49;

const EV_ENTER: u8 = 0x03;
const EV_LEAVE: u8 = 0x04;
const EV_MOTION: u8 = 0x05;
const EV_CONTROLLER_READY: u8 = 0x10;
const EV_STATUS: u8 = 0x16;

/// Finger state shared with the front end (window / scripted taps).
#[derive(Default, Debug, Clone, Copy)]
pub struct TouchState {
    pub down: bool,
    /// Screen coordinates, landscape, 0..1280 × 0..720.
    pub x: u32,
    pub y: u32,
}

pub type SharedTouch = Rc<RefCell<TouchState>>;

pub struct Stmfts {
    input: SharedTouch,
    fifo: VecDeque<[u8; 8]>,
    last_cmd: Vec<u8>,
    /// Whether the last reported contact was a touch (for enter/leave).
    reported_down: bool,
    latest: [u8; 8],
    sensing: bool,
    hw_regs: [u8; 256],
    framebuffer: Vec<u8>,
}

const FB_SIZE: usize = 0x800;
const FB_INFO_PTR: usize = 0x0060;
const FB_INFO: usize = 0x0400;

impl Stmfts {
    pub fn new(input: SharedTouch) -> Stmfts {
        let mut fifo = VecDeque::new();
        // After power-up the controller announces that it is ready.
        fifo.push_back([EV_CONTROLLER_READY, 0, 0, 0, 0, 0, 0, 0]);
        let mut hw_regs = [0u8; 256];
        hw_regs[0x04] = 0x36; // chip ID: FTM4CD60D
        hw_regs[0x05] = 0x70;
        hw_regs[0x06] = 0x00; // firmware version
        hw_regs[0x07] = 0x5a;
        let mut framebuffer = vec![0u8; FB_SIZE];
        framebuffer[FB_INFO_PTR..FB_INFO_PTR + 2].copy_from_slice(&(FB_INFO as u16).to_le_bytes());
        // Firmware version 0x001A0000 (a known old-format release), then the
        // config ID and config version.
        framebuffer[FB_INFO..FB_INFO + 8].copy_from_slice(&[0x00, 0x1a, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00]);
        Stmfts {
            input,
            fifo,
            last_cmd: Vec::new(),
            reported_down: false,
            latest: [0; 8],
            sensing: false,
            hw_regs,
            framebuffer,
        }
    }

    fn push(&mut self, ev: [u8; 8]) {
        if self.fifo.len() >= 32 {
            self.fifo.pop_front();
        }
        self.fifo.push_back(ev);
    }

    /// Build a contact event from the shared finger state.
    fn contact_event(t: &TouchState, kind: u8) -> [u8; 8] {
        let x = 15 + (t.x.min(1279) * 1249) / 1279;
        let y = 15 + (t.y.min(719) * 689) / 719;
        let pressure: u16 = 0x0010; // light, valid touch
        [
            kind, // touch id 0
            (x >> 4) as u8,
            (y >> 4) as u8,
            (((x & 0xf) << 4) | (y & 0xf)) as u8,
            pressure as u8,
            (pressure >> 8) as u8,
            0x10, // contact area
            0,
        ]
    }

    /// Turn changes of the shared finger state into events.
    fn sample_input(&mut self) {
        if !self.sensing {
            return;
        }
        let t = *self.input.borrow();
        let ev = if t.down {
            let kind = if self.reported_down { EV_MOTION } else { EV_ENTER };
            self.reported_down = true;
            Some(Self::contact_event(&t, kind))
        } else if self.reported_down {
            self.reported_down = false;
            Some(Self::contact_event(&t, EV_LEAVE))
        } else {
            None
        };
        if let Some(ev) = ev {
            if ev != self.latest {
                self.push(ev);
            }
            self.latest = ev;
        }
    }

    /// Answer a 0xD0 framebuffer read: a dummy byte, then data from `base`.
    fn read_framebuffer(&self, base: usize, out: &mut [u8]) {
        for (i, b) in out.iter_mut().enumerate().skip(1) {
            *b = self.framebuffer.get(base + i - 1).copied().unwrap_or(0);
        }
    }

    fn command(&mut self, cmd: u8) {
        match cmd {
            0xa0 => {
                // System reset
                self.fifo.clear();
                self.sensing = false;
                self.push([EV_CONTROLLER_READY, 0, 0, 0, 0, 0, 0, 0]);
            }
            0xa1 => self.fifo.clear(),
            0x93 => self.sensing = true,
            0x92 => self.sensing = false,
            0xa3 => self.push([EV_STATUS, 0x01, 0, 0, 0, 0, 0, 0]), // MS CX tuning done
            0xa4 => self.push([EV_STATUS, 0x02, 0, 0, 0, 0, 0, 0]), // SS CX tuning done
            0xa2 | 0xa5 => self.push([EV_STATUS, 0x04, 0, 0, 0, 0, 0, 0]), // calibration / save done
            _ => {}
        }
    }
}

impl I2cDevice for Stmfts {
    fn name(&self) -> &'static str {
        "STMFTS touch"
    }

    fn write(&mut self, data: &[u8], _ctx: &mut Ctx) {
        crate::trace!("touch: command {:02x?}", data);
        self.last_cmd = data.to_vec();
        // Read commands only select what the next read returns.
        if let [cmd] = data {
            if !matches!(cmd, 0x85..=0x87) {
                self.command(*cmd);
            }
        } else if let [0xb6, hi, lo, vals @ ..] = data {
            // Hardware register write (when data follows the address).
            let base = ((*hi as usize) << 8) | *lo as usize;
            for (i, v) in vals.iter().enumerate() {
                if let Some(r) = self.hw_regs.get_mut(base + i) {
                    *r = *v;
                }
            }
            // Register 0x0028 bit 7: system reset.
            if (base..base + vals.len()).contains(&0x28) && vals[0x28 - base] & 0x80 != 0 {
                self.command(0xa0);
            }
        } else if let Some(&cmd) = data.first() {
            if cmd != 0xd0 {
                self.command(cmd);
            }
        }
    }

    fn read(&mut self, out: &mut [u8], _ctx: &mut Ctx) {
        out.fill(0);
        self.sample_input();
        match self.last_cmd.as_slice() {
            [0x85, ..] => {
                if let Some(ev) = self.fifo.pop_front() {
                    let n = out.len().min(8);
                    out[..n].copy_from_slice(&ev[..n]);
                }
            }
            [0x86, ..] => {
                for chunk in out.chunks_mut(8) {
                    match self.fifo.pop_front() {
                        Some(ev) => chunk.copy_from_slice(&ev[..chunk.len()]),
                        None => break,
                    }
                }
            }
            [0x87, ..] => {
                // Latest event: drop older queued contacts.
                self.fifo.retain(|e| !matches!(e[0] & 0xf, EV_ENTER | EV_LEAVE | EV_MOTION));
                let n = out.len().min(8);
                out[..n].copy_from_slice(&self.latest[..n]);
                if self.latest[0] & 0xf == EV_LEAVE {
                    self.latest = [0; 8];
                }
            }
            [0xb6, hi, lo] => {
                self.hw_regs[0x23] = (self.fifo.len().min(127) as u8) << 1;
                let base = ((*hi as usize) << 8) | *lo as usize;
                for (i, b) in out.iter_mut().enumerate().skip(1) {
                    *b = self.hw_regs.get(base + i - 1).copied().unwrap_or(0);
                }
            }
            [0xd0, hi, lo] => self.read_framebuffer(((*hi as usize) << 8) | *lo as usize, out),
            other => crate::debug!("touch: read of {} bytes after unknown command {:02x?}", out.len(), other),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn firmware_info_via_framebuffer() {
        let t = Stmfts::new(Default::default());
        // hid: D0 00 60 -> 3 bytes (dummy + LE pointer).
        let mut ptr = [0u8; 3];
        t.read_framebuffer(0x0060, &mut ptr);
        let info = u16::from_le_bytes([ptr[1], ptr[2]]) as usize;
        assert_ne!(info, 0);
        // D0 <info> -> 9 bytes: dummy, BE version word, two u16 fields.
        let mut blk = [0u8; 9];
        t.read_framebuffer(info, &mut blk);
        let ver = u32::from_be_bytes(blk[1..5].try_into().unwrap());
        assert!(ver >> 24 > 0x31 || matches!((ver >> 16) & 0xff, 0x05 | 0x12 | 0x1a), "{ver:#x}");
    }
}
