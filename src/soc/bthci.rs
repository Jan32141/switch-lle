//! The Bluetooth half of the Wi-Fi/Bluetooth chip (a Broadcom BCM4356) on
//! UART-D: an HCI controller over the H4 transport (one type byte before
//! each packet: 1 command, 2 ACL data, 3 SCO data, 4 event).
//!
//! It answers what a stack asks while bringing the controller up (reset,
//! versions, features, buffer sizes, address, Broadcom vendor commands such
//! as the baud rate change and the patch RAM download) and accepts every
//! other command, so the system's Bluetooth service comes up. There is no
//! radio: inquiries end at once without results and connections fail.

/// The controller's address (a Broadcom OUI).
const BD_ADDR: [u8; 6] = [0x56, 0x34, 0x12, 0x5e, 0x73, 0x00];

pub struct BtController {
    /// Bytes received that do not make a whole packet yet.
    pending: Vec<u8>,
    /// Commands seen (for logs).
    pub commands: u64,
}

impl Default for BtController {
    fn default() -> Self {
        Self::new()
    }
}

/// HCI event packet (H4 type 4).
fn event(code: u8, params: &[u8]) -> Vec<u8> {
    let mut e = vec![0x04, code, params.len() as u8];
    e.extend_from_slice(params);
    e
}

/// Command Complete for `op` with return parameters (status first).
fn complete(op: u16, ret: &[u8]) -> Vec<u8> {
    let mut p = vec![1, op as u8, (op >> 8) as u8];
    p.extend_from_slice(ret);
    event(0x0e, &p)
}

/// Command Status: success, the result follows as its own event.
fn status(op: u16) -> Vec<u8> {
    event(0x0f, &[0x00, 1, op as u8, (op >> 8) as u8])
}

impl BtController {
    pub fn new() -> BtController {
        BtController { pending: Vec::new(), commands: 0 }
    }

    /// Bytes the host sent; returns the controller's answer bytes.
    pub fn receive(&mut self, data: &[u8]) -> Vec<u8> {
        self.pending.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            let Some(&kind) = self.pending.first() else { break };
            let need = match kind {
                // Command: opcode (2), length (1).
                0x01 if self.pending.len() >= 4 => 4 + self.pending[3] as usize,
                // ACL: handle (2), length (2).
                0x02 if self.pending.len() >= 5 => 5 + u16::from_le_bytes([self.pending[3], self.pending[4]]) as usize,
                // SCO: handle (2), length (1).
                0x03 if self.pending.len() >= 4 => 4 + self.pending[3] as usize,
                0x01..=0x03 => break,
                _ => {
                    // Not a packet start (line noise, a break): skip it.
                    self.pending.remove(0);
                    continue;
                }
            };
            if self.pending.len() < need {
                break;
            }
            let pkt: Vec<u8> = self.pending.drain(..need).collect();
            if kind == 0x01 {
                let op = u16::from_le_bytes([pkt[1], pkt[2]]);
                out.extend(self.command(op, &pkt[4..]));
            }
        }
        out
    }

    fn command(&mut self, op: u16, params: &[u8]) -> Vec<u8> {
        self.commands += 1;
        if std::env::var("SL_BT_LOG").is_ok_and(|v| v != "0") {
            crate::info!("bluetooth: HCI command {:#06x} ({} bytes)", op, params.len());
        }
        let ok = |ret: &[u8]| {
            let mut r = vec![0u8];
            r.extend_from_slice(ret);
            complete(op, &r)
        };
        match op {
            // Link control: these report Command Status, then their result.
            0x0401 => {
                // Inquiry: nothing out there.
                let mut r = status(op);
                r.extend(event(0x01, &[0x00]));
                r
            }
            0x0405 | 0x0406 | 0x0419 | 0x041b | 0x041d | 0x0429 | 0x200d | 0x2016 => {
                let mut r = status(op);
                // A connection attempt fails: page timeout.
                if op == 0x0405 {
                    let mut c = vec![0x04, 0, 0];
                    c.extend_from_slice(params.get(..6).unwrap_or(&[0; 6]));
                    c.extend_from_slice(&[0x01, 0x00]);
                    r.extend(event(0x03, &c));
                }
                r
            }
            // Read Local Version Information: HCI 4.1, Broadcom.
            0x1001 => ok(&[0x07, 0x00, 0x10, 0x07, 0x0f, 0x00, 0x0e, 0x41]),
            // Read Local Supported Commands: everything.
            0x1002 => ok(&[0xff; 64]),
            // Read Local Supported Features: a BR/EDR + LE controller.
            0x1003 => ok(&[0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87]),
            // Read Local Extended Features (page, max page, features).
            0x1004 => {
                let page = params.first().copied().unwrap_or(0);
                let mut r = vec![page, 1];
                r.extend_from_slice(if page == 0 { &[0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87] } else { &[0x01, 0, 0, 0, 0, 0, 0, 0] });
                ok(&r)
            }
            // Read Buffer Size: ACL 1021 x 8, SCO 64 x 1.
            0x1005 => ok(&[0xfd, 0x03, 0x40, 0x08, 0x00, 0x01, 0x00]),
            // Read BD_ADDR.
            0x1009 => ok(&BD_ADDR),
            // Read Local Name.
            0x0c14 => {
                let mut name = b"BCM4356".to_vec();
                name.resize(248, 0);
                ok(&name)
            }
            // Read Class of Device, Voice Setting, number of IACs, Page
            // Timeout, Scan Enable, Inquiry Response TX power.
            0x0c23 => ok(&[0x00, 0x00, 0x00]),
            0x0c25 => ok(&[0x60, 0x00]),
            0x0c38 => ok(&[0x01]),
            0x0c17 => ok(&[0x00, 0x20]),
            0x0c19 => ok(&[0x00]),
            0x0c58 => ok(&[0x00]),
            // LE Read Buffer Size, Local Supported Features, White List
            // Size, Supported States, Advertising TX power.
            0x2002 => ok(&[0xfb, 0x00, 0x08]),
            0x2003 => ok(&[0x01, 0, 0, 0, 0, 0, 0, 0]),
            0x2007 => ok(&[0x00]),
            0x200f => ok(&[0x08]),
            0x201c => ok(&[0xff, 0xff, 0xff, 0x1f, 0x00, 0x00, 0x00, 0x00]),
            // Read RSSI, Read Link Quality (handle, value).
            0x1405 | 0x1403 => ok(&[params.first().copied().unwrap_or(0), params.get(1).copied().unwrap_or(0), 0x00]),
            // Broadcom: Read Verbose Config Version Info (chip id, target,
            // build).
            0xfc79 => ok(&[0x56, 0x43, 0x00, 0x00, 0x00]),
            // Everything else (resets, writes, vendor commands such as the
            // UART baud rate, minidriver download, RAM write and launch):
            // success.
            _ => ok(&[]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_reset_version_and_address() {
        let mut bt = BtController::new();
        // HCI_Reset, split across two writes.
        assert!(bt.receive(&[0x01, 0x03]).is_empty());
        assert_eq!(bt.receive(&[0x0c, 0x00]), vec![0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00]);
        let v = bt.receive(&[0x01, 0x01, 0x10, 0x00]);
        assert_eq!(&v[..7], &[0x04, 0x0e, 12, 0x01, 0x01, 0x10, 0x00]);
        assert_eq!(&v[11..13], &[0x0f, 0x00]); // Broadcom
        let a = bt.receive(&[0x01, 0x09, 0x10, 0x00]);
        assert_eq!(&a[7..13], &BD_ADDR);
    }

    #[test]
    fn vendor_commands_and_acl_data() {
        let mut bt = BtController::new();
        // ACL data is taken in silently; a Broadcom baud rate change after
        // it still gets its Command Complete.
        let mut d = vec![0x02, 0x01, 0x00, 0x02, 0x00, 0xaa, 0xbb];
        d.extend_from_slice(&[0x01, 0x18, 0xfc, 0x06, 0, 0, 0x40, 0x42, 0x0f, 0]);
        assert_eq!(bt.receive(&d), vec![0x04, 0x0e, 0x04, 0x01, 0x18, 0xfc, 0x00]);
        // Inquiry: Command Status, then Inquiry Complete.
        let r = bt.receive(&[0x01, 0x01, 0x04, 0x05, 0x33, 0x8b, 0x9e, 0x08, 0x00]);
        assert_eq!(r, vec![0x04, 0x0f, 0x04, 0x00, 0x01, 0x01, 0x04, 0x04, 0x01, 0x01, 0x00]);
    }
}
