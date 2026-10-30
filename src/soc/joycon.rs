//! A Joy-Con attached to a rail (UART B: right, UART C: left).
//!
//! The wired protocol as used by Horizon and hekate (bdk/input/joycon.c)
//! and documented by dekuNukem's Nintendo_Switch_Reverse_Engineering:
//! after the wake bytes A1 A2 A3 A4 the console sends packets
//!   19 01 03 <size:u16> <cmd> <subcmd> <payload size:u16> <status>
//!   <payload crc> <header crc> <payload...>
//! (size counts from cmd), the Joy-Con answers with 19 81 03 ... . Commands
//! 0x91 (wired, answered with 0x94), 0xA5 (handshake) and 0x92 (HID output
//! report, answered with an input report: 0x30 standard, 0x21 for a
//! subcommand reply). CRC-8 with polynomial 0x8D.

/// Buttons in input report order (bytes 3..5 of a report).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Buttons {
    /// Right byte: Y X B A SR SL R ZR (bits 0..7).
    pub right: u8,
    /// Shared byte: - + RStick LStick Home Capture (bits 0..5).
    pub shared: u8,
    /// Left byte: Down Up Right Left SR SL L ZL (bits 0..7).
    pub left: u8,
}

pub struct JoyCon {
    pub right: bool,
    /// Bytes from the console not yet parsed.
    inbuf: Vec<u8>,
    /// Report timer (increments per report).
    timer: u8,
    pub buttons: Buttons,
    /// Stick positions (12-bit, 0x800 centred).
    pub stick: (u16, u16),
    /// Packets handled (for logging).
    pub packets: u64,
    /// Pairing state (subcommand 0x01): the host's Bluetooth address (big
    /// endian) once paired; kept in the SPI pairing area at 0x2000.
    host_addr: Option<[u8; 6]>,
    /// Scripted presses (SL_PRESS): (from, until) in emulated
    /// microseconds, and the buttons held meanwhile.
    script: Vec<(u64, u64, Buttons)>,
    /// Emulated time (microseconds), kept by the UART.
    pub now_us: u64,
    /// When the last queued tap (`hold`) and its release end.
    taps_end: u64,
}

/// Bits of a named button: (right byte, shared byte, left byte).
fn button_bits(name: &str) -> Option<(u8, u8, u8)> {
    Some(match name.to_ascii_uppercase().as_str() {
        "Y" => (0x01, 0, 0),
        "X" => (0x02, 0, 0),
        "B" => (0x04, 0, 0),
        "A" => (0x08, 0, 0),
        "R" => (0x40, 0, 0),
        "ZR" => (0x80, 0, 0),
        "MINUS" | "-" => (0, 0x01, 0),
        "PLUS" | "+" => (0, 0x02, 0),
        "RSTICK" => (0, 0x04, 0),
        "LSTICK" => (0, 0x08, 0),
        "HOME" => (0, 0x10, 0),
        "CAPTURE" => (0, 0x20, 0),
        "DOWN" => (0, 0, 0x01),
        "UP" => (0, 0, 0x02),
        "RIGHT" => (0, 0, 0x04),
        "LEFT" => (0, 0, 0x08),
        "L" => (0, 0, 0x40),
        "ZL" => (0, 0, 0x80),
        _ => return None,
    })
}

/// Parse SL_PRESS: comma-separated `<emulated ms>:<button>[+<button>...]`
/// entries, each held for 150 ms.
fn parse_script(spec: &str) -> Vec<(u64, u64, Buttons)> {
    let mut v = Vec::new();
    for item in spec.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let Some((ms, names)) = item.split_once(':') else { continue };
        let Ok(ms) = ms.trim().parse::<f64>() else { continue };
        let mut b = Buttons::default();
        for n in names.split('+') {
            match button_bits(n.trim()) {
                Some((r, s, l)) => {
                    b.right |= r;
                    b.shared |= s;
                    b.left |= l;
                }
                None => crate::warn!("SL_PRESS: unknown button {:?}", n),
            }
        }
        let from = (ms * 1000.0) as u64;
        v.push((from, from + 150_000, b));
    }
    v
}

/// The Long Term Key this Joy-Con hands out when paired.
const LTK: [u8; 16] = [0x5a, 0x1c, 0x93, 0x2e, 0x47, 0x8b, 0x10, 0xd6, 0x39, 0xa4, 0x6e, 0x02, 0xf5, 0x81, 0x7c, 0x2b];

pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x8d } else { crc << 1 };
        }
    }
    crc
}

/// A Joy-Con -> console packet.
fn packet(cmd: u8, subcmd: u8, status: u8, payload: &[u8]) -> Vec<u8> {
    let size = 7 + payload.len();
    let mut p = vec![0x19, 0x81, 0x03, size as u8, (size >> 8) as u8, cmd, subcmd];
    p.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    p.push(status);
    p.push(if payload.is_empty() { 0 } else { crc8(payload) });
    let hdr_crc = crc8(&p[5..11]);
    p.push(hdr_crc);
    p.extend_from_slice(payload);
    p
}

impl JoyCon {
    pub fn new(right: bool) -> JoyCon {
        let script = std::env::var("SL_PRESS").map(|s| parse_script(&s)).unwrap_or_default();
        JoyCon { right, inbuf: Vec::new(), timer: 0, buttons: Buttons::default(), stick: (0x800, 0x800), packets: 0, host_addr: None, script, now_us: 0, taps_end: 0 }
    }

    fn mac(&self) -> [u8; 6] {
        [0x98, 0xb6, 0xe9, 0x12, 0x34, if self.right { 0x02 } else { 0x01 }]
    }

    /// Bytes from the console; returns the reply bytes.
    pub fn receive(&mut self, data: &[u8]) -> Vec<u8> {
        self.inbuf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            // Drop anything before a packet header (wake bytes, noise).
            match self.inbuf.windows(3).position(|w| w == [0x19, 0x01, 0x03]) {
                Some(0) => {}
                Some(n) => {
                    self.inbuf.drain(..n);
                }
                None => {
                    let keep = self.inbuf.len().min(2);
                    self.inbuf.drain(..self.inbuf.len() - keep);
                    break;
                }
            }
            if self.inbuf.len() < 5 {
                break;
            }
            let size = u16::from_le_bytes([self.inbuf[3], self.inbuf[4]]) as usize;
            if self.inbuf.len() < 5 + size {
                break;
            }
            let pkt: Vec<u8> = self.inbuf.drain(..5 + size).collect();
            self.packets += 1;
            out.extend(self.handle(&pkt));
        }
        out
    }

    fn handle(&mut self, p: &[u8]) -> Vec<u8> {
        let (cmd, subcmd) = (p[5], p.get(6).copied().unwrap_or(0));
        let payload = p.get(12..).unwrap_or(&[]);
        let reply = match cmd {
            // Handshake: echo with the Joy-Con's magic.
            0xa5 => vec![0x19, 0x81, 0x03, 0x07, 0x00, 0xa5, 0x02, 0x02, 0x7d, 0x00, 0x00, 0x64],
            0x91 => {
                let (status, data): (u8, Vec<u8>) = match subcmd {
                    // Get info: type (1 left, 2 right) and the MAC (reversed).
                    0x01 => {
                        let mut d = vec![if self.right { 2 } else { 1 }];
                        d.extend(self.mac().iter().rev());
                        d.push(0);
                        (0, d)
                    }
                    // HID disconnect: "not connected".
                    0x11 => (0x0f, Vec::new()),
                    _ => (0, Vec::new()),
                };
                packet(0x94, subcmd, status, &data)
            }
            0x92 => packet(0x92, 0, 0, &self.hid(payload)),
            _ => Vec::new(),
        };
        if std::env::var_os("SL_JOYCON_LOG").is_some() {
            crate::info!("joycon {}: {:02x?} -> {:02x?}", if self.right { 'R' } else { 'L' }, p, reply);
        }
        reply
    }

    /// Hold `b` for at least `us` microseconds of emulated time from now,
    /// whenever it is released: a key tapped on the host while emulation
    /// runs slower than real time would otherwise fall between reports.
    /// Taps queue up, each followed by a release as long as the hold, so
    /// quick taps stay separate presses.
    pub fn hold(&mut self, b: Buttons, us: u64) {
        let now = self.now_us;
        let start = self.taps_end.max(now);
        self.script.retain(|&(_, until, _)| until > now);
        self.script.push((start, start + us, b));
        self.taps_end = start + 2 * us;
    }

    /// The report header shared by 0x30 and 0x21: timer, battery and
    /// connection, buttons, sticks, vibrator.
    fn report_head(&mut self, id: u8) -> Vec<u8> {
        self.timer = self.timer.wrapping_add(1);
        let mut b = self.buttons;
        for &(from, until, s) in &self.script {
            if (from..until).contains(&self.now_us) {
                b.right |= s.right;
                b.shared |= s.shared;
                b.left |= s.left;
            }
        }
        // Each Joy-Con reports only its own buttons.
        if self.right {
            b.left = 0;
            b.shared &= 0x16;
        } else {
            b.right = 0;
            b.shared &= 0x29;
        }
        if b != Buttons::default() && self.timer % 32 == 0 {
            crate::info!("joycon {}: buttons {:02x} {:02x} {:02x} at {} ms", if self.right { "R" } else { "L" }, b.right, b.shared, b.left, self.now_us / 1000);
        }
        let (x, y) = self.stick;
        let st = [(x & 0xff) as u8, ((x >> 8) & 0xf) as u8 | ((y & 0xf) << 4) as u8, (y >> 4) as u8];
        let centre = [0x00, 0x08, 0x80];
        let (l, r) = if self.right { (centre, st) } else { (st, centre) };
        // Battery full, powered by the rail (charging), Joy-Con on the rail.
        // Connection nibble 0xF: Joy-Con, powered by the console.
        let mut v = vec![id, self.timer, 0x9f, b.right, b.shared, b.left];
        v.extend_from_slice(&l);
        v.extend_from_slice(&r);
        v.push(0x80);
        v
    }

    /// Reply to an HID output report.
    fn hid(&mut self, out: &[u8]) -> Vec<u8> {
        // 0x01: rumble + subcommand (id at byte 10), else poll / rumble only.
        if out.first() == Some(&0x01) && out.len() > 10 {
            let sub = out[10];
            let args = &out[11..];
            let mut v = self.report_head(0x21);
            let (ack, data) = self.subcommand(sub, args);
            v.push(ack);
            v.push(sub);
            v.extend_from_slice(&data);
            v.resize(49, 0);
            return v;
        }
        let mut v = self.report_head(0x30);
        // IMU: three samples of accel + gyro (Int16LE): at rest, 1 G
        // (4096 at +-8 G) on the accelerometer's X axis, no rotation.
        for _ in 0..3 {
            for a in [4096i16, 0, 0, 0, 0, 0] {
                v.extend_from_slice(&a.to_le_bytes());
            }
        }
        v.resize(49, 0);
        v
    }

    /// A subcommand reply: (ACK byte, data). Formats from dekuNukem's
    /// bluetooth_hid_subcommands_notes; where the notes give no reply, a
    /// plain ACK (0x80), and 0x80 | data type for replies with data.
    fn subcommand(&mut self, sub: u8, args: &[u8]) -> (u8, Vec<u8>) {
        match sub {
            // Bluetooth manual pairing: 1 = host address in, our address
            // out (little endian); 2 = LTK (each byte XOR 0xAA); 3 = save.
            0x01 => match args.first() {
                Some(1) => {
                    if args.len() >= 7 {
                        let mut a = [0u8; 6];
                        for i in 0..6 {
                            a[i] = args[6 - i];
                        }
                        self.host_addr = Some(a);
                    }
                    let mut d = vec![0x01];
                    d.extend(self.mac().iter().rev());
                    (0x81, d)
                }
                Some(2) => {
                    let mut d = vec![0x02];
                    d.extend(LTK.iter().rev().map(|b| b ^ 0xaa));
                    (0x81, d)
                }
                Some(&step) => (0x81, vec![step]),
                None => (0x80, Vec::new()),
            },
            // Device info: firmware, type, 2, MAC (big endian), 1, colours.
            0x02 => {
                // Firmware 4.33 (current for this system software).
                let mut d = vec![0x04, 0x21, if self.right { 2 } else { 1 }, 0x02];
                d.extend_from_slice(&self.mac());
                d.extend_from_slice(&[0x01, 0x01]);
                (0x82, d)
            }
            // Trigger buttons elapsed time: seven u16, nothing held.
            0x04 => (0x83, vec![0; 14]),
            // SPI flash read: address (u32), size (u8) echoed, then data.
            0x10 if args.len() >= 5 => {
                let addr = u32::from_le_bytes([args[0], args[1], args[2], args[3]]);
                let len = args[4].min(0x1d) as usize;
                let mut d = args[..5].to_vec();
                d.extend((0..len).map(|i| self.spi_byte(addr + i as u32)));
                (0x90, d)
            }
            // SPI write / erase: status 0 (success).
            0x11 | 0x12 => (0x80, vec![0]),
            // NFC/IR MCU configuration: 34 bytes of status.
            0x21 => (0xa0, vec![0; 34]),
            0x24 | 0x25 => (0x80, vec![0]),
            0x29 => (0xa8, vec![0; 34]),
            0x2b => (0xa9, vec![0; 20]),
            // Player lights.
            0x31 => (0xb0, vec![0x01]),
            // IMU registers: address and count echoed, zeros.
            0x43 if args.len() >= 2 => {
                let mut d = vec![args[0], args[1]];
                d.extend(std::iter::repeat_n(0, args[1].min(0x20) as usize));
                (0xc0, d)
            }
            // Regulated voltage: 0x0640 (1600, "full").
            0x50 => (0xd0, vec![0x40, 0x06]),
            0x52 => (0xd1, vec![0x00]),
            _ => (0x80, Vec::new()),
        }
    }

    fn spi_byte(&self, addr: u32) -> u8 {
        // Pairing info (0x2000): magic 0x95, size 0x22, checksum, host
        // address (big endian), LTK (little endian), zeros, capability 0x68.
        if (0x2000..0x2026).contains(&addr) {
            let Some(host) = self.host_addr else { return 0xff };
            let o = (addr - 0x2000) as usize;
            return match o {
                0 => 0x95,
                1 => 0x22,
                2 | 3 => 0,
                4..=9 => host[o - 4],
                10..=25 => LTK[o - 10],
                36 => 0x68,
                _ => 0,
            };
        }
        spi_byte(addr, self.right)
    }
}

/// The Joy-Con's SPI flash: factory configuration with neutral stick and
/// IMU calibration, grey colours; user calibration areas empty.
fn spi_byte(addr: u32, right: bool) -> u8 {
    // Stick factory calibration: left at 0x603d (max above, centre, min
    // below), right at 0x6046 (centre, min below, max above); 0x600 range
    // around 0x800, packed 12-bit.
    let pack = |a: u16, b: u16| [(a & 0xff) as u8, ((a >> 8) & 0xf) as u8 | ((b & 0xf) << 4) as u8, (b >> 4) as u8];
    let range = pack(0x600, 0x600);
    let centre = pack(0x800, 0x800);
    let left: Vec<u8> = [range, centre, range].concat();
    let right_cal: Vec<u8> = [centre, range, range].concat();
    match addr {
        0x6000..=0x600f => 0xff, // serial number: none
        0x6012 => if right { 2 } else { 1 },
        0x6013 => 0xa0,
        0x601b => 0x01, // colours present
        // IMU factory calibration: origins 0, sensitivities 0x4000 (accel)
        // and 0x343b (gyro).
        0x6020..=0x6037 => {
            let o = (addr - 0x6020) as usize;
            match o {
                6..=11 => [0x00, 0x40][o % 2],
                18..=23 => [0x3b, 0x34][o % 2],
                _ => 0,
            }
        }
        // 6-axis horizontal offsets: X 350, Y 0, Z +-4081.
        0x6080..=0x6085 => {
            let z: u16 = if right { 0xf00f } else { 0x0ff1 };
            [0x5e, 0x01, 0x00, 0x00, z as u8, (z >> 8) as u8][(addr - 0x6080) as usize]
        }
        0x603d..=0x6045 => left[(addr - 0x603d) as usize],
        0x6046..=0x604e => right_cal[(addr - 0x6046) as usize],
        0x6050..=0x6052 => 0x82, // body colour
        0x6053..=0x6055 => 0x0f, // button colour
        0x6056..=0x605b => 0xff,
        // Stick parameters: dead zone 0xae, range ratio 0xe14.
        0x6086..=0x609b | 0x6098..=0x60aa => [0x0f, 0x30, 0x61, 0xae, 0x90, 0xd9, 0xd4, 0x14, 0x54, 0x41, 0x15, 0x54, 0xc7, 0x79, 0x9c, 0x33, 0x36, 0x63][((addr - 0x6086) % 18) as usize],
        0x8010..=0x803f => 0xff, // user calibration: none
        _ => 0xff,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_a_captured_get_info_reply() {
        // 19 81 03 0F 00 94 01 08 00 00 FA E8 01 31 67 9C 8A BB 7C 00
        let payload = [0x01, 0x31, 0x67, 0x9c, 0x8a, 0xbb, 0x7c, 0x00];
        assert_eq!(crc8(&payload), 0xfa);
        assert_eq!(crc8(&[0x94, 0x01, 0x08, 0x00, 0x00, 0xfa]), 0xe8);
        // hekate's get-info request header CRC.
        assert_eq!(crc8(&[0x91, 0x01, 0x00, 0x00, 0x00, 0x00]), 0x24);
    }

    #[test]
    fn handshake_info_and_poll() {
        let mut jc = JoyCon::new(true);
        let mut req = vec![0xa1, 0xa2, 0xa3, 0xa4];
        req.extend_from_slice(&[0x19, 0x01, 0x03, 0x07, 0x00, 0xa5, 0x02, 0x01, 0x7e, 0x00, 0x00, 0x00]);
        let r = jc.receive(&req);
        assert_eq!(&r[..6], &[0x19, 0x81, 0x03, 0x07, 0x00, 0xa5]);
        let r = jc.receive(&[0x19, 0x01, 0x03, 0x07, 0x00, 0x91, 0x01, 0x00, 0x00, 0x00, 0x00, 0x24]);
        assert_eq!(r[5..7], [0x94, 0x01]);
        assert_eq!(r[12], 2);
        // A poll in two pieces.
        let poll = [0x19, 0x01, 0x03, 0x08, 0x00, 0x92, 0x00, 0x01, 0x00, 0x00, 0x69, 0x2d, 0x1f];
        assert!(jc.receive(&poll[..6]).is_empty());
        let r = jc.receive(&poll[6..]);
        assert_eq!(r[5], 0x92);
        assert_eq!(r[12], 0x30);
        assert_eq!(r.len(), 12 + 49);
    }
}
