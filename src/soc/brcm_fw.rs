//! Stand-in for the firmware of the Broadcom Wi-Fi chip: the device side of
//! Broadcom's PCIe "msgbuf" protocol, enough for a host driver to bring the
//! chip up and find a Wi-Fi interface that is not connected to anything.
//!
//! The host and the firmware share, in the chip's RAM (TCM), a ring memory
//! table (per ring: max items @4, item size @6, host base address @8) and
//! 16-bit read/write indices for each ring. The rings themselves live in
//! host memory, which the chip reaches by DMA. Rings 0 and 1 are host to
//! device (control submit, rx buffer post), 2..4 device to host (control
//! complete, tx complete, rx complete).
//!
//! Control messages handled: buffer posts for ioctl responses and events,
//! ioctl requests (acknowledged, then completed into a posted response
//! buffer), flow ring create/delete.

use super::Ctx;
use std::collections::{HashMap, VecDeque};

// Message types.
const FLOW_RING_CREATE: u8 = 0x3;
const FLOW_RING_CREATE_CMPLT: u8 = 0x4;
const FLOW_RING_DELETE: u8 = 0x5;
const FLOW_RING_DELETE_CMPLT: u8 = 0x6;
const IOCTLPTR_REQ: u8 = 0x9;
const IOCTLPTR_REQ_ACK: u8 = 0xa;
const IOCTLRESP_BUF_POST: u8 = 0xb;
const IOCTL_CMPLT: u8 = 0xc;
const EVENT_BUF_POST: u8 = 0xd;
const RXBUF_POST: u8 = 0x11;

const CTRL_SUBMIT: u32 = 0;
const RXPOST_SUBMIT: u32 = 1;
const CTRL_COMPLETE: u32 = 2;
const FIRST_D2H_RING: u32 = 2;
const RING_MEM_SIZE: u32 = 16;

// wl ioctls.
const WLC_GET_VERSION: u32 = 1;
const WLC_GET_REVINFO: u32 = 98;
const WLC_GET_VAR: u32 = 262;
const WLC_SET_VAR: u32 = 263;
/// WLC_IOCTL_VERSION of 7.x firmware.
const IOCTL_VERSION: u32 = 2;

/// `ver` of the firmware when its image has no recognisable trailer.
const FW_VERSION: &str = "wl0: Aug 29 2021 19:24:39 version 7.35.252.108 (c216b7c) FWID 01-65333037\n";

/// The `ver` answer of the firmware in `image`, from the trailer Broadcom
/// images end with: "... Version: 7.35.252.108 (c216b7c) CRC: 1be69227
/// Date: Sun 2021-08-29 19:24:39 PDT Ucode Ver: 1020.228 FWID 01-65333037".
/// The firmware prints "wl0: <__DATE__> <__TIME__> version <v> FWID 01-<id>".
pub fn version_from_image(image: &[u8]) -> Option<String> {
    let key = b" Version: ";
    let at = image.windows(key.len()).rposition(|w| w == key)?;
    let end = image[at..].iter().position(|&b| b == 0).map_or(image.len(), |n| at + n);
    let trailer = String::from_utf8_lossy(&image[at + key.len()..end]).into_owned();
    let version = trailer.split(" CRC:").next()?.trim();
    let date = trailer.split("Date: ").nth(1)?;
    let mut d = date.split_whitespace().skip(1);
    let (ymd, time) = (d.next()?, d.next()?);
    let mut ymd = ymd.split('-');
    let (y, m, day) = (ymd.next()?, ymd.next()?.parse::<usize>().ok()?, ymd.next()?.parse::<u32>().ok()?);
    const MONTHS: [&str; 12] = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"];
    let fwid = trailer.split("FWID 01-").nth(1)?.split_whitespace().next()?;
    Some(format!("wl0: {} {:2} {} {} version {} FWID 01-{}\n", MONTHS.get(m - 1)?, day, y, time, version, fwid))
}

/// Where the host and firmware keep their shared state in TCM.
#[derive(Clone, Copy)]
pub struct Layout {
    pub ringmem: u32,
    pub h2d_w: u32,
    pub h2d_r: u32,
    pub d2h_w: u32,
    pub d2h_r: u32,
}

/// A host buffer posted for the firmware to fill: (request id, address, length).
type HostBuf = (u32, u64, usize);

pub struct Firmware {
    layout: Layout,
    ioctl_bufs: VecDeque<HostBuf>,
    event_bufs: VecDeque<HostBuf>,
    rx_bufs: VecDeque<HostBuf>,
    /// Values the host set: iovars by name, plain ioctls by their GET number.
    vars: HashMap<String, Vec<u8>>,
    ioctls: HashMap<u32, Vec<u8>>,
    /// Answer to the `ver` iovar.
    pub version: String,
}

/// The chip's RAM as the firmware sees it (addresses are backplane ones).
pub struct Tcm<'a> {
    pub ram: &'a mut [u8],
    pub base: u32,
}

impl Tcm<'_> {
    fn off(&self, addr: u32, n: usize) -> Option<usize> {
        let o = addr.checked_sub(self.base)? as usize;
        (o + n <= self.ram.len()).then_some(o)
    }
    pub fn r16(&self, addr: u32) -> u16 {
        self.off(addr, 2).map_or(0, |o| u16::from_le_bytes([self.ram[o], self.ram[o + 1]]))
    }
    pub fn w16(&mut self, addr: u32, v: u16) {
        if let Some(o) = self.off(addr, 2) {
            self.ram[o..o + 2].copy_from_slice(&v.to_le_bytes());
        }
    }
    pub fn r32(&self, addr: u32) -> u32 {
        self.off(addr, 4).map_or(0, |o| u32::from_le_bytes(self.ram[o..o + 4].try_into().unwrap()))
    }
    pub fn w32(&mut self, addr: u32, v: u32) {
        if let Some(o) = self.off(addr, 4) {
            self.ram[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }
    }
}

fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn le64(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}

impl Firmware {
    pub fn new(layout: Layout) -> Firmware {
        Firmware {
            layout,
            ioctl_bufs: VecDeque::new(),
            event_bufs: VecDeque::new(),
            rx_bufs: VecDeque::new(),
            // Until the host sets the console's own address: Nintendo's OUI.
            vars: HashMap::from([("cur_etheraddr".to_string(), vec![0x98, 0xb6, 0xe9, 0x00, 0x00, 0x01])]),
            ioctls: HashMap::new(),
            version: FW_VERSION.to_string(),
        }
    }

    /// (host base, max items, item size) of ring `id`.
    fn ring(&self, tcm: &Tcm, id: u32) -> (u64, u32, u32) {
        let m = self.layout.ringmem + id * RING_MEM_SIZE;
        let base = tcm.r32(m + 8) as u64 | (tcm.r32(m + 12) as u64) << 32;
        (base, tcm.r16(m + 4) as u32, tcm.r16(m + 6) as u32)
    }

    /// The host rang the doorbell: consume its submission rings. Returns
    /// whether anything was posted to the host.
    pub fn doorbell(&mut self, tcm: &mut Tcm, ctx: &mut Ctx) -> bool {
        let mut posted = false;
        for id in [CTRL_SUBMIT, RXPOST_SUBMIT] {
            let (base, max, size) = self.ring(tcm, id);
            if base == 0 || max == 0 || size == 0 {
                continue;
            }
            let (wa, ra) = (self.layout.h2d_w + 4 * id, self.layout.h2d_r + 4 * id);
            let w = tcm.r16(wa) as u32 % max;
            let mut r = tcm.r16(ra) as u32 % max;
            while r != w {
                let mut item = vec![0u8; size.max(32) as usize];
                ctx.dma_read(base + (r * size) as u64, &mut item[..size as usize]);
                posted |= self.message(tcm, ctx, &item);
                r = (r + 1) % max;
            }
            tcm.w16(ra, r as u16);
        }
        posted
    }

    fn message(&mut self, tcm: &mut Tcm, ctx: &mut Ctx, m: &[u8]) -> bool {
        let (ty, ifidx, req_id) = (m[0], m[1], le32(m, 4));
        match ty {
            IOCTLRESP_BUF_POST | EVENT_BUF_POST => {
                let buf = (req_id, le64(m, 16), le16(m, 8) as usize);
                if ty == IOCTLRESP_BUF_POST {
                    self.ioctl_bufs.push_back(buf);
                } else {
                    self.event_bufs.push_back(buf);
                }
                false
            }
            RXBUF_POST => {
                self.rx_bufs.push_back((req_id, le64(m, 24), le16(m, 10) as usize));
                false
            }
            IOCTLPTR_REQ => {
                let (cmd, trans_id, in_len, out_len) = (le32(m, 8), le16(m, 12), le16(m, 14), le16(m, 16));
                let mut input = vec![0u8; in_len as usize];
                ctx.dma_read(le64(m, 24), &mut input);
                let (status, mut data) = self.ioctl(cmd, &input);
                data.truncate(out_len as usize);
                let mut ack = [0u8; 24];
                ack[0] = IOCTLPTR_REQ_ACK;
                ack[1] = ifidx;
                ack[4..8].copy_from_slice(&req_id.to_le_bytes());
                ack[12..16].copy_from_slice(&cmd.to_le_bytes());
                self.post(tcm, ctx, CTRL_COMPLETE, &ack);
                let Some((buf_id, addr, len)) = self.ioctl_bufs.pop_front() else {
                    crate::warn!("BCM4356: no ioctl response buffer for cmd {}", cmd);
                    return true;
                };
                data.truncate(len);
                ctx.dma_write(addr, &data);
                let mut c = [0u8; 24];
                c[0] = IOCTL_CMPLT;
                c[1] = ifidx;
                c[4..8].copy_from_slice(&buf_id.to_le_bytes());
                c[8..10].copy_from_slice(&(status as u16).to_le_bytes());
                c[12..14].copy_from_slice(&(data.len() as u16).to_le_bytes());
                c[14..16].copy_from_slice(&trans_id.to_le_bytes());
                c[16..20].copy_from_slice(&cmd.to_le_bytes());
                self.post(tcm, ctx, CTRL_COMPLETE, &c);
                true
            }
            FLOW_RING_CREATE | FLOW_RING_DELETE => {
                let flow = if ty == FLOW_RING_CREATE { le16(m, 22) } else { le16(m, 8) };
                let mut c = [0u8; 24];
                c[0] = if ty == FLOW_RING_CREATE { FLOW_RING_CREATE_CMPLT } else { FLOW_RING_DELETE_CMPLT };
                c[1] = ifidx;
                c[4..8].copy_from_slice(&req_id.to_le_bytes());
                c[10..12].copy_from_slice(&flow.to_le_bytes());
                self.post(tcm, ctx, CTRL_COMPLETE, &c);
                true
            }
            _ => {
                crate::warn!("BCM4356: unhandled message type {:#x}", ty);
                false
            }
        }
    }

    /// Append `item` to device-to-host ring `id`.
    fn post(&mut self, tcm: &mut Tcm, ctx: &mut Ctx, id: u32, item: &[u8]) {
        let (base, max, size) = self.ring(tcm, id);
        if base == 0 || max == 0 {
            return;
        }
        let wa = self.layout.d2h_w + 4 * (id - FIRST_D2H_RING);
        let w = tcm.r16(wa) as u32 % max;
        let mut buf = vec![0u8; size as usize];
        let n = item.len().min(buf.len());
        buf[..n].copy_from_slice(&item[..n]);
        ctx.dma_write(base + (w * size) as u64, &buf);
        tcm.w16(wa, ((w + 1) % max) as u16);
    }

    /// Answer a wl ioctl: (status, output data).
    fn ioctl(&mut self, cmd: u32, input: &[u8]) -> (i16, Vec<u8>) {
        let end = input.iter().position(|&b| b == 0).unwrap_or(input.len());
        let name = if cmd == WLC_GET_VAR || cmd == WLC_SET_VAR {
            String::from_utf8_lossy(&input[..end]).into_owned()
        } else {
            String::new()
        };
        crate::info!("BCM4356: ioctl {} {} ({} bytes in)", cmd, name, input.len());
        let mut out = vec![0u8; input.len().max(4)];
        match (cmd, name.as_str()) {
            (WLC_SET_VAR, _) => {
                if name == "event_msgs" {
                    let mask = input.get(end + 1..).unwrap_or(&[]);
                    let on: Vec<usize> = (0..mask.len() * 8).filter(|&e| mask[e / 8] >> (e % 8) & 1 != 0).collect();
                    crate::info!("BCM4356: host wants events {:?} ({} event buffers posted)", on, self.event_bufs.len());
                }
                self.vars.insert(name, input.get(end + 1..).unwrap_or(&[]).to_vec());
            }
            (WLC_GET_VAR, _) if self.vars.contains_key(&name) => {
                let v = &self.vars[&name];
                out.iter_mut().for_each(|b| *b = 0);
                let n = v.len().min(out.len());
                out[..n].copy_from_slice(&v[..n]);
            }
            // Odd ioctls above WLC_GET_VERSION set what the one below gets.
            (c, _) if c > WLC_GET_VERSION && c % 2 == 0 && c < WLC_GET_VAR && !input.is_empty() => {
                self.ioctls.insert(c - 1, input.to_vec());
            }
            (c, _) if self.ioctls.contains_key(&c) => {
                let v = &self.ioctls[&c];
                let n = v.len().min(out.len());
                out[..n].copy_from_slice(&v[..n]);
            }
            (WLC_GET_VERSION, _) => out[..4].copy_from_slice(&IOCTL_VERSION.to_le_bytes()),
            (WLC_GET_REVINFO, _) => {
                // wlc_rev_info_t: vendor, device, radiorev, chiprev, corerev,
                // boardid, boardvendor, boardrev, driverrev, ucoderev, bus,
                // chipnum, ...
                let words = [0x14e4, 0x43ec, 0, 2, 0x2a, 0, 0x14e4, 0x1100, 0, 0, 2, 0x4356];
                out = words.iter().flat_map(|w: &u32| w.to_le_bytes()).collect();
            }
            (WLC_GET_VAR, "ver") => out = self.version.as_bytes().to_vec(),
            (WLC_GET_VAR, "country") => {
                // wl_country_t: abbrev[4], rev, ccode[4].
                out = b"US\0\0\0\0\0\0US\0\0".to_vec();
            }
            (WLC_GET_VAR, _) => out.iter_mut().for_each(|b| *b = 0),
            _ => {}
        }
        (0, out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_comes_from_the_image_trailer() {
        let mut image = vec![0u8; 64];
        image.extend_from_slice(b"4356a3-roml/pcie-ag-msgbuf Version: 7.35.252.108 (c216b7c) CRC: 1be69227 Date: Sun 2021-08-29 19:24:39 PDT Ucode Ver: 1020.228 FWID 01-65333037\0");
        assert_eq!(version_from_image(&image).unwrap(), FW_VERSION);
        assert_eq!(version_from_image(&[0; 16]), None);
    }
}
