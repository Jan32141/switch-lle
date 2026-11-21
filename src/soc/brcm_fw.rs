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
//!
//! Events (WL_EVENT messages into posted event buffers): an Ethernet frame
//! with Broadcom's event header and a big-endian wl_event_msg. A scan
//! (the `escan` iovar) finds one open network, SSID "switch-lle" on
//! channel 6, then reports the scan complete (layouts as in Linux's
//! brcmfmac: brcmf_event, brcmf_escan_result_le, brcmf_bss_info_le).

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
const WL_EVENT: u8 = 0xe;
const TX_POST: u8 = 0xf;
const TX_STATUS: u8 = 0x10;
const RX_CMPLT: u8 = 0x12;

// Events and their status values.
const WLC_E_SET_SSID: u32 = 0;
const WLC_E_JOIN: u32 = 1;
const WLC_E_AUTH: u32 = 3;
const WLC_E_ASSOC: u32 = 7;
const WLC_E_LINK: u32 = 16;
/// The association request / response information elements, which a
/// driver may wait for before it reports the connection.
const WLC_E_ASSOC_REQ_IE: u32 = 87;
const WLC_E_ASSOC_RESP_IE: u32 = 88;
const WLC_E_IF: u32 = 54;
const WLC_E_ESCAN_RESULT: u32 = 69;
const WLC_E_STATUS_SUCCESS: u32 = 0;
const WLC_E_STATUS_PARTIAL: u32 = 8;
/// wl_event_msg flags: the link is up (vs. down) for WLC_E_LINK.
const WLC_EVENT_MSG_LINK: u16 = 0x01;

/// The network a scan finds.
/// Set when the ioctl named by SL_TRACE_AFTER_IOCTL arrives (debugging).
pub static TRACE_REQUESTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub const FAKE_SSID: &[u8] = b"switch-lle";
const FAKE_BSSID: [u8; 6] = [0x00, 0x13, 0x37, 0x53, 0x4c, 0x01];
const FAKE_CHANNEL: u8 = 6;

const CTRL_SUBMIT: u32 = 0;
const RXPOST_SUBMIT: u32 = 1;
const CTRL_COMPLETE: u32 = 2;
const TX_COMPLETE: u32 = 3;
const RX_COMPLETE: u32 = 4;
const FIRST_D2H_RING: u32 = 2;
/// Transmit flow rings the console creates are host-to-device rings with
/// ids at or above this; the controller drains them for tx frames.
const FIRST_FLOW_RING: u32 = 5;
const MAX_RING_ID: u32 = 64;
const RING_MEM_SIZE: u32 = 16;

// wl ioctls.
const WLC_GET_VERSION: u32 = 1;
const WLC_UP: u32 = 2;
const WLC_SET_SSID: u32 = 26;
const WLC_DISASSOC: u32 = 52;
const WLC_GET_REVINFO: u32 = 98;
const WLC_GET_RATE: u32 = 12;
const WLC_GET_BSSID: u32 = 23;
const WLC_GET_SSID: u32 = 25;
const WLC_GET_CHANNEL: u32 = 29;
const WLC_GET_RSSI: u32 = 127;
const WLC_GET_PHY_NOISE: u32 = 135;
const WLC_GET_BSS_INFO: u32 = 136;
const WLC_GET_BANDLIST: u32 = 140;
const WLC_GET_VALID_CHANNELS: u32 = 217;
const WLC_GET_VAR: u32 = 262;
const WLC_SET_VAR: u32 = 263;
/// WLC_IOCTL_VERSION of 7.x firmware.
const IOCTL_VERSION: u32 = 2;

/// The channels the (US-region) radio may use: 2.4 GHz 1-11 and the
/// non-DFS 5 GHz ones. The driver only joins a BSS on one of these.
const CHANNELS_2G: [u32; 11] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const CHANNELS_5G: [u32; 9] = [36, 40, 44, 48, 149, 153, 157, 161, 165];
/// d11ac chanspec (ioctl version 2): band 2G = 0, 5G = 0xc000; 20 MHz = 0x1000.
const CHANSPEC_BW_20: u32 = 0x1000;
const CHANSPEC_BAND_5G: u32 = 0xc000;
const WLC_BAND_5G: u32 = 1;
const WLC_BAND_2G: u32 = 2;

/// A wl_uint32_list_t: count, then the elements.
fn u32_list(items: impl Iterator<Item = u32>) -> Vec<u8> {
    let items: Vec<u32> = items.collect();
    let mut out = (items.len() as u32).to_le_bytes().to_vec();
    items.iter().for_each(|v| out.extend_from_slice(&v.to_le_bytes()));
    out
}

fn channel_list() -> Vec<u8> {
    u32_list(CHANNELS_2G.iter().chain(&CHANNELS_5G).copied())
}

fn chanspec_list() -> Vec<u8> {
    let g = CHANNELS_2G.iter().map(|&c| c | CHANSPEC_BW_20);
    let a = CHANNELS_5G.iter().map(|&c| c | CHANSPEC_BW_20 | CHANSPEC_BAND_5G);
    u32_list(g.chain(a))
}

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
    /// Events to deliver once event buffers allow: (type, status, data).
    /// Queued events: (type, status, flags, payload).
    pending_events: VecDeque<(u32, u32, u16, Vec<u8>)>,
    /// The chip's MAC address (for event frames).
    mac: [u8; 6],
    /// The router and NAT behind the fake access point.
    net: super::wifi_net::Net,
    /// Frames for the console waiting for a posted rx buffer.
    rx_pending: VecDeque<Vec<u8>>,
    /// Joined to the fake access point.
    associated: bool,
    /// Transmit flow rings the host created: id -> (base, items, item size).
    flow_rings: HashMap<u32, (u64, u32, u32)>,
    /// A join in progress: when (emulated µs) it completes; 0 until the
    /// ioctl that asked for it has been answered.
    join_at: Option<u64>,
}

/// How long a join takes (emulated µs): the events come after the ioctl
/// that asked for it, as from a real radio.
const JOIN_TIME_US: u64 = 30_000;

/// Frames held for the console at most (older ones are dropped).
const MAX_RX_PENDING: usize = 4096;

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
            pending_events: VecDeque::new(),
            mac: [0x98, 0xb6, 0xe9, 0x00, 0x00, 0x01],
            version: FW_VERSION.to_string(),
            net: super::wifi_net::Net::new(),
            rx_pending: VecDeque::new(),
            associated: false,
            join_at: None,
            flow_rings: HashMap::new(),
        }
    }

    /// (host base, max items, item size) of ring `id`.
    fn ring(&self, tcm: &Tcm, id: u32) -> (u64, u32, u32) {
        // Flow rings are described by their create request, not ringmem.
        if id >= FIRST_FLOW_RING {
            return self.flow_rings.get(&id).copied().unwrap_or((0, 0, 0));
        }
        let m = self.layout.ringmem + id * RING_MEM_SIZE;
        let base = tcm.r32(m + 8) as u64 | (tcm.r32(m + 12) as u64) << 32;
        (base, tcm.r16(m + 4) as u32, tcm.r16(m + 6) as u32)
    }

    /// The host rang the doorbell: consume its submission rings. Returns
    /// whether anything was posted to the host.
    pub fn doorbell(&mut self, tcm: &mut Tcm, ctx: &mut Ctx) -> bool {
        let mut posted = false;
        // The two common submit rings, then any transmit flow rings.
        let flow = FIRST_FLOW_RING..MAX_RING_ID;
        for id in [CTRL_SUBMIT, RXPOST_SUBMIT].into_iter().chain(flow) {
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
                posted |= self.message(tcm, ctx, &item, id);
                r = (r + 1) % max;
            }
            tcm.w16(ra, r as u16);
        }
        posted
    }

    fn message(&mut self, tcm: &mut Tcm, ctx: &mut Ctx, m: &[u8], ring: u32) -> bool {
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
                if std::env::var_os("SL_WIFI_LOG").is_some() && self.rx_bufs.is_empty() {
                    crate::info!("BCM4356: rx buffer posted: metadata {} bytes, data {} bytes", le16(m, 8), le16(m, 10));
                }
                self.rx_bufs.push_back((req_id, le64(m, 24), le16(m, 10) as usize));
                self.flush_rx(tcm, ctx)
            }
            TX_POST => {
                // A transmit frame: host_txbuf_post carries the Ethernet
                // header itself (at 8); the rest is in the data buffer.
                let (data_addr, data_len) = (le64(m, 32), le16(m, 42) as usize);
                let mut frame = m[8..22].to_vec();
                let mut data = vec![0u8; data_len];
                ctx.dma_read(data_addr, &mut data);
                frame.extend_from_slice(&data);
                if std::env::var_os("SL_WIFI_LOG").is_some() {
                    crate::info!("BCM4356: tx {} bytes {:02x?}", frame.len(), &frame[..frame.len().min(42)]);
                }
                // Tx status back to the console (flow ring id in req_id).
                let mut s = [0u8; 24];
                s[0] = TX_STATUS;
                s[1] = ifidx;
                s[4..8].copy_from_slice(&req_id.to_le_bytes());
                // Completion header: status 0, then the flow ring.
                s[10..12].copy_from_slice(&(ring as u16).to_le_bytes());
                self.post(tcm, ctx, TX_COMPLETE, &s);
                // Answer the frame (ARP, DHCP, ...) and hand replies back.
                for reply in self.net.handle_frame(&frame) {
                    self.queue_rx(reply);
                }
                self.flush_rx(tcm, ctx);
                true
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
                if self.join_at == Some(0) {
                    self.join_at = Some(ctx.clock.us() + JOIN_TIME_US);
                }
                self.deliver_events(tcm, ctx);
                true
            }
            FLOW_RING_CREATE | FLOW_RING_DELETE => {
                let flow = if ty == FLOW_RING_CREATE { le16(m, 22) } else { le16(m, 8) };
                if ty == FLOW_RING_CREATE {
                    // tx_flowring_create_request: max items at 28, item
                    // size at 30, ring address at 32.
                    self.flow_rings.insert(flow as u32, (le64(m, 32), le16(m, 28) as u32, le16(m, 30) as u32));
                } else {
                    self.flow_rings.remove(&(flow as u32));
                }
                crate::info!("BCM4356: flow ring {} {}", flow, if ty == FLOW_RING_CREATE { "created" } else { "deleted" });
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

    /// The results of an escan: one partial result with the fake network,
    /// then completion. `params` is the host's escan parameters (version
    /// u32, action u16, sync id u16, ...).
    fn queue_escan(&mut self, params: &[u8]) {
        let sync_id = params.get(6..8).map_or(0, |b| u16::from_le_bytes([b[0], b[1]]));
        let bss = bss_info();
        // brcmf_escan_result_le: buflen, version, sync id, bss count.
        let mut result = Vec::new();
        result.extend_from_slice(&((12 + bss.len()) as u32).to_le_bytes());
        result.extend_from_slice(&109u32.to_le_bytes());
        result.extend_from_slice(&sync_id.to_le_bytes());
        result.extend_from_slice(&1u16.to_le_bytes());
        result.extend_from_slice(&bss);
        self.pending_events.push_back((WLC_E_ESCAN_RESULT, WLC_E_STATUS_PARTIAL, 0, result));
        let mut done = Vec::new();
        done.extend_from_slice(&12u32.to_le_bytes());
        done.extend_from_slice(&109u32.to_le_bytes());
        done.extend_from_slice(&sync_id.to_le_bytes());
        done.extend_from_slice(&0u16.to_le_bytes());
        self.pending_events.push_back((WLC_E_ESCAN_RESULT, WLC_E_STATUS_SUCCESS, 0, done));
    }
}

/// The fake access point as a wl_bss_info (version 109) with its
/// information elements.
fn bss_info() -> Vec<u8> {
    {
        // brcmf_bss_info_le (128 bytes) and its information elements, as a
        // complete 802.11n open AP broadcasts them (so the console's
        // connection manager accepts it for an 11n association).
        let mut ies = vec![0u8, FAKE_SSID.len() as u8];
        ies.extend_from_slice(FAKE_SSID);
        // Supported rates (basic 1/2/5.5/11, then 6/9/12/18 Mbps).
        ies.extend_from_slice(&[1, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24]);
        ies.extend_from_slice(&[3, 1, FAKE_CHANNEL]); // DS parameter set
        // Extended supported rates (24/36/48/54 Mbps).
        ies.extend_from_slice(&[50, 4, 0x30, 0x48, 0x60, 0x6c]);
        // HT Capabilities (IE 45, 26 bytes): 20 MHz, SGI, default MCS 0-15.
        ies.extend_from_slice(&[
            45, 26, 0x2c, 0x01, 0x1b, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ]);
        // HT Operation (IE 61, 22 bytes): primary channel, 20 MHz.
        ies.extend_from_slice(&[61, 22, FAKE_CHANNEL]);
        ies.extend_from_slice(&[0u8; 21]);
        // WMM/WME Parameter Element (vendor-specific, Microsoft OUI).
        ies.extend_from_slice(&[
            221, 24, 0x00, 0x50, 0xf2, 0x02, 0x01, 0x01, 0x80, 0x00, 0x03, 0xa4, 0x00, 0x00, 0x27,
            0xa4, 0x00, 0x00, 0x42, 0x43, 0x5e, 0x00, 0x62, 0x32, 0x2f, 0x00,
        ]);
        let mut bss = vec![0u8; 128];
        bss[0..4].copy_from_slice(&109u32.to_le_bytes()); // version
        bss[4..8].copy_from_slice(&((128 + ies.len()) as u32).to_le_bytes());
        bss[8..14].copy_from_slice(&FAKE_BSSID);
        bss[14..16].copy_from_slice(&100u16.to_le_bytes()); // beacon period
        bss[16..18].copy_from_slice(&0x0401u16.to_le_bytes()); // ESS, short slot
        bss[18] = FAKE_SSID.len() as u8;
        bss[19..19 + FAKE_SSID.len()].copy_from_slice(FAKE_SSID);
        bss[52..56].copy_from_slice(&8u32.to_le_bytes());
        bss[56..64].copy_from_slice(&[0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24]);
        bss[72..74].copy_from_slice(&(0x1000 | FAKE_CHANNEL as u16).to_le_bytes()); // chanspec: 2.4 GHz, 20 MHz
        bss[76] = 1; // DTIM period
        bss[78..80].copy_from_slice(&(-45i16).to_le_bytes()); // RSSI
        bss[80] = -92i8 as u8; // noise
        bss[88] = FAKE_CHANNEL;
        bss[116..118].copy_from_slice(&128u16.to_le_bytes()); // ie offset
        bss[120..124].copy_from_slice(&(ies.len() as u32).to_le_bytes());
        bss[124..126].copy_from_slice(&40i16.to_le_bytes()); // SNR
        bss.extend_from_slice(&ies);
        bss
    }
}

impl Firmware {

    /// Hand queued events to the host, one per posted event buffer.
    fn deliver_events(&mut self, tcm: &mut Tcm, ctx: &mut Ctx) {
        while !self.pending_events.is_empty() {
            let Some((buf_id, addr, len)) = self.event_bufs.pop_front() else { return };
            let (ty, status, flags, data) = self.pending_events.pop_front().unwrap();
            // Ethernet header (to us, from us, Broadcom's ethertype),
            // bcmeth header, then wl_event_msg (big endian) and the data.
            let mut f = Vec::new();
            f.extend_from_slice(&self.mac);
            f.extend_from_slice(&self.mac);
            f.extend_from_slice(&0x886cu16.to_be_bytes());
            let msg_len = 10 + 48 + data.len();
            f.extend_from_slice(&0x8001u16.to_be_bytes()); // subtype
            f.extend_from_slice(&(msg_len as u16).to_be_bytes());
            f.push(0); // version
            f.extend_from_slice(&[0x00, 0x10, 0x18]); // Broadcom OUI
            f.extend_from_slice(&1u16.to_be_bytes()); // user subtype: event
            f.extend_from_slice(&2u16.to_be_bytes()); // event message version
            f.extend_from_slice(&flags.to_be_bytes()); // flags
            f.extend_from_slice(&ty.to_be_bytes());
            f.extend_from_slice(&status.to_be_bytes());
            f.extend_from_slice(&0u32.to_be_bytes()); // reason
            f.extend_from_slice(&0u32.to_be_bytes()); // auth type
            f.extend_from_slice(&(data.len() as u32).to_be_bytes());
            let from_ap = matches!(ty, WLC_E_ESCAN_RESULT | WLC_E_SET_SSID | WLC_E_JOIN | WLC_E_AUTH | WLC_E_ASSOC | WLC_E_LINK | WLC_E_ASSOC_REQ_IE | WLC_E_ASSOC_RESP_IE);
            f.extend_from_slice(if from_ap { &FAKE_BSSID } else { &self.mac });
            let mut ifname = [0u8; 16];
            ifname[..4].copy_from_slice(b"wlan");
            f.extend_from_slice(&ifname);
            f.push(0); // ifidx
            f.push(0); // bsscfgidx
            f.extend_from_slice(&data);
            if f.len() > len {
                crate::warn!("BCM4356: event {} ({} bytes) does not fit a {}-byte buffer", ty, f.len(), len);
                f.truncate(len);
            }
            ctx.dma_write(addr, &f);
            let mut c = [0u8; 24];
            c[0] = WL_EVENT;
            c[4..8].copy_from_slice(&buf_id.to_le_bytes());
            c[12..14].copy_from_slice(&(f.len() as u16).to_le_bytes());
            self.post(tcm, ctx, CTRL_COMPLETE, &c);
            crate::info!("BCM4356: event {} status {} ({} bytes)", ty, status, data.len());
        }
    }

    /// Hand the console what the network sent since the last call.
    /// Returns whether anything was posted.
    pub fn poll(&mut self, tcm: &mut Tcm, ctx: &mut Ctx) -> bool {
        let mut posted = false;
        if self.join_at.is_some_and(|t| t != 0 && ctx.clock.us() >= t) {
            self.join_done();
        }
        if !self.pending_events.is_empty() && !self.event_bufs.is_empty() {
            self.deliver_events(tcm, ctx);
            posted = true;
        }
        for f in self.net.poll() {
            self.queue_rx(f);
        }
        self.flush_rx(tcm, ctx) | posted
    }

    fn queue_rx(&mut self, frame: Vec<u8>) {
        if self.rx_pending.len() >= MAX_RX_PENDING {
            self.rx_pending.pop_front();
        }
        self.rx_pending.push_back(frame);
    }

    /// Deliver queued frames while the console has rx buffers posted.
    fn flush_rx(&mut self, tcm: &mut Tcm, ctx: &mut Ctx) -> bool {
        let mut posted = false;
        while !self.rx_pending.is_empty() && !self.rx_bufs.is_empty() {
            let f = self.rx_pending.pop_front().unwrap();
            self.deliver_rx(tcm, ctx, &f);
            posted = true;
        }
        posted
    }

    /// Deliver a received Ethernet frame into a posted rx buffer and
    /// complete it on the rx ring.
    fn deliver_rx(&mut self, tcm: &mut Tcm, ctx: &mut Ctx, frame: &[u8]) {
        let Some((buf_id, addr, len)) = self.rx_bufs.pop_front() else { return };
        let n = frame.len().min(len);
        if n < frame.len() {
            crate::warn!("BCM4356: a {}-byte frame does not fit a {}-byte rx buffer", frame.len(), len);
        }
        ctx.dma_write(addr, &frame[..n]);
        let mut c = [0u8; 32];
        c[0] = RX_CMPLT;
        c[4..8].copy_from_slice(&buf_id.to_le_bytes());
        // host_rxbuf_cmpl: completion header (status, flow ring), then
        // metadata length, data length, data offset, flags (0 = 802.3).
        c[14..16].copy_from_slice(&(n as u16).to_le_bytes());
        self.post(tcm, ctx, RX_COMPLETE, &c);
        if std::env::var_os("SL_WIFI_LOG").is_some() {
            crate::info!("BCM4356: rx {} bytes delivered", n);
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
    /// Join the one fake open network: the events a Broadcom driver sees
    /// on a successful association, ending with the link coming up.
    fn associate(&mut self) {
        crate::info!("BCM4356: associating with {}", String::from_utf8_lossy(FAKE_SSID));
        self.join_at = Some(0);
    }

    /// The join completes: the events a Broadcom radio sends for a
    /// successful open association.
    fn join_done(&mut self) {
        self.join_at = None;
        self.associated = true;
        let e = WLC_E_STATUS_SUCCESS;
        // The order the console's driver acts on (it ignored the link
        // coming up with JOIN missing or SET_SSID after ASSOC).
        // SL_WIFI_JOIN_EVENTS="1,3,0,7,87,88,16" picks another order or
        // set (to try what a driver waits for): numbers are WLC_E_*
        // events, 16 is sent with the link-up flag, 46 as the supplicant
        // reporting the port keyed.
        let default = if crate::log::flag("SL_WIFI_ASSOC_IES", true) { "1,3,0,7,87,88,16" } else { "1,3,0,7,16" };
        let order = std::env::var("SL_WIFI_JOIN_EVENTS").unwrap_or_else(|_| default.into());
        let rates: [u8; 16] = [1, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24, 50, 4, 0x30, 0x48, 0x60, 0x6c];
        for ev in order.split(',').filter_map(|v| v.trim().parse::<u32>().ok()) {
            let event = match ev {
                WLC_E_SET_SSID => (ev, e, 0, FAKE_SSID.to_vec()),
                WLC_E_LINK => (ev, e, WLC_EVENT_MSG_LINK, Vec::new()),
                WLC_E_ASSOC_REQ_IE => {
                    // What we asked for (SSID, rates).
                    let mut req = vec![0u8, FAKE_SSID.len() as u8];
                    req.extend_from_slice(FAKE_SSID);
                    req.extend_from_slice(&rates);
                    (ev, e, 0, req)
                }
                // What the AP granted.
                WLC_E_ASSOC_RESP_IE => (ev, e, 0, rates.to_vec()),
                // WLC_E_PSK_SUP: supplicant state 6 (keyed), reason 0.
                46 => (ev, 6, 0, Vec::new()),
                _ => (ev, e, 0, Vec::new()),
            };
            self.pending_events.push_back(event);
        }
    }

    /// While joined: what the driver reads back about the link.
    fn link_state(&self, cmd: u32, name: &str) -> Option<Vec<u8>> {
        if !self.associated {
            return None;
        }
        let chanspec = CHANSPEC_BW_20 | FAKE_CHANNEL as u32;
        Some(match (cmd, name) {
            (WLC_GET_VAR, "chanspec") => chanspec.to_le_bytes().to_vec(),
            (WLC_GET_BSSID, _) => FAKE_BSSID.to_vec(),
            (WLC_GET_SSID, _) => {
                // wlc_ssid_t: length, then 32 bytes.
                let mut v = (FAKE_SSID.len() as u32).to_le_bytes().to_vec();
                v.extend_from_slice(FAKE_SSID);
                v.resize(36, 0);
                v
            }
            (WLC_GET_CHANNEL, _) => {
                // channel_info_t: hw, target, scan channel.
                let c = FAKE_CHANNEL as u32;
                [c, c, 0].iter().flat_map(|v| v.to_le_bytes()).collect()
            }
            (WLC_GET_RSSI, _) => (-45i32).to_le_bytes().to_vec(),
            (WLC_GET_PHY_NOISE, _) => (-92i32).to_le_bytes().to_vec(),
            (WLC_GET_RATE, _) => 130u32.to_le_bytes().to_vec(), // 65 Mbps in 500 kbps units
            (WLC_GET_BSS_INFO, _) => {
                let bss = bss_info();
                let mut v = ((4 + bss.len()) as u32).to_le_bytes().to_vec();
                v.extend_from_slice(&bss);
                v
            }
            _ => return None,
        })
    }

    fn ioctl(&mut self, cmd: u32, input: &[u8]) -> (i16, Vec<u8>) {
        if std::env::var("SL_TRACE_AFTER_IOCTL").is_ok_and(|v| v.parse() == Ok(cmd)) {
            TRACE_REQUESTED.store(true, std::sync::atomic::Ordering::Relaxed);
        }
        let end = input.iter().position(|&b| b == 0).unwrap_or(input.len());
        let name = if cmd == WLC_GET_VAR || cmd == WLC_SET_VAR {
            String::from_utf8_lossy(&input[..end]).into_owned()
        } else {
            String::new()
        };
        crate::info!("BCM4356: ioctl {} {} ({} bytes in)", cmd, name, input.len());
        if std::env::var_os("SL_WIFI_LOG").is_some() {
            // The bytes after the iovar name (or the whole plain ioctl).
            let data = if cmd == WLC_GET_VAR || cmd == WLC_SET_VAR { input.get(end + 1..).unwrap_or(&[]) } else { input };
            let n = if name == "join" { 128 } else { 48 };
            crate::info!("BCM4356:   in {:02x?}", &data[..data.len().min(n)]);
        }
        let mut out = vec![0u8; input.len().max(4)];
        // Radio capabilities: without them the driver sees no usable channel
        // and never joins the network it scanned.
        let caps = match (cmd, name.as_str()) {
            (WLC_GET_VALID_CHANNELS, _) => Some(channel_list()),
            (WLC_GET_BANDLIST, _) => Some(u32_list([WLC_BAND_5G, WLC_BAND_2G].into_iter())),
            (WLC_GET_VAR, "chanspecs") => Some(chanspec_list()),
            (WLC_GET_VAR, "nmode") => Some(1u32.to_le_bytes().to_vec()),
            _ => None,
        };
        let caps = caps.or_else(|| self.link_state(cmd, &name));
        if let Some(v) = caps {
            let n = v.len().min(out.len());
            out[..n].copy_from_slice(&v[..n]);
            return (0, out);
        }
        match (cmd, name.as_str()) {
            (WLC_SET_VAR, _) => {
                if name == "escan" {
                    let params = input.get(end + 1..).unwrap_or(&[]).to_vec();
                    self.queue_escan(&params);
                }
                if name == "join" {
                    self.associate();
                }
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
            (WLC_SET_SSID, _) => self.associate(),
            (WLC_DISASSOC, _) => {
                self.associated = false;
                self.join_at = None;
                // Link down: the interface is no longer connected.
                self.pending_events.push_back((WLC_E_LINK, WLC_E_STATUS_SUCCESS, 0, Vec::new()));
            }
            (WLC_UP, _) => {
                // The firmware announces the primary interface; wlan's
                // driver turns that into CTRL-EVENT-INTERFACE-UP and only
                // then finishes bringing the interface up. Data:
                // wl_event_data_if (ifidx, opcode 1 = add, reserved,
                // bssidx, role).
                self.pending_events.push_back((WLC_E_IF, WLC_E_STATUS_SUCCESS, 0, vec![0, 1, 0, 0, 0]));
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
    fn escan_finds_the_fake_network_then_completes() {
        let mut fw = Firmware::new(Layout { ringmem: 0, h2d_w: 0, h2d_r: 0, d2h_w: 0, d2h_r: 0 });
        // escan iovar: name, then version 1, action 1 (start), sync id 0x1234.
        let mut input = b"escan\0".to_vec();
        input.extend_from_slice(&1u32.to_le_bytes());
        input.extend_from_slice(&1u16.to_le_bytes());
        input.extend_from_slice(&0x1234u16.to_le_bytes());
        fw.ioctl(WLC_SET_VAR, &input);
        let events: Vec<_> = fw.pending_events.iter().cloned().collect();
        assert_eq!(events.len(), 2);
        let (ty, status, _flags, data) = &events[0];
        assert_eq!((*ty, *status), (WLC_E_ESCAN_RESULT, WLC_E_STATUS_PARTIAL));
        assert_eq!(u16::from_le_bytes([data[8], data[9]]), 0x1234); // sync id
        assert_eq!(u16::from_le_bytes([data[10], data[11]]), 1); // one BSS
        let bss = &data[12..];
        assert_eq!(bss[18] as usize, FAKE_SSID.len());
        assert_eq!(&bss[19..19 + FAKE_SSID.len()], FAKE_SSID);
        assert_eq!(u32::from_le_bytes(bss[4..8].try_into().unwrap()) as usize, bss.len());
        assert_eq!((events[1].0, events[1].1), (WLC_E_ESCAN_RESULT, WLC_E_STATUS_SUCCESS));
    }

    #[test]
    fn set_ssid_brings_the_link_up() {
        let mut fw = Firmware::new(Layout { ringmem: 0, h2d_w: 0, h2d_r: 0, d2h_w: 0, d2h_r: 0 });
        fw.ioctl(WLC_SET_SSID, b"switch-lle");
        // Nothing until the join completes (after the ioctl's answer).
        assert!(fw.pending_events.is_empty());
        fw.join_done();
        let events: Vec<_> = fw.pending_events.iter().cloned().collect();
        // WLC_E_LINK with the link-up flag set.
        let (_, status, flags, _) = events.iter().find(|e| e.0 == WLC_E_LINK).unwrap();
        assert_eq!(*status, WLC_E_STATUS_SUCCESS);
        assert_ne!(*flags & WLC_EVENT_MSG_LINK, 0);
        // WLC_E_SET_SSID (success) is among them.
        assert!(events.iter().any(|(t, s, ..)| *t == WLC_E_SET_SSID && *s == WLC_E_STATUS_SUCCESS));
    }

    #[test]
    fn the_radio_reports_usable_channels() {
        let mut fw = Firmware::new(Layout { ringmem: 0, h2d_w: 0, h2d_r: 0, d2h_w: 0, d2h_r: 0 });
        let (st, out) = fw.ioctl(WLC_GET_VALID_CHANNELS, &[0; 288]);
        assert_eq!(st, 0);
        let n = u32::from_le_bytes(out[..4].try_into().unwrap()) as usize;
        let chans: Vec<u32> = (0..n).map(|i| u32::from_le_bytes(out[4 + 4 * i..8 + 4 * i].try_into().unwrap())).collect();
        assert!(chans.contains(&(FAKE_CHANNEL as u32)));
        let mut q = b"chanspecs\0".to_vec();
        q.resize(1024, 0);
        let (_, out) = fw.ioctl(WLC_GET_VAR, &q);
        let n = u32::from_le_bytes(out[..4].try_into().unwrap()) as usize;
        assert!(n > 0);
        assert_eq!(u32::from_le_bytes(out[4 + 4 * 5..8 + 4 * 5].try_into().unwrap()), 0x1006); // channel 6, 2G 20 MHz
        let (_, out) = fw.ioctl(WLC_GET_BANDLIST, &[0; 32]);
        assert_eq!(u32::from_le_bytes(out[..4].try_into().unwrap()), 2);
    }

    #[test]
    fn a_joined_link_reports_its_channel_and_bssid() {
        let mut fw = Firmware::new(Layout { ringmem: 0, h2d_w: 0, h2d_r: 0, d2h_w: 0, d2h_r: 0 });
        fw.ioctl(WLC_SET_SSID, b"switch-lle");
        fw.join_done();
        let mut q = b"chanspec\0".to_vec();
        q.resize(64, 0);
        let (_, out) = fw.ioctl(WLC_GET_VAR, &q);
        assert_eq!(u32::from_le_bytes(out[..4].try_into().unwrap()), 0x1006);
        let (_, out) = fw.ioctl(WLC_GET_BSSID, &[0; 6]);
        assert_eq!(&out[..6], &FAKE_BSSID);
        let (_, out) = fw.ioctl(WLC_GET_BSS_INFO, &[0; 2048]);
        assert_eq!(&out[4 + 8..4 + 14], &FAKE_BSSID);
        fw.ioctl(WLC_DISASSOC, &[0; 4]);
        let (_, out) = fw.ioctl(WLC_GET_BSSID, &[0; 6]);
        assert_eq!(&out[..6], &[0; 6]);
    }

    #[test]
    fn version_comes_from_the_image_trailer() {
        let mut image = vec![0u8; 64];
        image.extend_from_slice(b"4356a3-roml/pcie-ag-msgbuf Version: 7.35.252.108 (c216b7c) CRC: 1be69227 Date: Sun 2021-08-29 19:24:39 PDT Ucode Ver: 1020.228 FWID 01-65333037\0");
        assert_eq!(version_from_image(&image).unwrap(), FW_VERSION);
        assert_eq!(version_from_image(&[0; 16]), None);
    }
}
