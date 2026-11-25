//! The network behind the emulated Wi-Fi: the console's Ethernet frames go
//! to a small router that gives it an address and NATs its traffic onto
//! the host's own network.
//!
//! - ARP: answers for the gateway.
//! - DHCP: a fixed lease (`CLIENT_IP`, gateway and DNS `GATEWAY_IP`).
//! - DNS to the gateway: names are resolved with the host's resolver (on a
//!   helper thread) and answered as A records.
//! - UDP elsewhere: one host socket per console source port.
//! - TCP elsewhere: the console's connection ends here; a host `TcpStream`
//!   carries the bytes. Our side of the console's connection keeps unacked
//!   data and retransmits it, so frames lost on the way in recover.
//!
//! Addresses: the emulator is the gateway `10.13.37.1` (hardware address
//! `GATEWAY_MAC`) and hands the console `10.13.37.16`/24.

use std::collections::{HashMap, VecDeque};
use std::io::{ErrorKind, Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, SocketAddrV4, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::{Duration, Instant};

/// The gateway / DHCP / DNS server address and the lease it hands out.
const GATEWAY_IP: [u8; 4] = [10, 13, 37, 1];
const CLIENT_IP: [u8; 4] = [10, 13, 37, 16];
const NETMASK: [u8; 4] = [255, 255, 255, 0];
/// The gateway's hardware address (the fake AP's BSSID).
pub const GATEWAY_MAC: [u8; 6] = [0x00, 0x13, 0x37, 0x53, 0x4c, 0x01];

const ETHERTYPE_ARP: u16 = 0x0806;
const ETHERTYPE_IPV4: u16 = 0x0800;
const PROTO_ICMP: u8 = 1;
const PROTO_TCP: u8 = 6;
const PROTO_UDP: u8 = 17;

const TCP_FIN: u8 = 0x01;
const TCP_SYN: u8 = 0x02;
const TCP_RST: u8 = 0x04;
const TCP_PSH: u8 = 0x08;
const TCP_ACK: u8 = 0x10;

/// Segment size towards the console (fits a 1500-byte MTU).
const MSS: usize = 1400;
/// Receive window we advertise (no window scaling is offered).
const WINDOW: u16 = 65535;
/// Host bytes buffered per connection before we stop reading the socket.
const MAX_UNACKED: usize = 512 * 1024;
const RETRANSMIT: Duration = Duration::from_millis(800);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const UDP_IDLE: Duration = Duration::from_secs(120);

/// SL_NET_LOCAL_HOST=<name>: for testing without outside DNS, answer that
/// name with `LOCAL_ALIAS` and send connections to it to this machine
/// (127.0.0.1) instead.
const LOCAL_ALIAS: [u8; 4] = [198, 18, 0, 1];

fn local_host() -> Option<&'static str> {
    static H: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    H.get_or_init(|| std::env::var("SL_NET_LOCAL_HOST").ok()).as_deref()
}

/// Where a console destination really goes on the host.
fn host_ip(dst: [u8; 4]) -> Ipv4Addr {
    if dst == LOCAL_ALIAS && local_host().is_some() {
        Ipv4Addr::LOCALHOST
    } else {
        Ipv4Addr::from(dst)
    }
}

/// Where the connection test's name points offline (outside the console's
/// subnet, so it goes through the gateway).
const CONNTEST_IP: [u8; 4] = [198, 18, 0, 2];

/// The connection test's host names (Horizon's nifm asks one of them). Dev
/// units run in another network environment than retail consoles, whose
/// server names carry it (ctest.cdn.<env>.nintendo.net and the like), so any
/// ctest.* name of Nintendo's domains counts.
fn is_conntest(name: &str) -> bool {
    let n = name.trim_end_matches('.').to_ascii_lowercase();
    n.starts_with("ctest.") && (n.ends_with(".nintendo.net") || n.ends_with(".nintendoswitch.cn"))
}

/// A local HTTP server answering the connection test as Nintendo's does
/// (as 90DNS's conntest server): its address, started once.
fn conntest_server() -> Option<SocketAddr> {
    static ADDR: std::sync::OnceLock<Option<SocketAddr>> = std::sync::OnceLock::new();
    *ADDR.get_or_init(|| {
        let l = std::net::TcpListener::bind("127.0.0.1:0").ok()?;
        let addr = l.local_addr().ok()?;
        std::thread::spawn(move || {
            for mut c in l.incoming().flatten() {
                let _ = c.set_read_timeout(Some(Duration::from_secs(5)));
                let mut req = Vec::new();
                let mut buf = [0u8; 1024];
                while !req.windows(4).any(|w| w == b"\r\n\r\n") {
                    match c.read(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => req.extend_from_slice(&buf[..n]),
                    }
                }
                let _ = c.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nX-Organization: Nintendo\r\nConnection: close\r\n\r\nok");
                let _ = c.shutdown(Shutdown::Both);
            }
        });
        crate::info!("wifi-net: offline; the connection test is answered locally (ctest.cdn.nintendo.net)");
        Some(addr)
    })
}

/// SL_NO_INTERNET=1: the console gets on the network (address, gateway)
/// but nothing beyond it: names do not resolve, connections are refused,
/// UDP goes nowhere. Only the connection test passes (answered here, as
/// 90DNS does), so the console stays connected.
fn offline() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_NO_INTERNET").is_ok_and(|v| v != "0"))
}

fn log_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SL_WIFI_LOG").is_some())
}

/// (remote address, remote port, console port).
type TcpKey = ([u8; 4], u16, u16);

struct UdpFlow {
    sock: UdpSocket,
    used: Instant,
}

struct Tcp {
    /// The host connection, once established.
    stream: Option<TcpStream>,
    connecting: Option<Receiver<std::io::Result<TcpStream>>>,
    /// Our initial sequence number; the SYN-ACK uses it.
    iss: u32,
    syn_acked: bool,
    /// Next byte expected from the console.
    rcv_nxt: u32,
    /// Oldest unacknowledged sequence number of ours.
    snd_una: u32,
    /// Host bytes from `snd_una` on; `sent` of them are in flight.
    unacked: VecDeque<u8>,
    sent: usize,
    peer_wnd: usize,
    host_eof: bool,
    fin_sent: bool,
    fin_acked: bool,
    console_fin: bool,
    /// When our side last sent something that awaits an ack.
    last_send: Instant,
}

impl Tcp {
    fn snd_nxt(&self) -> u32 {
        self.snd_una.wrapping_add(self.sent as u32).wrapping_add(self.fin_sent as u32)
    }
}

/// SL_NET_TRACE=1: log each new flow the console starts (UDP, including
/// broadcasts and multicast, and TCP connections), once.
fn trace_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_NET_TRACE", false))
}

/// SL_NET_PORTSCAN=1: some seconds after the console got its address,
/// probe every TCP port on it from the gateway and log the open ones
/// (which services listen, e.g. a debug agent).
fn portscan_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_NET_PORTSCAN", false))
}

/// The gateway port the scan's probes come from.
const SCAN_SPORT: u16 = 47_123;

#[derive(Default)]
struct PortScan {
    /// When the console's address was handed out.
    leased: Option<Instant>,
    next: u32,
    open: Vec<u16>,
    reported: bool,
}

pub struct Net {
    scan: PortScan,
    /// Flows already logged by SL_NET_TRACE.
    traced: std::collections::HashSet<(u8, [u8; 4], u16, u16)>,
    client_mac: [u8; 6],
    udp: HashMap<u16, UdpFlow>,
    tcp: HashMap<TcpKey, Tcp>,
    /// Finished DNS answers (whole frames) from the resolver threads.
    dns_tx: Sender<Vec<u8>>,
    dns_rx: Receiver<Vec<u8>>,
    ip_id: u16,
    /// Frames for the console.
    out: Vec<Vec<u8>>,
    isn: u32,
}

impl Default for Net {
    fn default() -> Self {
        Net::new()
    }
}

impl Net {
    pub fn new() -> Net {
        let (dns_tx, dns_rx) = channel();
        Net {
            scan: PortScan::default(),
            traced: Default::default(),
            client_mac: [0xff; 6],
            udp: HashMap::new(),
            tcp: HashMap::new(),
            dns_tx,
            dns_rx,
            ip_id: 1,
            out: Vec::new(),
            isn: 0x1000_0000,
        }
    }

    /// Take one Ethernet frame from the console; returns the frames that
    /// answer it right away.
    pub fn handle_frame(&mut self, frame: &[u8]) -> Vec<Vec<u8>> {
        if frame.len() >= 14 {
            let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
            let src_mac: [u8; 6] = frame[6..12].try_into().unwrap();
            if src_mac[0] & 1 == 0 {
                self.client_mac = src_mac;
            }
            match ethertype {
                ETHERTYPE_ARP => {
                    if let Some(r) = arp_reply(&frame[14..], src_mac) {
                        self.out.push(r);
                    }
                }
                ETHERTYPE_IPV4 => self.ipv4(&frame[14..]),
                _ => {}
            }
        }
        std::mem::take(&mut self.out)
    }

    /// Collect what the host network sent since the last call.
    pub fn poll(&mut self) -> Vec<Vec<u8>> {
        while let Ok(f) = self.dns_rx.try_recv() {
            let mut f = f;
            f[0..6].copy_from_slice(&self.client_mac);
            self.out.push(f);
        }
        self.poll_udp();
        self.poll_tcp();
        self.poll_scan();
        std::mem::take(&mut self.out)
    }

    /// SL_NET_PORTSCAN: send the next batch of probes.
    fn poll_scan(&mut self) {
        if !portscan_on() || self.scan.reported {
            return;
        }
        let Some(t) = self.scan.leased else { return };
        let el = t.elapsed();
        if el < Duration::from_secs(20) {
            return;
        }
        if self.scan.next == 0 {
            crate::info!("wifi-net: port scan of the console started (TCP 1-65535)");
            self.scan.next = 1;
        }
        for _ in 0..512 {
            if self.scan.next > 65535 {
                break;
            }
            let port = self.scan.next as u16;
            self.scan.next += 1;
            let seg = tcp_segment(GATEWAY_IP, CLIENT_IP, SCAN_SPORT, port, 0x5ca0_0000, 0, TCP_SYN, &[], &[]);
            let f = self.ip_frame(GATEWAY_IP, PROTO_TCP, &seg);
            self.out.push(f);
        }
        if self.scan.next > 65535 && el > Duration::from_secs(40) {
            self.scan.reported = true;
            crate::info!("wifi-net: port scan done; open TCP ports on the console: {:?}", self.scan.open);
        }
    }

    /// SL_NET_TRACE: log a new flow once.
    fn trace(&mut self, proto: u8, dst: [u8; 4], sport: u16, dport: u16, len: usize) {
        if trace_on() && self.traced.insert((proto, dst, sport, dport)) {
            crate::info!(
                "wifi-net: console {} {} -> {}:{} ({} bytes)",
                if proto == PROTO_TCP { "TCP" } else { "UDP" },
                sport,
                Ipv4Addr::from(dst),
                dport,
                len
            );
        }
    }

    fn ipv4(&mut self, ip: &[u8]) {
        if ip.len() < 20 || ip[0] >> 4 != 4 {
            return;
        }
        let ihl = (ip[0] & 0xf) as usize * 4;
        let total = (u16::from_be_bytes([ip[2], ip[3]]) as usize).min(ip.len());
        if total < ihl {
            return;
        }
        let proto = ip[9];
        let src: [u8; 4] = ip[12..16].try_into().unwrap();
        let dst: [u8; 4] = ip[16..20].try_into().unwrap();
        let payload = &ip[ihl..total];
        match proto {
            PROTO_UDP if payload.len() >= 8 => {
                let sport = u16::from_be_bytes([payload[0], payload[1]]);
                let dport = u16::from_be_bytes([payload[2], payload[3]]);
                let data = &payload[8..];
                if dport != 67 && dport != 53 {
                    self.trace(PROTO_UDP, dst, sport, dport, data.len());
                }
                if dport == 67 {
                    if let Some(r) = dhcp_reply(data) {
                        self.out.push(r);
                        self.scan.leased.get_or_insert_with(Instant::now);
                    }
                } else if dst == GATEWAY_IP && dport == 53 {
                    self.dns(sport, data);
                } else if dst != GATEWAY_IP && !is_broadcast(dst) {
                    self.udp_out(sport, dst, dport, data);
                }
            }
            // Answers to the port scan's probes.
            PROTO_TCP if payload.len() >= 20 && dst == GATEWAY_IP && u16::from_be_bytes([payload[2], payload[3]]) == SCAN_SPORT => {
                let port = u16::from_be_bytes([payload[0], payload[1]]);
                let flags = payload[13];
                if flags & (TCP_SYN | TCP_ACK) == TCP_SYN | TCP_ACK {
                    if !self.scan.open.contains(&port) {
                        self.scan.open.push(port);
                        crate::info!("wifi-net: the console listens on TCP port {}", port);
                    }
                    // Close the half-open connection again.
                    let ack = u32::from_be_bytes([payload[4], payload[5], payload[6], payload[7]]).wrapping_add(1);
                    let seg = tcp_segment(GATEWAY_IP, CLIENT_IP, SCAN_SPORT, port, 0x5ca0_0001, ack, TCP_RST | TCP_ACK, &[], &[]);
                    let f = self.ip_frame(GATEWAY_IP, PROTO_TCP, &seg);
                    self.out.push(f);
                }
            }
            PROTO_TCP if payload.len() >= 20 && dst != GATEWAY_IP && src == CLIENT_IP => {
                if payload[13] & TCP_SYN != 0 {
                    let (sport, dport) = (u16::from_be_bytes([payload[0], payload[1]]), u16::from_be_bytes([payload[2], payload[3]]));
                    self.trace(PROTO_TCP, dst, sport, dport, 0);
                }
                self.tcp_in(dst, payload)
            }
            PROTO_ICMP if dst == GATEWAY_IP && payload.len() >= 8 && payload[0] == 8 => {
                // Echo request to the gateway: answer it.
                let mut r = payload.to_vec();
                r[0] = 0;
                r[2..4].copy_from_slice(&[0, 0]);
                let c = checksum(&r);
                r[2..4].copy_from_slice(&c.to_be_bytes());
                let f = self.ip_frame(GATEWAY_IP, PROTO_ICMP, &r);
                self.out.push(f);
            }
            _ => {}
        }
    }

    /// An IPv4 frame from `src` to the console.
    fn ip_frame(&mut self, src: [u8; 4], proto: u8, payload: &[u8]) -> Vec<u8> {
        self.ip_id = self.ip_id.wrapping_add(1);
        ip_frame(self.client_mac, src, CLIENT_IP, proto, self.ip_id, payload)
    }

    fn udp_frame(&mut self, src: [u8; 4], sport: u16, dport: u16, data: &[u8]) -> Vec<u8> {
        let udp = udp_packet(sport, dport, data);
        self.ip_frame(src, PROTO_UDP, &udp)
    }

    // ---- DNS ---------------------------------------------------------

    fn dns(&mut self, sport: u16, query: &[u8]) {
        let Some((name, qtype, qend)) = parse_dns_query(query) else { return };
        let query = query[..qend].to_vec();
        let tx = self.dns_tx.clone();
        if log_on() {
            crate::info!("wifi-net: DNS {} (type {})", name, qtype);
        }
        std::thread::spawn(move || {
            let addrs: Vec<[u8; 4]> = if offline() && qtype == 1 && is_conntest(&name) && conntest_server().is_some() {
                vec![CONNTEST_IP]
            } else if offline() {
                Vec::new()
            } else if qtype == 1 && local_host() == Some(name.as_str()) {
                vec![LOCAL_ALIAS]
            } else if qtype == 1 {
                (name.as_str(), 0)
                    .to_socket_addrs()
                    .map(|it| {
                        it.filter_map(|a| match a {
                            SocketAddr::V4(v) => Some(v.ip().octets()),
                            _ => None,
                        })
                        .collect()
                    })
                    .unwrap_or_default()
            } else {
                Vec::new()
            };
            let answer = dns_answer(&query, qtype, &addrs);
            let udp = udp_packet(53, sport, &answer);
            let _ = tx.send(ip_frame([0xff; 6], GATEWAY_IP, CLIENT_IP, PROTO_UDP, 0, &udp));
        });
    }

    // ---- UDP ---------------------------------------------------------

    fn udp_out(&mut self, sport: u16, dst: [u8; 4], dport: u16, data: &[u8]) {
        if offline() {
            return;
        }
        let flow = match self.udp.entry(sport) {
            std::collections::hash_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::hash_map::Entry::Vacant(e) => {
                let Ok(sock) = UdpSocket::bind("0.0.0.0:0") else { return };
                let _ = sock.set_nonblocking(true);
                e.insert(UdpFlow { sock, used: Instant::now() })
            }
        };
        flow.used = Instant::now();
        let _ = flow.sock.send_to(data, SocketAddrV4::new(host_ip(dst), dport));
    }

    fn poll_udp(&mut self) {
        let mut got = Vec::new();
        let mut buf = vec![0u8; 65536];
        self.udp.retain(|&sport, flow| {
            loop {
                match flow.sock.recv_from(&mut buf) {
                    Ok((n, SocketAddr::V4(from))) => {
                        flow.used = Instant::now();
                        got.push((from.ip().octets(), from.port(), sport, buf[..n].to_vec()));
                    }
                    Ok(_) => {}
                    Err(_) => break,
                }
            }
            flow.used.elapsed() < UDP_IDLE
        });
        for (src, from_port, sport, data) in got {
            let f = self.udp_frame(src, from_port, sport, &data);
            self.out.push(f);
        }
    }

    // ---- TCP ---------------------------------------------------------

    fn tcp_frame(&mut self, key: TcpKey, seq: u32, ack: u32, flags: u8, opts: &[u8], data: &[u8]) -> Vec<u8> {
        let (raddr, rport, cport) = key;
        let seg = tcp_segment(raddr, CLIENT_IP, rport, cport, seq, ack, flags, opts, data);
        self.ip_frame(raddr, PROTO_TCP, &seg)
    }

    fn tcp_in(&mut self, dst: [u8; 4], seg: &[u8]) {
        let sport = u16::from_be_bytes([seg[0], seg[1]]);
        let dport = u16::from_be_bytes([seg[2], seg[3]]);
        let seq = u32::from_be_bytes(seg[4..8].try_into().unwrap());
        let ack = u32::from_be_bytes(seg[8..12].try_into().unwrap());
        let off = ((seg[12] >> 4) as usize * 4).min(seg.len());
        let flags = seg[13];
        let wnd = u16::from_be_bytes([seg[14], seg[15]]) as usize;
        let data = &seg[off..];
        let key: TcpKey = (dst, dport, sport);

        if flags & TCP_RST != 0 {
            self.tcp.remove(&key);
            return;
        }
        if flags & TCP_SYN != 0 && flags & TCP_ACK == 0 {
            if self.tcp.contains_key(&key) {
                return; // a retransmitted SYN while we connect
            }
            if log_on() {
                crate::info!("wifi-net: TCP connect {}:{}", Ipv4Addr::from(dst), dport);
            }
            let conntest = (offline() && dst == CONNTEST_IP).then(conntest_server).flatten();
            if offline() && conntest.is_none() {
                // Refused, as by a host that is not listening.
                let f = self.tcp_frame(key, 0, seq.wrapping_add(1), TCP_RST | TCP_ACK, &[], &[]);
                self.out.push(f);
                return;
            }
            let (tx, rx) = channel();
            let addr = conntest.unwrap_or(SocketAddr::V4(SocketAddrV4::new(host_ip(dst), dport)));
            std::thread::spawn(move || {
                let _ = tx.send(TcpStream::connect_timeout(&addr, CONNECT_TIMEOUT));
            });
            self.isn = self.isn.wrapping_add(0x0101_7d3b);
            self.tcp.insert(
                key,
                Tcp {
                    stream: None,
                    connecting: Some(rx),
                    iss: self.isn,
                    syn_acked: false,
                    rcv_nxt: seq.wrapping_add(1),
                    snd_una: self.isn,
                    unacked: VecDeque::new(),
                    sent: 0,
                    peer_wnd: wnd,
                    host_eof: false,
                    fin_sent: false,
                    fin_acked: false,
                    console_fin: false,
                    last_send: Instant::now(),
                },
            );
            return;
        }
        let Some(c) = self.tcp.get_mut(&key) else {
            // Not ours (any more): reset it.
            if flags & TCP_ACK != 0 {
                let f = self.tcp_frame(key, ack, 0, TCP_RST, &[], &[]);
                self.out.push(f);
            }
            return;
        };
        if c.stream.is_none() {
            return;
        }
        let mut reply_ack = false;
        if flags & TCP_ACK != 0 {
            c.peer_wnd = wnd;
            let n = ack.wrapping_sub(c.snd_una) as i32;
            let in_flight = c.snd_nxt().wrapping_sub(c.snd_una) as i32 + (!c.syn_acked) as i32;
            if n > 0 && n <= in_flight {
                let mut n = n as usize;
                if !c.syn_acked {
                    c.syn_acked = true;
                    c.snd_una = c.snd_una.wrapping_add(1);
                    n -= 1;
                }
                let d = n.min(c.sent);
                c.unacked.drain(..d);
                c.sent -= d;
                c.snd_una = c.snd_una.wrapping_add(d as u32);
                if c.fin_sent && n > d {
                    c.fin_acked = true;
                }
                c.last_send = Instant::now();
            }
        }
        if !data.is_empty() {
            if seq == c.rcv_nxt && !c.console_fin {
                let written = match c.stream.as_mut().unwrap().write(data) {
                    Ok(w) => w,
                    Err(e) if e.kind() == ErrorKind::WouldBlock => 0,
                    Err(_) => {
                        let f = self.tcp_frame(key, 0, 0, TCP_RST, &[], &[]);
                        self.tcp.remove(&key);
                        self.out.push(f);
                        return;
                    }
                };
                c.rcv_nxt = c.rcv_nxt.wrapping_add(written as u32);
            }
            reply_ack = true;
        }
        if flags & TCP_FIN != 0 && seq.wrapping_add(data.len() as u32) == c.rcv_nxt && !c.console_fin {
            c.console_fin = true;
            c.rcv_nxt = c.rcv_nxt.wrapping_add(1);
            let _ = c.stream.as_ref().unwrap().shutdown(Shutdown::Write);
            reply_ack = true;
        }
        let done = c.console_fin && c.fin_acked;
        let (s, a) = (c.snd_nxt(), c.rcv_nxt);
        if reply_ack {
            let f = self.tcp_frame(key, s, a, TCP_ACK, &[], &[]);
            self.out.push(f);
        }
        if done {
            self.tcp.remove(&key);
        }
    }

    fn poll_tcp(&mut self) {
        let keys: Vec<TcpKey> = self.tcp.keys().copied().collect();
        let mut buf = vec![0u8; 16384];
        for key in keys {
            let mut frames: Vec<(u32, u32, u8, Vec<u8>, Vec<u8>)> = Vec::new();
            let mut remove = false;
            {
                let c = self.tcp.get_mut(&key).unwrap();
                // Host connect finished?
                if let Some(rx) = &c.connecting {
                    match rx.try_recv() {
                        Ok(Ok(s)) => {
                            let _ = s.set_nonblocking(true);
                            let _ = s.set_nodelay(true);
                            c.stream = Some(s);
                            c.connecting = None;
                            c.last_send = Instant::now();
                            let mss = (MSS as u16).to_be_bytes();
                            frames.push((c.iss, c.rcv_nxt, TCP_SYN | TCP_ACK, vec![2, 4, mss[0], mss[1]], Vec::new()));
                        }
                        Ok(Err(e)) => {
                            if log_on() {
                                crate::info!("wifi-net: TCP connect {}:{} failed: {}", Ipv4Addr::from(key.0), key.1, e);
                            }
                            frames.push((0, c.rcv_nxt, TCP_RST | TCP_ACK, Vec::new(), Vec::new()));
                            remove = true;
                        }
                        Err(_) => {}
                    }
                }
                if !remove && c.stream.is_some() {
                    // Read what the host has for the console.
                    while !c.host_eof && c.unacked.len() < MAX_UNACKED {
                        match c.stream.as_mut().unwrap().read(&mut buf) {
                            Ok(0) => c.host_eof = true,
                            Ok(n) => c.unacked.extend(&buf[..n]),
                            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                            Err(_) => {
                                frames.push((c.snd_nxt(), c.rcv_nxt, TCP_RST | TCP_ACK, Vec::new(), Vec::new()));
                                remove = true;
                                break;
                            }
                        }
                    }
                    // Retransmit after silence: back to the oldest unacked byte.
                    let waiting = !c.syn_acked || c.sent > 0 || (c.fin_sent && !c.fin_acked);
                    if !remove && waiting && c.last_send.elapsed() > RETRANSMIT {
                        if !c.syn_acked {
                            let mss = (MSS as u16).to_be_bytes();
                            frames.push((c.iss, c.rcv_nxt, TCP_SYN | TCP_ACK, vec![2, 4, mss[0], mss[1]], Vec::new()));
                        }
                        c.sent = 0;
                        c.fin_sent = false;
                        c.last_send = Instant::now();
                    }
                    if !remove && c.syn_acked {
                        let wnd = c.peer_wnd.max(MSS);
                        while c.sent < c.unacked.len() && c.sent < wnd {
                            let n = MSS.min(c.unacked.len() - c.sent).min(wnd - c.sent);
                            let data: Vec<u8> = c.unacked.range(c.sent..c.sent + n).copied().collect();
                            let seq = c.snd_una.wrapping_add(c.sent as u32);
                            c.sent += n;
                            c.last_send = Instant::now();
                            frames.push((seq, c.rcv_nxt, TCP_ACK | TCP_PSH, Vec::new(), data));
                        }
                        if c.host_eof && c.sent == c.unacked.len() && !c.fin_sent && !c.fin_acked {
                            c.fin_sent = true;
                            c.last_send = Instant::now();
                            let seq = c.snd_una.wrapping_add(c.sent as u32);
                            frames.push((seq, c.rcv_nxt, TCP_FIN | TCP_ACK, Vec::new(), Vec::new()));
                        }
                        if c.console_fin && c.fin_acked {
                            remove = true;
                        }
                    }
                }
            }
            for (seq, ack, flags, opts, data) in frames {
                let f = self.tcp_frame(key, seq, ack, flags, &opts, &data);
                self.out.push(f);
            }
            if remove {
                self.tcp.remove(&key);
            }
        }
    }
}

fn is_broadcast(ip: [u8; 4]) -> bool {
    ip == [255; 4] || ip[3] == 255 || ip[0] >= 224
}

/// An Ethernet header from the gateway to `dst`.
fn eth(dst: [u8; 6], ethertype: u16) -> Vec<u8> {
    let mut f = Vec::new();
    f.extend_from_slice(&dst);
    f.extend_from_slice(&GATEWAY_MAC);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f
}

fn ip_frame(dst_mac: [u8; 6], src: [u8; 4], dst: [u8; 4], proto: u8, id: u16, payload: &[u8]) -> Vec<u8> {
    let total = 20 + payload.len();
    let mut iph = vec![0x45, 0x00, (total >> 8) as u8, total as u8, (id >> 8) as u8, id as u8, 0x40, 0, 64, proto, 0, 0];
    iph.extend_from_slice(&src);
    iph.extend_from_slice(&dst);
    let c = checksum(&iph);
    iph[10..12].copy_from_slice(&c.to_be_bytes());
    let mut f = eth(dst_mac, ETHERTYPE_IPV4);
    f.extend_from_slice(&iph);
    f.extend_from_slice(payload);
    f
}

/// A UDP packet (checksum 0: optional over IPv4).
fn udp_packet(sport: u16, dport: u16, data: &[u8]) -> Vec<u8> {
    let len = 8 + data.len();
    let mut u = Vec::with_capacity(len);
    u.extend_from_slice(&sport.to_be_bytes());
    u.extend_from_slice(&dport.to_be_bytes());
    u.extend_from_slice(&(len as u16).to_be_bytes());
    u.extend_from_slice(&[0, 0]);
    u.extend_from_slice(data);
    u
}

#[allow(clippy::too_many_arguments)]
fn tcp_segment(src: [u8; 4], dst: [u8; 4], sport: u16, dport: u16, seq: u32, ack: u32, flags: u8, opts: &[u8], data: &[u8]) -> Vec<u8> {
    let hlen = 20 + opts.len().div_ceil(4) * 4;
    let mut t = Vec::with_capacity(hlen + data.len());
    t.extend_from_slice(&sport.to_be_bytes());
    t.extend_from_slice(&dport.to_be_bytes());
    t.extend_from_slice(&seq.to_be_bytes());
    t.extend_from_slice(&ack.to_be_bytes());
    t.push(((hlen / 4) as u8) << 4);
    t.push(flags);
    t.extend_from_slice(&WINDOW.to_be_bytes());
    t.extend_from_slice(&[0, 0, 0, 0]); // checksum, urgent
    t.extend_from_slice(opts);
    t.resize(hlen, 0);
    t.extend_from_slice(data);
    // Checksum over the pseudo header and the segment.
    let mut p = Vec::with_capacity(12 + t.len());
    p.extend_from_slice(&src);
    p.extend_from_slice(&dst);
    p.extend_from_slice(&[0, PROTO_TCP]);
    p.extend_from_slice(&(t.len() as u16).to_be_bytes());
    p.extend_from_slice(&t);
    let c = checksum(&p);
    t[16..18].copy_from_slice(&c.to_be_bytes());
    t
}

/// Reply to an ARP request for the gateway's address.
fn arp_reply(arp: &[u8], src_mac: [u8; 6]) -> Option<Vec<u8>> {
    // htype=1 ethernet, ptype=0x0800, hlen=6, plen=4, op=1 request.
    if arp.len() < 28 || arp[6..8] != [0, 1] {
        return None;
    }
    let sender_ha: [u8; 6] = arp[8..14].try_into().unwrap();
    let sender_ip: [u8; 4] = arp[14..18].try_into().unwrap();
    let target_ip: [u8; 4] = arp[24..28].try_into().unwrap();
    if target_ip != GATEWAY_IP {
        return None;
    }
    let mut f = eth(src_mac, ETHERTYPE_ARP);
    f.extend_from_slice(&[0, 1]); // htype ethernet
    f.extend_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    f.extend_from_slice(&[6, 4, 0, 2]); // hlen, plen, op=reply
    f.extend_from_slice(&GATEWAY_MAC);
    f.extend_from_slice(&GATEWAY_IP);
    f.extend_from_slice(&sender_ha);
    f.extend_from_slice(&sender_ip);
    Some(f)
}

/// The internet checksum (one's-complement sum of 16-bit words).
fn checksum(data: &[u8]) -> u16 {
    let mut sum = 0u32;
    let mut i = 0;
    while i + 1 < data.len() {
        sum += u16::from_be_bytes([data[i], data[i + 1]]) as u32;
        i += 2;
    }
    if i < data.len() {
        sum += (data[i] as u32) << 8;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

/// The one question of a DNS query: (name, qtype, end of the question).
fn parse_dns_query(q: &[u8]) -> Option<(String, u16, usize)> {
    if q.len() < 12 || q[2] & 0x80 != 0 || u16::from_be_bytes([q[4], q[5]]) != 1 {
        return None;
    }
    let mut i = 12;
    let mut labels = Vec::new();
    loop {
        let n = *q.get(i)? as usize;
        i += 1;
        if n == 0 {
            break;
        }
        if n > 63 {
            return None;
        }
        labels.push(String::from_utf8_lossy(q.get(i..i + n)?).into_owned());
        i += n;
    }
    let qtype = u16::from_be_bytes([*q.get(i)?, *q.get(i + 1)?]);
    Some((labels.join("."), qtype, i + 4))
}

/// Answer `query` (header + question) with A records for `addrs`.
fn dns_answer(query: &[u8], qtype: u16, addrs: &[[u8; 4]]) -> Vec<u8> {
    let mut r = query.to_vec();
    // QR, opcode from the query, RD copied, RA; NXDOMAIN when an A lookup failed.
    let rcode = if qtype == 1 && addrs.is_empty() { 3 } else { 0 };
    r[2] = 0x80 | (query[2] & 0x79);
    r[3] = 0x80 | rcode;
    r[6..8].copy_from_slice(&(addrs.len() as u16).to_be_bytes());
    r[8..12].copy_from_slice(&[0, 0, 0, 0]);
    for a in addrs {
        r.extend_from_slice(&[0xc0, 0x0c, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4]);
        r.extend_from_slice(a);
    }
    r
}

/// Answer a DHCP DISCOVER or REQUEST with an OFFER or ACK: the fixed lease.
fn dhcp_reply(dhcp: &[u8]) -> Option<Vec<u8>> {
    // BOOTP: op(1) must be a request; xid at 4; chaddr at 28.
    if dhcp.len() < 240 || dhcp[0] != 1 || dhcp[236..240] != [0x63, 0x82, 0x53, 0x63] {
        return None;
    }
    let xid = &dhcp[4..8];
    let chaddr = &dhcp[28..44];
    // The requested message type (option 53).
    let mut msg_type = 0u8;
    let mut i = 240;
    while i + 1 < dhcp.len() {
        let (opt, len) = (dhcp[i], dhcp[i + 1] as usize);
        if opt == 255 {
            break;
        }
        if opt == 0 {
            i += 1;
            continue;
        }
        if opt == 53 && len >= 1 {
            msg_type = dhcp[i + 2];
        }
        i += 2 + len;
    }
    // DISCOVER(1) -> OFFER(2); REQUEST(3) -> ACK(5).
    let reply_type = match msg_type {
        1 => 2,
        3 => 5,
        _ => return None,
    };
    if log_on() {
        crate::info!("wifi-net: DHCP {} -> lease {}", if msg_type == 1 { "DISCOVER" } else { "REQUEST" }, Ipv4Addr::from(CLIENT_IP));
    }

    let mut b = vec![0u8; 240];
    b[0] = 2; // BOOTREPLY
    b[1] = 1; // ethernet
    b[2] = 6; // hlen
    b[4..8].copy_from_slice(xid);
    b[16..20].copy_from_slice(&CLIENT_IP); // yiaddr
    b[20..24].copy_from_slice(&GATEWAY_IP); // siaddr (next server)
    b[28..44].copy_from_slice(chaddr);
    b[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]); // magic cookie
    // Options: message type, server id, lease time, netmask, router, DNS.
    b.extend_from_slice(&[53, 1, reply_type]);
    b.extend_from_slice(&[54, 4]);
    b.extend_from_slice(&GATEWAY_IP);
    b.extend_from_slice(&[51, 4, 0, 0x01, 0x51, 0x80]); // lease 86400 s
    b.extend_from_slice(&[1, 4]);
    b.extend_from_slice(&NETMASK);
    b.extend_from_slice(&[3, 4]);
    b.extend_from_slice(&GATEWAY_IP); // router
    b.extend_from_slice(&[6, 4]);
    b.extend_from_slice(&GATEWAY_IP); // DNS
    b.extend_from_slice(&[26, 2, 0x05, 0xdc]); // MTU 1500
    b.push(255);

    let udp = udp_packet(67, 68, &b);
    Some(ip_frame([0xff; 6], GATEWAY_IP, [255; 4], PROTO_UDP, 0, &udp))
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_connection_test_is_answered_like_nintendos() {
        use std::io::{Read, Write};
        assert!(super::is_conntest("CTEST.cdn.nintendo.net."));
        assert!(super::is_conntest("ctest.cdn.dd1.nintendo.net"));
        assert!(!super::is_conntest("ctest.example.com") && !super::is_conntest("atum.hac.lp1.d4c.nintendo.net"));
        let addr = super::conntest_server().unwrap();
        let mut c = std::net::TcpStream::connect(addr).unwrap();
        c.write_all(b"GET / HTTP/1.1\r\nHost: ctest.cdn.nintendo.net\r\n\r\n").unwrap();
        let mut r = String::new();
        c.read_to_string(&mut r).unwrap();
        assert!(r.starts_with("HTTP/1.1 200 OK") && r.contains("X-Organization: Nintendo") && r.ends_with("\r\n\r\nok"));
    }

    use super::*;

    const CLIENT_MAC: [u8; 6] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];

    fn eth_frame(ethertype: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = vec![0xff; 6];
        f.extend_from_slice(&CLIENT_MAC);
        f.extend_from_slice(&ethertype.to_be_bytes());
        f.extend_from_slice(payload);
        f
    }

    fn client_ip(dst: [u8; 4], proto: u8, payload: &[u8]) -> Vec<u8> {
        let total = 20 + payload.len();
        let mut ip = vec![0x45, 0, (total >> 8) as u8, total as u8, 0, 0, 0, 0, 64, proto, 0, 0];
        ip.extend_from_slice(&CLIENT_IP);
        ip.extend_from_slice(&dst);
        ip.extend_from_slice(payload);
        eth_frame(ETHERTYPE_IPV4, &ip)
    }

    #[test]
    fn arp_for_the_gateway_is_answered() {
        let mut arp = vec![0, 1];
        arp.extend_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        arp.extend_from_slice(&[6, 4, 0, 1]); // request
        arp.extend_from_slice(&CLIENT_MAC); // sender ha
        arp.extend_from_slice(&CLIENT_IP); // sender ip
        arp.extend_from_slice(&[0; 6]); // target ha
        arp.extend_from_slice(&GATEWAY_IP); // target ip
        let reply = Net::new().handle_frame(&eth_frame(ETHERTYPE_ARP, &arp)).pop().expect("arp reply");
        assert_eq!(u16::from_be_bytes([reply[12], reply[13]]), ETHERTYPE_ARP);
        assert_eq!(&reply[14 + 8..14 + 14], &GATEWAY_MAC); // sender ha in reply
        assert_eq!(&reply[14 + 14..14 + 18], &GATEWAY_IP);
        assert_eq!(&reply[0..6], &CLIENT_MAC); // to the client
    }

    #[test]
    fn dhcp_discover_gets_an_offer() {
        let mut d = vec![0u8; 240];
        d[0] = 1; // request
        d[4..8].copy_from_slice(&[0xde, 0xad, 0xbe, 0xef]); // xid
        d[28..34].copy_from_slice(&CLIENT_MAC);
        d[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]);
        d.extend_from_slice(&[53, 1, 1, 255]); // DISCOVER
        let reply = Net::new().handle_frame(&client_ip([255; 4], PROTO_UDP, &udp_packet(68, 67, &d))).pop().expect("dhcp offer");
        // yiaddr is the client lease; option 53 is OFFER (2).
        let dhcp = &reply[14 + 20 + 8..];
        assert_eq!(&dhcp[16..20], &CLIENT_IP);
        assert_eq!(dhcp[0], 2); // BOOTREPLY
        assert!(dhcp[240..].windows(3).any(|w| w == [53, 1, 2]));
    }

    #[test]
    fn dns_query_parses_and_answers() {
        let mut q = vec![0x12, 0x34, 0x01, 0x00, 0, 1, 0, 0, 0, 0, 0, 0];
        q.extend_from_slice(b"\x07example\x03com\x00\x00\x01\x00\x01");
        let (name, qtype, end) = parse_dns_query(&q).unwrap();
        assert_eq!((name.as_str(), qtype, end), ("example.com", 1, q.len()));
        let a = dns_answer(&q, 1, &[[93, 184, 216, 34]]);
        assert_eq!(&a[0..2], &[0x12, 0x34]);
        assert_eq!(a[2] & 0x80, 0x80); // a response
        assert_eq!(u16::from_be_bytes([a[6], a[7]]), 1);
        assert_eq!(&a[a.len() - 4..], &[93, 184, 216, 34]);
    }

    #[test]
    fn tcp_checksum_verifies() {
        let seg = tcp_segment([1, 2, 3, 4], CLIENT_IP, 80, 5000, 7, 9, TCP_ACK, &[2, 4, 5, 0x78], b"hi");
        let mut p = Vec::new();
        p.extend_from_slice(&[1, 2, 3, 4]);
        p.extend_from_slice(&CLIENT_IP);
        p.extend_from_slice(&[0, PROTO_TCP]);
        p.extend_from_slice(&(seg.len() as u16).to_be_bytes());
        p.extend_from_slice(&seg);
        assert_eq!(checksum(&p), 0);
    }

    /// A whole TCP exchange through the NAT to a local server.
    #[test]
    fn tcp_reaches_a_host_server() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut b = [0u8; 4];
            s.read_exact(&mut b).unwrap();
            assert_eq!(&b, b"ping");
            s.write_all(b"pong").unwrap();
        });
        let mut net = Net::new();
        let tcp = |seq: u32, ack: u32, flags: u8, data: &[u8]| {
            let seg = tcp_segment(CLIENT_IP, [127, 0, 0, 1], 40000, port, seq, ack, flags, &[], data);
            client_ip([127, 0, 0, 1], PROTO_TCP, &seg)
        };
        let seg_of = |f: &Vec<u8>| f[14 + 20..].to_vec();
        net.handle_frame(&tcp(100, 0, TCP_SYN, &[]));
        // Wait for the SYN-ACK.
        let deadline = Instant::now() + Duration::from_secs(5);
        let synack = loop {
            if let Some(f) = net.poll().into_iter().next() {
                break f;
            }
            assert!(Instant::now() < deadline, "no SYN-ACK");
            std::thread::sleep(Duration::from_millis(5));
        };
        let s = seg_of(&synack);
        assert_eq!(s[13], TCP_SYN | TCP_ACK);
        let iss = u32::from_be_bytes(s[4..8].try_into().unwrap());
        assert_eq!(u32::from_be_bytes(s[8..12].try_into().unwrap()), 101);
        net.handle_frame(&tcp(101, iss + 1, TCP_ACK, &[]));
        let acks = net.handle_frame(&tcp(101, iss + 1, TCP_ACK | TCP_PSH, b"ping"));
        assert_eq!(u32::from_be_bytes(seg_of(&acks[0])[8..12].try_into().unwrap()), 105);
        // The reply comes back as data.
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut got = Vec::new();
        while got.len() < 4 {
            for f in net.poll() {
                let s = seg_of(&f);
                let off = (s[12] >> 4) as usize * 4;
                got.extend_from_slice(&s[off..]);
            }
            assert!(Instant::now() < deadline, "no data");
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(&got, b"pong");
        server.join().unwrap();
    }
}
