//! switch-lle-tm: talk to a development unit's target manager agent (tma)
//! over its USB data endpoints, through the emulator's TM bridge
//! (SL_TM_PORT). Our own tool, written from what goes over the wire.
//!
//! For now it is a probe to learn the protocol by:
//!   switch-lle-tm [--port N] watch              show what the console sends
//!   switch-lle-tm [--port N] send <hex> [...]   send bytes, then show replies
//!   switch-lle-tm [--port N] file <path>        send a file's bytes, show replies
//!   switch-lle-tm [--port N] beacon|connect     a control packet (below), show replies
//!   switch-lle-tm [--port N] hb watch|send|control  the PCIe host bridge (SL_HB_PORT)
//!
//! The dev kits' own (older) tma, as found on 12.x firmware, frames every
//! packet with a 32-byte header: u32 service id (a hash of the service),
//! u32 task id, s16 command, u8 (1: a new request, 0: an answer), u32
//! body size at 0x0c (at most 0xe000),
//! then the body. Service 0xcd5ed1b8 is the connection hello: tma sends
//! the packet back with a text about itself in the body.
//!
//! Service ids are a hash of the service's name (`service_id`): start with
//! the first byte, then h = h * 1000003 ^ byte for every byte, and xor the
//! length at the end (32-bit).
//!
//! Control packets use the 32-byte header of the host-target protocol as
//! Atmosphère's open reimplementation (htclow ctrl) lays it out: signature
//! 0x78825637, sequence id, reserved, body size, version (s16), packet type
//! (u16: 16 ConnectFromHost, 28 BeaconQuery), channel (u32), share (u64).

#[path = "tm/hostio.rs"]
mod hostio;
#[path = "tm/nandfs.rs"]
mod nandfs;
#[path = "tm/npdm.rs"]
mod npdm;

use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};

const USAGE: &str = "\
switch-lle-tm - talk to a development unit's tma over the emulator's USB bridge

Start the emulator with SL_TM_PORT=<port> (and the dev kit on USB), then:
    switch-lle-tm npdm <file.nsp> <keys> [dir]  a program's debug permissions (main.npdm);
                                                with dir, also save its ExeFS files there
    switch-lle-tm nand-npdm <rawnand> <keys> [id..]  the same for installed system
                                                programs (default dmnt and tma), read only
    switch-lle-tm nand-programs <rawnand> <keys>  every installed system program: id and name
                                                (from its main.npdm), read only
    switch-lle-tm sd-ls <sd.img> [dir]          list an SD card image's folders and files with their
                                                sizes (default Nintendo/Contents: installed and
                                                half-installed content), read only
    switch-lle-tm [--port N] watch              show what the console sends
    switch-lle-tm [--port N] send <hex> [...]   send bytes (e.g. 01020304), show replies
    switch-lle-tm [--port N] file <path>        send a file's bytes, show replies
    switch-lle-tm [--port N] hello              say hello to tma (service 0xcd5ed1b8), show its answer
    switch-lle-tm [--port N] [--task T] packet <service> [command] [body hex]
                                                a tma packet to a service (name or hex id),
                                                with task id T (default 1)
    switch-lle-tm services                      the services tma has, with their ids
    switch-lle-tm [--port N] beacon [version]   ask the console who it is (BeaconQuery)
    switch-lle-tm [--port N] connect [version]  start a session (ConnectFromHost)

    switch-lle-tm [--port N] uart [A-E]         the console's serial port (emulator started with
                                                SL_UART_PORT=N, default 20182): shows what it sends,
                                                what you type goes to it (Enter sends a line)

    switch-lle-tm [--port N] hb watch           the PCIe host bridge (SL_HB_PORT): show tma's messages
    switch-lle-tm [--port N] hb send <header hex> [payload hex]
                                                send a message to tma, show replies
    switch-lle-tm [--port N] hb control <code>  send a link control code (e.g. -1 close)
    switch-lle-tm [--port N] hb open [channel]  open a channel (default 1, Control)
    switch-lle-tm [--port N] hb hello           the session hello (0x30eb2f3a) on channel 0x100, show replies
    switch-lle-tm [--port N] hb ctl <type> [body hex]
                                                a Control message (u32 type, u32 length, body)
    switch-lle-tm [--port N] hb get <name> <key>   read a system setting through tma (after hb start)
    switch-lle-tm [--port N] hb set <name> <key> <hex>
                                                write one (as a 64-byte value; careful: it is saved)
    switch-lle-tm [--port N] hb launch <path> [args]
                                                have tma load a program from this PC (DebugService LoadExe),
                                                answering its HostIO file requests (read only)
    switch-lle-tm [--port N] hb probe           open channel 1 and try each Control type tma handles
    switch-lle-tm [--port N] hb start           open Control, announce channel 0x100 (tma_hb), open it,
                                                say hello there, ask TMADiagnosticsService (command 69)
    switch-lle-tm [--port N] [--task T] hb packet <service> [command] [body hex]
                                                a tma packet on channel 0x100 (after hb start)

The default port is 20180 (20181 for hb).";

/// Hex and printable text, 16 bytes a line.
fn dump(b: &[u8]) -> String {
    let mut s = String::new();
    for (k, line) in b.chunks(16).enumerate() {
        let hex: Vec<String> = line.iter().map(|x| format!("{:02x}", x)).collect();
        let text: String = line.iter().map(|&c| if (0x20..0x7f).contains(&c) { c as char } else { '.' }).collect();
        s += &format!("  {:06x}  {:<48} {}\n", k * 16, hex.join(" "), text);
    }
    s
}

/// The services the dev kits' tma (12.x) offers, by name.
const SERVICES: &[&str] = &[
    "HTCSService",
    "HostIOService",
    "HostDirectoryIOService",
    "DebugService",
    "CoredumpService",
    "EnvService",
    "SettingsService",
    "PowerManagementService",
    "ControllerService",
    "TMADiagnosticsService",
    "BenchmarkService",
    "BenchmarkReportService",
    "PerformanceMonitor::Service",
];

/// A service's id: tma's hash of its name.
fn service_id(name: &str) -> u32 {
    let b = name.as_bytes();
    let Some(&first) = b.first() else { return 0 };
    let mut h = first as u32;
    for &c in b {
        h = h.wrapping_mul(1_000_003) ^ c as u32;
    }
    h ^ b.len() as u32
}

/// A service by name (any of tma's, or another name to hash) or hex id.
fn parse_service(s: &str) -> Result<u32, String> {
    if let Some(h) = s.strip_prefix("0x") {
        return u32::from_str_radix(h, 16).map_err(|_| format!("not a hex service id: {:?}", s));
    }
    if s.len() == 8 && s.chars().all(|c| c.is_ascii_hexdigit()) {
        return u32::from_str_radix(s, 16).map_err(|_| format!("not a hex service id: {:?}", s));
    }
    Ok(service_id(s))
}

/// The name of a known service id.
fn service_name(id: u32) -> Option<&'static str> {
    if id == 0xcd5e_d1b8 {
        return Some("hello");
    }
    SERVICES.iter().copied().find(|n| service_id(n) == id)
}

/// A tma packet: the 32-byte header and the body.
fn tma_packet(service: u32, task: u32, command: i16, body: &[u8]) -> Vec<u8> {
    let mut p = vec![0u8; 32];
    p[0..4].copy_from_slice(&service.to_le_bytes());
    p[4..8].copy_from_slice(&task.to_le_bytes());
    p[8..10].copy_from_slice(&command.to_le_bytes());
    p[12..16].copy_from_slice(&(body.len() as u32).to_le_bytes());
    p.extend_from_slice(body);
    p
}

/// A request to a service: header byte 0x0a set. tma starts a task only
/// for such packets; with 0 a packet is taken as the answer to one of its
/// own tasks (and dropped when there is none).
fn request_packet(service: u32, task: u32, command: i16, body: &[u8]) -> Vec<u8> {
    let mut p = tma_packet(service, task, command, body);
    p[10] = 1;
    p
}

/// Split what arrived into tma packets and describe each (header fields,
/// body as text when it is text).
fn describe(b: &[u8]) -> String {
    let mut s = String::new();
    let mut at = 0;
    while b.len() - at >= 32 {
        let h = &b[at..at + 32];
        let w = |o: usize| u32::from_le_bytes(h[o..o + 4].try_into().unwrap());
        let size = w(12) as usize;
        let body = &b[at + 32..(at + 32 + size).min(b.len())];
        s += &format!(
            "  tma packet: service {:#010x}{}, task {:#x}, command {}, byte 0x0a {:#x}, body {} bytes{}\n",
            w(0),
            service_name(w(0)).map_or(String::new(), |n| format!(" ({})", n)),
            w(4),
            i16::from_le_bytes([h[8], h[9]]),
            h[10],
            size,
            if body.len() < size { " (more to come)" } else { "" }
        );
        let text: String = body.iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
        if !text.is_empty() && text.chars().all(|c| c == '\n' || c == '\r' || c == '\t' || (' '..='~').contains(&c)) {
            s += &format!("  body text: {}\n", text.trim_end());
        }
        at += 32 + size;
    }
    s
}

/// Whether `b` is whole tma packets: 32-byte headers, each followed by the
/// body size it announces.
fn whole_packets(b: &[u8]) -> Result<(), String> {
    let mut at = 0;
    while at < b.len() {
        if b.len() - at < 32 {
            return Err(format!("{} bytes left after {} are not a whole 32-byte header", b.len() - at, at));
        }
        let size = u32::from_le_bytes(b[at + 12..at + 16].try_into().unwrap()) as usize;
        if b.len() - at - 32 < size {
            return Err(format!("the header at {} announces a {}-byte body, only {} follow", at, size, b.len() - at - 32));
        }
        at += 32 + size;
    }
    Ok(())
}

/// A control packet header with no body.
fn ctrl_packet(packet_type: u16, version: i16) -> Vec<u8> {
    let mut p = Vec::with_capacity(32);
    p.extend_from_slice(&0x7882_5637u32.to_le_bytes()); // signature
    p.extend_from_slice(&0u32.to_le_bytes()); // sequence id
    p.extend_from_slice(&0u32.to_le_bytes()); // reserved
    p.extend_from_slice(&0u32.to_le_bytes()); // body size
    p.extend_from_slice(&version.to_le_bytes());
    p.extend_from_slice(&packet_type.to_le_bytes());
    p.extend_from_slice(&0u32.to_le_bytes()); // channel
    p.extend_from_slice(&0u64.to_le_bytes()); // share
    p
}

fn parse_hex(s: &str) -> Result<Vec<u8>, String> {
    let s: String = s.chars().filter(|c| !c.is_whitespace() && *c != ':').collect();
    if s.len() % 2 != 0 {
        return Err(format!("odd number of hex digits in {:?}", s));
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| format!("not hex: {:?}", s))).collect()
}

/// Print what arrives for `wait` (forever if None), each chunk with the
/// time since start.
fn show(c: &mut TcpStream, wait: Option<Duration>) -> std::io::Result<()> {
    let start = Instant::now();
    c.set_read_timeout(Some(Duration::from_millis(200)))?;
    let mut buf = vec![0u8; 1 << 20];
    loop {
        if wait.is_some_and(|w| start.elapsed() >= w) {
            return Ok(());
        }
        match c.read(&mut buf) {
            Ok(0) => {
                println!("(the emulator closed the connection)");
                return Ok(());
            }
            Ok(n) => {
                println!("[{:7.3} s] console -> PC, {} bytes:", start.elapsed().as_secs_f64(), n);
                print!("{}", dump(&buf[..n]));
                print!("{}", describe(&buf[..n]));
                std::io::stdout().flush()?;
            }
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
    }
}

fn run() -> Result<(), String> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut port = None;
    if let Some(i) = args.iter().position(|a| a == "--port") {
        port = Some(args.get(i + 1).and_then(|p| p.parse::<u16>().ok()).ok_or("--port needs a number")?);
        args.drain(i..i + 2);
    }
    let mut task = 1u32;
    if let Some(i) = args.iter().position(|a| a == "--task") {
        task = args.get(i + 1).and_then(|t| t.parse().ok()).ok_or("--task needs a number")?;
        args.drain(i..i + 2);
    }
    let Some(cmd) = args.first().cloned() else {
        println!("{}", USAGE);
        return Ok(());
    };
    if cmd == "services" {
        println!("tma's services (12.x) and their ids:");
        for n in SERVICES {
            println!("  {:#010x}  {}", service_id(n), n);
        }
        println!("  0xcd5ed1b8  (the connection hello)");
        return Ok(());
    }
    if cmd == "npdm" {
        let path = args.get(1).ok_or("npdm needs an NSP path")?;
        let keys = args.get(2).ok_or("npdm needs a key file")?;
        return npdm::run_with(path, keys, args.get(3).map(|s| s.as_str()));
    }
    if cmd == "sd-ls" {
        let path = args.get(1).ok_or("sd-ls needs the SD card image")?;
        let dir = args.get(2).map_or("Nintendo/Contents", |d| d.as_str());
        return sd_ls(path, dir);
    }
    if cmd == "nand-programs" {
        let path = args.get(1).ok_or("nand-programs needs the rawnand path")?;
        let keys = args.get(2).ok_or("nand-programs needs a key file")?;
        return npdm::list_nand(path, keys);
    }
    if cmd == "nand-npdm" {
        let path = args.get(1).ok_or("nand-npdm needs the rawnand path")?;
        let keys = args.get(2).ok_or("nand-npdm needs a key file")?;
        let mut ids = Vec::new();
        for a in &args[3..] {
            ids.push(u64::from_str_radix(a.trim_start_matches("0x"), 16).map_err(|_| format!("not a program id: {:?}", a))?);
        }
        if ids.is_empty() {
            ids = vec![0x0100_0000_0000_000d, 0x0100_0000_0000_1001];
        }
        return npdm::run_nand(path, keys, &ids);
    }
    if cmd == "hb" {
        return hb(&args[1..], port.unwrap_or(20181), task);
    }
    if cmd == "uart" {
        let which = args.get(1).map_or("A".to_string(), |p| p.to_ascii_uppercase());
        return uart(port.unwrap_or(20182), &which);
    }
    let port = port.unwrap_or(20180);
    let mut c = TcpStream::connect(("127.0.0.1", port))
        .map_err(|e| format!("cannot connect to 127.0.0.1:{} ({}); is the emulator running with SL_TM_PORT={}?", port, e, port))?;
    c.set_nodelay(true).ok();
    println!("connected to the console's tma (127.0.0.1:{})", port);
    let io = |e: std::io::Error| e.to_string();
    match cmd.as_str() {
        "watch" => show(&mut c, None).map_err(io),
        "send" | "file" | "beacon" | "connect" | "hello" | "packet" => {
            let version = || -> Result<i16, String> {
                args.get(1).map_or(Ok(0), |v| v.parse().map_err(|_| format!("not a version number: {:?}", v)))
            };
            let bytes = if cmd == "hello" {
                tma_packet(0xcd5e_d1b8, 0, 0, &[])
            } else if cmd == "packet" {
                let service = parse_service(args.get(1).ok_or("packet needs a service (name or hex id)")?)?;
                let command: i16 = args.get(2).map_or(Ok(0), |c| c.parse().map_err(|_| format!("not a command number: {:?}", c)))?;
                let body = match args.get(3) {
                    Some(h) => parse_hex(h)?,
                    None => Vec::new(),
                };
                request_packet(service, task, command, &body)
            } else if cmd == "beacon" {
                ctrl_packet(28, version()?)
            } else if cmd == "connect" {
                ctrl_packet(16, version()?)
            } else if cmd == "send" {
                let mut v = Vec::new();
                for a in &args[1..] {
                    v.extend(parse_hex(a)?);
                }
                v
            } else {
                let path = args.get(1).ok_or("file needs a path")?;
                std::fs::read(path).map_err(|e| format!("{}: {}", path, e))?
            };
            if bytes.is_empty() {
                return Err("nothing to send".into());
            }
            // tma reads a 32-byte header and then exactly the body it
            // announces; anything shorter makes its receive thread give up
            // (the console then needs a restart). Only whole packets go out.
            if matches!(cmd.as_str(), "send" | "file") && std::env::var_os("TM_RAW").is_none() {
                if let Err(e) = whole_packets(&bytes) {
                    return Err(format!("{} (set TM_RAW=1 to send it anyway)", e));
                }
            }
            println!("PC -> console, {} bytes:", bytes.len());
            print!("{}", dump(&bytes));
            c.write_all(&bytes).map_err(io)?;
            show(&mut c, Some(Duration::from_secs(3))).map_err(io)
        }
        _ => Err(format!("unknown command {:?}\n\n{}", cmd, USAGE)),
    }
}

/// A host bridge message for the client: u32 header length (0xffffffff:
/// a control code), u32 payload length (or the code), header, payload.
fn hb_frame(hdr: Option<&[u8]>, payload_or_code: &[u8], code: i32) -> Vec<u8> {
    let mut v = Vec::new();
    match hdr {
        None => {
            v.extend(u32::MAX.to_le_bytes());
            v.extend((code as u32).to_le_bytes());
        }
        Some(h) => {
            v.extend((h.len() as u32).to_le_bytes());
            v.extend((payload_or_code.len() as u32).to_le_bytes());
            v.extend(h);
            v.extend(payload_or_code);
        }
    }
    v
}

/// The hello of tma's session on the host bridge (channel 0x100): a u32
/// body; tma answers with a text about itself, as to the USB hello.
const HB_HELLO: u32 = 0x30eb_2f3a;

/// A data message's header: i32 total size (header and payload), u16
/// channel, u8 header size (8), 0.
fn hb_data_header(channel: u16, payload: usize) -> Vec<u8> {
    let mut h = ((payload + 8) as i32).to_le_bytes().to_vec();
    h.extend(channel.to_le_bytes());
    h.extend([8, 0]);
    h
}

/// The header that opens a channel (kind -3).
fn open_header(channel: u16) -> Vec<u8> {
    let mut h = (-3i32).to_le_bytes().to_vec();
    h.extend(channel.to_le_bytes());
    h.extend([8, 0]);
    h
}

/// A Control type 16 body naming one channel: u32 status (bit 31 set),
/// u32 count, then per entry a 12-byte descriptor (u32 length first), the
/// name (with its zero byte) padded to 4 bytes, u16 channel, u8 flags (bit 0: on) and 7 bytes.
fn announce_body(name: &str, channel: u16) -> Vec<u8> {
    let mut b = 0x8000_0000u32.to_le_bytes().to_vec();
    b.extend(1u32.to_le_bytes());
    // tma copies the name as a C string: the zero byte is part of it.
    b.extend((name.len() as u32 + 1).to_le_bytes());
    b.extend([0; 8]);
    b.extend(name.as_bytes());
    b.push(0);
    while b.len() % 4 != 0 {
        b.push(0);
    }
    b.extend(channel.to_le_bytes());
    b.push(1);
    b.extend([0; 7]);
    b
}

/// Send a Control message as tma reads it: the 8-byte header in one
/// bridge message, then the body in another (tma reads the header first,
/// then exactly the rest; one piece works as well).
fn send_ctl(c: &mut TcpStream, msg: &[u8]) -> std::io::Result<()> {
    let (head, body) = msg.split_at(8.min(msg.len()));
    c.write_all(&hb_frame(Some(&hb_data_header(1, head.len())), head, 0))?;
    if !body.is_empty() {
        std::thread::sleep(Duration::from_millis(300));
        c.write_all(&hb_frame(Some(&hb_data_header(1, body.len())), body, 0))?;
    }
    Ok(())
}

/// A Control channel message: u32 type, u32 total length, body,
/// padded to 4 bytes: tma does not take a message of another length.
fn ctl_msg(ty: u32, body: &[u8]) -> Vec<u8> {
    let n = (body.len() + 8 + 3) & !3;
    let mut m = ty.to_le_bytes().to_vec();
    m.extend((n as u32).to_le_bytes());
    m.extend(body);
    m.resize(n, 0);
    m
}

fn parse_num(v: &str) -> Result<u16, String> {
    let r = match v.strip_prefix("0x") {
        Some(h) => u16::from_str_radix(h, 16),
        None => v.parse(),
    };
    r.map_err(|_| format!("not a number: {:?}", v))
}

/// The header's fields as far as known: i32 total size (negative: channel
/// control), u16 channel, u8 header size, 0, the rest.
fn hb_describe(h: &[u8]) -> String {
    if h.len() < 8 {
        return format!("short header {:02x?}", h);
    }
    let kind = i32::from_le_bytes(h[0..4].try_into().unwrap());
    let ch = u16::from_le_bytes(h[4..6].try_into().unwrap());
    let name = match ch {
        1 => " (Control)",
        0x100 => " (tma_hb)",
        _ => "",
    };
    let rest: Vec<String> = h[6..].iter().map(|x| format!("{:02x}", x)).collect();
    format!("kind {} channel {:#x}{} rest [{}]", kind, ch, name, rest.join(" "))
}

/// Print the messages tma sends over the host bridge, for `limit` or for ever.
fn hb_show(c: &mut TcpStream, limit: Option<Duration>) -> std::io::Result<()> {
    let start = Instant::now();
    c.set_read_timeout(Some(Duration::from_millis(200)))?;
    let mut buf = Vec::new();
    let mut chunk = [0u8; 65536];
    loop {
        if limit.is_some_and(|l| start.elapsed() > l) {
            return Ok(());
        }
        match c.read(&mut chunk) {
            Ok(0) => {
                println!("(the emulator closed the connection)");
                return Ok(());
            }
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
        while buf.len() >= 8 {
            let h = u32::from_le_bytes(buf[0..4].try_into().unwrap());
            let p = u32::from_le_bytes(buf[4..8].try_into().unwrap());
            if h == u32::MAX {
                println!("console -> PC: link control code {}", p as i32);
                buf.drain(..8);
                continue;
            }
            let n = 8 + h as usize + p as usize;
            if buf.len() < n {
                break;
            }
            let hdr = &buf[8..8 + h as usize];
            let payload = &buf[8 + h as usize..n];
            println!("console -> PC: {}, payload {} bytes", hb_describe(hdr), payload.len());
            print!("{}", dump(hdr));
            print!("{}", dump(&payload[..payload.len().min(512)]));
            if hdr.len() >= 6 && hdr[4..6] == [0, 1] && payload.len() >= 32 {
                print!("{}", describe(payload));
            }
            if hdr.len() >= 6 && hdr[4..6] == [1, 0] && payload.len() >= 8 {
                let ty = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                let len = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                println!("  (Control message type {}, length {})", ty, len);
            }
            buf.drain(..n);
        }
    }
}

/// Wait for SettingsService's answer on channel 0x100 and print it.
fn hb_settings_reply(c: &mut TcpStream, limit: Duration) -> std::io::Result<()> {
    let sid = service_id("SettingsService");
    let start = Instant::now();
    c.set_read_timeout(Some(Duration::from_millis(200)))?;
    let mut buf = Vec::new();
    let mut chunk = [0u8; 65536];
    while start.elapsed() < limit {
        match c.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
        while buf.len() >= 8 {
            let h = u32::from_le_bytes(buf[0..4].try_into().unwrap());
            if h == u32::MAX {
                buf.drain(..8);
                continue;
            }
            let p = u32::from_le_bytes(buf[4..8].try_into().unwrap());
            let n = 8 + h as usize + p as usize;
            if buf.len() < n {
                break;
            }
            let payload = buf[8 + h as usize..n].to_vec();
            buf.drain(..n);
            if payload.len() < 32 || u32::from_le_bytes(payload[0..4].try_into().unwrap()) != sid {
                continue;
            }
            let body = &payload[32..];
            if body.len() < 5 {
                println!("SettingsService answered with {} bytes: {:02x?}", body.len(), body);
                return Ok(());
            }
            let op = u32::from_le_bytes(body[0..4].try_into().unwrap());
            let ok = body[4] != 0;
            println!("SettingsService: op {} {}", op, if ok { "ok" } else { "FAILED (unknown setting, or not allowed)" });
            if body.len() > 5 {
                // tma fills the 64-byte buffer with 'Y' (0x59) beyond the
                // value; its size is not sent.
                let v = &body[5..];
                let end = v.iter().rposition(|&b| b != b'Y').map_or(0, |i| i + 1);
                if !ok {
                    return Ok(());
                }
                println!("value ({} bytes before tma's 'Y' fill):", end);
                print!("{}", dump(&v[..end]));
                match end {
                    1 => println!("  = {} (u8/bool)", v[0]),
                    4 => println!("  = {} (u32)", u32::from_le_bytes(v[0..4].try_into().unwrap())),
                    _ if v[..end].ends_with(&[0]) && v[..end - 1].iter().all(|c| (0x20..0x7f).contains(c)) => {
                        println!("  = \"{}\" (string)", String::from_utf8_lossy(&v[..end - 1]))
                    }
                    _ => {}
                }
            }
            return Ok(());
        }
    }
    println!("(no answer from SettingsService; run hb start first in this emulator session)");
    Ok(())
}

/// Answer tma's HostIO requests (files on this PC, read only) and show
/// everything else it sends, for `limit`.
fn hb_serve(c: &mut TcpStream, limit: Duration) -> std::io::Result<()> {
    let mut hio = hostio::HostIo::new();
    let start = Instant::now();
    c.set_read_timeout(Some(Duration::from_millis(200)))?;
    let mut buf = Vec::new();
    let mut chunk = [0u8; 65536];
    while start.elapsed() < limit {
        match c.read(&mut chunk) {
            Ok(0) => {
                println!("(the emulator closed the connection)");
                return Ok(());
            }
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
        while buf.len() >= 8 {
            let h = u32::from_le_bytes(buf[0..4].try_into().unwrap());
            let p = u32::from_le_bytes(buf[4..8].try_into().unwrap());
            if h == u32::MAX {
                buf.drain(..8);
                continue;
            }
            let n = 8 + h as usize + p as usize;
            if buf.len() < n {
                break;
            }
            let hdr = buf[8..8 + h as usize].to_vec();
            let payload = buf[8 + h as usize..n].to_vec();
            buf.drain(..n);
            let on_session = hdr.len() >= 6 && hdr[4..6] == [0, 1];
            if on_session && payload.len() >= 32 {
                let sid = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                let task = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                let cmd = i16::from_le_bytes(payload[8..10].try_into().unwrap());
                let size = u32::from_le_bytes(payload[12..16].try_into().unwrap()) as usize;
                let body = &payload[32..(32 + size).min(payload.len())];
                if sid == hostio::SERVICE && payload[10] != 0 {
                    let (answers, what) = hio.handle(cmd, body);
                    println!("HostIO task {:#x}: {}", task, what);
                    for answer in answers {
                        let mut pkt = tma_packet(sid, task, cmd, &answer);
                        pkt[10] = 0;
                        c.write_all(&hb_frame(Some(&hb_data_header(0x100, pkt.len())), &pkt, 0))?;
                    }
                    continue;
                }
                if sid == service_id("HTCSService") {
                    continue;
                }
            }
            println!("console -> PC: {}, payload {} bytes", hb_describe(&hdr), payload.len());
            if payload.len() >= 32 {
                print!("{}", describe(&payload));
                print!("{}", dump(&payload[32..payload.len().min(32 + 256)]));
            } else {
                print!("{}", dump(&payload));
            }
        }
    }
    Ok(())
}

fn hb(args: &[String], port: u16, task: u32) -> Result<(), String> {
    let io = |e: std::io::Error| e.to_string();
    let mut c = TcpStream::connect(("127.0.0.1", port))
        .map_err(|e| format!("cannot connect to 127.0.0.1:{} ({}); is the emulator running with SL_HB_PORT={}?", port, e, port))?;
    c.set_nodelay(true).ok();
    println!("connected to the console's host bridge (127.0.0.1:{})", port);
    match args.first().map(String::as_str) {
        Some("watch") | None => hb_show(&mut c, None).map_err(io),
        Some("send") => {
            let hdr = parse_hex(args.get(1).ok_or("hb send needs a header (hex, at least 8 bytes)")?)?;
            if hdr.len() < 8 {
                return Err("tma wants a header of at least 8 bytes".into());
            }
            let payload = match args.get(2) {
                Some(p) => parse_hex(p)?,
                None => Vec::new(),
            };
            println!("PC -> console: {}, payload {} bytes", hb_describe(&hdr), payload.len());
            c.write_all(&hb_frame(Some(&hdr), &payload, 0)).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(3))).map_err(io)
        }
        Some("hello") | Some("packet") => {
            // A tma packet on channel 1 ("Control"), as over USB.
            let pkt = if args[0] == "hello" {
                tma_packet(HB_HELLO, 0, 0, &[0; 4])
            } else {
                let service = parse_service(args.get(1).ok_or("hb packet needs a service (name or hex id)")?)?;
                let command: i16 = args.get(2).map_or(Ok(0), |c| c.parse().map_err(|_| format!("not a command number: {:?}", c)))?;
                let body = match args.get(3) {
                    Some(h) => parse_hex(h)?,
                    None => Vec::new(),
                };
                request_packet(service, task, command, &body)
            };
            // tma's packets go on channel 0x100 (tma_hb, see hb start).
            let hdr = hb_data_header(0x100, pkt.len());
            println!("PC -> console: {}, payload {} bytes", hb_describe(&hdr), pkt.len());
            print!("{}", dump(&pkt));
            c.write_all(&hb_frame(Some(&hdr), &pkt, 0)).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(5))).map_err(io)
        }
        Some("open") => {
            let ch: u16 = args.get(1).map_or(Ok(1), |v| parse_num(v))?;
            let mut hdr = (-3i32).to_le_bytes().to_vec();
            hdr.extend(ch.to_le_bytes());
            hdr.extend([8, 0]);
            println!("PC -> console: {}", hb_describe(&hdr));
            c.write_all(&hb_frame(Some(&hdr), &[0], 0)).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(3))).map_err(io)
        }
        Some("get") | Some("set") => {
            // SettingsService: u32 op (2 get, 1 set), name and key as C
            // strings, for a set the 64-byte value. tma answers u32 op,
            // u8 ok and for a get the 64-byte value.
            let name = args.get(1).ok_or("hb get/set needs a settings name and a key")?;
            let key = args.get(2).ok_or("hb get/set needs a settings name and a key")?;
            let set = args[0] == "set";
            let mut body = (if set { 1u32 } else { 2u32 }).to_le_bytes().to_vec();
            for s in [name, key] {
                if s.len() >= 64 {
                    return Err(format!("{:?} is too long (at most 63 bytes)", s));
                }
                body.extend(s.as_bytes());
                body.push(0);
            }
            if set {
                let v = parse_hex(args.get(3).ok_or("hb set needs a value (hex, at most 64 bytes)")?)?;
                if v.len() > 64 {
                    return Err("the value is at most 64 bytes".into());
                }
                let mut v64 = v.clone();
                v64.resize(64, 0);
                body.extend(v64);
            }
            let pkt = request_packet(service_id("SettingsService"), task, 0, &body);
            println!("PC -> console: SettingsService {} {}!{}", if set { "set" } else { "get" }, name, key);
            c.write_all(&hb_frame(Some(&hb_data_header(0x100, pkt.len())), &pkt, 0)).map_err(io)?;
            hb_settings_reply(&mut c, Duration::from_secs(5)).map_err(io)
        }
        Some("launch") => {
            // DebugService op 1 (LoadExe): u32 op, u64 0, the program's path
            // and its arguments as C strings (at most 1024 bytes each). tma
            // has dmnt load it; dmnt reads the file from the PC through
            // HostIO, so watch what tma asks for.
            let path = args.get(1).ok_or("hb launch needs the program's path (as the PC would give it)")?;
            let argv = args.get(2).map(String::as_str).unwrap_or("");
            if path.len() >= 1024 || argv.len() >= 1024 {
                return Err("path and arguments are at most 1023 bytes".into());
            }
            let mut body = 1u32.to_le_bytes().to_vec();
            body.extend(0u64.to_le_bytes());
            body.extend(path.as_bytes());
            body.push(0);
            body.extend(argv.as_bytes());
            body.push(0);
            let pkt = request_packet(service_id("DebugService"), task, 1, &body);
            println!("PC -> console: DebugService LoadExe {:?} {:?}; serving HostIO (Ctrl+C to stop)", path, argv);
            c.write_all(&hb_frame(Some(&hb_data_header(0x100, pkt.len())), &pkt, 0)).map_err(io)?;
            hb_serve(&mut c, Duration::from_secs(600)).map_err(io)
        }
        Some("ctl") => {
            // A Control channel message: u32 type, u32 total length, body.
            let ty: u32 = args.get(1).and_then(|v| v.parse().ok()).ok_or("hb ctl needs a type number")?;
            let body = match args.get(2) {
                Some(h) => parse_hex(h)?,
                None => Vec::new(),
            };
            let msg = ctl_msg(ty, &body);
            println!("PC -> console: Control type {} ({} bytes)", ty, msg.len());
            send_ctl(&mut c, &msg).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(4))).map_err(io)
        }
        Some("start") => {
            // Open Control, announce the "tma_hb" channel (0x100) with a
            // type 16 message, open it, then say hello on it.
            let step = |c: &mut TcpStream, what: &str, hdr: Vec<u8>, payload: Vec<u8>, wait: u64| -> Result<(), String> {
                println!("\n=== PC -> console: {}", what);
                c.write_all(&hb_frame(Some(&hdr), &payload, 0)).map_err(io)?;
                hb_show(c, Some(Duration::from_secs(wait))).map_err(io)
            };
            step(&mut c, "open channel 1 (Control)", open_header(1), vec![0], 2)?;
            // Type 9 sets up what creates named channels.
            let msg = ctl_msg(9, &[]);
            step(&mut c, "Control type 9", hb_data_header(1, msg.len()), msg, 2)?;
            let msg = ctl_msg(16, &announce_body("tma_hb", 0x100));
            println!("\n=== PC -> console: Control type 16: channel \"tma_hb\" is 0x100 (header, then body)");
            send_ctl(&mut c, &msg).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(3))).map_err(io)?;
            step(&mut c, "open channel 0x100 (tma_hb)", open_header(0x100), vec![0], 3)?;
            // The session's hello: tma answers with what it is (as the USB
            // hello) and from then on serves.
            let pkt = tma_packet(HB_HELLO, 0, 0, &[0; 4]);
            step(&mut c, "hello (0x30eb2f3a) on channel 0x100", hb_data_header(0x100, pkt.len()), pkt, 4)?;
            let pkt = request_packet(service_id("TMADiagnosticsService"), 1, 69, &[0, 0, 0, 0]);
            step(&mut c, "TMADiagnosticsService command 69 on channel 0x100", hb_data_header(0x100, pkt.len()), pkt, 5)
        }
        Some("probe") => {
            // Open channel 1, then each Control type tma handles, header only.
            let mut open = (-3i32).to_le_bytes().to_vec();
            open.extend([1, 0, 8, 0]);
            println!("PC -> console: open channel 1");
            c.write_all(&hb_frame(Some(&open), &[0], 0)).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(2))).map_err(io)?;
            for ty in [4u32, 6, 7, 8, 9, 16, 20, 5] {
                let msg = ctl_msg(ty, &[]);
                println!("\n=== PC -> console: Control type {} (header only)", ty);
                c.write_all(&hb_frame(Some(&hb_data_header(1, msg.len())), &msg, 0)).map_err(io)?;
                hb_show(&mut c, Some(Duration::from_secs(2))).map_err(io)?;
            }
            Ok(())
        }
        Some("control") => {
            let code: i32 = args.get(1).and_then(|v| v.parse().ok()).ok_or("hb control needs a number")?;
            c.write_all(&hb_frame(None, &[], code)).map_err(io)?;
            hb_show(&mut c, Some(Duration::from_secs(3))).map_err(io)
        }
        Some(o) => Err(format!("unknown hb command {:?}\n\n{}", o, USAGE)),
    }
}

/// `sd-ls`: an SD card image's tree below `dir`, with sizes.
fn sd_ls(path: &str, dir: &str) -> Result<(), String> {
    let mut fat = nandfs::Fat::open(nandfs::Part::sd(path)?)?;
    let start = fat.dir(dir)?;
    println!("{}/", dir.trim_end_matches('/'));
    let (mut files, mut bytes) = (0u64, 0u64);
    fn walk(fat: &mut nandfs::Fat, c: u32, depth: usize, files: &mut u64, bytes: &mut u64) -> Result<(), String> {
        let mut entries = fat.list(c)?;
        entries.sort_by(|a, b| a.0.to_lowercase().cmp(&b.0.to_lowercase()));
        for e in entries {
            let indent = "  ".repeat(depth);
            // A content split in parts is a folder named *.nca.
            if e.3 && e.0.to_ascii_lowercase().ends_with(".nca") {
                let size: u64 = fat.nca_parts(&e)?.iter().map(|p| p.1 as u64).sum();
                println!("{}{}  {} bytes (in parts)", indent, e.0, size);
                *files += 1;
                *bytes += size;
            } else if e.3 {
                println!("{}{}/", indent, e.0);
                if depth < 6 {
                    walk(fat, e.1, depth + 1, files, bytes)?;
                }
            } else {
                println!("{}{}  {} bytes", indent, e.0, e.2);
                *files += 1;
                *bytes += e.2 as u64;
            }
        }
        Ok(())
    }
    walk(&mut fat, start, 1, &mut files, &mut bytes)?;
    println!("{} files, {:.1} MiB", files, bytes as f64 / (1 << 20) as f64);
    Ok(())
}

/// Typed lines as a terminal sends them: Enter is a carriage return.
fn typed(line: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(line.len());
    let mut i = 0;
    while i < line.len() {
        match line[i] {
            b'\r' if line.get(i + 1) == Some(&b'\n') => {
                out.push(b'\r');
                i += 1;
            }
            b'\n' => out.push(b'\r'),
            c => out.push(c),
        }
        i += 1;
    }
    out
}

/// `uart`: follow one of the console's UARTs (SL_UART_PORT).
fn uart(port: u16, which: &str) -> Result<(), String> {
    let mut c = TcpStream::connect(("127.0.0.1", port))
        .map_err(|e| format!("cannot connect to 127.0.0.1:{} ({}); is the emulator running with SL_UART_PORT={}?", port, e, port))?;
    c.set_nodelay(true).ok();
    c.write_all(format!("{}\n", which).as_bytes()).map_err(|e| e.to_string())?;
    eprintln!("switch-lle-tm: following uart{} (Ctrl+C to stop)", which);
    let mut w = c.try_clone().map_err(|e| e.to_string())?;
    std::thread::spawn(move || {
        let mut stdin = std::io::stdin();
        let mut buf = [0u8; 1024];
        loop {
            match stdin.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => {
                    if w.write_all(&typed(&buf[..n])).is_err() {
                        break;
                    }
                }
            }
        }
    });
    let mut out = std::io::stdout();
    let mut buf = [0u8; 4096];
    loop {
        match c.read(&mut buf) {
            Ok(0) => {
                eprintln!("\nswitch-lle-tm: the emulator closed the connection");
                return Ok(());
            }
            Ok(n) => {
                // Carriage returns alone would overwrite lines on some terminals.
                let text: Vec<u8> = buf[..n].iter().copied().filter(|&b| b != b'\r').collect();
                out.write_all(&text).map_err(|e| e.to_string())?;
                out.flush().ok();
            }
            Err(e) => return Err(e.to_string()),
        }
    }
}

fn main() {
    if let Err(e) = run() {
        eprintln!("switch-lle-tm: {}", e);
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn hex_and_dump() {
        assert_eq!(super::parse_hex("01 0a:ff").unwrap(), vec![1, 10, 255]);
        assert!(super::parse_hex("abc").is_err());
        let p = super::tma_packet(0xcd5e_d1b8, 0, 3, b"hi");
        assert!(super::whole_packets(&p).is_ok());
        assert!(super::whole_packets(&p[..4]).is_err());
        assert!(super::whole_packets(&p[..33]).is_err());
        assert_eq!((p.len(), &p[..4], &p[8..10], &p[12..16]), (34, &[0xb8, 0xd1, 0x5e, 0xcd][..], &[3, 0][..], &[2, 0, 0, 0][..]));
        let d = super::describe(&p);
        assert!(d.contains("service 0xcd5ed1b8") && d.contains("body text: hi"), "{}", d);
        assert_eq!(super::service_id("HTCSService"), 0xb644_d830);
        assert_eq!(super::service_id("HostIOService"), 0x5fae_4d7e);
        assert_eq!(super::parse_service("0x5fae4d7e"), Ok(0x5fae_4d7e));
        assert_eq!(super::parse_service("HostIOService"), Ok(0x5fae_4d7e));
        assert_eq!(super::service_name(0xb644_d830), Some("HTCSService"));
        let b = super::ctrl_packet(28, 1);
        assert_eq!(b.len(), 32);
        assert_eq!(&b[..4], &[0x37, 0x56, 0x82, 0x78]);
        assert_eq!(&b[16..20], &[1, 0, 28, 0]);
        assert!(super::dump(b"AB\x00").contains("41 42 00"));
        assert_eq!(super::typed(b"ls\r\nx\n"), b"ls\rx\r");
    }
}
