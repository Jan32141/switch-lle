//! switch-lle-tm: talk to a development unit's target manager agent (tma)
//! over its USB data endpoints, through the emulator's TM bridge
//! (SL_TM_PORT). Our own tool, written from what goes over the wire.
//!
//! For now it is a probe to learn the protocol by:
//!   switch-lle-tm [--port N] watch              show what the console sends
//!   switch-lle-tm [--port N] send <hex> [...]   send bytes, then show replies
//!   switch-lle-tm [--port N] file <path>        send a file's bytes, show replies
//!   switch-lle-tm [--port N] beacon|connect     a control packet (below), show replies
//!
//! Control packets use the 32-byte header of the host-target protocol as
//! Atmosphère's open reimplementation (htclow ctrl) lays it out: signature
//! 0x78825637, sequence id, reserved, body size, version (s16), packet type
//! (u16: 16 ConnectFromHost, 28 BeaconQuery), channel (u32), share (u64).

use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};

const USAGE: &str = "\
switch-lle-tm - talk to a development unit's tma over the emulator's USB bridge

Start the emulator with SL_TM_PORT=<port> (and the dev kit on USB), then:
    switch-lle-tm [--port N] watch              show what the console sends
    switch-lle-tm [--port N] send <hex> [...]   send bytes (e.g. 01020304), show replies
    switch-lle-tm [--port N] file <path>        send a file's bytes, show replies
    switch-lle-tm [--port N] beacon [version]   ask the console who it is (BeaconQuery)
    switch-lle-tm [--port N] connect [version]  start a session (ConnectFromHost)

The default port is 20180.";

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
                std::io::stdout().flush()?;
            }
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
    }
}

fn run() -> Result<(), String> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut port = 20180u16;
    if let Some(i) = args.iter().position(|a| a == "--port") {
        port = args.get(i + 1).and_then(|p| p.parse().ok()).ok_or("--port needs a number")?;
        args.drain(i..i + 2);
    }
    let Some(cmd) = args.first().cloned() else {
        println!("{}", USAGE);
        return Ok(());
    };
    let mut c = TcpStream::connect(("127.0.0.1", port))
        .map_err(|e| format!("cannot connect to 127.0.0.1:{} ({}); is the emulator running with SL_TM_PORT={}?", port, e, port))?;
    c.set_nodelay(true).ok();
    println!("connected to the console's tma (127.0.0.1:{})", port);
    let io = |e: std::io::Error| e.to_string();
    match cmd.as_str() {
        "watch" => show(&mut c, None).map_err(io),
        "send" | "file" | "beacon" | "connect" => {
            let version = || -> Result<i16, String> {
                args.get(1).map_or(Ok(0), |v| v.parse().map_err(|_| format!("not a version number: {:?}", v)))
            };
            let bytes = if cmd == "beacon" {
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
            println!("PC -> console, {} bytes:", bytes.len());
            print!("{}", dump(&bytes));
            c.write_all(&bytes).map_err(io)?;
            show(&mut c, Some(Duration::from_secs(3))).map_err(io)
        }
        _ => Err(format!("unknown command {:?}\n\n{}", cmd, USAGE)),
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
        let b = super::ctrl_packet(28, 1);
        assert_eq!(b.len(), 32);
        assert_eq!(&b[..4], &[0x37, 0x56, 0x82, 0x78]);
        assert_eq!(&b[16..20], &[1, 0, 28, 0]);
        assert!(super::dump(b"AB\x00").contains("41 42 00"));
    }
}
