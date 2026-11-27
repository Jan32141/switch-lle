//! A small X11 client that shows the emulated screen in a window.
//!
//! It speaks the X11 wire protocol directly over the display socket (no
//! Xlib / third-party crates): connection setup with MIT-MAGIC-COOKIE-1
//! authentication, CreateWindow, PutImage (split into strips that fit the
//! server's maximum request size) and a non-blocking event reader for the
//! close button, mouse and keyboard. Works on X11 desktops and on Wayland
//! through XWayland.

use std::io::{Read, Write};
use std::os::unix::net::UnixStream;

use super::Event;

enum Conn {
    Unix(UnixStream),
    Tcp(std::net::TcpStream),
}

impl Conn {
    fn write_all(&mut self, b: &[u8]) -> std::io::Result<()> {
        match self {
            Conn::Unix(s) => s.write_all(b),
            Conn::Tcp(s) => s.write_all(b),
        }
    }
    fn read_exact(&mut self, b: &mut [u8]) -> std::io::Result<()> {
        match self {
            Conn::Unix(s) => s.read_exact(b),
            Conn::Tcp(s) => s.read_exact(b),
        }
    }
    fn read(&mut self, b: &mut [u8]) -> std::io::Result<usize> {
        match self {
            Conn::Unix(s) => s.read(b),
            Conn::Tcp(s) => s.read(b),
        }
    }
    fn set_nonblocking(&self, v: bool) -> std::io::Result<()> {
        match self {
            Conn::Unix(s) => s.set_nonblocking(v),
            Conn::Tcp(s) => s.set_nonblocking(v),
        }
    }
}

pub struct Window {
    conn: Conn,
    window: u32,
    gc: u32,
    depth: u8,
    pub width: u32,
    pub height: u32,
    max_request_bytes: usize,
    wm_protocols: u32,
    wm_delete: u32,
    rx: Vec<u8>,
    image: Vec<u8>,
}

fn pad4(n: usize) -> usize {
    (4 - n % 4) % 4
}

fn push_padded(v: &mut Vec<u8>, data: &[u8]) {
    v.extend_from_slice(data);
    v.extend(std::iter::repeat_n(0u8, pad4(data.len())));
}

fn u16le(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

fn u32le(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}

/// Parse $DISPLAY into (host, display number). Empty host = local socket.
fn parse_display(d: &str) -> Option<(String, u32)> {
    let (host, rest) = d.rsplit_once(':')?;
    let num = rest.split('.').next()?.parse().ok()?;
    let host = if host == "unix" { String::new() } else { host.to_string() };
    Some((host, num))
}

/// Find an MIT-MAGIC-COOKIE-1 for this display in ~/.Xauthority.
fn find_cookie(display: u32) -> Option<Vec<u8>> {
    let path = std::env::var_os("XAUTHORITY")
        .map(std::path::PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| std::path::Path::new(&h).join(".Xauthority")))?;
    let data = std::fs::read(path).ok()?;
    let hostname = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default().trim().to_string();
    let want = display.to_string();
    let mut fallback = None;
    let mut p = 0;
    let field = |p: &mut usize| -> Option<Vec<u8>> {
        if *p + 2 > data.len() {
            return None;
        }
        let n = u16::from_be_bytes([data[*p], data[*p + 1]]) as usize;
        *p += 2;
        let v = data.get(*p..*p + n)?.to_vec();
        *p += n;
        Some(v)
    };
    while p + 2 <= data.len() {
        let family = u16::from_be_bytes([data[p], data[p + 1]]);
        p += 2;
        let (Some(addr), Some(num), Some(name), Some(cookie)) =
            (field(&mut p), field(&mut p), field(&mut p), field(&mut p))
        else {
            break;
        };
        if name != b"MIT-MAGIC-COOKIE-1" || !(num.is_empty() || num == want.as_bytes()) {
            continue;
        }
        let host_match = family == 65535 || (family == 256 && addr == hostname.as_bytes());
        if host_match {
            return Some(cookie);
        }
        fallback.get_or_insert(cookie);
    }
    fallback
}

impl Window {
    /// Open a window of `width`×`height` on $DISPLAY.
    pub fn open(title: &str, width: u32, height: u32) -> Result<Window, String> {
        let display =
            std::env::var("DISPLAY").map_err(|_| "DISPLAY is not set (no X11/XWayland session)".to_string())?;
        let (host, num) = parse_display(&display).ok_or_else(|| format!("cannot parse DISPLAY={}", display))?;
        let mut conn = if host.is_empty() {
            // The usual socket, then $TMPDIR's (Termux:X11 on Android, which
            // has no writable /tmp).
            let mut paths = vec![format!("/tmp/.X11-unix/X{}", num)];
            if let Ok(t) = std::env::var("TMPDIR") {
                paths.push(format!("{}/.X11-unix/X{}", t.trim_end_matches('/'), num));
            }
            let mut last = String::new();
            let mut stream = None;
            for path in &paths {
                match UnixStream::connect(path) {
                    Ok(s) => {
                        stream = Some(s);
                        break;
                    }
                    Err(e) => last = format!("{}: {}", path, e),
                }
            }
            Conn::Unix(stream.ok_or(last)?)
        } else {
            let addr = format!("{}:{}", host, 6000 + num);
            Conn::Tcp(std::net::TcpStream::connect(&addr).map_err(|e| format!("{}: {}", addr, e))?)
        };

        // --- connection setup -------------------------------------------
        let cookie = find_cookie(num);
        let (auth_name, auth_data): (&[u8], Vec<u8>) = match &cookie {
            Some(c) => (b"MIT-MAGIC-COOKIE-1", c.clone()),
            None => (b"", Vec::new()),
        };
        let mut req = vec![b'l', 0];
        req.extend_from_slice(&11u16.to_le_bytes());
        req.extend_from_slice(&0u16.to_le_bytes());
        req.extend_from_slice(&(auth_name.len() as u16).to_le_bytes());
        req.extend_from_slice(&(auth_data.len() as u16).to_le_bytes());
        req.extend_from_slice(&[0, 0]);
        push_padded(&mut req, auth_name);
        push_padded(&mut req, &auth_data);
        conn.write_all(&req).map_err(|e| e.to_string())?;
        let mut hdr = [0u8; 8];
        conn.read_exact(&mut hdr).map_err(|e| e.to_string())?;
        let extra = u16le(&hdr, 6) as usize * 4;
        let mut body = vec![0u8; extra];
        conn.read_exact(&mut body).map_err(|e| e.to_string())?;
        if hdr[0] != 1 {
            let reason = String::from_utf8_lossy(&body[..(hdr[1] as usize).min(body.len())]).into_owned();
            return Err(format!("X server refused the connection: {}", reason));
        }
        let id_base = u32le(&body, 4);
        let vendor_len = u16le(&body, 16) as usize;
        let max_request_units = u16le(&body, 18) as usize;
        let num_formats = body[21] as usize;
        let mut o = 32 + vendor_len + pad4(vendor_len);
        let mut bpp_for_depth = std::collections::HashMap::new();
        for _ in 0..num_formats {
            bpp_for_depth.insert(body[o], body[o + 1]);
            o += 8;
        }
        let root = u32le(&body, o);
        let root_depth = body[o + 38];
        if bpp_for_depth.get(&root_depth) != Some(&32) {
            return Err(format!("unsupported X visual: depth {} without 32 bits per pixel", root_depth));
        }

        let mut w = Window {
            conn,
            window: id_base | 1,
            gc: id_base | 2,
            depth: root_depth,
            width,
            height,
            max_request_bytes: max_request_units * 4,
            wm_protocols: 0,
            wm_delete: 0,
            rx: Vec::new(),
            image: Vec::new(),
        };

        // CreateWindow: background black, events we care about.
        let event_mask: u32 = 0x1 | 0x2 | 0x4 | 0x8 | 0x40 | 0x8000 | 0x20000;
        let mut r = vec![1u8, 0, 10, 0];
        r.extend_from_slice(&w.window.to_le_bytes());
        r.extend_from_slice(&root.to_le_bytes());
        r.extend_from_slice(&[0, 0, 0, 0]); // x, y
        r.extend_from_slice(&(width as u16).to_le_bytes());
        r.extend_from_slice(&(height as u16).to_le_bytes());
        r.extend_from_slice(&0u16.to_le_bytes()); // border
        r.extend_from_slice(&1u16.to_le_bytes()); // InputOutput
        r.extend_from_slice(&0u32.to_le_bytes()); // visual: CopyFromParent
        r.extend_from_slice(&(0x2u32 | 0x800).to_le_bytes());
        r.extend_from_slice(&0u32.to_le_bytes()); // background pixel
        r.extend_from_slice(&event_mask.to_le_bytes());
        w.send(&r)?;

        w.set_string_property(39, 31, title.as_bytes())?; // WM_NAME, STRING
                                                          // Fixed size: WM_NORMAL_HINTS with min = max = size.
        let mut hints = [0u32; 18];
        hints[0] = (1 << 4) | (1 << 5); // PMinSize | PMaxSize
        hints[5] = width;
        hints[6] = height;
        hints[7] = width;
        hints[8] = height;
        let hints: Vec<u8> = hints.iter().flat_map(|v| v.to_le_bytes()).collect();
        w.change_property(40, 41, 32, &hints)?; // WM_NORMAL_HINTS, WM_SIZE_HINTS

        w.wm_protocols = w.intern_atom("WM_PROTOCOLS")?;
        w.wm_delete = w.intern_atom("WM_DELETE_WINDOW")?;
        let del = w.wm_delete.to_le_bytes();
        w.change_property(w.wm_protocols, 4, 32, &del)?; // type ATOM

        if let Err(e) = w.detectable_auto_repeat() {
            crate::warn!("window: no detectable key auto-repeat ({}); held keys may stutter", e);
        }

        // CreateGC without graphics exposures
        let mut r = vec![55u8, 0, 5, 0];
        r.extend_from_slice(&w.gc.to_le_bytes());
        r.extend_from_slice(&w.window.to_le_bytes());
        r.extend_from_slice(&0x10000u32.to_le_bytes());
        r.extend_from_slice(&0u32.to_le_bytes());
        w.send(&r)?;

        // MapWindow
        let mut r = vec![8u8, 0, 2, 0];
        r.extend_from_slice(&w.window.to_le_bytes());
        w.send(&r)?;
        w.conn.set_nonblocking(true).map_err(|e| e.to_string())?;
        Ok(w)
    }

    fn send(&mut self, r: &[u8]) -> Result<(), String> {
        self.conn.set_nonblocking(false).ok();
        let res = self.conn.write_all(r).map_err(|e| format!("X11 write failed: {}", e));
        self.conn.set_nonblocking(true).ok();
        res
    }

    fn change_property(&mut self, prop: u32, typ: u32, format: u8, data: &[u8]) -> Result<(), String> {
        let units = data.len() / (format as usize / 8);
        let len = 6 + (data.len() + pad4(data.len())) / 4;
        let mut r = vec![18u8, 0];
        r.extend_from_slice(&(len as u16).to_le_bytes());
        r.extend_from_slice(&self.window.to_le_bytes());
        r.extend_from_slice(&prop.to_le_bytes());
        r.extend_from_slice(&typ.to_le_bytes());
        r.extend_from_slice(&[format, 0, 0, 0]);
        r.extend_from_slice(&(units as u32).to_le_bytes());
        push_padded(&mut r, data);
        self.send(&r)
    }

    fn set_string_property(&mut self, prop: u32, typ: u32, s: &[u8]) -> Result<(), String> {
        self.change_property(prop, typ, 8, s)
    }

    /// Send a request and wait for its reply (only used during setup):
    /// the 32-byte reply head plus any extra data.
    fn request(&mut self, r: &[u8]) -> Result<Vec<u8>, String> {
        self.send(r)?;
        self.conn.set_nonblocking(false).ok();
        let res = loop {
            let mut ev = [0u8; 32];
            if let Err(e) = self.conn.read_exact(&mut ev) {
                break Err(e.to_string());
            }
            match ev[0] {
                1 => {
                    let extra = u32le(&ev, 4) as usize * 4;
                    let mut v = ev.to_vec();
                    v.resize(32 + extra, 0);
                    break self.conn.read_exact(&mut v[32..]).map(|_| v).map_err(|e| e.to_string());
                }
                0 => break Err(format!("X11 error {} (request opcode {})", ev[1], ev[10])),
                _ => self.rx.extend_from_slice(&ev), // keep early events
            }
        };
        self.conn.set_nonblocking(true).ok();
        res
    }

    /// InternAtom (synchronous; only used during setup).
    fn intern_atom(&mut self, name: &str) -> Result<u32, String> {
        let len = 2 + (name.len() + pad4(name.len())) / 4;
        let mut r = vec![16u8, 0];
        r.extend_from_slice(&(len as u16).to_le_bytes());
        r.extend_from_slice(&(name.len() as u16).to_le_bytes());
        r.extend_from_slice(&[0, 0]);
        push_padded(&mut r, name.as_bytes());
        Ok(u32le(&self.request(&r)?, 8))
    }

    /// Ask the server (XKB) not to send a release before each auto-repeated
    /// press, so a held key arrives as one press, repeats of it and one
    /// release ("detectable auto-repeat", as SDL and GLFW do).
    fn detectable_auto_repeat(&mut self) -> Result<(), String> {
        let name = b"XKEYBOARD";
        let mut r = vec![98u8, 0];
        r.extend_from_slice(&((2 + (name.len() + pad4(name.len())) / 4) as u16).to_le_bytes());
        r.extend_from_slice(&(name.len() as u16).to_le_bytes());
        r.extend_from_slice(&[0, 0]);
        push_padded(&mut r, name);
        let q = self.request(&r)?;
        if q[8] == 0 {
            return Err("no XKEYBOARD extension".into());
        }
        let xkb = q[9];
        // XkbUseExtension 1.0
        let u = self.request(&[xkb, 0, 2, 0, 1, 0, 0, 0])?;
        if u[1] == 0 {
            return Err("XKB 1.0 not supported".into());
        }
        // XkbPerClientFlags: core keyboard, change = value = DetectableAutoRepeat.
        let mut r = vec![xkb, 21, 7, 0, 0x00, 0x01, 0, 0];
        for v in [1u32, 1, 0, 0, 0] {
            r.extend_from_slice(&v.to_le_bytes());
        }
        let f = self.request(&r)?;
        if u32le(&f, 12) & 1 == 0 {
            return Err("the server refused it".into());
        }
        Ok(())
    }

    /// Show an RGB image of exactly `width`×`height` pixels.
    pub fn present(&mut self, rgb: &[u8]) -> Result<(), String> {
        let (w, h) = (self.width as usize, self.height as usize);
        if rgb.len() < w * h * 3 {
            return Err("image size mismatch".into());
        }
        self.image.clear();
        self.image.reserve(w * h * 4);
        for p in rgb[..w * h * 3].chunks_exact(3) {
            self.image.extend_from_slice(&[p[2], p[1], p[0], 0]);
        }
        let row_bytes = w * 4;
        let rows_per_req = ((self.max_request_bytes - 24) / row_bytes).max(1);
        let mut y = 0;
        let mut batch = Vec::new();
        while y < h {
            let rows = rows_per_req.min(h - y);
            let data = &self.image[y * row_bytes..(y + rows) * row_bytes];
            let len = 6 + data.len() / 4;
            batch.clear();
            batch.extend_from_slice(&[72u8, 2]); // PutImage, ZPixmap
            batch.extend_from_slice(&(len as u16).to_le_bytes());
            batch.extend_from_slice(&self.window.to_le_bytes());
            batch.extend_from_slice(&self.gc.to_le_bytes());
            batch.extend_from_slice(&(w as u16).to_le_bytes());
            batch.extend_from_slice(&(rows as u16).to_le_bytes());
            batch.extend_from_slice(&0i16.to_le_bytes());
            batch.extend_from_slice(&(y as i16).to_le_bytes());
            batch.extend_from_slice(&[0, self.depth, 0, 0]);
            batch.extend_from_slice(data);
            let b = std::mem::take(&mut batch);
            self.send(&b)?;
            batch = b;
            y += rows;
        }
        Ok(())
    }

    /// Drain pending events without blocking.
    pub fn poll_events(&mut self) -> Vec<Event> {
        let mut buf = [0u8; 4096];
        loop {
            match self.conn.read(&mut buf) {
                Ok(0) => {
                    self.rx.clear();
                    return vec![Event::Close]; // server went away
                }
                Ok(n) => self.rx.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => return vec![Event::Close],
            }
        }
        let (out, consumed) = parse_events(&self.rx, self.wm_protocols, self.wm_delete);
        self.rx.drain(..consumed);
        out
    }
}

/// Decode the complete X11 events at the start of `rx`; returns them and
/// the number of bytes they took.
fn parse_events(rx: &[u8], wm_protocols: u32, wm_delete: u32) -> (Vec<Event>, usize) {
    let mut out = Vec::new();
    let mut consumed = 0;
    while rx.len() - consumed >= 32 {
        let ev = &rx[consumed..consumed + 32];
        let code = ev[0] & 0x7f;
        let mut size = 32;
        match code {
            0 => crate::debug!("X11 error code {} (request opcode {})", ev[1], ev[10]),
            1 => size += u32le(ev, 4) as usize * 4,
            // A held key auto-repeats as a release immediately followed
            // by a press of the same key with the same timestamp: drop
            // both, or a long press turns into a string of short taps.
            3 if rx.len() - consumed >= 64 && {
                let next = &rx[consumed + 32..consumed + 64];
                next[0] & 0x7f == 2 && next[1] == ev[1] && next[4..8] == ev[4..8]
            } =>
            {
                size = 64
            }
            2 | 3 => out.push(Event::Key { keycode: ev[1], pressed: code == 2 }),
            4 | 5 => out.push(Event::Button {
                x: u16le(ev, 24) as i16 as i32,
                y: u16le(ev, 26) as i16 as i32,
                button: ev[1],
                pressed: code == 4,
            }),
            6 => out.push(Event::Motion {
                x: u16le(ev, 24) as i16 as i32,
                y: u16le(ev, 26) as i16 as i32,
                buttons: u16le(ev, 28),
            }),
            33 if u32le(ev, 8) == wm_protocols && u32le(ev, 12) == wm_delete => out.push(Event::Close),
            _ => {}
        }
        if rx.len() - consumed < size {
            break;
        }
        consumed += size;
    }
    (out, consumed)
}

#[cfg(test)]
mod tests {
    #[test]
    fn display_parsing() {
        assert_eq!(super::parse_display(":0"), Some((String::new(), 0)));
        assert_eq!(super::parse_display(":1.0"), Some((String::new(), 1)));
        assert_eq!(super::parse_display("localhost:10.0"), Some(("localhost".into(), 10)));
        assert_eq!(super::parse_display("unix:2"), Some((String::new(), 2)));
    }

    fn key(code: u8, keycode: u8, time: u32) -> [u8; 32] {
        let mut e = [0u8; 32];
        e[0] = code;
        e[1] = keycode;
        e[4..8].copy_from_slice(&time.to_le_bytes());
        e
    }

    #[test]
    fn auto_repeat_pairs_are_dropped() {
        use super::Event;
        // Press, two auto-repeat release+press pairs, real release later.
        let mut rx = Vec::new();
        for e in [key(2, 43, 10), key(3, 43, 500), key(2, 43, 500), key(3, 43, 530), key(2, 43, 530), key(3, 43, 900)] {
            rx.extend_from_slice(&e);
        }
        let (ev, used) = super::parse_events(&rx, 0, 0);
        assert_eq!(used, rx.len());
        let keys: Vec<_> = ev.iter().map(|e| match e {
            Event::Key { keycode, pressed } => (*keycode, *pressed),
            _ => panic!(),
        }).collect();
        assert_eq!(keys, [(43, true), (43, false)]);
        // A real release and a later press stay separate.
        let mut rx = Vec::new();
        rx.extend_from_slice(&key(3, 43, 100));
        rx.extend_from_slice(&key(2, 43, 140));
        assert_eq!(super::parse_events(&rx, 0, 0).0.len(), 2);
    }
}
