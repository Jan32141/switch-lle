//! The PC side of tma's HostIOService: the console's programs (and dmnt
//! loading a program from the PC) read files on the PC through it. tma
//! sends a request packet per operation and waits for the answer: the same
//! service id, task id and command, header byte 0x0a = 0.
//!
//! Request and answer layouts as tma builds and parses them (12.1.3.0);
//! what each command does is inferred from its fields and checked against
//! what tma asks for, so every request is logged with the answer given.
//! Read only: commands that would change files on the PC are refused.

use std::collections::HashMap;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};

pub const SERVICE: u32 = 0x5fae_4d7e;

/// File system "path not found" (module 2, description 1), as tma checks.
const PATH_NOT_FOUND: u32 = 0x202;
/// A generic failure for what is not served.
const NOT_SUPPORTED: u32 = 0x1_0002;
const INVALID_HANDLE: u32 = 0x1_0602;

pub struct HostIo {
    files: HashMap<u64, (File, String)>,
    next: u64,
}

/// Little-endian reader over a request body.
struct Body<'a>(&'a [u8], usize);

impl Body<'_> {
    fn u64(&mut self) -> u64 {
        let v = self.0.get(self.1..self.1 + 8).map_or(0, |b| u64::from_le_bytes(b.try_into().unwrap()));
        self.1 += 8;
        v
    }

    fn string(&mut self) -> String {
        let rest = self.0.get(self.1..).unwrap_or(&[]);
        let end = rest.iter().position(|&c| c == 0).unwrap_or(rest.len());
        self.1 += end + 1;
        String::from_utf8_lossy(&rest[..end]).into_owned()
    }
}

fn le64(v: u64) -> [u8; 8] {
    v.to_le_bytes()
}

/// u64, u32 result, u64: the answer most commands have.
fn std_answer(a: u64, result: u32, b: u64) -> Vec<u8> {
    let mut v = le64(a).to_vec();
    v.extend(result.to_le_bytes());
    v.extend(le64(b));
    v
}

impl HostIo {
    pub fn new() -> HostIo {
        HostIo { files: HashMap::new(), next: 1 }
    }

    /// Answer the body of a HostIO request (`command`); also a line saying
    /// what was asked and answered.
    pub fn handle(&mut self, command: i16, body: &[u8]) -> (Vec<u8>, String) {
        let mut b = Body(body, 0);
        match command {
            // Entry type: u64, path -> u64, result, type (0 directory, 1 file).
            15 | 0x4f => {
                let x = b.u64();
                let path = b.string();
                let (r, t, what) = match std::fs::metadata(&path) {
                    Ok(m) if m.is_dir() => (0, 0, "a directory"),
                    Ok(_) => (0, 1, "a file"),
                    Err(_) => (PATH_NOT_FOUND, 0, "not found"),
                };
                (std_answer(x, r, t), format!("entry type of {:?} ({:#x}): {}", path, x, what))
            }
            // Open a file: u64 (mode), path -> u64, result, handle.
            5 | 0x49 => {
                let mode = b.u64();
                let path = b.string();
                if mode & 0x6 != 0 {
                    return (std_answer(mode, NOT_SUPPORTED, 0), format!("open {:?} mode {:#x}: refused (writing)", path, mode));
                }
                match File::open(&path) {
                    Ok(f) => {
                        let h = self.next;
                        self.next += 1;
                        self.files.insert(h, (f, path.clone()));
                        (std_answer(mode, 0, h), format!("open {:?} mode {:#x}: handle {}", path, mode, h))
                    }
                    Err(e) => (std_answer(mode, PATH_NOT_FOUND, 0), format!("open {:?} mode {:#x}: {}", path, mode, e)),
                }
            }
            // File size: handle -> u64, result, size.
            3 => {
                let h = b.u64();
                match self.files.get(&h).and_then(|(f, _)| f.metadata().ok()) {
                    Some(m) => (std_answer(h, 0, m.len()), format!("size of handle {}: {}", h, m.len())),
                    None => (std_answer(h, INVALID_HANDLE, 0), format!("size of handle {}: no such handle", h)),
                }
            }
            // Read: handle, offset, size -> u32 length, u32 result, data.
            6 => {
                let (h, off, size) = (b.u64(), b.u64(), b.u64());
                let mut out = Vec::new();
                let Some((f, path)) = self.files.get_mut(&h) else {
                    out.extend(0u32.to_le_bytes());
                    out.extend(INVALID_HANDLE.to_le_bytes());
                    return (out, format!("read handle {}: no such handle", h));
                };
                let mut data = vec![0u8; size.min(0xd000) as usize];
                let n = f.seek(SeekFrom::Start(off)).and_then(|_| read_full(f, &mut data)).unwrap_or(0);
                data.truncate(n);
                out.extend((n as u32).to_le_bytes());
                out.extend(0u32.to_le_bytes());
                out.extend(&data);
                (out, format!("read {:?} at {:#x}, {:#x} bytes: {:#x}", path, off, size, n))
            }
            // Close, flush and the like: handle -> u64, result, u64.
            2 | 8 | 0xb => {
                let h = b.u64();
                let known = self.files.contains_key(&h);
                if command == 2 {
                    self.files.remove(&h);
                }
                (std_answer(h, 0, 0), format!("command {} on handle {}{}", command, h, if known { "" } else { " (unknown handle)" }))
            }
            // Commands that change files: refused.
            7 | 9 | 0xc | 0xd | 0xe | 0x2b => {
                let x = b.u64();
                let path = if matches!(command, 0xc | 0xd | 0xe | 0x2b) { b.string() } else { String::new() };
                (std_answer(x, NOT_SUPPORTED, 0), format!("command {} {:#x} {:?}: refused (read only)", command, x, path))
            }
            _ => (std_answer(0, NOT_SUPPORTED, 0), format!("command {} not served (body {} bytes: {:02x?})", command, body.len(), &body[..body.len().min(48)])),
        }
    }
}

fn read_full(f: &mut File, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match f.read(&mut buf[n..])? {
            0 => break,
            k => n += k,
        }
    }
    Ok(n)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(parts: &[&[u8]]) -> Vec<u8> {
        parts.concat()
    }

    #[test]
    fn serves_a_file() {
        let dir = std::env::temp_dir().join(format!("hostio-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("f.bin");
        std::fs::write(&p, b"hello world").unwrap();
        let path = p.to_string_lossy().to_string();
        let mut h = HostIo::new();
        let (a, _) = h.handle(15, &req(&[&u64::MAX.to_le_bytes(), path.as_bytes(), &[0]]));
        assert_eq!(&a[8..12], &[0; 4]);
        assert_eq!(&a[12..20], &1u64.to_le_bytes());
        let (a, _) = h.handle(5, &req(&[&1u64.to_le_bytes(), path.as_bytes(), &[0]]));
        let handle = u64::from_le_bytes(a[12..20].try_into().unwrap());
        let (a, _) = h.handle(3, &handle.to_le_bytes());
        assert_eq!(u64::from_le_bytes(a[12..20].try_into().unwrap()), 11);
        let (a, _) = h.handle(6, &req(&[&handle.to_le_bytes(), &6u64.to_le_bytes(), &100u64.to_le_bytes()]));
        assert_eq!(&a[0..4], &5u32.to_le_bytes());
        assert_eq!(&a[8..], b"world");
        let (a, _) = h.handle(15, &req(&[&u64::MAX.to_le_bytes(), b"/no/such/file\0"]));
        assert_eq!(&a[8..12], &PATH_NOT_FOUND.to_le_bytes());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
