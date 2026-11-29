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
/// Data per read answer: a packet's 0xe000 bytes less the 8-byte header.
const READ_CHUNK: u64 = 0xdff8;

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
    /// The answer packets' bodies (a read takes several).
    pub fn handle(&mut self, command: i16, body: &[u8]) -> (Vec<Vec<u8>>, String) {
        if command == 6 {
            return self.read(body);
        }
        let (a, what) = self.single(command, body);
        (vec![a], what)
    }

    fn single(&mut self, command: i16, body: &[u8]) -> (Vec<u8>, String) {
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
            // Open a file: u64 (-1), path, u32 mode (1 read, 2 write, 4
            // append), u32 1 -> u64 handle, u32 result, u64 (size); tma
            // reads more only when more follows.
            1 | 0x4d => {
                let _ = b.u64();
                let path = b.string();
                let mode = b.u64() as u32;
                if mode & 0x6 != 0 {
                    return (std_answer(0, NOT_SUPPORTED, 0), format!("open {:?} mode {:#x}: refused (writing)", path, mode));
                }
                match File::open(&path) {
                    Ok(f) => {
                        let size = f.metadata().map_or(0, |m| m.len());
                        let h = self.next;
                        self.next += 1;
                        self.files.insert(h, (f, path.clone()));
                        (std_answer(h, 0, size), format!("open {:?} mode {:#x}: handle {}, {} bytes", path, mode, h, size))
                    }
                    Err(e) => (std_answer(0, PATH_NOT_FOUND, 0), format!("open {:?} mode {:#x}: {}", path, mode, e)),
                }
            }
            // Another open-like command: u64, path -> u64, result, u64.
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
            // File size: handle -> u64, result, size (dmnt asks right
            // after opening).
            2 | 3 => {
                let h = b.u64();
                match self.files.get(&h).and_then(|(f, _)| f.metadata().ok()) {
                    Some(m) => (std_answer(h, 0, m.len()), format!("size of handle {}: {}", h, m.len())),
                    None => (std_answer(h, INVALID_HANDLE, 0), format!("size of handle {}: no such handle", h)),
                }
            }
            // Close (0xb, after dmnt is done), flush and the like: handle ->
            // u64, result, u64.
            8 | 0xb => {
                let h = b.u64();
                let known = self.files.contains_key(&h);
                if command == 0xb {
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

impl HostIo {
    /// Read: handle, offset, size. tma takes size / 0xdff8 + 1 answers,
    /// each u32 length, u32 status, then that much data.
    fn read(&mut self, body: &[u8]) -> (Vec<Vec<u8>>, String) {
        let mut b = Body(body, 0);
        let (h, off, size) = (b.u64(), b.u64(), b.u64());
        let parts = (size / READ_CHUNK + 1) as usize;
        let Some((f, path)) = self.files.get_mut(&h) else {
            let mut a = 0u32.to_le_bytes().to_vec();
            a.extend(INVALID_HANDLE.to_le_bytes());
            return (vec![a; parts], format!("read handle {}: no such handle", h));
        };
        let mut data = vec![0u8; size.min(64 << 20) as usize];
        let n = f.seek(SeekFrom::Start(off)).and_then(|_| read_full(f, &mut data)).unwrap_or(0);
        data.truncate(n);
        let mut answers = Vec::with_capacity(parts);
        for k in 0..parts {
            let lo = (k * READ_CHUNK as usize).min(n);
            let hi = ((k + 1) * READ_CHUNK as usize).min(n);
            let mut a = ((hi - lo) as u32).to_le_bytes().to_vec();
            a.extend(0u32.to_le_bytes());
            a.extend(&data[lo..hi]);
            answers.push(a);
        }
        (answers, format!("read {:?} at {:#x}, {:#x} bytes: {:#x} in {} packets", path, off, size, n, parts))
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

    impl HostIo {
        fn handle1(&mut self, command: i16, body: &[u8]) -> (Vec<u8>, String) {
            let (mut a, w) = self.handle(command, body);
            (a.remove(0), w)
        }
    }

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
        let (a, _) = h.handle1(15, &req(&[&u64::MAX.to_le_bytes(), path.as_bytes(), &[0]]));
        assert_eq!(&a[8..12], &[0; 4]);
        assert_eq!(&a[12..20], &1u64.to_le_bytes());
        let (a, _) = h.handle1(1, &req(&[&u64::MAX.to_le_bytes(), path.as_bytes(), &[0], &1u32.to_le_bytes(), &1u32.to_le_bytes()]));
        assert_eq!(&a[8..12], &[0; 4]);
        assert_eq!(u64::from_le_bytes(a[12..20].try_into().unwrap()), 11);
        let handle = u64::from_le_bytes(a[0..8].try_into().unwrap());
        let (a, _) = h.handle1(3, &handle.to_le_bytes());
        assert_eq!(u64::from_le_bytes(a[12..20].try_into().unwrap()), 11);
        let (a, _) = h.handle1(6, &req(&[&handle.to_le_bytes(), &6u64.to_le_bytes(), &100u64.to_le_bytes()]));
        assert_eq!(&a[0..4], &5u32.to_le_bytes());
        assert_eq!(&a[8..], b"world");
        // A read of more than a packet holds comes in parts (and one more).
        std::fs::write(&p, vec![7u8; 0x1e000]).unwrap();
        let (a, _) = h.handle1(1, &req(&[&u64::MAX.to_le_bytes(), path.as_bytes(), &[0], &1u32.to_le_bytes(), &1u32.to_le_bytes()]));
        let h2 = u64::from_le_bytes(a[0..8].try_into().unwrap());
        let (parts, _) = h.handle(6, &req(&[&h2.to_le_bytes(), &0u64.to_le_bytes(), &0x1e000u64.to_le_bytes()]));
        assert_eq!(parts.len(), 3);
        let lens: Vec<u32> = parts.iter().map(|p| u32::from_le_bytes(p[0..4].try_into().unwrap())).collect();
        assert_eq!(lens, vec![0xdff8, 0xdff8, 0x1e000 - 2 * 0xdff8]);
        let (a, _) = h.handle1(15, &req(&[&u64::MAX.to_le_bytes(), b"/no/such/file\0"]));
        assert_eq!(&a[8..12], &PATH_NOT_FOUND.to_le_bytes());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
