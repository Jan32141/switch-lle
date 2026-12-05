//! Read-only access to the SYSTEM partition of a raw NAND image on the PC:
//! the GPT, BIS decryption (AES-XTS, 16 KiB sectors, bis_key_02) and just
//! enough FAT32 to list /Contents/registered and read its NCAs.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use switch_lle::crypto::xts::Xts;

const SECTOR: u64 = 0x4000;

/// A decrypted, read-only view of one BIS partition.
pub struct Part {
    f: File,
    base: u64,
    size: u64,
    /// None: not encrypted (an SD card's FAT volume).
    xts: Option<Xts>,
}

impl Part {
    /// Find partition `name` in the GPT of `path` and open it with `key`.
    pub fn open(path: &str, name: &str, key: &[u8]) -> Result<Part, String> {
        let io = |e: std::io::Error| format!("{}: {}", path, e);
        let mut f = File::open(path).map_err(io)?;
        let mut gpt = vec![0u8; 512 * 34];
        f.read_exact(&mut gpt).map_err(io)?;
        if &gpt[512..520] != b"EFI PART" {
            return Err(format!("{}: no GPT (is this the whole rawnand?)", path));
        }
        let le32 = |b: &[u8], o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as usize;
        let (count, esize) = (le32(&gpt, 512 + 0x50), le32(&gpt, 512 + 0x54));
        for i in 0..count.min(128) {
            let e = 1024 + i * esize;
            if e + 0x80 > gpt.len() {
                break;
            }
            let units: Vec<u16> = gpt[e + 0x38..e + 0x80].chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).take_while(|&u| u != 0).collect();
            if String::from_utf16_lossy(&units) == name {
                let first = u64::from_le_bytes(gpt[e + 0x20..e + 0x28].try_into().unwrap());
                let last = u64::from_le_bytes(gpt[e + 0x28..e + 0x30].try_into().unwrap());
                return Ok(Part { f, base: first * 512, size: (last + 1 - first) * 512, xts: Some(Xts::new(key)) });
            }
        }
        Err(format!("{}: no {} partition in the GPT", path, name))
    }

    #[cfg(test)]
    fn raw(f: File, base: u64, size: u64, key: &[u8]) -> Part {
        Part { f, base, size, xts: Some(Xts::new(key)) }
    }

    /// An SD card image's FAT volume (not encrypted; its files are): the
    /// first MBR partition, or the whole image when it starts with the
    /// volume itself.
    pub fn sd(path: &str) -> Result<Part, String> {
        let io = |e: std::io::Error| format!("{}: {}", path, e);
        let mut f = File::open(path).map_err(io)?;
        let len = f.metadata().map_err(io)?.len();
        let mut mbr = [0u8; 512];
        f.read_exact(&mut mbr).map_err(io)?;
        if mbr[510] != 0x55 || mbr[511] != 0xaa {
            return Err(format!("{}: no MBR or FAT boot sector", path));
        }
        // A FAT boot sector starts with a jump; an MBR's first partition
        // entry is at 0x1be.
        let fat_itself = matches!(mbr[0], 0xeb | 0xe9) && &mbr[0x52..0x57] == b"FAT32";
        let base = if fat_itself { 0 } else { u32::from_le_bytes(mbr[0x1c6..0x1ca].try_into().unwrap()) as u64 * 512 };
        if base >= len {
            return Err(format!("{}: the first partition starts past the end", path));
        }
        Ok(Part { f, base, size: len - base, xts: None })
    }

    /// Read `len` bytes at `off` inside the partition, decrypted.
    pub fn read(&mut self, off: u64, len: usize) -> Result<Vec<u8>, String> {
        if off + len as u64 > self.size {
            return Err("read past the end of the partition".into());
        }
        let first = off / SECTOR;
        let end = (off + len as u64).div_ceil(SECTOR);
        let Some(xts) = &self.xts else {
            let mut buf = vec![0u8; len];
            self.f.seek(SeekFrom::Start(self.base + off)).map_err(|e| e.to_string())?;
            self.f.read_exact(&mut buf).map_err(|e| e.to_string())?;
            return Ok(buf);
        };
        let mut buf = vec![0u8; ((end - first) * SECTOR) as usize];
        self.f.seek(SeekFrom::Start(self.base + first * SECTOR)).map_err(|e| e.to_string())?;
        self.f.read_exact(&mut buf).map_err(|e| e.to_string())?;
        for (i, s) in buf.chunks_exact_mut(SECTOR as usize).enumerate() {
            xts.decrypt_sector(first + i as u64, s);
        }
        let skip = (off - first * SECTOR) as usize;
        Ok(buf[skip..skip + len].to_vec())
    }
}

/// A directory entry: (long name, first cluster, size, is a directory).
pub type Entry = (String, u32, u32, bool);

/// Just enough FAT32 to walk directories and read files.
pub struct Fat {
    pub part: Part,
    cluster_size: u64,
    data: u64,
    root: u32,
    fat: Vec<u32>,
}

impl Fat {
    pub fn open(mut part: Part) -> Result<Fat, String> {
        let b = part.read(0, 512)?;
        if b[510] != 0x55 || b[511] != 0xaa {
            return Err(if part.xts.is_some() { "SYSTEM does not decrypt to a FAT volume (wrong bis_key_02?)" } else { "not a FAT volume" }.into());
        }
        let le16 = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]) as u64;
        let le32 = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as u64;
        let (bps, spc, reserved, fats, spf) = (le16(0xb), b[0xd] as u64, le16(0xe), b[0x10] as u64, le32(0x24));
        let root = le32(0x2c) as u32;
        let raw = part.read(reserved * bps, (spf * bps) as usize)?;
        let fat = raw.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap()) & 0x0fff_ffff).collect();
        Ok(Fat { part, cluster_size: spc * bps, data: (reserved + fats * spf) * bps, root, fat })
    }

    fn chain(&self, mut c: u32) -> Vec<u32> {
        let mut out = Vec::new();
        while (2..0x0fff_fff7).contains(&c) && out.len() < self.fat.len() {
            out.push(c);
            c = self.fat.get(c as usize).copied().unwrap_or(0x0fff_ffff);
        }
        out
    }

    /// Read `len` bytes at `off` of the file starting at cluster `first`.
    pub fn read_file(&mut self, first: u32, off: u64, len: usize) -> Result<Vec<u8>, String> {
        let chain = self.chain(first);
        let mut out = Vec::with_capacity(len);
        let mut pos = off;
        while out.len() < len {
            let idx = (pos / self.cluster_size) as usize;
            let c = *chain.get(idx).ok_or("file shorter than its size")?;
            let within = pos % self.cluster_size;
            let n = ((self.cluster_size - within) as usize).min(len - out.len());
            out.extend(self.part.read(self.data + (c as u64 - 2) * self.cluster_size + within, n)?);
            pos += n as u64;
        }
        Ok(out)
    }

    /// List the directory starting at cluster `first` (0 = the root).
    pub fn list(&mut self, first: u32) -> Result<Vec<Entry>, String> {
        let first = if first == 0 { self.root } else { first };
        let n = self.chain(first).len() * self.cluster_size as usize;
        let raw = self.read_file(first, 0, n)?;
        let mut out = Vec::new();
        let mut long: Vec<u16> = Vec::new();
        for e in raw.chunks_exact(32) {
            match e[0] {
                0 => break,
                0xe5 => {
                    long.clear();
                    continue;
                }
                _ => {}
            }
            if e[0xb] == 0x0f {
                let mut part: Vec<u16> = Vec::new();
                for r in [1..11, 14..26, 28..32] {
                    part.extend(e[r].chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])));
                }
                part.retain(|&u| u != 0 && u != 0xffff);
                part.extend(long.drain(..));
                long = part;
                continue;
            }
            let name = if long.is_empty() {
                let base = String::from_utf8_lossy(&e[0..8]).trim_end().to_string();
                let ext = String::from_utf8_lossy(&e[8..11]).trim_end().to_string();
                if ext.is_empty() { base } else { format!("{}.{}", base, ext) }
            } else {
                String::from_utf16_lossy(&long)
            };
            long.clear();
            if e[0xb] & 0x08 != 0 || name == "." || name == ".." {
                continue;
            }
            let cl = (u16::from_le_bytes([e[0x14], e[0x15]]) as u32) << 16 | u16::from_le_bytes([e[0x1a], e[0x1b]]) as u32;
            let size = u32::from_le_bytes(e[0x1c..0x20].try_into().unwrap());
            out.push((name, cl, size, e[0xb] & 0x10 != 0));
        }
        Ok(out)
    }

    /// The directory at `path` ("a/b", case-insensitive; "" = the root).
    pub fn dir(&mut self, path: &str) -> Result<u32, String> {
        let mut c = 0;
        for name in path.split(['/', '\\']).filter(|n| !n.is_empty()) {
            let e = self.find(c, name)?;
            if !e.3 {
                return Err(format!("{} is a file", name));
            }
            c = e.1;
        }
        Ok(c)
    }

    /// Find `name` (case-insensitive) in the directory at cluster `dir`.
    pub fn find(&mut self, dir: u32, name: &str) -> Result<Entry, String> {
        self.list(dir)?.into_iter().find(|e| e.0.eq_ignore_ascii_case(name)).ok_or(format!("{} not found", name))
    }

    /// The parts of an NCA in /Contents/registered: a plain file, or a
    /// directory (archive bit) of 00, 01, ... parts. (cluster, size) each.
    pub fn nca_parts(&mut self, e: &Entry) -> Result<Vec<(u32, u32)>, String> {
        if !e.3 {
            return Ok(vec![(e.1, e.2)]);
        }
        let mut parts: Vec<Entry> = self.list(e.1)?.into_iter().filter(|p| !p.3).collect();
        parts.sort_by(|a, b| a.0.cmp(&b.0));
        Ok(parts.into_iter().map(|p| (p.1, p.2)).collect())
    }

    /// Read a whole (possibly split) NCA, or only its first `limit` bytes.
    pub fn read_nca(&mut self, parts: &[(u32, u32)], limit: Option<usize>) -> Result<Vec<u8>, String> {
        let mut out = Vec::new();
        for &(c, size) in parts {
            let want = match limit {
                Some(l) if out.len() >= l => break,
                Some(l) => (l - out.len()).min(size as usize),
                None => size as usize,
            };
            out.extend(self.read_file(c, 0, want)?);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use switch_lle::fat::{self, Node, Source};

    #[test]
    fn reads_a_built_volume() {
        let key: Vec<u8> = (0..32u8).collect();
        let big: Vec<u8> = (0..0x9000u32).map(|i| (i * 7) as u8).collect();
        let root = vec![Node::dir(
            "Contents",
            vec![Node::dir(
                "registered",
                vec![
                    Node::File { name: "0123456789abcdef0123456789abcdef.nca".into(), source: Source::Bytes(big.clone()), len: big.len() as u64 },
                    Node::dir("fedcba9876543210fedcba9876543210.nca", vec![
                        Node::File { name: "00".into(), source: Source::Bytes(vec![1; 0x4000]), len: 0x4000 },
                        Node::File { name: "01".into(), source: Source::Bytes(vec![2; 10]), len: 10 },
                    ]),
                ],
            )],
        )];
        // FAT32 with 16 KiB clusters needs about 1 GiB; a sparse file.
        let size = 1100u64 << 20;
        let base = 0x10000u64;
        let path = std::env::temp_dir().join(format!("sl-nandfs-{}.img", std::process::id()));
        let mut out = File::create(&path).unwrap();
        out.set_len(base + size).unwrap();
        let xts = Xts::new(&key);
        fat::build(size, &root, &mut |pos, block| {
            let mut b = block.to_vec();
            xts.encrypt_sector(pos / SECTOR, &mut b);
            out.seek(SeekFrom::Start(base + pos)).map_err(|e| e.to_string())?;
            out.write_all(&b).map_err(|e| e.to_string())
        })
        .unwrap();
        drop(out);
        let mut fs = Fat::open(Part::raw(File::open(&path).unwrap(), base, size, &key)).unwrap();
        let c = fs.find(0, "Contents").unwrap();
        let r = fs.find(c.1, "registered").unwrap();
        let list = fs.list(r.1).unwrap();
        assert_eq!(list.len(), 2);
        let plain = list.iter().find(|e| e.0.starts_with("0123")).unwrap();
        assert_eq!(plain.0, "0123456789abcdef0123456789abcdef.nca");
        let parts = fs.nca_parts(plain).unwrap();
        assert_eq!(fs.read_nca(&parts, None).unwrap(), big);
        assert_eq!(fs.read_nca(&parts, Some(0xc00)).unwrap(), big[..0xc00]);
        let split = list.iter().find(|e| e.0.starts_with("fedc")).unwrap();
        let parts = fs.nca_parts(split).unwrap();
        let all = fs.read_nca(&parts, None).unwrap();
        assert_eq!(all.len(), 0x4000 + 10);
        assert_eq!((all[0], all[0x4000]), (1, 2));
        std::fs::remove_file(&path).ok();
    }

    /// An SD card image (MBR, plain FAT32): folders and a split NCA.
    #[test]
    fn sd_card_tree() {
        let root = vec![Node::dir(
            "Nintendo",
            vec![Node::dir(
                "Contents",
                vec![Node::dir(
                    "registered",
                    vec![Node::dir(
                        "000000AB",
                        vec![Node::dir(
                            "aa.nca",
                            vec![
                                Node::File { name: "00".into(), source: Source::Bytes(vec![1; 0x4000]), len: 0x4000 },
                                Node::File { name: "01".into(), source: Source::Bytes(vec![2; 10]), len: 10 },
                            ],
                        )],
                    )],
                )],
            )],
        )];
        let size = 1100u64 << 20;
        let base = 0x10_0000u64;
        let path = std::env::temp_dir().join(format!("sl-sd-{}.img", std::process::id()));
        let mut out = File::create(&path).unwrap();
        out.set_len(base + size).unwrap();
        let mut mbr = [0u8; 512];
        mbr[0x1c2] = 0x0c;
        mbr[0x1c6..0x1ca].copy_from_slice(&((base / 512) as u32).to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xaa;
        out.write_all(&mbr).unwrap();
        fat::build(size, &root, &mut |pos, block| {
            out.seek(SeekFrom::Start(base + pos)).map_err(|e| e.to_string())?;
            out.write_all(block).map_err(|e| e.to_string())
        })
        .unwrap();
        drop(out);
        let mut fs = Fat::open(Part::sd(path.to_str().unwrap()).unwrap()).unwrap();
        let reg = fs.dir("Nintendo/Contents/registered").unwrap();
        let ab = fs.find(reg, "000000ab").unwrap();
        let nca = fs.find(ab.1, "AA.NCA").unwrap();
        assert!(nca.3);
        let parts = fs.nca_parts(&nca).unwrap();
        assert_eq!(parts.iter().map(|p| p.1).sum::<u32>(), 0x4000 + 10);
        assert!(fs.dir("Nintendo/Contents/registered/000000AB/aa.nca/00").is_err());
        std::fs::remove_file(&path).ok();
    }
}
