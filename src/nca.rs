//! Reading Nintendo Content Archives (NCA3) on the host: header decryption,
//! key area keys, AES-CTR sections and PFS0, enough to extract the content
//! meta (.cnmt) of a firmware's meta NCAs.

use crate::crypto::mac::{ctr_crypt, ecb_decrypt};
use crate::crypto::xts::Xts;
use std::collections::HashMap;

/// Content types (NCA header byte 0x205).
pub const CONTENT_TYPE_META: u8 = 1;

/// Key material for NCAs: the parsed key file plus derived master keys.
pub struct Keys<'a> {
    map: &'a HashMap<String, Vec<u8>>,
    master: Vec<Option<[u8; 16]>>,
    /// Bytes searched for newer master KEK sources (a fusée payload).
    search: Option<&'a [u8]>,
}

fn key16(v: &[u8]) -> Option<[u8; 16]> {
    v.try_into().ok()
}

impl<'a> Keys<'a> {
    pub fn new(map: &'a HashMap<String, Vec<u8>>, search: Option<&'a [u8]>) -> Keys<'a> {
        let mut master = Vec::new();
        for i in 0..0x20 {
            let direct = map.get(&format!("master_key_{:02x}", i)).and_then(|k| key16(k));
            let derived = || {
                let kek = map.get(&format!("master_kek_{:02x}", i))?;
                let src = map.get("master_key_source")?;
                Some(ecb_decrypt(kek, src))
            };
            master.push(direct.or_else(derived));
        }
        Keys { map, master, search }
    }

    /// The master keys known so far (index = generation).
    pub fn masters(&self) -> Vec<(usize, [u8; 16])> {
        self.master.iter().enumerate().filter_map(|(i, k)| k.map(|k| (i, k))).collect()
    }

    fn get(&self, name: &str) -> Result<&[u8], String> {
        self.map.get(name).map(|v| v.as_slice()).ok_or_else(|| format!("key {} missing", name))
    }

    /// Key area key for master key `mk` and key area key index `kaek`
    /// (0 application, 1 ocean, 2 system).
    fn key_area_key(&self, mk: &[u8; 16], kaek: u8) -> Result<[u8; 16], String> {
        let src = ["key_area_key_application_source", "key_area_key_ocean_source", "key_area_key_system_source"]
            .get(kaek as usize)
            .ok_or("bad key area key index")?;
        let kek = ecb_decrypt(mk, self.get("aes_kek_generation_source")?);
        let src_kek = ecb_decrypt(&kek, self.get(src)?);
        Ok(ecb_decrypt(&src_kek, self.get("aes_key_generation_source")?))
    }
}

/// A decrypted NCA header with access to the file's sections.
pub struct Nca {
    data: Vec<u8>,
    header: Vec<u8>,
    pub content_type: u8,
    pub program_id: u64,
    key_gen: usize,
    kaek: u8,
}

impl Nca {
    pub fn open(data: Vec<u8>, keys: &Keys) -> Result<Nca, String> {
        if data.len() < 0xc00 {
            return Err("file too small for an NCA".into());
        }
        let hk = keys.get("header_key")?;
        if hk.len() != 32 {
            return Err("header_key must be 32 bytes".into());
        }
        let xts = Xts::new(hk);
        let mut header = data[..0xc00].to_vec();
        for (i, s) in header.chunks_mut(0x200).enumerate() {
            xts.decrypt_sector(i as u64, s);
        }
        if &header[0x200..0x204] != b"NCA3" {
            return Err("not an NCA3 (wrong header_key?)".into());
        }
        let gen = header[0x206].max(header[0x220]) as usize;
        Ok(Nca {
            content_type: header[0x205],
            program_id: u64::from_le_bytes(header[0x210..0x218].try_into().unwrap()),
            key_gen: gen.saturating_sub(1),
            kaek: header[0x207],
            data,
            header,
        })
    }

    /// (start, end) byte offsets of section `i`, if present.
    fn section(&self, i: usize) -> Option<(usize, usize)> {
        let e = &self.header[0x240 + 16 * i..];
        let start = u32::from_le_bytes(e[0..4].try_into().unwrap()) as usize * 0x200;
        let end = u32::from_le_bytes(e[4..8].try_into().unwrap()) as usize * 0x200;
        (end > start && end <= self.data.len()).then_some((start, end))
    }

    fn fs_header(&self, i: usize) -> &[u8] {
        &self.header[0x400 + 0x200 * i..0x600 + 0x200 * i]
    }

    /// Decrypt `len` bytes at `off` within section `i` with key area key
    /// `ctr_key` (AES-CTR sections only).
    fn read_section(&self, i: usize, ctr_key: &[u8; 16], off: usize, len: usize) -> Result<Vec<u8>, String> {
        let (start, end) = self.section(i).ok_or("missing section")?;
        let fsh = self.fs_header(i);
        let abs = start + off;
        if abs + len > end {
            return Err("read past section end".into());
        }
        let aligned = abs & !0xf;
        let mut buf = self.data[aligned..(abs + len).div_ceil(16) * 16].to_vec();
        match fsh[4] {
            1 => {}
            3 => {
                let mut upper = [0u8; 8];
                for (j, b) in fsh[0x140..0x148].iter().rev().enumerate() {
                    upper[j] = *b;
                }
                let ctr = ((u64::from_be_bytes(upper) as u128) << 64) | (aligned as u128 >> 4);
                ctr_crypt(ctr_key, ctr, &mut buf);
            }
            t => return Err(format!("unsupported section encryption {}", t)),
        }
        Ok(buf[abs - aligned..abs - aligned + len].to_vec())
    }

    /// The CTR key from the key area, decrypted with master key `mk`.
    fn ctr_key(&self, keys: &Keys, mk: &[u8; 16]) -> Result<[u8; 16], String> {
        let kak = keys.key_area_key(mk, self.kaek)?;
        Ok(ecb_decrypt(&kak, &self.header[0x320..0x330]))
    }

    /// Offset of the PFS0 inside section 0 (hierarchical SHA-256 layout).
    fn pfs0_offset(&self) -> usize {
        u64::from_le_bytes(self.fs_header(0)[0x40..0x48].try_into().unwrap()) as usize
    }

    /// The master key this NCA needs, searching the payload for a missing
    /// newest master KEK source if necessary.
    pub(crate) fn master_key(&self, keys: &mut Keys) -> Result<[u8; 16], String> {
        if let Some(Some(k)) = keys.master.get(self.key_gen) {
            return Ok(*k);
        }
        let search = keys.search.ok_or_else(|| format!("no master key {:02x}", self.key_gen))?;
        let root = keys.get("tsec_root_key_02")?.to_vec();
        let mks = keys.get("master_key_source")?.to_vec();
        let off = self.pfs0_offset();
        for i in 0..search.len().saturating_sub(16) {
            let kek = ecb_decrypt(&root, &search[i..i + 16]);
            let mk = ecb_decrypt(&kek, &mks);
            let ok = self
                .ctr_key(keys, &mk)
                .and_then(|k| self.read_section(0, &k, off, 4))
                .is_ok_and(|m| m == b"PFS0");
            if ok {
                crate::info!("master key {:02x} derived from a KEK source in the payload", self.key_gen);
                keys.master[self.key_gen] = Some(mk);
                return Ok(mk);
            }
        }
        Err(format!("no master key {:02x} (not derivable from the payload either)", self.key_gen))
    }

    /// All of section `i`, decrypted (AES-CTR sections); None if absent.
    pub fn section_data(&self, keys: &mut Keys, i: usize) -> Result<Option<Vec<u8>>, String> {
        let Some((start, end)) = self.section(i) else { return Ok(None) };
        let mk = self.master_key(keys)?;
        let key = self.ctr_key(keys, &mk)?;
        self.read_section(i, &key, 0, end - start).map(Some)
    }

    /// Files of the PFS0 in section 0: (name, data).
    pub fn pfs0_files(&self, keys: &mut Keys) -> Result<Vec<(String, Vec<u8>)>, String> {
        let mk = self.master_key(keys)?;
        let key = self.ctr_key(keys, &mk)?;
        let base = self.pfs0_offset();
        let hdr = self.read_section(0, &key, base, 16)?;
        if &hdr[0..4] != b"PFS0" {
            return Err("section 0 is not a PFS0".into());
        }
        let count = u32::from_le_bytes(hdr[4..8].try_into().unwrap()) as usize;
        let strings = u32::from_le_bytes(hdr[8..12].try_into().unwrap()) as usize;
        let meta = self.read_section(0, &key, base, 16 + 24 * count + strings)?;
        let data_start = base + 16 + 24 * count + strings;
        let mut out = Vec::new();
        for i in 0..count {
            let e = &meta[16 + 24 * i..16 + 24 * (i + 1)];
            let off = u64::from_le_bytes(e[0..8].try_into().unwrap()) as usize;
            let size = u64::from_le_bytes(e[8..16].try_into().unwrap()) as usize;
            let name_off = 16 + 24 * count + u32::from_le_bytes(e[16..20].try_into().unwrap()) as usize;
            let name: Vec<u8> = meta[name_off..].iter().take_while(|&&b| b != 0).copied().collect();
            let data = self.read_section(0, &key, data_start + off, size)?;
            out.push((String::from_utf8_lossy(&name).into_owned(), data));
        }
        Ok(out)
    }

    /// The data of the file named `name` in the RomFS of section 0
    /// (IVFC layout), if there is one.
    pub fn romfs_file(&self, keys: &mut Keys, name: &str) -> Result<Option<Vec<u8>>, String> {
        let fsh = self.fs_header(0);
        if &fsh[0x8..0xc] != b"IVFC" {
            return Err("section 0 is not a RomFS".into());
        }
        // The data level is the last of six IVFC levels.
        let base = u64::from_le_bytes(fsh[0x90..0x98].try_into().unwrap()) as usize;
        let mk = self.master_key(keys)?;
        let key = self.ctr_key(keys, &mk)?;
        let hdr = self.read_section(0, &key, base, 0x50)?;
        let word = |i: usize| u64::from_le_bytes(hdr[8 * i..8 * i + 8].try_into().unwrap()) as usize;
        let (meta_off, meta_size, data_off) = (word(7), word(8), word(9));
        let meta = self.read_section(0, &key, base + meta_off, meta_size)?;
        let mut pos = 0;
        while pos + 0x20 <= meta.len() {
            let e = &meta[pos..];
            let off = u64::from_le_bytes(e[8..16].try_into().unwrap()) as usize;
            let size = u64::from_le_bytes(e[16..24].try_into().unwrap()) as usize;
            let len = u32::from_le_bytes(e[28..32].try_into().unwrap()) as usize;
            if 0x20 + len > e.len() {
                break;
            }
            if &e[0x20..0x20 + len] == name.as_bytes() {
                return self.read_section(0, &key, base + data_off + off, size).map(Some);
            }
            pos += 0x20 + len.div_ceil(4) * 4;
        }
        Ok(None)
    }
}

/// SL_FW_DIR=<firmware dir> SL_FW_KEYS=<prod.keys> SL_FW_FIND=<text,...>:
/// search every NCA's decrypted sections for the texts (any case) and print
/// each hit with its surroundings. No key is printed.
#[test]
#[ignore]
fn search_firmware() {
    let dir = std::env::var("SL_FW_DIR").unwrap();
    let keys_txt = std::fs::read_to_string(std::env::var("SL_FW_KEYS").unwrap()).unwrap();
    let map = crate::loader::parse_key_file(&keys_txt);
    // SL_FW_SEARCH=<payload>: where to look for the newest master KEK
    // source (as the emulator does with the RCM payload).
    let search = std::env::var("SL_FW_SEARCH").ok().and_then(|p| std::fs::read(p).ok());
    let mut keys = Keys::new(&map, search.as_deref());
    let needles: Vec<Vec<u8>> = std::env::var("SL_FW_FIND").unwrap().split(',').map(|n| n.to_lowercase().into_bytes()).collect();
    let mut names: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).collect();
    names.sort();
    for path in names {
        let Ok(data) = std::fs::read(&path) else { continue };
        let nca = match Nca::open(data, &keys) {
            Ok(n) => n,
            Err(e) => {
                eprintln!("{}: {}", path.display(), e);
                continue;
            }
        };
        // Programs: the NSOs of the ExeFS, decompressed (their strings are
        // LZ4-compressed in the file).
        let mut blobs: Vec<(String, Vec<u8>)> = Vec::new();
        if let Ok(files) = nca.pfs0_files(&mut keys) {
            for (name, f) in files {
                if f.len() >= 0x100 && &f[..4] == b"NSO0" {
                    let flags = u32::from_le_bytes(f[0xc..0x10].try_into().unwrap());
                    let mut out = Vec::new();
                    for seg in 0..3 {
                        let h = 0x10 + 0x10 * seg;
                        let off = u32::from_le_bytes(f[h..h + 4].try_into().unwrap()) as usize;
                        let size = u32::from_le_bytes(f[h + 8..h + 12].try_into().unwrap()) as usize;
                        let csize = u32::from_le_bytes(f[0x60 + 4 * seg..0x64 + 4 * seg].try_into().unwrap()) as usize;
                        let Some(src) = f.get(off..off + if flags & (1 << seg) != 0 { csize } else { size }) else { continue };
                        if flags & (1 << seg) != 0 {
                            out.extend(lz4_block(src, size));
                        } else {
                            out.extend_from_slice(src);
                        }
                    }
                    blobs.push((format!("exefs/{}", name), out));
                }
            }
        }
        for (name, d) in &blobs {
            let low: Vec<u8> = d.iter().map(|b| b.to_ascii_lowercase()).collect();
            for n in &needles {
                let mut at = 0;
                let mut shown = 0;
                while let Some(p) = low[at..].windows(n.len()).position(|w| w == &n[..]) {
                    let p = at + p;
                    let ctx: String = d[p.saturating_sub(48)..(p + n.len() + 48).min(d.len())].iter().map(|&b| if (0x20..0x7f).contains(&b) { b as char } else { '.' }).collect();
                    println!("{:016x} {} +{:#x} [{}]: {}", nca.program_id, name, p, String::from_utf8_lossy(n), ctx);
                    at = p + 1;
                    shown += 1;
                    if shown >= 40 {
                        break;
                    }
                }
            }
        }
        for sec in 0..4 {
            let d = match nca.section_data(&mut keys, sec) {
                Ok(Some(d)) => d,
                Ok(None) => continue,
                Err(e) => {
                    eprintln!("{} section {}: {}", path.display(), sec, e);
                    continue;
                }
            };
            let low: Vec<u8> = d.iter().map(|b| b.to_ascii_lowercase()).collect();
            for n in &needles {
                let mut shown = 0;
                let mut at = 0;
                while let Some(p) = low[at..].windows(n.len()).position(|w| w == &n[..]) {
                    let p = at + p;
                    let ctx: String = d[p.saturating_sub(48)..(p + n.len() + 48).min(d.len())].iter().map(|&b| if (0x20..0x7f).contains(&b) { b as char } else { '.' }).collect();
                    println!("{:016x} sec{} +{:#x} [{}]: {}", nca.program_id, sec, p, String::from_utf8_lossy(n), ctx);
                    at = p + 1;
                    shown += 1;
                    if shown >= 40 {
                        println!("{:016x} sec{}: more hits for {}", nca.program_id, sec, String::from_utf8_lossy(n));
                        break;
                    }
                }
            }
        }
    }
}

/// An LZ4 block (no frame) decompressed to `size` bytes.
#[cfg(test)]
fn lz4_block(src: &[u8], size: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(size);
    let mut i = 0;
    while i < src.len() {
        let token = src[i];
        i += 1;
        let mut lit = (token >> 4) as usize;
        if lit == 15 {
            while i < src.len() {
                let b = src[i];
                i += 1;
                lit += b as usize;
                if b != 255 {
                    break;
                }
            }
        }
        let end = (i + lit).min(src.len());
        out.extend_from_slice(&src[i..end]);
        i = end;
        if i + 2 > src.len() {
            break;
        }
        let off = u16::from_le_bytes([src[i], src[i + 1]]) as usize;
        i += 2;
        let mut len = (token & 15) as usize;
        if len == 15 {
            while i < src.len() {
                let b = src[i];
                i += 1;
                len += b as usize;
                if b != 255 {
                    break;
                }
            }
        }
        len += 4;
        if off == 0 || off > out.len() {
            break;
        }
        let start = out.len() - off;
        for k in 0..len {
            let b = out[start + k];
            out.push(b);
        }
    }
    out
}

/// BLZ (backwards LZ) as KIPs use: `data` is the compressed segment; the
/// result is `size` bytes.
fn blz(data: &[u8], size: usize) -> Vec<u8> {
    let mut b = data.to_vec();
    let n = b.len();
    if n < 12 {
        return b;
    }
    let w = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as usize;
    let (cmp_and_hdr, hdr, addl) = (w(n - 12), w(n - 8), w(n - 4));
    b.resize(size.max(n + addl), 0);
    let start = n - cmp_and_hdr;
    let mut cmp = cmp_and_hdr - hdr;
    let mut out = cmp_and_hdr + addl;
    'outer: while out > 0 && cmp > 0 {
        cmp -= 1;
        let mut control = b[start + cmp];
        for _ in 0..8 {
            if control & 0x80 != 0 {
                if cmp < 2 {
                    break 'outer;
                }
                cmp -= 2;
                let v = b[start + cmp] as usize | (b[start + cmp + 1] as usize) << 8;
                let mut len = ((v >> 12) & 0xf) + 3;
                let off = (v & 0xfff) + 3;
                len = len.min(out);
                out -= len;
                for j in 0..len {
                    b[start + out + j] = b[start + out + j + off];
                }
            } else {
                if cmp < 1 {
                    break 'outer;
                }
                cmp -= 1;
                out -= 1;
                b[start + out] = b[start + cmp];
            }
            control <<= 1;
            if out == 0 {
                break 'outer;
            }
        }
    }
    b.truncate(size);
    b
}

/// The KIP named `name` from package2's INI1, as laid out in memory (text,
/// rodata and data at their offsets, decompressed). package2 is decrypted
/// with package2_key = ECB(master key, package2_key_source), trying each of
/// `masters` until the header reads "PK21".
pub fn package2_kip(pk2: &[u8], masters: &[[u8; 16]], package2_key_source: &[u8], name: &str) -> Option<Vec<u8>> {
    let hdr0 = pk2.get(0x100..0x200)?;
    let (key, hdr) = masters.iter().find_map(|mk| {
        let key = ecb_decrypt(mk, package2_key_source);
        let mut hdr = hdr0.to_vec();
        ctr_crypt(&key, u128::from_be_bytes(hdr[..16].try_into().unwrap()), &mut hdr);
        (&hdr[0x50..0x54] == b"PK21").then_some((key, hdr))
    })?;
    let u = |o: usize| u32::from_le_bytes(hdr[o..o + 4].try_into().unwrap()) as usize;
    let mut pos = 0x200;
    for sec in 0..4 {
        let size = u(0x60 + 4 * sec);
        if size == 0 {
            continue;
        }
        let mut d = pk2.get(pos..pos + size)?.to_vec();
        pos += size;
        ctr_crypt(&key, u128::from_be_bytes(hdr[0x10 + 16 * sec..0x20 + 16 * sec].try_into().unwrap()), &mut d);
        let mut at = 0;
        while let Some(p) = d[at..].windows(4).position(|w| w == b"KIP1") {
            let k = at + p;
            at = k + 4;
            let Some(h) = d.get(k..k + 0x100) else { break };
            let kname: String = h[4..0x10].iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
            if kname != name {
                continue;
            }
            let flags = h[0x1f];
            let mut img = Vec::new();
            let mut o = k + 0x100;
            for s in 0..3 {
                let sh = 0x20 + 0x10 * s;
                let r = |a: usize| u32::from_le_bytes(h[sh + a..sh + a + 4].try_into().unwrap()) as usize;
                let (dst, dsize, csize) = (r(0), r(4), r(8));
                let seg = d.get(o..o + csize)?;
                o += csize;
                let seg = if flags & (1 << s) != 0 { blz(seg, dsize) } else { seg.to_vec() };
                if img.len() < dst + seg.len() {
                    img.resize(dst + seg.len(), 0);
                }
                img[dst..dst + seg.len()].copy_from_slice(&seg);
            }
            return Some(img);
        }
    }
    None
}

/// Like `search_firmware`, for package2: the kernel and the INI1's KIPs
/// (decompressed), decrypted with package2_key (master key of each
/// generation over package2_key_source, the one giving "PK21").
#[test]
#[ignore]
fn search_package2() {
    let dir = std::env::var("SL_FW_DIR").unwrap();
    let keys_txt = std::fs::read_to_string(std::env::var("SL_FW_KEYS").unwrap()).unwrap();
    let map = crate::loader::parse_key_file(&keys_txt);
    let search = std::env::var("SL_FW_SEARCH").ok().and_then(|p| std::fs::read(p).ok());
    let needles: Vec<Vec<u8>> = std::env::var("SL_FW_FIND").unwrap().split(',').map(|n| n.to_lowercase().into_bytes()).collect();
    // Derive the newest master key the way the NCAs need it.
    let mut keys = Keys::new(&map, search.as_deref());
    for e in std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()) {
        if let Ok(nca) = Nca::open(std::fs::read(e.path()).unwrap_or_default(), &keys) {
            let _ = nca.master_key(&mut keys);
        }
    }
    let pk2 = crate::nand::package2_from_firmware(std::path::Path::new(&dir), &map, search.as_deref()).unwrap().expect("package2");
    let src = map.get("package2_key_source").expect("package2_key_source");
    let mut found = None;
    for (gen, mk) in keys.masters() {
        let key = ecb_decrypt(&mk, src);
        let mut hdr = pk2[0x100..0x200].to_vec();
        let ctr = u128::from_be_bytes(hdr[..16].try_into().unwrap());
        ctr_crypt(&key, ctr, &mut hdr);
        if &hdr[0x50..0x54] == b"PK21" {
            println!("package2: key generation {:#x}, version {:#x}", gen, hdr[0x5c]);
            found = Some((key, hdr));
            break;
        }
    }
    let (key, hdr) = found.expect("no package2 key works");
    let u = |o: usize| u32::from_le_bytes(hdr[o..o + 4].try_into().unwrap()) as usize;
    let mut blobs: Vec<(String, Vec<u8>)> = Vec::new();
    let mut pos = 0x200;
    for sec in 0..4 {
        let size = u(0x60 + 4 * sec);
        if size == 0 {
            continue;
        }
        let mut d = pk2[pos..pos + size].to_vec();
        pos += size;
        ctr_crypt(&key, u128::from_be_bytes(hdr[0x10 + 16 * sec..0x20 + 16 * sec].try_into().unwrap()), &mut d);
        // KIPs of the INI1 (inside the kernel section since 8.0.0).
        let mut at = 0;
        while let Some(p) = d[at..].windows(4).position(|w| w == b"KIP1") {
            let k = at + p;
            at = k + 4;
            let Some(h) = d.get(k..k + 0x100) else { break };
            let name: String = h[4..0x10].iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
            let flags = h[0x1f];
            let mut off = k + 0x100;
            let mut out = Vec::new();
            for s in 0..3 {
                let sh = 0x20 + 0x10 * s;
                let dsize = u32::from_le_bytes(h[sh + 4..sh + 8].try_into().unwrap()) as usize;
                let csize = u32::from_le_bytes(h[sh + 8..sh + 12].try_into().unwrap()) as usize;
                let Some(seg) = d.get(off..off + csize) else { break };
                off += csize;
                out.extend(if flags & (1 << s) != 0 { blz(seg, dsize) } else { seg.to_vec() });
            }
            println!("KIP {} ({} bytes)", name, out.len());
            // SL_PK2_DUMP=<dir>: write each KIP's text, rodata and data
            // (concatenated as in memory) for disassembly.
            if let Ok(dir) = std::env::var("SL_PK2_DUMP") {
                let _ = std::fs::create_dir_all(&dir);
                let mut img = Vec::new();
                let mut o = k + 0x100;
                for s in 0..3 {
                    let sh = 0x20 + 0x10 * s;
                    let r = |a: usize| u32::from_le_bytes(h[sh + a..sh + a + 4].try_into().unwrap()) as usize;
                    let (dst, dsize, csize) = (r(0), r(4), r(8));
                    let Some(seg) = d.get(o..o + csize) else { break };
                    o += csize;
                    let seg = if flags & (1 << s) != 0 { blz(seg, dsize) } else { seg.to_vec() };
                    if img.len() < dst + seg.len() {
                        img.resize(dst + seg.len(), 0);
                    }
                    img[dst..dst + seg.len()].copy_from_slice(&seg);
                    if s == 0 {
                        println!("KIP {}: text {:#x} bytes at {:#x}", name, dsize, dst);
                    }
                }
                let _ = std::fs::write(format!("{}/{}.bin", dir, name), &img);
            }
            blobs.push((format!("KIP {}", name), out));
        }
        if let Ok(dir) = std::env::var("SL_PK2_DUMP") {
            let _ = std::fs::write(format!("{}/section{}.bin", dir, sec), &d);
        }
        blobs.push((format!("package2 section {}", sec), d));
    }
    for (name, d) in &blobs {
        let low: Vec<u8> = d.iter().map(|b| b.to_ascii_lowercase()).collect();
        for n in &needles {
            let mut at = 0;
            let mut shown = 0;
            while let Some(p) = low[at..].windows(n.len()).position(|w| w == &n[..]) {
                let p = at + p;
                let ctx: String = d[p.saturating_sub(48)..(p + n.len() + 48).min(d.len())].iter().map(|&b| if (0x20..0x7f).contains(&b) { b as char } else { '.' }).collect();
                println!("{} +{:#x} [{}]: {}", name, p, String::from_utf8_lossy(n), ctx);
                at = p + 1;
                shown += 1;
                if shown >= 40 {
                    break;
                }
            }
        }
    }
}


/// SL_FW_DIR, SL_FW_KEYS, SL_DUMP_PROG=<hex program id>, SL_DUMP_DIR:
/// write each NSO of that program's ExeFS (decompressed) to the dir.
#[test]
#[ignore]
fn dump_nso() {
    let dir = std::env::var("SL_FW_DIR").unwrap();
    let map = crate::loader::parse_key_file(&std::fs::read_to_string(std::env::var("SL_FW_KEYS").unwrap()).unwrap());
    let search = std::env::var("SL_FW_SEARCH").ok().and_then(|p| std::fs::read(p).ok());
    let pw=std::env::var("SL_DUMP_PROG").unwrap(); let want = if pw=="all" {u64::MAX} else {u64::from_str_radix(&pw,16).unwrap()};
    let out_dir = std::env::var("SL_DUMP_DIR").unwrap();
    let _ = std::fs::create_dir_all(&out_dir);
    let mut keys = Keys::new(&map, search.as_deref());
    // Derive master keys from the NCAs first.
    let mut paths: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).collect();
    paths.sort();
    for path in &paths {
        let Ok(data) = std::fs::read(path) else { continue };
        if let Ok(nca) = Nca::open(data, &keys) {
            let _ = nca.master_key(&mut keys);
        }
    }
    for path in &paths {
        let Ok(data) = std::fs::read(path) else { continue };
        let Ok(nca) = Nca::open(data, &keys) else { continue };
        if want == 0 {
            println!("program {:016x} content_type {}", nca.program_id, nca.content_type);
            continue;
        }
        if (want!=u64::MAX && nca.program_id != want) || nca.content_type == CONTENT_TYPE_META {
            continue;
        }
        let Ok(files) = nca.pfs0_files(&mut keys) else { continue };
        for (name, f) in files {
            if f.len() < 0x100 || &f[..4] != b"NSO0" {
                continue;
            }
            let flags = u32::from_le_bytes(f[0xc..0x10].try_into().unwrap());
            let mut out = Vec::new();
            let mut bases = [0u32; 3];
            for seg in 0..3 {
                let h = 0x10 + 0x10 * seg;
                let memoff = u32::from_le_bytes(f[h + 4..h + 8].try_into().unwrap());
                bases[seg] = memoff;
                let off = u32::from_le_bytes(f[h..h + 4].try_into().unwrap()) as usize;
                let size = u32::from_le_bytes(f[h + 8..h + 12].try_into().unwrap()) as usize;
                let csize = u32::from_le_bytes(f[0x60 + 4 * seg..0x64 + 4 * seg].try_into().unwrap()) as usize;
                let Some(src) = f.get(off..off + if flags & (1 << seg) != 0 { csize } else { size }) else { continue };
                let seg_data = if flags & (1 << seg) != 0 { lz4_block(src, size) } else { src.to_vec() };
                // Pad to the segment's memory offset so the image is laid
                // out as loaded.
                if out.len() < memoff as usize {
                    out.resize(memoff as usize, 0);
                }
                out.extend_from_slice(&seg_data);
            }
            let p = format!("{}/{:016x}_{}.bin", out_dir, nca.program_id, name);
            std::fs::write(&p, &out).unwrap();
            println!("wrote {} ({} bytes, text@{:#x})", p, out.len(), bases[0]);
        }
    }
}
