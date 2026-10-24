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
    fn master_key(&self, keys: &mut Keys) -> Result<[u8; 16], String> {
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
