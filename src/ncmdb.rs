//! The content meta database of the built-in system storage, generated
//! from a firmware's meta NCAs.
//!
//! The database is a key-value archive ("IMKV" header, then one "IMEN"
//! record per entry) mapping a ContentMetaKey {id, version, type,
//! install type} to the stored form of the title's packaged content meta:
//! the header {extended header size, content count, content meta count,
//! attributes, storage}, the extended header, a content info for the meta
//! NCA itself followed by those of the title's contents (without their
//! hashes; delta fragments dropped), the content meta infos and any
//! extended data.

use crate::nca::{Keys, Nca, CONTENT_TYPE_META};
use std::path::Path;

const CONTENT_TYPE_DELTA_FRAGMENT: u8 = 6;
const PACKAGED_HEADER: usize = 0x20;
const PACKAGED_CONTENT_INFO: usize = 0x38;
const CONTENT_INFO: usize = 0x18;
const CONTENT_META_INFO: usize = 0x10;

/// One database entry.
pub struct Entry {
    pub id: u64,
    pub version: u32,
    pub meta_type: u8,
    pub key: [u8; 16],
    pub value: Vec<u8>,
}

fn u16_at(b: &[u8], o: usize) -> usize {
    u16::from_le_bytes([b[o], b[o + 1]]) as usize
}

/// Size of the extended data following the content meta infos, as given
/// by the extended header (SystemUpdate: u32 at 0; Patch: u32 at 0xc;
/// Delta: u32 at 0x8).
fn extended_data_size(meta_type: u8, ext: &[u8]) -> usize {
    let at = |o: usize| ext.get(o..o + 4).map_or(0, |b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
    match meta_type {
        0x03 => at(0),
        0x81 => at(0xc),
        0x83 => at(0x8),
        _ => 0,
    }
}

/// Convert a packaged content meta (.cnmt) to its database entry; `meta_id`
/// and `meta_size` describe the meta NCA itself.
pub fn convert(cnmt: &[u8], meta_id: [u8; 16], meta_size: u64) -> Result<Entry, String> {
    if cnmt.len() < PACKAGED_HEADER {
        return Err("truncated cnmt".into());
    }
    let id = u64::from_le_bytes(cnmt[0..8].try_into().unwrap());
    let version = u32::from_le_bytes(cnmt[8..12].try_into().unwrap());
    let meta_type = cnmt[0xc];
    let ext_size = u16_at(cnmt, 0xe);
    let content_count = u16_at(cnmt, 0x10);
    let meta_count = u16_at(cnmt, 0x12);
    let attributes = cnmt[0x14];
    let ext = PACKAGED_HEADER;
    let infos = ext + ext_size;
    let metas = infos + content_count * PACKAGED_CONTENT_INFO;
    let ext_data = metas + meta_count * CONTENT_META_INFO;
    let ext_data_size = extended_data_size(meta_type, &cnmt[ext..infos.min(cnmt.len())]);
    if cnmt.len() < ext_data + ext_data_size {
        return Err(format!("cnmt of {:016x} is truncated", id));
    }

    let mut contents = Vec::new();
    let mut meta_info = [0u8; CONTENT_INFO];
    meta_info[..16].copy_from_slice(&meta_id);
    meta_info[16..20].copy_from_slice(&(meta_size as u32).to_le_bytes());
    meta_info[20] = (meta_size >> 32) as u8;
    meta_info[22] = 0; // ContentType::Meta
    contents.push(meta_info.to_vec());
    for i in 0..content_count {
        let info = &cnmt[infos + i * PACKAGED_CONTENT_INFO + 0x20..infos + (i + 1) * PACKAGED_CONTENT_INFO];
        if info[22] != CONTENT_TYPE_DELTA_FRAGMENT {
            contents.push(info.to_vec());
        }
    }

    let mut value = Vec::new();
    value.extend_from_slice(&(ext_size as u16).to_le_bytes());
    value.extend_from_slice(&(contents.len() as u16).to_le_bytes());
    value.extend_from_slice(&(meta_count as u16).to_le_bytes());
    value.push(attributes);
    value.push(0); // storage id: none
    value.extend_from_slice(&cnmt[ext..infos]);
    for c in &contents {
        value.extend_from_slice(c);
    }
    value.extend_from_slice(&cnmt[metas..ext_data]);
    value.extend_from_slice(&cnmt[ext_data..ext_data + ext_data_size]);

    let mut key = [0u8; 16];
    key[0..8].copy_from_slice(&id.to_le_bytes());
    key[8..12].copy_from_slice(&version.to_le_bytes());
    key[12] = meta_type;
    key[13] = 0; // install type: full
    Ok(Entry { id, version, meta_type, key, value })
}

/// Database entries for all meta NCAs in the firmware folder `fw`.
pub fn entries(fw: &Path, keys: &mut Keys) -> Result<Vec<Entry>, String> {
    let mut names: Vec<String> = std::fs::read_dir(fw)
        .map_err(|e| format!("{}: {}", fw.display(), e))?
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .filter(|n| n.ends_with(".cnmt.nca"))
        .collect();
    names.sort();
    let mut out = Vec::new();
    for name in names {
        let path = fw.join(&name);
        let data = std::fs::read(&path).map_err(|e| format!("{}: {}", path.display(), e))?;
        let size = data.len() as u64;
        let id_hex = &name[..name.len() - ".cnmt.nca".len()];
        let meta_id: [u8; 16] = (0..16)
            .map(|i| id_hex.get(2 * i..2 * i + 2).and_then(|h| u8::from_str_radix(h, 16).ok()))
            .collect::<Option<Vec<u8>>>()
            .and_then(|v| v.try_into().ok())
            .ok_or_else(|| format!("{}: name is not a content id", name))?;
        let nca = Nca::open(data, keys).map_err(|e| format!("{}: {}", name, e))?;
        if nca.content_type != CONTENT_TYPE_META {
            return Err(format!("{}: not a meta NCA", name));
        }
        let files = nca.pfs0_files(keys).map_err(|e| format!("{}: {}", name, e))?;
        let (_, cnmt) =
            files.iter().find(|(n, _)| n.ends_with(".cnmt")).ok_or_else(|| format!("{}: no .cnmt", name))?;
        out.push(convert(cnmt, meta_id, size).map_err(|e| format!("{}: {}", name, e))?);
    }
    out.sort_by(|a, b| (a.id, a.version, a.meta_type).cmp(&(b.id, b.version, b.meta_type)));
    Ok(out)
}

/// Serialize entries as a key-value archive (imkvdb.arc).
pub fn archive(entries: &[Entry]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(b"IMKV");
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(entries.len() as u32).to_le_bytes());
    for e in entries {
        out.extend_from_slice(b"IMEN");
        out.extend_from_slice(&(e.key.len() as u32).to_le_bytes());
        out.extend_from_slice(&(e.value.len() as u32).to_le_bytes());
        out.extend_from_slice(&e.key);
        out.extend_from_slice(&e.value);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_packaged_meta() {
        // SystemProgram 0100000000000001 v0x100 with one Program content.
        let mut cnmt = vec![0u8; PACKAGED_HEADER + PACKAGED_CONTENT_INFO + 0x20];
        cnmt[0..8].copy_from_slice(&0x0100000000000001u64.to_le_bytes());
        cnmt[8..12].copy_from_slice(&0x100u32.to_le_bytes());
        cnmt[0xc] = 1;
        cnmt[0x10] = 1;
        let info = PACKAGED_HEADER + 0x20;
        cnmt[info..info + 16].copy_from_slice(&[0xab; 16]);
        cnmt[info + 16] = 0x34;
        cnmt[info + 22] = 1; // Program
        let e = convert(&cnmt, [0xcd; 16], 0x1000).unwrap();
        assert_eq!(e.key[..12], [1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0]);
        assert_eq!(e.key[12], 1);
        assert_eq!(e.value.len(), 8 + 2 * CONTENT_INFO);
        assert_eq!(e.value[2], 2); // meta + program
        assert_eq!(e.value[8..24], [0xcd; 16]);
        assert_eq!(e.value[8 + 16..8 + 20], 0x1000u32.to_le_bytes());
        assert_eq!(e.value[8 + CONTENT_INFO..8 + CONTENT_INFO + 16], [0xab; 16]);
        assert_eq!(e.value[8 + CONTENT_INFO + 22], 1);
        let arc = archive(&[e]);
        assert_eq!(&arc[..4], b"IMKV");
        assert_eq!(arc[8], 1);
        assert_eq!(&arc[12..16], b"IMEN");
    }
}
