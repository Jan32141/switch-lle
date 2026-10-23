//! Generating a Horizon save data image ("DISF" format) on the host.
//!
//! The layout reproduces what the system's FS creates for a small system
//! save (n blocks of 16 KiB data, as much journal space), layer by layer:
//!
//! * header (twice): DISF layout, duplex (DPFS), integrity (IVFC), journal
//!   (JNGL), save filesystem (SAVE) and two remap (RMAP) headers, extra
//!   data (twice), the allocation table's integrity header; a SHA-256 over
//!   0x300..0x4000 and an AES-CMAC over 0x100..0x300;
//! * the main remap maps the duplex bitmaps, the two duplex data copies and
//!   the journal data into the file;
//! * the meta remap maps the journal tables, the allocation table and the
//!   hash levels into the duplex data;
//! * the journal maps the virtual blocks to physical blocks (identity here);
//! * hash levels: SHA-256(salt || block) with bit 255 set; the salt is an
//!   HMAC-SHA256 keyed with "HierarchicalIntegrityVerificationStorage::Lx"
//!   over a salt source (zero for the allocation table's tree);
//! * the save filesystem: an allocation table of {prev, next} chains and
//!   directory/file tables of 0x60-byte entries in blocks 0 and 1.
//!
//! Duplex copies and master hashes are written identically, so whichever
//! the reader selects holds the same data.

use crate::crypto::mac::{cmac, hmac_sha256};
use crate::crypto::sha::sha256;

const BLOCK: usize = 0x4000;
/// Largest data size the fixed meta layout covers (journal map: 0x200 bytes).
pub const MAX_DATA_BLOCKS: usize = 64;

const MAIN_ENTRIES: usize = 0x8000;
const META_ENTRIES: usize = 0xc000;
const MAIN_DATA: usize = 0x10000;
// Main remap physical layout (relative to MAIN_DATA).
const DUPLEX_L1_A: usize = 0;
const DUPLEX_L1_B: usize = 0x4000;
const DUPLEX_DATA_A: usize = 0x8000;
const DUPLEX_DATA_B: usize = 0x24000;
const DUPLEX_DATA_SIZE: usize = 0x1c000;
const JOURNAL_DATA: usize = 0x40000;
// Meta remap physical layout (relative to the duplex data).
const JMAP: usize = 0;
const JFREE_BITMAP: usize = 0x600;
const FAT: usize = 0x800;
const IVFC_L1: usize = 0x4800;
const IVFC_L2: usize = 0x8800;
const IVFC_L3: usize = 0xc800;
const FAT_IVFC_L1: usize = 0x10800;
const FAT_IVFC_L2: usize = 0x14800;

/// Entries in the directory and file tables (0x60 bytes each).
const TABLE_ENTRY: usize = 0x60;
const TABLE_CAPACITY: u32 = (BLOCK / TABLE_ENTRY) as u32;

fn put32(b: &mut [u8], off: usize, v: u32) {
    b[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

fn put64(b: &mut [u8], off: usize, v: u64) {
    b[off..off + 8].copy_from_slice(&v.to_le_bytes());
}

/// Salted block hash with the "valid" bit set.
fn block_hash(salt_source: &[u8; 32], level: &str, data: &[u8]) -> [u8; 32] {
    let salt = hmac_sha256(format!("HierarchicalIntegrityVerificationStorage::{}", level).as_bytes(), salt_source);
    let mut buf = salt.to_vec();
    buf.extend_from_slice(data);
    let mut h = sha256(&buf);
    h[31] |= 0x80;
    h
}

/// A file to place into the save: path relative to the root ("meta/x").
pub struct SaveFile<'a> {
    pub path: &'a str,
    pub data: &'a [u8],
}

struct Dir {
    name: String,
    parent: usize,
    child_dirs: Vec<usize>,
    files: Vec<usize>,
}

/// Build a system save image of `data_blocks` 16 KiB blocks holding `files`.
///
/// `save_id` and `flags` go into the extra data; `mac_key` is the
/// console's save MAC key; `seed` makes the salt and commit id
/// deterministic.
pub fn build_system_save(
    save_id: u64,
    flags: u32,
    data_blocks: usize,
    files: &[SaveFile],
    mac_key: &[u8],
    seed: &[u8],
) -> Result<Vec<u8>, String> {
    if !(3..=MAX_DATA_BLOCKS).contains(&data_blocks) {
        return Err(format!("unsupported save size of {} blocks", data_blocks));
    }
    let journal_blocks = 2 * data_blocks;
    let data_size = BLOCK * data_blocks;
    let file_size = MAIN_DATA + JOURNAL_DATA + journal_blocks * BLOCK;
    // --- save filesystem: directory tree, tables, allocation -------------
    let mut dirs = vec![Dir { name: String::new(), parent: 0, child_dirs: Vec::new(), files: Vec::new() }];
    let mut file_dir = Vec::new();
    for (fi, f) in files.iter().enumerate() {
        let parts: Vec<&str> = f.path.split('/').filter(|p| !p.is_empty()).collect();
        let (name, path) = parts.split_last().ok_or("empty path")?;
        if name.len() > 0x40 {
            return Err(format!("name too long: {}", name));
        }
        let mut cur = 0;
        for p in path {
            cur = match dirs[cur].child_dirs.iter().copied().find(|&d| dirs[d].name == *p) {
                Some(d) => d,
                None => {
                    dirs.push(Dir { name: p.to_string(), parent: cur, child_dirs: Vec::new(), files: Vec::new() });
                    let d = dirs.len() - 1;
                    dirs[cur].child_dirs.push(d);
                    d
                }
            };
        }
        dirs[cur].files.push(fi);
        file_dir.push(cur);
    }
    if dirs.len() + 2 > TABLE_CAPACITY as usize || files.len() + 2 > TABLE_CAPACITY as usize {
        return Err("too many entries for one table block".into());
    }

    // Data blocks: 0 = directory table, 1 = file table, then the files.
    let mut blocks = vec![vec![0u8; BLOCK]; data_blocks];
    let mut fat = vec![0u8; BLOCK];
    let mut next_block = 2;
    let mut file_start = Vec::new();
    let set_entry = |fat: &mut Vec<u8>, i: usize, prev: u32, next: u32| {
        put32(fat, 8 * i, prev);
        put32(fat, 8 * i + 4, next);
    };
    // A contiguous chain of `n` blocks starting at block `s` (entries s+1..).
    let chain = |fat: &mut Vec<u8>, s: usize, n: usize| {
        let first = s + 1;
        let last = s + n;
        if n == 1 {
            set_entry(fat, first, 0x8000_0000, 0);
        } else {
            set_entry(fat, first, 0x8000_0000, 0x8000_0000);
            set_entry(fat, first + 1, 0x8000_0000 | first as u32, last as u32);
            set_entry(fat, last, 0x8000_0000 | first as u32, last as u32);
        }
    };
    chain(&mut fat, 0, 1);
    chain(&mut fat, 1, 1);
    for f in files {
        let n = f.data.len().div_ceil(BLOCK);
        if f.data.is_empty() {
            file_start.push(0x8000_0000u32);
            continue;
        }
        if next_block + n > data_blocks {
            return Err("files do not fit into the save".into());
        }
        for (k, c) in f.data.chunks(BLOCK).enumerate() {
            blocks[next_block + k][..c.len()].copy_from_slice(c);
        }
        chain(&mut fat, next_block, n);
        file_start.push(next_block as u32);
        next_block += n;
    }
    let used_blocks = next_block;
    // Free list: the remaining blocks as one range.
    if used_blocks < data_blocks {
        set_entry(&mut fat, 0, 0, used_blocks as u32 + 1);
        chain(&mut fat, used_blocks, data_blocks - used_blocks);
    }

    // Directory table (entries 0 header, 1 used-list head, 2 root, 3..).
    {
        let t = &mut blocks[0];
        put32(t, 0, dirs.len() as u32 + 2);
        put32(t, 4, TABLE_CAPACITY);
        for (i, d) in dirs.iter().enumerate() {
            let e = &mut t[(i + 2) * TABLE_ENTRY..(i + 3) * TABLE_ENTRY];
            put32(e, 0, if i == 0 { 0 } else { d.parent as u32 + 2 });
            e[4..4 + d.name.len()].copy_from_slice(d.name.as_bytes());
            let next_sibling = if i == 0 {
                None
            } else {
                let list = &dirs[d.parent].child_dirs;
                list.iter().position(|&x| x == i).and_then(|p| list.get(p + 1).copied())
            };
            put32(e, 0x44, next_sibling.map_or(0, |s| s as u32 + 2));
            put32(e, 0x48, d.child_dirs.first().map_or(0, |&c| c as u32 + 2));
            put32(e, 0x4c, d.files.first().map_or(0, |&f| f as u32 + 2));
            // Used list runs from the newest entry back to the root.
            put32(e, 0x5c, if i == 0 { 0 } else { i as u32 + 1 });
        }
        put32(t, TABLE_ENTRY + 0x5c, dirs.len() as u32 + 1);
    }
    // File table (entries 0 header, 1 used-list head, 2..).
    {
        let t = &mut blocks[1];
        put32(t, 0, files.len() as u32 + 2);
        put32(t, 4, TABLE_CAPACITY);
        for (i, f) in files.iter().enumerate() {
            let name = f.path.rsplit('/').next().unwrap();
            let dir = file_dir[i];
            let e = &mut t[(i + 2) * TABLE_ENTRY..(i + 3) * TABLE_ENTRY];
            put32(e, 0, dir as u32 + 2);
            e[4..4 + name.len()].copy_from_slice(name.as_bytes());
            let list = &dirs[dir].files;
            let pos = list.iter().position(|&x| x == i).unwrap();
            put32(e, 0x44, list.get(pos + 1).map_or(0, |&s| s as u32 + 2));
            put32(e, 0x48, file_start[i]);
            put64(e, 0x4c, f.data.len() as u64);
            put32(e, 0x5c, if i == 0 { 0 } else { i as u32 + 1 });
        }
        put32(t, TABLE_ENTRY + 0x5c, if files.is_empty() { 0 } else { files.len() as u32 + 1 });
    }

    // --- hash trees -------------------------------------------------------
    let salt_source = sha256(&[seed, b"salt"].concat());
    let mut l3 = vec![0u8; BLOCK];
    for (i, b) in blocks.iter().enumerate().take(used_blocks) {
        l3[32 * i..32 * i + 32].copy_from_slice(&block_hash(&salt_source, "L3", b));
    }
    let mut l2 = vec![0u8; BLOCK];
    l2[..32].copy_from_slice(&block_hash(&salt_source, "L2", &l3));
    let mut l1 = vec![0u8; BLOCK];
    l1[..32].copy_from_slice(&block_hash(&salt_source, "L1", &l2));
    let master = block_hash(&salt_source, "Master", &l1);

    let zero = [0u8; 32];
    let mut fl2 = vec![0u8; BLOCK];
    fl2[..32].copy_from_slice(&block_hash(&zero, "L2", &fat));
    let mut fl1 = vec![0u8; BLOCK];
    fl1[..32].copy_from_slice(&block_hash(&zero, "L1", &fl2));
    let fat_master = block_hash(&zero, "Master", &fl1);

    // --- meta data (inside the duplex data) -------------------------------
    let mut duplex = vec![0u8; DUPLEX_DATA_SIZE];
    for i in 0..data_blocks {
        put32(&mut duplex, JMAP + 8 * i, 0x8000_0000 | i as u32);
    }
    // Free physical journal blocks (bit set = free, MSB first per word).
    for blk in data_blocks..journal_blocks {
        let off = JFREE_BITMAP + (blk / 32) * 4;
        let w = u32::from_le_bytes(duplex[off..off + 4].try_into().unwrap()) | (1 << (31 - blk % 32));
        put32(&mut duplex, off, w);
    }
    duplex[FAT..FAT + BLOCK].copy_from_slice(&fat);
    duplex[IVFC_L1..IVFC_L1 + BLOCK].copy_from_slice(&l1);
    duplex[IVFC_L2..IVFC_L2 + BLOCK].copy_from_slice(&l2);
    duplex[IVFC_L3..IVFC_L3 + BLOCK].copy_from_slice(&l3);
    duplex[FAT_IVFC_L1..FAT_IVFC_L1 + BLOCK].copy_from_slice(&fl1);
    duplex[FAT_IVFC_L2..FAT_IVFC_L2 + BLOCK].copy_from_slice(&fl2);

    // --- the file ---------------------------------------------------------
    let mut out = vec![0u8; file_size];
    // Main remap entries: virtual (segment << 60), physical, size, alignment.
    let main_map: [(u64, usize, usize, u32); 5] = [
        (0, DUPLEX_L1_A, 0x4000, 0x200),
        (1 << 60, DUPLEX_L1_B, 0x4000, 0x200),
        (2 << 60, DUPLEX_DATA_A, DUPLEX_DATA_SIZE, 0x200),
        (3 << 60, DUPLEX_DATA_B, DUPLEX_DATA_SIZE, 0x200),
        (4 << 60, JOURNAL_DATA, journal_blocks * BLOCK, 0x4000),
    ];
    for (i, &(v, p, s, a)) in main_map.iter().enumerate() {
        let o = MAIN_ENTRIES + 0x20 * i;
        put64(&mut out, o, v);
        put64(&mut out, o + 8, p as u64);
        put64(&mut out, o + 16, s as u64);
        put32(&mut out, o + 24, a);
    }
    // Meta remap entries (segment << 59).
    let meta_map: [(usize, usize); 10] = [
        (0, 0x200),
        (0x200, 0x200),
        (0x400, 0x200),
        (0x600, 0x200),
        (FAT, BLOCK),
        (IVFC_L1, BLOCK),
        (IVFC_L2, BLOCK),
        (IVFC_L3, BLOCK),
        (FAT_IVFC_L1, BLOCK),
        (FAT_IVFC_L2, BLOCK),
    ];
    for (i, &(p, s)) in meta_map.iter().enumerate() {
        let o = META_ENTRIES + 0x20 * i;
        put64(&mut out, o, (i as u64) << 59);
        put64(&mut out, o + 8, p as u64);
        put64(&mut out, o + 16, s as u64);
        put32(&mut out, o + 24, 0x200);
    }
    // Duplex: both bitmaps zero, both data copies identical.
    let md = MAIN_DATA;
    out[md + DUPLEX_DATA_A..md + DUPLEX_DATA_A + DUPLEX_DATA_SIZE].copy_from_slice(&duplex);
    out[md + DUPLEX_DATA_B..md + DUPLEX_DATA_B + DUPLEX_DATA_SIZE].copy_from_slice(&duplex);
    // Journal data: virtual block i in physical block i.
    for (i, b) in blocks.iter().enumerate() {
        let o = md + JOURNAL_DATA + i * BLOCK;
        out[o..o + BLOCK].copy_from_slice(b);
    }

    // --- header -----------------------------------------------------------
    let mut h = vec![0u8; 0x4000];
    // DISF layout.
    h[0x100..0x104].copy_from_slice(b"DISF");
    put32(&mut h, 0x104, 0x50000);
    let layout: [u64; 38] = [
        MAIN_ENTRIES as u64,
        0x4000,
        META_ENTRIES as u64,
        0x4000,
        MAIN_DATA as u64,
        (file_size - MAIN_DATA) as u64,
        0,
        1 << 60,
        0x4000,
        2 << 60,
        3 << 60,
        DUPLEX_DATA_SIZE as u64,
        4 << 60,
        data_size as u64,
        data_size as u64,
        data_size as u64,
        0xc00,
        0xc40,
        0x40,
        0xc80,
        0xca0,
        0x20,
        0,
        0x200,
        1 << 59,
        0x200,
        2 << 59,
        0x200,
        3 << 59,
        0x200,
        5 << 59,
        0x4000,
        6 << 59,
        0x4000,
        7 << 59,
        0x4000,
        4 << 59,
        0x4000,
    ];
    for (i, v) in layout.iter().enumerate() {
        put64(&mut h, 0x128 + 8 * i, *v);
    }
    h[0x258] = 0; // duplex index
    put64(&mut h, 0x260, 0xcc0);
    put64(&mut h, 0x268, 0xce0);
    put64(&mut h, 0x270, 8 << 59);
    put64(&mut h, 0x278, 0x4000);
    put64(&mut h, 0x280, 9 << 59);
    put64(&mut h, 0x288, 0x4000);
    // DPFS (duplex) header: master bitmap, L1 bitmap, data.
    h[0x300..0x304].copy_from_slice(b"DPFS");
    put32(&mut h, 0x304, 0x10000);
    put64(&mut h, 0x308, 0);
    put64(&mut h, 0x310, 0x40);
    put32(&mut h, 0x318, 0);
    put64(&mut h, 0x31c, 0x80);
    put64(&mut h, 0x324, 0x4000);
    put32(&mut h, 0x32c, 14);
    put64(&mut h, 0x330, 0xc000);
    put64(&mut h, 0x338, DUPLEX_DATA_SIZE as u64);
    put32(&mut h, 0x340, 14);
    // IVFC header: three hash levels and the data (journal virtual space).
    h[0x344..0x348].copy_from_slice(b"IVFC");
    put32(&mut h, 0x348, 0x20000);
    put32(&mut h, 0x34c, 0x20);
    let levels: [(u64, u64); 4] = [(5 << 59, 0x4000), (6 << 59, 0x4000), (7 << 59, 0x4000), (0, data_size as u64)];
    for (i, &(o, s)) in levels.iter().enumerate() {
        let b = 0x354 + 0x18 * i;
        put64(&mut h, b, o);
        put64(&mut h, b + 8, s);
        put32(&mut h, b + 16, 14);
    }
    h[0x3e4..0x404].copy_from_slice(&salt_source);
    // The allocation table's integrity header (zero salt source).
    h[0xad8..0xadc].copy_from_slice(b"IVFC");
    put32(&mut h, 0xadc, 0x20000);
    put32(&mut h, 0xae0, 0x20);
    let fat_levels: [(u64, u64); 3] = [(8 << 59, 0x4000), (9 << 59, 0x4000), (4 << 59, 0x4000)];
    for (i, &(o, s)) in fat_levels.iter().enumerate() {
        let b = 0xae8 + 0x18 * i;
        put64(&mut h, b, o);
        put64(&mut h, b + 8, s);
        put32(&mut h, b + 16, 14);
    }
    // JNGL (journal) header.
    h[0x408..0x40c].copy_from_slice(b"JNGL");
    put32(&mut h, 0x40c, 0x10000);
    put64(&mut h, 0x410, (journal_blocks * BLOCK) as u64);
    put64(&mut h, 0x418, data_size as u64);
    put64(&mut h, 0x420, BLOCK as u64);
    put32(&mut h, 0x428, 1);
    put32(&mut h, 0x42c, data_blocks as u32);
    put32(&mut h, 0x430, data_blocks as u32);
    // SAVE (filesystem) header.
    h[0x608..0x60c].copy_from_slice(b"SAVE");
    put32(&mut h, 0x60c, 0x60000);
    put64(&mut h, 0x610, data_blocks as u64);
    put64(&mut h, 0x618, BLOCK as u64);
    put64(&mut h, 0x620, BLOCK as u64);
    put64(&mut h, 0x628, 0);
    put32(&mut h, 0x630, data_blocks as u32);
    put64(&mut h, 0x638, 0);
    put64(&mut h, 0x640, data_blocks as u64);
    put32(&mut h, 0x648, 0); // directory table block
    put32(&mut h, 0x64c, 1); // file table block
                             // Remap headers.
    for (o, n, bits) in [(0x650, 5u32, 4u32), (0x690, 10, 5)] {
        h[o..o + 4].copy_from_slice(b"RMAP");
        put32(&mut h, o + 4, 0x10000);
        put32(&mut h, o + 8, n);
        put32(&mut h, o + 12, n);
        put32(&mut h, o + 16, bits);
    }
    // Extra data, twice.
    for base in [0x6d8, 0x8d8] {
        put64(&mut h, base + 0x18, save_id);
        put32(&mut h, base + 0x50, flags);
        put64(&mut h, base + 0x58, data_size as u64);
        put64(&mut h, base + 0x60, data_size as u64);
        h[base + 0x68..base + 0x70].copy_from_slice(&sha256(&[seed, b"commit"].concat())[..8]);
    }
    // Master hashes (both copies).
    h[0xc80..0xca0].copy_from_slice(&master);
    h[0xca0..0xcc0].copy_from_slice(&master);
    h[0xcc0..0xce0].copy_from_slice(&fat_master);
    h[0xce0..0xd00].copy_from_slice(&fat_master);
    // Integrity of the header.
    let layout_hash = sha256(&h[0x300..0x4000]);
    h[0x108..0x128].copy_from_slice(&layout_hash);
    let mac = cmac(mac_key, &h[0x100..0x300]);
    h[..16].copy_from_slice(&mac);
    out[..0x4000].copy_from_slice(&h);
    out[0x4000..0x8000].copy_from_slice(&h);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_integrity() {
        let key = [7u8; 16];
        let data = b"IMKV\0\0\0\0\0\0\0\0";
        let files = [SaveFile { path: "meta/imkvdb.arc", data }];
        let img = build_system_save(0x8000_0000_0000_0120, 3, 27, &files, &key, b"t").unwrap();
        assert_eq!(img.len(), 0x128000);
        assert_eq!(&img[0x100..0x104], b"DISF");
        assert_eq!(img[..0x4000], img[0x4000..0x8000]);
        assert_eq!(cmac(&key, &img[0x100..0x300]), img[..16]);
        assert_eq!(sha256(&img[0x300..0x4000]), img[0x108..0x128]);
        // The file's data is the third block of the journal data.
        let o = MAIN_DATA + JOURNAL_DATA + 2 * BLOCK;
        assert_eq!(&img[o..o + data.len()], data);
        // Master hash over the L1 level (in duplex data copy A).
        let salt: [u8; 32] = img[0x3e4..0x404].try_into().unwrap();
        let l1 = MAIN_DATA + DUPLEX_DATA_A + IVFC_L1;
        assert_eq!(block_hash(&salt, "Master", &img[l1..l1 + BLOCK]), img[0xc80..0xca0]);
    }
}
