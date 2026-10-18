//! FAT32 volume builder (for generating eMMC partitions such as SYSTEM).
//!
//! The volume uses 512-byte sectors and 16 KiB clusters with the data area
//! aligned to a cluster, so every 16 KiB block of the volume is either
//! metadata or exactly one cluster. Blocks are produced in order through a
//! callback, which lets the caller encrypt and store them without holding
//! the whole volume in memory. Blocks that are never produced are free
//! space. Names that are not plain upper-case 8.3 get long file name (VFAT)
//! entries. A directory whose name ends in ".nca" gets the archive bit,
//! which Horizon uses for "concatenation files" (content split into 00, 01..).

use std::path::PathBuf;

pub const CLUSTER: u64 = 0x4000;
const SECTOR: u64 = 512;
const SECTORS_PER_CLUSTER: u64 = CLUSTER / SECTOR;
const EOC: u32 = 0x0fff_ffff;
const ATTR_DIRECTORY: u8 = 0x10;
const ATTR_ARCHIVE: u8 = 0x20;
const ATTR_LFN: u8 = 0x0f;
/// 2025-01-01 00:00 in FAT date format.
const FAT_DATE: u16 = ((2025 - 1980) << 9) | (1 << 5) | 1;

pub enum Source {
    Bytes(Vec<u8>),
    Host(PathBuf),
}

pub enum Node {
    Dir { name: String, children: Vec<Node> },
    File { name: String, source: Source, len: u64 },
}

impl Node {
    pub fn dir(name: &str, children: Vec<Node>) -> Node {
        Node::Dir { name: name.to_string(), children }
    }

    pub fn host_file(name: &str, path: PathBuf) -> Result<Node, String> {
        let len = std::fs::metadata(&path).map_err(|e| format!("{}: {}", path.display(), e))?.len();
        Ok(Node::File { name: name.to_string(), source: Source::Host(path), len })
    }

    /// Mirror a host directory tree.
    pub fn from_host_dir(name: &str, path: &std::path::Path) -> Result<Node, String> {
        let mut entries: Vec<_> =
            std::fs::read_dir(path).map_err(|e| format!("{}: {}", path.display(), e))?.filter_map(|e| e.ok()).collect();
        entries.sort_by_key(|e| e.file_name());
        let mut children = Vec::new();
        for e in entries {
            let n = e.file_name().to_string_lossy().to_string();
            let p = e.path();
            if p.is_dir() {
                children.push(Node::from_host_dir(&n, &p)?);
            } else {
                children.push(Node::host_file(&n, p)?);
            }
        }
        Ok(Node::Dir { name: name.to_string(), children })
    }

    fn name(&self) -> &str {
        match self {
            Node::Dir { name, .. } | Node::File { name, .. } => name,
        }
    }
}

/// Geometry of the volume.
struct Layout {
    total_sectors: u64,
    reserved: u64,
    fat_sectors: u64,
    clusters: u64,
}

impl Layout {
    fn new(size: u64) -> Result<Layout, String> {
        let total_sectors = size / SECTOR;
        let mut reserved = 32;
        // An upper bound on the FAT size is good enough.
        let fat_sectors = ((total_sectors - reserved) / SECTORS_PER_CLUSTER + 2).div_ceil(SECTOR / 4);
        let data_start = reserved + 2 * fat_sectors;
        reserved += data_start.next_multiple_of(SECTORS_PER_CLUSTER) - data_start;
        let clusters = (total_sectors - reserved - 2 * fat_sectors) / SECTORS_PER_CLUSTER;
        if clusters < 65525 {
            return Err(format!("volume of {:#x} bytes is too small for FAT32 with 16 KiB clusters", size));
        }
        Ok(Layout { total_sectors, reserved, fat_sectors, clusters })
    }

    fn data_start(&self) -> u64 {
        (self.reserved + 2 * self.fat_sectors) * SECTOR
    }

    fn cluster_offset(&self, cluster: u32) -> u64 {
        self.data_start() + (cluster as u64 - 2) * CLUSTER
    }
}

/// One directory entry to be written (name already split into LFN + SFN).
struct Entry {
    lfn: Option<Vec<u16>>,
    sfn: [u8; 11],
    attr: u8,
    cluster: u32,
    size: u32,
}

/// Allocation result for one node.
struct Alloc {
    first: u32,
    count: u32,
}

fn is_plain_sfn(name: &str) -> bool {
    let (base, ext) = match name.rsplit_once('.') {
        Some((b, e)) => (b, e),
        None => (name, ""),
    };
    let ok =
        |s: &str| s.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || "_-~!#$%&'()@^`{}".contains(c));
    !base.is_empty() && base.len() <= 8 && ext.len() <= 3 && ok(base) && ok(ext) && name != "." && name != ".."
}

fn sfn_bytes(base: &str, ext: &str) -> [u8; 11] {
    let mut s = [b' '; 11];
    for (i, b) in base.bytes().take(8).enumerate() {
        s[i] = b;
    }
    for (i, b) in ext.bytes().take(3).enumerate() {
        s[8 + i] = b;
    }
    s
}

/// Short names for the children of one directory (unique within it).
fn short_names(names: &[&str]) -> Vec<(Option<Vec<u16>>, [u8; 11])> {
    let mut used = std::collections::HashSet::new();
    let mut out = Vec::new();
    for name in names {
        if is_plain_sfn(name) {
            let (b, e) = name.rsplit_once('.').unwrap_or((name, ""));
            let s = sfn_bytes(b, e);
            used.insert(s);
            out.push((None, s));
            continue;
        }
        let clean = |s: &str| -> String {
            s.chars().filter(|c| c.is_ascii_alphanumeric()).map(|c| c.to_ascii_uppercase()).collect()
        };
        let (b, e) = match name.rsplit_once('.') {
            Some((b, e)) if !b.is_empty() => (clean(b), clean(e)),
            _ => (clean(name), String::new()),
        };
        let mut n = 1;
        let s = loop {
            let tail = format!("~{}", n);
            let base: String = b.chars().take(8 - tail.len()).collect::<String>() + &tail;
            let s = sfn_bytes(&base, &e.chars().take(3).collect::<String>());
            if used.insert(s) {
                break s;
            }
            n += 1;
        };
        out.push((Some(name.encode_utf16().collect()), s));
    }
    out
}

fn lfn_checksum(sfn: &[u8; 11]) -> u8 {
    sfn.iter().fold(0u8, |sum, &c| ((sum & 1) << 7).wrapping_add(sum >> 1).wrapping_add(c))
}

fn encode_entries(entries: &[Entry]) -> Vec<u8> {
    let mut out = Vec::new();
    for e in entries {
        if let Some(name) = &e.lfn {
            let csum = lfn_checksum(&e.sfn);
            let mut chars = name.clone();
            if chars.len() % 13 != 0 {
                chars.push(0);
                while chars.len() % 13 != 0 {
                    chars.push(0xffff);
                }
            }
            let parts = chars.len() / 13;
            for p in (0..parts).rev() {
                let mut d = [0u8; 32];
                d[0] = (p as u8 + 1) | if p == parts - 1 { 0x40 } else { 0 };
                d[11] = ATTR_LFN;
                d[13] = csum;
                let c = &chars[p * 13..p * 13 + 13];
                let pos = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];
                for (i, &ch) in c.iter().enumerate() {
                    d[pos[i]..pos[i] + 2].copy_from_slice(&ch.to_le_bytes());
                }
                out.extend_from_slice(&d);
            }
        }
        let mut d = [0u8; 32];
        d[..11].copy_from_slice(&e.sfn);
        d[11] = e.attr;
        for o in [16, 18, 24] {
            d[o..o + 2].copy_from_slice(&FAT_DATE.to_le_bytes());
        }
        d[20..22].copy_from_slice(&((e.cluster >> 16) as u16).to_le_bytes());
        d[26..28].copy_from_slice(&(e.cluster as u16).to_le_bytes());
        d[28..32].copy_from_slice(&e.size.to_le_bytes());
        out.extend_from_slice(&d);
    }
    out
}

fn entries_len(children: &[Node], is_root: bool) -> u64 {
    let names: Vec<&str> = children.iter().map(|c| c.name()).collect();
    let mut n = if is_root { 0 } else { 2 };
    for (lfn, _) in short_names(&names) {
        n += 1 + lfn.map_or(0, |l| (l.len() + 1).div_ceil(13));
    }
    n as u64 * 32
}

/// Build the volume, calling `emit(offset, block)` for every 16 KiB block
/// that holds metadata or file data, in increasing offset order.
pub fn build(size: u64, root: &[Node], emit: &mut dyn FnMut(u64, &[u8]) -> Result<(), String>) -> Result<(), String> {
    let layout = Layout::new(size)?;
    // Pass 1: allocate clusters (contiguous per directory / file).
    let mut next: u32 = 2;
    let mut allocs: Vec<Alloc> = Vec::new(); // in pre-order: root, then nodes
    fn alloc(n: u64, next: &mut u32) -> Alloc {
        let a = Alloc { first: if n == 0 { 0 } else { *next }, count: n as u32 };
        *next += n as u32;
        a
    }
    fn walk_alloc(children: &[Node], is_root: bool, next: &mut u32, allocs: &mut Vec<Alloc>) {
        allocs.push(alloc(entries_len(children, is_root).div_ceil(CLUSTER).max(1), next));
        for c in children {
            match c {
                Node::Dir { children, .. } => walk_alloc(children, false, next, allocs),
                Node::File { len, .. } => allocs.push(alloc(len.div_ceil(CLUSTER), next)),
            }
        }
    }
    walk_alloc(root, true, &mut next, &mut allocs);
    if next as u64 - 2 > layout.clusters {
        return Err(format!("contents need {} clusters, the volume has {}", next - 2, layout.clusters));
    }

    // Reserved area + both FATs.
    let fat_bytes = layout.fat_sectors * SECTOR;
    let mut meta = vec![0u8; layout.data_start() as usize];
    write_boot_sector(&mut meta, &layout, 0);
    write_fsinfo(&mut meta, &layout, next, 1);
    write_boot_sector(&mut meta, &layout, 6);
    write_fsinfo(&mut meta, &layout, next, 7);
    let mut fat = vec![0u8; fat_bytes as usize];
    fat[0..4].copy_from_slice(&0x0fff_fff8u32.to_le_bytes());
    fat[4..8].copy_from_slice(&EOC.to_le_bytes());
    for a in &allocs {
        for i in 0..a.count {
            let c = a.first + i;
            let v = if i + 1 == a.count { EOC } else { c + 1 };
            fat[c as usize * 4..c as usize * 4 + 4].copy_from_slice(&v.to_le_bytes());
        }
    }
    for f in 0..2 {
        let off = (layout.reserved * SECTOR + f * fat_bytes) as usize;
        meta[off..off + fat_bytes as usize].copy_from_slice(&fat);
    }
    for (i, block) in meta.chunks(CLUSTER as usize).enumerate() {
        emit(i as u64 * CLUSTER, block)?;
    }

    // Pass 2: directory contents and file data, in allocation order.
    let mut idx = 0;
    emit_dir(&layout, root, true, 0, &allocs, &mut idx, emit)
}

fn emit_dir(
    layout: &Layout,
    children: &[Node],
    is_root: bool,
    parent_cluster: u32,
    allocs: &[Alloc],
    idx: &mut usize,
    emit: &mut dyn FnMut(u64, &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    let me = &allocs[*idx];
    *idx += 1;
    // Children allocations follow in pre-order; find each child's index.
    let mut child_idx = Vec::new();
    let mut i = *idx;
    fn subtree_len(n: &Node) -> usize {
        match n {
            Node::File { .. } => 1,
            Node::Dir { children, .. } => 1 + children.iter().map(subtree_len).sum::<usize>(),
        }
    }
    for c in children {
        child_idx.push(i);
        i += subtree_len(c);
    }
    let names: Vec<&str> = children.iter().map(|c| c.name()).collect();
    let mut entries = Vec::new();
    if !is_root {
        entries.push(Entry { lfn: None, sfn: *b".          ", attr: ATTR_DIRECTORY, cluster: me.first, size: 0 });
        entries.push(Entry { lfn: None, sfn: *b"..         ", attr: ATTR_DIRECTORY, cluster: parent_cluster, size: 0 });
    }
    for ((c, (lfn, sfn)), ci) in children.iter().zip(short_names(&names)).zip(&child_idx) {
        let a = &allocs[*ci];
        entries.push(match c {
            Node::Dir { name, .. } => Entry {
                lfn,
                sfn,
                attr: ATTR_DIRECTORY | if name.to_lowercase().ends_with(".nca") { ATTR_ARCHIVE } else { 0 },
                cluster: a.first,
                size: 0,
            },
            Node::File { len, .. } => Entry { lfn, sfn, attr: ATTR_ARCHIVE, cluster: a.first, size: *len as u32 },
        });
    }
    let mut data = encode_entries(&entries);
    data.resize((me.count as u64 * CLUSTER) as usize, 0);
    for (k, block) in data.chunks(CLUSTER as usize).enumerate() {
        emit(layout.cluster_offset(me.first) + k as u64 * CLUSTER, block)?;
    }
    for c in children {
        match c {
            Node::Dir { children: cc, .. } => {
                emit_dir(layout, cc, false, if is_root { 0 } else { me.first }, allocs, idx, emit)?;
            }
            Node::File { source, len, name } => {
                let a = &allocs[*idx];
                *idx += 1;
                emit_file(layout, a, source, *len, name, emit)?;
            }
        }
    }
    Ok(())
}

fn emit_file(
    layout: &Layout,
    a: &Alloc,
    source: &Source,
    len: u64,
    name: &str,
    emit: &mut dyn FnMut(u64, &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    use std::io::Read;
    let mut block = vec![0u8; CLUSTER as usize];
    match source {
        Source::Bytes(b) => {
            for (k, chunk) in b.chunks(CLUSTER as usize).enumerate() {
                block.fill(0);
                block[..chunk.len()].copy_from_slice(chunk);
                emit(layout.cluster_offset(a.first) + k as u64 * CLUSTER, &block)?;
            }
        }
        Source::Host(path) => {
            let mut f = std::fs::File::open(path).map_err(|e| format!("{}: {}", path.display(), e))?;
            for k in 0..len.div_ceil(CLUSTER) {
                block.fill(0);
                let n = (len - k * CLUSTER).min(CLUSTER) as usize;
                f.read_exact(&mut block[..n]).map_err(|e| format!("{} ({}): {}", path.display(), name, e))?;
                emit(layout.cluster_offset(a.first) + k * CLUSTER, &block)?;
            }
        }
    }
    Ok(())
}

fn write_boot_sector(meta: &mut [u8], l: &Layout, sector: usize) {
    let b = &mut meta[sector * 512..sector * 512 + 512];
    b[0..3].copy_from_slice(&[0xeb, 0x58, 0x90]);
    b[3..11].copy_from_slice(b"MSWIN4.1");
    b[11..13].copy_from_slice(&(SECTOR as u16).to_le_bytes());
    b[13] = SECTORS_PER_CLUSTER as u8;
    b[14..16].copy_from_slice(&(l.reserved as u16).to_le_bytes());
    b[16] = 2;
    b[21] = 0xf8;
    b[24..26].copy_from_slice(&63u16.to_le_bytes());
    b[26..28].copy_from_slice(&255u16.to_le_bytes());
    b[32..36].copy_from_slice(&(l.total_sectors as u32).to_le_bytes());
    b[36..40].copy_from_slice(&(l.fat_sectors as u32).to_le_bytes());
    b[44..48].copy_from_slice(&2u32.to_le_bytes());
    b[48..50].copy_from_slice(&1u16.to_le_bytes());
    b[50..52].copy_from_slice(&6u16.to_le_bytes());
    b[64] = 0x80;
    b[66] = 0x29;
    b[67..71].copy_from_slice(&0x5357_4c45u32.to_le_bytes());
    b[71..82].copy_from_slice(b"NO NAME    ");
    b[82..90].copy_from_slice(b"FAT32   ");
    b[510] = 0x55;
    b[511] = 0xaa;
}

fn write_fsinfo(meta: &mut [u8], l: &Layout, next_free: u32, sector: usize) {
    let b = &mut meta[sector * 512..sector * 512 + 512];
    b[0..4].copy_from_slice(&0x4161_5252u32.to_le_bytes());
    b[484..488].copy_from_slice(&0x6141_7272u32.to_le_bytes());
    let free = l.clusters as u32 - (next_free - 2);
    b[488..492].copy_from_slice(&free.to_le_bytes());
    b[492..496].copy_from_slice(&next_free.to_le_bytes());
    b[508..512].copy_from_slice(&0xaa55_0000u32.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a small volume and walk it back with a minimal FAT32 reader.
    #[test]
    fn roundtrip() {
        let size = 2 << 30;
        let big: Vec<u8> = (0..40000u32).map(|i| (i % 251) as u8).collect();
        let root = vec![
            Node::dir(
                "Contents",
                vec![Node::dir(
                    "registered",
                    vec![Node::dir(
                        "000000AB",
                        vec![Node::dir(
                            "0123456789abcdef0123456789abcdef.nca",
                            vec![Node::File {
                                name: "00".into(),
                                source: Source::Bytes(big.clone()),
                                len: big.len() as u64,
                            }],
                        )],
                    )],
                )],
            ),
            Node::dir("save", vec![]),
            Node::File { name: "HELLO.TXT".into(), source: Source::Bytes(b"hi".to_vec()), len: 2 },
        ];
        let mut img = std::collections::HashMap::new();
        build(size, &root, &mut |off, b| {
            img.insert(off, b.to_vec());
            Ok(())
        })
        .unwrap();
        if let Ok(path) = std::env::var("FAT_DUMP") {
            use std::io::{Seek, Write};
            let mut f = std::fs::File::create(path).unwrap();
            f.set_len(size).unwrap();
            for (off, b) in &img {
                f.seek(std::io::SeekFrom::Start(*off)).unwrap();
                f.write_all(b).unwrap();
            }
        }
        let read = |off: u64, len: usize| -> Vec<u8> {
            let mut out = Vec::new();
            let mut o = off;
            while out.len() < len {
                let blk = img.get(&(o & !(CLUSTER - 1))).cloned().unwrap_or(vec![0; CLUSTER as usize]);
                let s = (o % CLUSTER) as usize;
                let n = (CLUSTER as usize - s).min(len - out.len());
                out.extend_from_slice(&blk[s..s + n]);
                o += n as u64;
            }
            out
        };
        let bs = read(0, 512);
        assert_eq!(&bs[82..90], b"FAT32   ");
        let reserved = u16::from_le_bytes([bs[14], bs[15]]) as u64;
        let fatsz = u32::from_le_bytes(bs[36..40].try_into().unwrap()) as u64;
        let data = (reserved + 2 * fatsz) * 512;
        assert_eq!(data % CLUSTER, 0);
        let fat = |c: u32| u32::from_le_bytes(read(reserved * 512 + c as u64 * 4, 4).try_into().unwrap());
        let chain = |c: u32| -> Vec<u8> {
            let mut out = Vec::new();
            let mut c = c;
            while c >= 2 && c < 0x0fff_fff8 {
                out.extend(read(data + (c as u64 - 2) * CLUSTER, CLUSTER as usize));
                c = fat(c);
            }
            out
        };
        // Look up a name in a directory (long names, case-insensitive).
        let lookup = |dir: &[u8], want: &str| -> Option<(u32, u32, u8)> {
            let mut lfn: Vec<u16> = Vec::new();
            for e in dir.chunks(32) {
                if e[0] == 0 {
                    break;
                }
                if e[11] == ATTR_LFN {
                    let pos = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];
                    let part: Vec<u16> = pos.iter().map(|&p| u16::from_le_bytes([e[p], e[p + 1]])).collect();
                    if e[0] & 0x40 != 0 {
                        lfn.clear();
                    }
                    lfn.splice(0..0, part);
                    continue;
                }
                let name = if lfn.is_empty() {
                    String::from_utf8_lossy(&e[..8]).trim().to_string()
                        + &if e[8] != b' ' {
                            format!(".{}", String::from_utf8_lossy(&e[8..11]).trim())
                        } else {
                            String::new()
                        }
                } else {
                    String::from_utf16_lossy(&lfn.iter().cloned().take_while(|&c| c != 0).collect::<Vec<_>>())
                };
                lfn.clear();
                if name.eq_ignore_ascii_case(want) {
                    let c =
                        ((u16::from_le_bytes([e[20], e[21]]) as u32) << 16) | u16::from_le_bytes([e[26], e[27]]) as u32;
                    return Some((c, u32::from_le_bytes(e[28..32].try_into().unwrap()), e[11]));
                }
            }
            None
        };
        let mut dir = chain(2);
        let mut attr = 0;
        for part in ["Contents", "registered", "000000AB", "0123456789abcdef0123456789abcdef.nca"] {
            let (c, _, a) = lookup(&dir, part).unwrap_or_else(|| panic!("{} not found", part));
            dir = chain(c);
            attr = a;
        }
        assert_eq!(attr, ATTR_DIRECTORY | ATTR_ARCHIVE);
        let (c, len, _) = lookup(&dir, "00").unwrap();
        assert_eq!(len as usize, big.len());
        assert_eq!(&chain(c)[..big.len()], &big[..]);
        let root_dir = chain(2);
        let (c, len, _) = lookup(&root_dir, "HELLO.TXT").unwrap();
        assert_eq!(&chain(c)[..len as usize], b"hi");
        assert!(lookup(&root_dir, "save").is_some());
    }
}
