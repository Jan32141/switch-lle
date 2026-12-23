//! A virtual eMMC user area ("rawnand") built from a folder instead of a
//! 32 GB dump.
//!
//! The partition table is generated with the standard Switch layout. Each
//! partition is filled from a file in the folder named like the partition
//! (`PRODINFO`, `BCPKG2-1-Normal-Main`, `SYSTEM`, …, optionally with `.bin`),
//! or left blank. A file named `package2` (from the firmware's
//! BootImagePackage) is placed into the BCPKG2 partitions at offset 0x4000,
//! where the boot chain reads it; the boot config before it stays zero.
//!
//! The FAT partitions (SAFE, SYSTEM, USER) can also be given as folders: a
//! FAT32 volume is generated from the folder and encrypted with the
//! console's BIS key, like Horizon expects. Without a folder or image they
//! get an empty FAT32 volume (when BIS keys are known). SYSTEM can be
//! populated from a firmware folder (the .nca files of a system update):
//! each content goes to Contents/registered/<hash>/<id>.nca/00, where
//! Horizon's content manager looks for built-in system content.
//! Writes by the guest are kept in memory only.

use crate::crypto::xts::Xts;
use crate::fat::{self, Node};
use crate::soc::sdmmc::Storage;
use std::collections::HashMap;
use std::path::Path;

const SECTOR: u64 = 512;

/// (name, byte offset, byte size) of the standard 32 GB Switch layout.
pub const LAYOUT: [(&str, u64, u64); 11] = [
    ("PRODINFO", 0x4400, 0x3F_BC00),
    ("PRODINFOF", 0x40_0000, 0x40_0000),
    ("BCPKG2-1-Normal-Main", 0x80_0000, 0x80_0000),
    ("BCPKG2-2-Normal-Sub", 0x100_0000, 0x80_0000),
    ("BCPKG2-3-SafeMode-Main", 0x180_0000, 0x80_0000),
    ("BCPKG2-4-SafeMode-Sub", 0x200_0000, 0x80_0000),
    ("BCPKG2-5-Repair-Main", 0x280_0000, 0x80_0000),
    ("BCPKG2-6-Repair-Sub", 0x300_0000, 0x80_0000),
    ("SAFE", 0x380_0000, 0x400_0000),
    ("SYSTEM", 0x780_0000, 0xA000_0000),
    ("USER", 0xA780_0000, 0x6_8000_0000),
];

/// Offset of package2 inside a BCPKG2 partition.
pub const PACKAGE2_OFFSET: u64 = 0x4000;

/// Total size: partitions plus room for the backup GPT.
pub fn total_size() -> u64 {
    let (_, off, size) = LAYOUT[LAYOUT.len() - 1];
    off + size + 0x4400
}

/// Partition type GUIDs (in GPT byte order), one per `LAYOUT` entry. The
/// system's FS finds partitions by these, not by name.
const TYPE_GUIDS: [&str; 11] = [
    "98109E25-64E2-4C95-8A77-414916F5BCEB", // PRODINFO
    "F3056AEC-5449-494C-9F2C-5FDCB75B6E6E", // PRODINFOF
    "5365DE36-911B-4BB4-8FF9-AA1EBCD73990", // BCPKG2-1-Normal-Main
    "8455717B-BD2B-4162-8454-91695218FC38", // BCPKG2-2-Normal-Sub
    "8ED6C9A6-9C48-490B-BBEB-001D17A4C0F7", // BCPKG2-3-SafeMode-Main
    "5E99751C-56C9-47CC-AA30-B65039888917", // BCPKG2-4-SafeMode-Sub
    "C447D9A2-24B7-468A-98C8-595CD077165A", // BCPKG2-5-Repair-Main
    "9586E1A1-3AA2-4C90-91B3-2F4A5195B4D2", // BCPKG2-6-Repair-Sub
    "A44F9F6B-4ED3-441F-A34A-56AAA136BC6A", // SAFE
    "ACB0CDF0-4F72-432D-AA0D-5388C733B224", // SYSTEM
    "2B777F63-E842-47AF-94C4-25A7F18B2280", // USER
];

/// Parse a GUID string into its mixed-endian on-disk form.
fn parse_guid(s: &str) -> [u8; 16] {
    let hex: Vec<u8> = s
        .split('-')
        .flat_map(|g| (0..g.len()).step_by(2).map(move |i| u8::from_str_radix(&g[i..i + 2], 16).unwrap()))
        .collect();
    let mut g = [0u8; 16];
    g[0..4].copy_from_slice(&[hex[3], hex[2], hex[1], hex[0]]);
    g[4..6].copy_from_slice(&[hex[5], hex[4]]);
    g[6..8].copy_from_slice(&[hex[7], hex[6]]);
    g[8..16].copy_from_slice(&hex[8..16]);
    g
}

fn guid(n: u32) -> [u8; 16] {
    // Deterministic, unique per partition.
    let mut g = *b"switch-lle-part\0";
    g[12..16].copy_from_slice(&n.to_le_bytes());
    g[7] = (g[7] & 0x0f) | 0x40;
    g
}

/// GPT entries array (128 entries of 128 bytes).
fn gpt_entries() -> Vec<u8> {
    let mut e = vec![0u8; 128 * 128];
    for (i, (name, off, size)) in LAYOUT.iter().enumerate() {
        let p = &mut e[i * 128..(i + 1) * 128];
        p[0..16].copy_from_slice(&parse_guid(TYPE_GUIDS[i]));
        p[16..32].copy_from_slice(&guid(i as u32 + 1));
        p[32..40].copy_from_slice(&(off / SECTOR).to_le_bytes());
        p[40..48].copy_from_slice(&((off + size) / SECTOR - 1).to_le_bytes());
        for (j, c) in name.encode_utf16().enumerate() {
            p[56 + 2 * j..58 + 2 * j].copy_from_slice(&c.to_le_bytes());
        }
    }
    e
}

fn gpt_header(entries: &[u8], current: u64, backup: u64, entries_lba: u64, last_usable: u64) -> [u8; 512] {
    let mut h = [0u8; 512];
    h[0..8].copy_from_slice(b"EFI PART");
    h[8..12].copy_from_slice(&0x0001_0000u32.to_le_bytes());
    h[12..16].copy_from_slice(&92u32.to_le_bytes());
    h[24..32].copy_from_slice(&current.to_le_bytes());
    h[32..40].copy_from_slice(&backup.to_le_bytes());
    h[40..48].copy_from_slice(&34u64.to_le_bytes());
    h[48..56].copy_from_slice(&last_usable.to_le_bytes());
    h[56..72].copy_from_slice(&guid(0));
    h[72..80].copy_from_slice(&entries_lba.to_le_bytes());
    h[80..84].copy_from_slice(&128u32.to_le_bytes());
    h[84..88].copy_from_slice(&128u32.to_le_bytes());
    h[88..92].copy_from_slice(&crate::png::crc32(entries).to_le_bytes());
    let crc = crate::png::crc32(&h[..92]);
    h[16..20].copy_from_slice(&crc.to_le_bytes());
    h
}

fn find_file(dir: &Path, name: &str) -> Option<std::path::PathBuf> {
    [name.to_string(), format!("{}.bin", name)].iter().map(|n| dir.join(n)).find(|p| p.is_file())
}

/// BIS key names for the encrypted FAT partitions.
const BIS_KEYS: [(&str, &str); 3] = [("SAFE", "bis_key_01"), ("SYSTEM", "bis_key_02"), ("USER", "bis_key_03")];

/// The metadata of an empty FAT12 volume of `size` bytes (boot sector,
/// two FATs, root directory), rounded up to whole BIS sectors; the rest of
/// the volume is free clusters whose contents do not matter.
fn empty_fat12(size: u64) -> Vec<u8> {
    const SPC: u64 = 8; // 4 KiB clusters
    const RESERVED: u64 = 1;
    const ROOT_ENTRIES: u64 = 512;
    let total = size / SECTOR;
    let root_sectors = ROOT_ENTRIES * 32 / SECTOR;
    let clusters = (total - RESERVED - root_sectors) / SPC;
    let fat_sectors = ((clusters + 2) * 3 / 2).div_ceil(SECTOR);
    let meta = (RESERVED + 2 * fat_sectors + root_sectors) * SECTOR;
    let mut img = vec![0u8; meta.next_multiple_of(BIS_SECTOR) as usize];
    let b = &mut img[..512];
    b[0..3].copy_from_slice(&[0xeb, 0x3c, 0x90]);
    b[3..11].copy_from_slice(b"MSDOS5.0");
    b[11..13].copy_from_slice(&(SECTOR as u16).to_le_bytes());
    b[13] = SPC as u8;
    b[14..16].copy_from_slice(&(RESERVED as u16).to_le_bytes());
    b[16] = 2; // FATs
    b[17..19].copy_from_slice(&(ROOT_ENTRIES as u16).to_le_bytes());
    b[19..21].copy_from_slice(&(total as u16).to_le_bytes());
    b[21] = 0xf8; // fixed medium
    b[22..24].copy_from_slice(&(fat_sectors as u16).to_le_bytes());
    b[24..26].copy_from_slice(&0x20u16.to_le_bytes()); // sectors per track
    b[26..28].copy_from_slice(&0x40u16.to_le_bytes()); // heads
    b[36] = 0x80; // drive number
    b[38] = 0x29; // extended boot signature
    b[39..43].copy_from_slice(&0x1234_5678u32.to_le_bytes());
    b[43..54].copy_from_slice(b"NO NAME    ");
    b[54..62].copy_from_slice(b"FAT12   ");
    b[510] = 0x55;
    b[511] = 0xaa;
    for f in 0..2 {
        let at = ((RESERVED + f * fat_sectors) * SECTOR) as usize;
        img[at..at + 3].copy_from_slice(&[0xf8, 0xff, 0xff]);
    }
    img
}

/// Device id of the emulated console, as exosphère derives it from the
/// fuse cache (whose lot/wafer/coordinate fuses are zero by default).
const GENERATED_DEVICE_ID: u64 = 0;

/// BIS encryption sector size.
const BIS_SECTOR: u64 = 0x4000;

/// Directory tree of SYSTEM content for a firmware folder of .nca files.
pub fn firmware_contents(fw: &Path, saves: Vec<(u64, Vec<u8>)>) -> Result<Vec<Node>, String> {
    let mut registered = Vec::new();
    let mut names: Vec<_> = std::fs::read_dir(fw)
        .map_err(|e| format!("{}: {}", fw.display(), e))?
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .collect();
    names.sort();
    for name in names {
        let Some(id_hex) = name.strip_suffix(".cnmt.nca").or_else(|| name.strip_suffix(".nca")) else {
            continue;
        };
        if id_hex.len() != 32 {
            continue;
        }
        if !id_hex.chars().all(|c| c.is_ascii_hexdigit()) {
            continue;
        }
        // ncm's flat layout for the built-in system storage:
        // registered/<content id>.nca, a concatenation file (a directory
        // with the archive bit holding the parts 00, 01, ...).
        let file = Node::host_file("00", fw.join(&name))?;
        registered.push(Node::dir(&format!("{}.nca", id_hex.to_lowercase()), vec![file]));
    }
    if registered.is_empty() {
        return Err(format!("{}: no .nca files", fw.display()));
    }
    Ok(vec![
        Node::dir("Contents", vec![Node::dir("placehld", vec![]), Node::dir("registered", registered)]),
        Node::dir(
            "save",
            saves
                .into_iter()
                .map(|(id, img)| Node::File { name: format!("{:016x}", id), len: img.len() as u64, source: fat::Source::Bytes(img) })
                .collect(),
        ),
    ])
}

/// Write a FAT32 volume for partition (`off`, `size`), BIS-encrypted.
fn write_fat(s: &mut Storage, off: u64, size: u64, contents: &[Node], key: &[u8]) -> Result<u64, String> {
    let xts = Xts::new(key);
    let mut bytes = 0u64;
    fat::build(size, contents, &mut |pos, block| {
        let mut b = block.to_vec();
        xts.encrypt_sector(pos / BIS_SECTOR, &mut b);
        s.write_at(off + pos, &b);
        bytes += b.len() as u64;
        Ok(())
    })?;
    Ok(bytes)
}

/// Save id of the built-in system content meta database, its size in
/// 16 KiB blocks and the save data flags ncm sets on it (keep across
/// system resets).
const CONTENT_META_DB_SAVE: u64 = 0x8000_0000_0000_0120;
const CONTENT_META_DB_BLOCKS: usize = 27;
const CONTENT_META_DB_FLAGS: u32 = 3;
/// FS's save data index, a system save of 48 blocks.
const SAVE_INDEXER_SAVE: u64 = 0x8000_0000_0000_0000;
const SAVE_INDEXER_BLOCKS: usize = 48;

/// System saves for the firmware in `fw`: (save id, image). These are the
/// content meta database as ncm keeps it (meta/imkvdb.arc) and FS's save
/// data index listing it, without which FS does not find the save.
fn system_saves(fw: &Path, keys: &HashMap<String, Vec<u8>>, search: Option<&[u8]>) -> Result<Vec<(u64, Vec<u8>)>, String> {
    let mut nca_keys = crate::nca::Keys::new(keys, search);
    let entries = crate::ncmdb::entries(fw, &mut nca_keys)?;
    let arc = crate::ncmdb::archive(&entries);
    let mac_key = keys.get("save_mac_key").ok_or("key save_mac_key missing")?;
    let files = [crate::save::SaveFile { path: "meta/imkvdb.arc", data: &arc }];
    let db = crate::save::build_system_save(
        CONTENT_META_DB_SAVE,
        CONTENT_META_DB_FLAGS,
        CONTENT_META_DB_BLOCKS,
        &files,
        mac_key,
        &arc,
    )?;

    // Index entry: SaveDataAttribute (system save id at 0x18, type 0 =
    // system) -> {save id, image size, space 0 = system, state 0}.
    let mut key = [0u8; 0x40];
    key[0x18..0x20].copy_from_slice(&CONTENT_META_DB_SAVE.to_le_bytes());
    let mut value = [0u8; 0x40];
    value[0..8].copy_from_slice(&CONTENT_META_DB_SAVE.to_le_bytes());
    value[8..16].copy_from_slice(&(db.len() as u64).to_le_bytes());
    let mut index = Vec::new();
    index.extend_from_slice(b"IMKV");
    index.extend_from_slice(&0u32.to_le_bytes());
    index.extend_from_slice(&1u32.to_le_bytes());
    index.extend_from_slice(b"IMEN");
    index.extend_from_slice(&0x40u32.to_le_bytes());
    index.extend_from_slice(&0x40u32.to_le_bytes());
    index.extend_from_slice(&key);
    index.extend_from_slice(&value);
    let files = [
        crate::save::SaveFile { path: "lastPublishedId", data: &[0; 8] },
        crate::save::SaveFile { path: "imkvdb.arc", data: &index },
    ];
    let indexer = crate::save::build_system_save(SAVE_INDEXER_SAVE, 0, SAVE_INDEXER_BLOCKS, &files, mac_key, &index)?;
    Ok(vec![(SAVE_INDEXER_SAVE, indexer), (CONTENT_META_DB_SAVE, db)])
}

/// Build the virtual user area from `dir`. `keys` (a parsed key file)
/// provides the BIS keys for generated FAT partitions; `firmware` is a
/// folder of system update .nca files for SYSTEM, whose content meta
/// database is generated too. `search` (the boot payload) is searched for
/// master KEK sources newer than the key file has.
/// BootImagePackage: the system update's boot images (package1/2, BCT).
const BOOT_IMAGE_PACKAGE: u64 = 0x0100_0000_0000_0819;

/// package2 from the firmware's BootImagePackage (its RomFS nx/package2).
pub(crate) fn package2_from_firmware(
    fw: &Path,
    keys: &HashMap<String, Vec<u8>>,
    search: Option<&[u8]>,
) -> Result<Option<Vec<u8>>, String> {
    let mut nca_keys = crate::nca::Keys::new(keys, search);
    let entries = std::fs::read_dir(fw).map_err(|e| format!("{}: {}", fw.display(), e))?;
    for e in entries.filter_map(|e| e.ok()) {
        let path = e.path();
        // A firmware folder holds either <id>.nca files or <id>.nca/00 folders.
        let file = if path.is_dir() { path.join("00") } else { path.clone() };
        if !path.to_string_lossy().ends_with(".nca") || !file.is_file() {
            continue;
        }
        // Check the program ID from the header before reading the whole file.
        let mut head = vec![0u8; 0xc00];
        let ok = std::fs::File::open(&file).and_then(|mut f| std::io::Read::read_exact(&mut f, &mut head)).is_ok();
        if !ok || crate::nca::Nca::open(head, &nca_keys).map(|n| n.program_id) != Ok(BOOT_IMAGE_PACKAGE) {
            continue;
        }
        let data = std::fs::read(&file).map_err(|e| format!("{}: {}", file.display(), e))?;
        let nca = crate::nca::Nca::open(data, &nca_keys)?;
        // The meta NCA shares the program ID; only the data NCA has a RomFS.
        if nca.content_type == crate::nca::CONTENT_TYPE_META {
            continue;
        }
        if let Some(pk2) = nca.romfs_file(&mut nca_keys, "package2")? {
            return Ok(Some(pk2));
        }
    }
    Ok(None)
}

/// FS's game card key sources (see `prodinfo::lotus_key_sources`), from the
/// FS KIP in `pk2`. The package2 key comes from one of the master keys the
/// key file gives or (with `search`) the newest one the firmware needs.
fn lotus_key_sources(
    pk2: &[u8],
    keys: &HashMap<String, Vec<u8>>,
    firmware: Option<&Path>,
    search: Option<&[u8]>,
) -> Option<([u8; 16], [u8; 16])> {
    let src = keys.get("package2_key_source").filter(|k| k.len() == 16)?;
    let mut masters: Vec<[u8; 16]> = crate::nca::Keys::new(keys, search).masters().into_iter().rev().map(|(_, k)| k).collect();
    let mut fs = crate::nca::package2_kip(pk2, &masters, src, "FS");
    if fs.is_none() {
        // The newest master key may only be derivable from an NCA that
        // needs it (the package2 NCA of the firmware), or from the TSEC
        // root key and the key seed in `search` (as the NCAs do).
        if let Some(mk) = firmware.and_then(|fw| package2_master_key(fw, keys, search)) {
            masters.insert(0, mk);
            fs = crate::nca::package2_kip(pk2, &masters, src, "FS");
        }
    }
    if fs.is_none() {
        if let (Some(search), Some(root), Some(mks)) =
            (search, keys.get("tsec_root_key_02"), keys.get("master_key_source"))
        {
            let found = (0..search.len().saturating_sub(16)).find_map(|i| {
                let kek = crate::crypto::mac::ecb_decrypt(root, &search[i..i + 16]);
                let mk = crate::crypto::mac::ecb_decrypt(&kek, mks);
                crate::nca::package2_kip(pk2, &[mk], src, "FS")
            });
            fs = found;
        }
    }
    crate::prodinfo::lotus_key_sources(&fs?)
}

/// The master key of the firmware's package2 NCA.
fn package2_master_key(fw: &Path, keys: &HashMap<String, Vec<u8>>, search: Option<&[u8]>) -> Option<[u8; 16]> {
    let mut nca_keys = crate::nca::Keys::new(keys, search);
    for e in std::fs::read_dir(fw).ok()?.filter_map(|e| e.ok()) {
        let path = e.path();
        let file = if path.is_dir() { path.join("00") } else { path.clone() };
        if !path.to_string_lossy().ends_with(".nca") || !file.is_file() {
            continue;
        }
        let mut head = vec![0u8; 0xc00];
        let ok = std::fs::File::open(&file).and_then(|mut f| std::io::Read::read_exact(&mut f, &mut head)).is_ok();
        let Ok(nca) = crate::nca::Nca::open(head, &nca_keys) else { continue };
        if !ok || nca.program_id != BOOT_IMAGE_PACKAGE || nca.content_type == crate::nca::CONTENT_TYPE_META {
            continue;
        }
        // Deriving a master key checks it against the content: read it all.
        let nca = crate::nca::Nca::open(std::fs::read(&file).ok()?, &nca_keys).ok()?;
        return nca.master_key(&mut nca_keys).ok();
    }
    None
}

/// Write the generated PRODINFO again, now with what came after the first
/// version: the TLS client certificate and key, and the emulator's game
/// card key sealed for FS (`lotus`, the key sources `build` found, if any).
/// Done after the saved-writes journal took the partition's fingerprint,
/// which stays that of the PRODINFO without them (so saved consoles keep
/// their state).
pub fn seal_late_keys(s: &mut Storage, keys: &HashMap<String, Vec<u8>>, lotus: Option<([u8; 16], [u8; 16])>) -> Result<(), String> {
    let bis = keys.get("bis_key_00").filter(|b| b.len() == 32).ok_or("bis_key_00 missing")?;
    let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO").ok_or("no PRODINFO")?;
    let mut cal = crate::prodinfo::build(keys, GENERATED_DEVICE_ID, lotus, true)?;
    let xts = Xts::new(bis);
    for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
        xts.encrypt_sector(i as u64, sector);
    }
    s.write_at(*off, &cal);
    Ok(())
}

/// ConfigurationId1 (the board name, such as "SDEV_00_02_00_00") in the
/// PRODINFO of `nand`, decrypting it with bis_key_00 when needed.
pub fn configuration_id(nand: &mut Storage, keys: Option<&HashMap<String, Vec<u8>>>) -> Option<String> {
    let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO")?;
    let mut cal = vec![0u8; BIS_SECTOR as usize];
    nand.read_at(*off, &mut cal);
    if &cal[..4] != b"CAL0" {
        let bis = keys?.get("bis_key_00").filter(|k| k.len() == 32)?;
        Xts::new(bis).decrypt_sector(0, &mut cal);
        if &cal[..4] != b"CAL0" {
            return None;
        }
    }
    let id = &cal[0x40..0x5e];
    let end = id.iter().position(|&c| c == 0).unwrap_or(id.len());
    Some(String::from_utf8_lossy(&id[..end]).into_owned())
}

/// Replace ConfigurationId1 (the board name, such as "SDEV_00_02_00_00")
/// in the PRODINFO of `nand`, with its CRC and the body hash. An SDEV's
/// tma waits for the PCIe host bridge FPGA the emulator does not have;
/// another name makes it use USB like other development units.
pub fn set_configuration_id(nand: &mut Storage, keys: Option<&HashMap<String, Vec<u8>>>, id: &str) -> Result<String, String> {
    let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO").ok_or("no PRODINFO")?;
    let mut cal = vec![0u8; 0x8000];
    nand.read_at(*off, &mut cal);
    let xts = if &cal[..4] == b"CAL0" {
        None
    } else {
        let bis = keys.and_then(|k| k.get("bis_key_00")).filter(|k| k.len() == 32).ok_or("PRODINFO is encrypted and bis_key_00 is missing")?;
        let x = Xts::new(bis);
        for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
            x.decrypt_sector(i as u64, sector);
        }
        if &cal[..4] != b"CAL0" {
            return Err("PRODINFO does not decrypt with bis_key_00".into());
        }
        Some(x)
    };
    let body = u32::from_le_bytes(cal[8..12].try_into().unwrap()) as usize;
    if body == 0 || 0x40 + body > cal.len() || id.len() > 0x1e {
        return Err("unexpected PRODINFO layout or name too long".into());
    }
    let old = String::from_utf8_lossy(&cal[0x40..0x5e]).trim_end_matches('\0').to_string();
    cal[0x40..0x5e].fill(0);
    cal[0x40..0x40 + id.len()].copy_from_slice(id.as_bytes());
    crate::prodinfo::write_crc(&mut cal, 0x40, 0x20);
    let h = crate::crypto::sha::sha256(&cal[0x40..0x40 + body]);
    cal[0x20..0x40].copy_from_slice(&h);
    crate::prodinfo::write_crc(&mut cal, 0, 0x20);
    if let Some(x) = xts {
        for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
            x.encrypt_sector(i as u64, sector);
        }
    }
    nand.write_at(*off, &cal);
    Ok(old)
}

/// Repair the PRODINFO CAL0 body hash when it is stale. Prototype units can
/// carry calibration whose stored SHA-256 (at 0x20) no longer matches the
/// body; the guest `set` module then rejects every cal field (`2105-0582`),
/// which in turn makes `es` abort extracting the device certificate. This
/// recomputes the body hash (and the header CRC) over the CAL0's *existing*
/// field data -- no field contents and no keys are touched -- so `set`
/// accepts the real calibration. Returns the number of stale block CRCs
/// fixed (0 when nothing needed repair).
pub fn repair_cal0(nand: &mut Storage, keys: Option<&HashMap<String, Vec<u8>>>) -> Result<usize, String> {
    let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO").ok_or("no PRODINFO")?;
    let mut cal = vec![0u8; 0x8000];
    nand.read_at(*off, &mut cal);
    let xts = if &cal[..4] == b"CAL0" {
        None
    } else {
        let bis = keys.and_then(|k| k.get("bis_key_00")).filter(|k| k.len() == 32).ok_or("PRODINFO is encrypted and bis_key_00 is missing")?;
        let x = Xts::new(bis);
        for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
            x.decrypt_sector(i as u64, sector);
        }
        if &cal[..4] != b"CAL0" {
            return Err("PRODINFO does not decrypt with bis_key_00".into());
        }
        Some(x)
    };
    // SL_DUMP_CAL0=<path>: write the emulator's correctly-decrypted CAL0 so it
    // can be inspected (e.g. with ImHex's PRODINFO pattern) against ground truth.
    if let Ok(p) = std::env::var("SL_DUMP_CAL0") {
        match std::fs::write(&p, &cal) {
            Ok(()) => crate::info!("PRODINFO: decrypted CAL0 ({} bytes) written to {}", cal.len(), p),
            Err(e) => crate::warn!("PRODINFO: could not write CAL0 dump to {} ({})", p, e),
        }
    }
    let body = u32::from_le_bytes(cal[8..12].try_into().unwrap()) as usize;
    if body == 0 || 0x40 + body > cal.len() {
        return Err("unexpected PRODINFO layout".into());
    }
    let hash_stale = {
        let h = crate::crypto::sha::sha256(&cal[0x40..0x40 + body]);
        cal[0x20..0x40] != h[..]
    };
    let before = cal.clone();
    let crcs = crate::prodinfo::reseal(&mut cal);
    if cal == before {
        return Ok(0);
    }
    if let Some(x) = xts {
        for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
            x.encrypt_sector(i as u64, sector);
        }
    }
    nand.write_at(*off, &cal);
    crate::info!(
        "PRODINFO: re-sealed CAL0 ({} stale block CRC(s){}) so the guest accepts calibration",
        crcs,
        if hash_stale { ", body hash" } else { "" }
    );
    Ok(crcs)
}

/// The device id in the PRODINFO of `nand` (from the "NX<16 hex>-0" id in
/// the ECC B233 device certificate), decrypting it with bis_key_00 when it
/// is stored encrypted. Exosphère checks sealed calibration keys against
/// the device id in the fuses, so these must agree.
pub fn prodinfo_device_id(nand: &mut Storage, keys: Option<&HashMap<String, Vec<u8>>>) -> Option<u64> {
    let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO")?;
    let mut cal = vec![0u8; BIS_SECTOR as usize];
    nand.read_at(*off, &mut cal);
    if &cal[..4] != b"CAL0" {
        let bis = keys?.get("bis_key_00").filter(|k| k.len() == 32)?;
        Xts::new(bis).decrypt_sector(0, &mut cal);
        if &cal[..4] != b"CAL0" {
            return None;
        }
    }
    // EccB233DeviceCertificate at 0x480, subject name at +0xc4.
    let id = &cal[0x480 + 0xc4..0x480 + 0xc4 + 20];
    if &id[..2] != b"NX" {
        return None;
    }
    let hex = std::str::from_utf8(&id[2..18]).ok()?;
    let v = u64::from_str_radix(hex, 16).ok()?;
    Some(v & 0x00ff_ffff_ffff_ffff)
}

pub fn build(
    dir: &Path,
    keys: Option<&HashMap<String, Vec<u8>>>,
    firmware: Option<&Path>,
    search: Option<&[u8]>,
) -> Result<(Storage, Option<Option<([u8; 16], [u8; 16])>>), String> {
    let len = total_size();
    let mut s = Storage::sparse(len);
    let sectors = len / SECTOR;

    // Protective MBR + primary and backup GPT.
    let mut mbr = [0u8; 512];
    mbr[446 + 4] = 0xEE;
    mbr[446 + 8..446 + 12].copy_from_slice(&1u32.to_le_bytes());
    mbr[446 + 12..446 + 16].copy_from_slice(&((sectors - 1).min(u32::MAX as u64) as u32).to_le_bytes());
    mbr[510] = 0x55;
    mbr[511] = 0xAA;
    s.write_at(0, &mbr);
    let entries = gpt_entries();
    let last_usable = sectors - 34;
    s.write_at(SECTOR, &gpt_header(&entries, 1, sectors - 1, 2, last_usable));
    s.write_at(2 * SECTOR, &entries);
    s.write_at((sectors - 33) * SECTOR, &entries);
    s.write_at((sectors - 1) * SECTOR, &gpt_header(&entries, sectors - 1, 1, sectors - 33, last_usable));

    let package2 = match find_file(dir, "package2") {
        Some(p) => Some((std::fs::read(&p).map_err(|e| format!("{}: {}", p.display(), e))?, p.display().to_string())),
        None => match (firmware, keys) {
            (Some(fw), Some(k)) => package2_from_firmware(fw, k, search)?.map(|d| (d, "the firmware".to_string())),
            _ => None,
        },
    };

    let mut loaded = Vec::new();
    let mut lotus = None;
    let mut generated: Option<Option<()>> = None;
    for (name, off, size) in LAYOUT {
        let bis = BIS_KEYS.iter().find(|(n, _)| *n == name).and_then(|(_, k)| keys?.get(*k)).filter(|k| k.len() == 32);
        if let Some(key) = bis {
            // SAFE (64 MiB) is too small for the FAT32 builder; only a
            // folder or image is used for it.
            let generate = name != "SAFE" || dir.join(name).is_dir();
            if generate && find_file(dir, name).is_none() {
                let folder = dir.join(name);
                let mut contents = if folder.is_dir() {
                    match Node::from_host_dir(name, &folder)? {
                        Node::Dir { children, .. } => children,
                        _ => unreachable!(),
                    }
                } else {
                    Vec::new()
                };
                let mut what = if folder.is_dir() { format!("{} (folder)", name) } else { format!("{} (empty)", name) };
                if name == "SYSTEM" {
                    if let Some(fw) = firmware {
                        let saves = match keys {
                            Some(k) => system_saves(fw, k, search)?,
                            None => Vec::new(),
                        };
                        contents.extend(firmware_contents(fw, saves)?);
                        what = format!("SYSTEM (firmware from {})", fw.display());
                    }
                }
                let bytes = write_fat(&mut s, off, size, &contents, key)?;
                loaded.push(format!("{} {} MiB", what, bytes >> 20));
                continue;
            }
        }
        if let Some(p) = find_file(dir, name) {
            let data = std::fs::read(&p).map_err(|e| format!("{}: {}", p.display(), e))?;
            if data.len() as u64 > size {
                return Err(format!("{}: {} bytes, partition {} holds {}", p.display(), data.len(), name, size));
            }
            write_nonzero(&mut s, off, &data);
            loaded.push(name.to_string());
        } else if name == "PRODINFOF" {
            // CalibrationFile: factory test logs that Horizon does not read;
            // an empty FAT12 volume keeps FS from seeing garbage.
            if let Some(bis) = keys.and_then(|k| k.get("bis_key_00")).filter(|b| b.len() == 32) {
                let mut img = empty_fat12(size);
                let xts = Xts::new(bis);
                for (i, sector) in img.chunks_mut(BIS_SECTOR as usize).enumerate() {
                    xts.encrypt_sector(i as u64, sector);
                }
                s.write_at(off, &img);
                loaded.push("PRODINFOF (empty FAT12)".into());
            }
        } else if name == "PRODINFO" {
            // No dump given: generate a calibration binary from the keys.
            if let Some(k) = keys {
                if let Some(bis) = k.get("bis_key_00").filter(|b| b.len() == 32) {
                    // The game card key goes in later (`seal_gamecard_key`):
                    // the partition fingerprint that saved writes are tied
                    // to stays that of the PRODINFO without it.
                    lotus = package2.as_ref().and_then(|(pk2, _)| lotus_key_sources(pk2, k, firmware, search));
                    if lotus.is_none() {
                        crate::info!("PRODINFO: game card key sources not found in FS; no game card key");
                    }
                    generated = Some(None);
                    let mut cal = crate::prodinfo::build(k, GENERATED_DEVICE_ID, None, false)
                        .map_err(|e| format!("generating PRODINFO: {}", e))?;
                    let xts = Xts::new(bis);
                    for (i, sector) in cal.chunks_mut(BIS_SECTOR as usize).enumerate() {
                        xts.encrypt_sector(i as u64, sector);
                    }
                    s.write_at(off, &cal);
                    loaded.push("PRODINFO (generated)".into());
                }
            }
        }
    }
    if let Some((pk2, src)) = package2 {
        let p = std::path::PathBuf::from(src);
        for (name, off, size) in LAYOUT.iter().filter(|(n, ..)| n.starts_with("BCPKG2")) {
            if loaded.iter().any(|l| l == name) {
                continue;
            }
            if PACKAGE2_OFFSET + pk2.len() as u64 > *size {
                return Err(format!("{}: package2 too large for {}", p.display(), name));
            }
            write_nonzero(&mut s, off + PACKAGE2_OFFSET, &pk2);
        }
        loaded.push(format!("package2 from {} -> BCPKG2-*", p.display()));
    }
    crate::info!(
        "virtual NAND from {}: {}",
        dir.display(),
        if loaded.is_empty() { "partition table only".to_string() } else { loaded.join(", ") }
    );
    // Generated: Some(the game card key sources, if found).
    Ok((s, generated.map(|_: Option<()>| lotus)))
}

/// Copy `data` in, skipping all-zero sectors so the image stays sparse.
fn write_nonzero(s: &mut Storage, off: u64, data: &[u8]) {
    for (i, chunk) in data.chunks(SECTOR as usize).enumerate() {
        if chunk.iter().any(|&b| b != 0) {
            s.write_at(off + i as u64 * SECTOR, chunk);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_id_from_encrypted_prodinfo() {
        let bis: Vec<u8> = (0..32u8).collect();
        let keys: HashMap<String, Vec<u8>> = [("bis_key_00".to_string(), bis.clone())].into();
        let mut cal = vec![0u8; BIS_SECTOR as usize];
        cal[..4].copy_from_slice(b"CAL0");
        cal[0x480 + 0xc4..0x480 + 0xc4 + 20].copy_from_slice(b"NX6300123456789ABC-0");
        Xts::new(&bis).encrypt_sector(0, &mut cal);
        let mut s = Storage::sparse(total_size());
        s.write_at(0x4400, &cal);
        assert_eq!(prodinfo_device_id(&mut s, Some(&keys)), Some(0x0000_1234_5678_9abc));
        assert_eq!(prodinfo_device_id(&mut s, None), None);
    }

    #[test]
    fn gpt_is_valid() {
        let dir = std::env::temp_dir().join("switch-lle-nand-test");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("package2"), vec![0xAB; 1000]).unwrap();
        let (mut s, _) = build(&dir, None, None, None).unwrap();
        let mut h = [0u8; 512];
        s.read_at(SECTOR, &mut h);
        assert_eq!(&h[0..8], b"EFI PART");
        let crc = u32::from_le_bytes(h[16..20].try_into().unwrap());
        h[16..20].fill(0);
        assert_eq!(crate::png::crc32(&h[..92]), crc);
        let mut e = vec![0u8; 128 * 128];
        s.read_at(2 * SECTOR, &mut e);
        assert_eq!(u32::from_le_bytes(h[88..92].try_into().unwrap()), crate::png::crc32(&e));
        // Second entry is PRODINFOF.
        let name: Vec<u16> = e[128 + 56..128 + 56 + 18].chunks(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
        assert_eq!(String::from_utf16(&name).unwrap(), "PRODINFOF");
        // SYSTEM's type GUID, in on-disk byte order.
        assert_eq!(e[9 * 128..9 * 128 + 16], [
            0xf0, 0xcd, 0xb0, 0xac, 0x72, 0x4f, 0x2d, 0x43, 0xaa, 0x0d, 0x53, 0x88, 0xc7, 0x33, 0xb2, 0x24
        ]);
        let mut b = [0u8; 4];
        s.read_at(0x80_0000 + PACKAGE2_OFFSET, &mut b);
        assert_eq!(b, [0xAB; 4]);
        s.read_at(0x100_0000 + PACKAGE2_OFFSET, &mut b);
        assert_eq!(b, [0xAB; 4]);
        std::fs::remove_dir_all(&dir).ok();
    }
}

#[cfg(test)]
mod fat12_tests {
    use super::*;

    #[test]
    fn configuration_id_is_replaced_with_crc_and_hash() {
        let (_, off, _) = LAYOUT.iter().find(|(n, ..)| *n == "PRODINFO").unwrap();
        let mut s = Storage::Memory(vec![0; *off as usize + 0x8000]);
        let mut cal = vec![0u8; 0x8000];
        cal[..4].copy_from_slice(b"CAL0");
        cal[8..12].copy_from_slice(&0x7fc0u32.to_le_bytes());
        cal[0x40..0x50].copy_from_slice(b"SDEV_00_02_00_00");
        s.write_at(*off, &cal);
        let old = set_configuration_id(&mut s, None, "EDEV_00_01_00_00").unwrap();
        assert_eq!(old, "SDEV_00_02_00_00");
        s.read_at(*off, &mut cal);
        assert_eq!(&cal[0x40..0x50], b"EDEV_00_01_00_00");
        assert_eq!(crate::prodinfo::crc16(&cal[0x40..0x5e]).to_le_bytes(), [cal[0x5e], cal[0x5f]]);
        assert_eq!(crate::crypto::sha::sha256(&cal[0x40..0x40 + 0x7fc0])[..], cal[0x20..0x40]);
    }

    #[test]
    fn empty_fat12_layout() {
        let img = empty_fat12(0x40_0000);
        assert_eq!(img.len() % BIS_SECTOR as usize, 0);
        assert_eq!(&img[510..512], &[0x55, 0xaa]);
        assert_eq!(&img[54..62], b"FAT12   ");
        let total = u16::from_le_bytes([img[19], img[20]]) as u64;
        assert_eq!(total * SECTOR, 0x40_0000);
        let fat_sectors = u16::from_le_bytes([img[22], img[23]]) as usize;
        // Both FATs start with the media descriptor; the root directory is empty.
        assert_eq!(&img[512..515], &[0xf8, 0xff, 0xff]);
        assert_eq!(&img[512 * (1 + fat_sectors)..512 * (1 + fat_sectors) + 3], &[0xf8, 0xff, 0xff]);
        let root = 512 * (1 + 2 * fat_sectors);
        assert!(img[root..root + 512 * 32].iter().all(|&b| b == 0));
        // Fewer than 4085 clusters: FAT12 by definition.
        assert!((total - 1 - 32 - 2 * fat_sectors as u64) / 8 < 4085);
    }
}

