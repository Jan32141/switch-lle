//! SDMMC host controllers (SDMMC1 = SD card slot, SDMMC4 = eMMC) and the
//! attached card models.
//!
//! The Tegra controller is a standard SD Host Controller (SDHCI v4) at
//! offsets 0x000..0x0FF plus NVIDIA vendor registers at 0x100.. used for
//! pad calibration, DLL calibration and tuning. Commands complete
//! instantly; data moves through PIO (BUFFER_DATA_PORT), SDMA or ADMA2.
//!
//! The card model speaks enough of the SD and eMMC (JEDEC) protocols for
//! boot firmware and OS drivers: identification, RCA, CSD/CID, EXT_CSD,
//! SWITCH (bus width / timing / partition selection), block read/write
//! (single, multiple, CMD23 pre-defined), status, tuning, SD SCR/SSR.
//! eMMC exposes BOOT0, BOOT1 and the user area as separate partitions.

use super::{Ctx, Mmio};
use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};

// --- SDHCI standard registers --------------------------------------------
const SDMA_ADDR: u32 = 0x00;
const BLOCK_SIZE: u32 = 0x04;
const BLOCK_COUNT: u32 = 0x06;
const ARGUMENT: u32 = 0x08;
const TRANSFER_MODE: u32 = 0x0c;
const COMMAND: u32 = 0x0e;
const RESPONSE: u32 = 0x10;
const BUFFER_DATA_PORT: u32 = 0x20;
const HOST_CONTROL: u32 = 0x28;
const CLOCK_CONTROL: u32 = 0x2c;
const SOFTWARE_RESET: u32 = 0x2f;
const NORMAL_INT_STATUS: u32 = 0x30;
const NORMAL_INT_SIGNAL_EN: u32 = 0x38;
const HOST_CONTROL2: u32 = 0x3e;
const CAPABILITIES: u32 = 0x40;
const ADMA_ADDR: u32 = 0x58;
const HOST_VERSION: u32 = 0xfe;

// --- vendor registers -------------------------------------------------------
const VENDOR_DLLCAL_CFG: u32 = 0x1b0;
const VENDOR_DLLCAL_STA: u32 = 0x1bc;
const VENDOR_TUNING_STATUS0: u32 = 0x1c8;
const AUTO_CAL_CONFIG: u32 = 0x1e4;
const AUTO_CAL_STATUS: u32 = 0x1ec;
const AUTO_CAL_STATUS_VALUE: u32 = 0x0000_0055;

// Interrupt bits
const INT_CMD_COMPLETE: u16 = 1 << 0;
const INT_XFER_COMPLETE: u16 = 1 << 1;
const INT_BUF_WRITE_READY: u16 = 1 << 4;
const INT_BUF_READ_READY: u16 = 1 << 5;
const INT_ERROR: u16 = 1 << 15;
const ERR_CMD_TIMEOUT: u16 = 1 << 0;
const ERR_CMD_INDEX: u16 = 1 << 3;

// Transfer mode bits
const TM_DMA_EN: u16 = 1 << 0;
const TM_BLK_CNT_EN: u16 = 1 << 1;
const TM_AUTO_CMD12: u16 = 1 << 2;
const TM_AUTO_CMD23: u16 = 2 << 2;
const TM_MULTI: u16 = 1 << 5;

const HOST_CONTROL2_EXEC_TUNING: u16 = 1 << 6;
const HOST_CONTROL2_SAMPLING_CLK: u16 = 1 << 7;

// ----------------------------------------------------------------------------
// Block storage
// ----------------------------------------------------------------------------

/// A backing image. Either fully in memory or a host file (opened read/write
/// if possible so the guest can modify its eMMC/SD like real hardware).
/// Granularity of `Storage::Sparse`.
pub const SPARSE_CHUNK: usize = 0x4000;

/// A disk image kept in one file or split over several back to back
/// (hekate writes rawnand.bin.00, .01, ... in 4 GB pieces for FAT32).
pub struct ImageFile {
    parts: Vec<(File, u64)>,
    pos: u64,
}

impl ImageFile {
    pub fn open(paths: &[std::path::PathBuf], writable: bool) -> std::io::Result<ImageFile> {
        let mut parts = Vec::new();
        for p in paths {
            let f = std::fs::OpenOptions::new().read(true).write(writable).open(p)?;
            let len = f.metadata()?.len();
            parts.push((f, len));
        }
        Ok(ImageFile { parts, pos: 0 })
    }

    pub fn len(&self) -> u64 {
        self.parts.iter().map(|p| p.1).sum()
    }

    /// The part holding `self.pos`, the offset in it and the bytes left in it.
    fn locate(&mut self) -> Option<(&mut File, u64, u64)> {
        let mut base = 0;
        for (f, len) in self.parts.iter_mut() {
            if self.pos < base + *len {
                let off = self.pos - base;
                return Some((f, off, *len - off));
            }
            base += *len;
        }
        None
    }
}

impl Read for ImageFile {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let Some((f, off, left)) = self.locate() else { return Ok(0) };
        f.seek(SeekFrom::Start(off))?;
        let k = (left as usize).min(buf.len());
        let n = f.read(&mut buf[..k])?;
        self.pos += n as u64;
        Ok(n)
    }
}

impl Write for ImageFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let Some((f, off, left)) = self.locate() else { return Ok(0) };
        f.seek(SeekFrom::Start(off))?;
        let n = f.write(&buf[..(left as usize).min(buf.len())])?;
        self.pos += n as u64;
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.parts.iter_mut().try_for_each(|p| p.0.flush())
    }
}

impl Seek for ImageFile {
    fn seek(&mut self, to: SeekFrom) -> std::io::Result<u64> {
        let pos = match to {
            SeekFrom::Start(p) => Some(p),
            SeekFrom::Current(d) => self.pos.checked_add_signed(d),
            SeekFrom::End(d) => self.len().checked_add_signed(d),
        };
        self.pos = pos.ok_or_else(|| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
        Ok(self.pos)
    }
}

pub enum Storage {
    Memory(Vec<u8>),
    File {
        file: ImageFile,
        len: u64,
        /// Read-only images keep guest writes here (copy-on-write chunks)
        /// so the guest reads back what it wrote; None when writable.
        overlay: Option<std::collections::HashMap<u64, Box<[u8; SPARSE_CHUNK]>>>,
    },
    /// A large, mostly empty image: only chunks that were filled in or
    /// written exist (in memory); everything else reads as zero.
    Sparse {
        len: u64,
        chunks: std::collections::HashMap<u64, Box<[u8; SPARSE_CHUNK]>>,
    },
}

impl Storage {
    pub fn open(path: &std::path::Path, writable: bool) -> std::io::Result<Storage> {
        Self::open_parts(&[path.to_path_buf()], writable)
    }

    /// An image split over several files, in order.
    pub fn open_parts(paths: &[std::path::PathBuf], writable: bool) -> std::io::Result<Storage> {
        let file = ImageFile::open(paths, writable)?;
        let len = file.len();
        let overlay = if writable { None } else { Some(Default::default()) };
        Ok(Storage::File { file, len, overlay })
    }

    pub fn len(&self) -> u64 {
        match self {
            Storage::Memory(v) => v.len() as u64,
            Storage::File { len, .. } => *len,
            Storage::Sparse { len, .. } => *len,
        }
    }

    /// An all-zero sparse image of `len` bytes.
    pub fn sparse(len: u64) -> Storage {
        Storage::Sparse { len, chunks: Default::default() }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn read_at(&mut self, off: u64, buf: &mut [u8]) {
        buf.fill(0);
        let len = self.len();
        if off >= len {
            return;
        }
        let n = ((len - off) as usize).min(buf.len());
        match self {
            Storage::Memory(v) => buf[..n].copy_from_slice(&v[off as usize..off as usize + n]),
            Storage::File { file, overlay, .. } => {
                if file.seek(SeekFrom::Start(off)).is_ok() {
                    let _ = file.read_exact(&mut buf[..n]);
                }
                if let Some(chunks) = overlay.as_ref().filter(|o| !o.is_empty()) {
                    let mut done = 0;
                    while done < n {
                        let pos = off + done as u64;
                        let in_chunk = (pos % SPARSE_CHUNK as u64) as usize;
                        let k = (SPARSE_CHUNK - in_chunk).min(n - done);
                        if let Some(c) = chunks.get(&(pos / SPARSE_CHUNK as u64)) {
                            buf[done..done + k].copy_from_slice(&c[in_chunk..in_chunk + k]);
                        }
                        done += k;
                    }
                }
            }
            Storage::Sparse { chunks, .. } => {
                let mut done = 0;
                while done < n {
                    let pos = off + done as u64;
                    let in_chunk = (pos % SPARSE_CHUNK as u64) as usize;
                    let k = (SPARSE_CHUNK - in_chunk).min(n - done);
                    if let Some(c) = chunks.get(&(pos / SPARSE_CHUNK as u64)) {
                        buf[done..done + k].copy_from_slice(&c[in_chunk..in_chunk + k]);
                    }
                    done += k;
                }
            }
        }
    }

    /// Write the whole image to `path`; untouched parts of a sparse image
    /// become holes in the file.
    pub fn save(&mut self, path: &std::path::Path) -> std::io::Result<()> {
        let mut f = File::create(path)?;
        f.set_len(self.len())?;
        match self {
            Storage::Sparse { chunks, .. } => {
                let mut keys: Vec<u64> = chunks.keys().copied().collect();
                keys.sort();
                for k in keys {
                    f.seek(SeekFrom::Start(k * SPARSE_CHUNK as u64))?;
                    f.write_all(&chunks[&k][..])?;
                }
            }
            _ => {
                let mut buf = vec![0u8; 1 << 20];
                let mut off = 0;
                while off < self.len() {
                    let n = ((self.len() - off) as usize).min(buf.len());
                    self.read_at(off, &mut buf[..n]);
                    f.write_all(&buf[..n])?;
                    off += n as u64;
                }
            }
        }
        Ok(())
    }

    /// A hash of the contents (Sparse: of the chunks present, in order),
    /// to tell one generated image from another.
    pub fn fingerprint(&mut self) -> u64 {
        let mix = |h: u64, v: u64| (h ^ v).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(29);
        // Each 8-byte group as a big-endian number (a shorter last group
        // likewise, without padding).
        let words = |h: u64, b: &[u8]| {
            let it = b.chunks_exact(8);
            let rest = it.remainder();
            let h = it.fold(h, |h, c| mix(h, u64::from_be_bytes(c.try_into().unwrap())));
            if rest.is_empty() { h } else { mix(h, rest.iter().fold(0u64, |a, &x| a << 8 | x as u64)) }
        };
        match self {
            Storage::Memory(v) => words(v.len() as u64, v),
            Storage::Sparse { len, chunks } => {
                let mut keys: Vec<&u64> = chunks.keys().collect();
                keys.sort();
                keys.into_iter().fold(*len, |h, k| words(mix(h, *k), &chunks[k][..]))
            }
            // A dump file: its size and first MiB (the GPT with the disk's
            // GUID), not the whole (up to 64 GiB) image.
            Storage::File { len, .. } => {
                let len = *len;
                let mut head = vec![0u8; (1 << 20).min(len as usize)];
                self.read_at(0, &mut head);
                words(len, &head)
            }
        }
    }

    pub fn write_at(&mut self, off: u64, buf: &[u8]) {
        let len = self.len();
        if off >= len {
            return;
        }
        let n = ((len - off) as usize).min(buf.len());
        match self {
            Storage::Memory(v) => v[off as usize..off as usize + n].copy_from_slice(&buf[..n]),
            Storage::File { file, overlay: None, .. } => {
                if file.seek(SeekFrom::Start(off)).is_ok() {
                    if let Err(e) = file.write_all(&buf[..n]) {
                        crate::warn!("SDMMC: image write failed: {}", e);
                    }
                }
            }
            Storage::File { file, overlay: Some(chunks), len } => {
                let mut done = 0;
                while done < n {
                    let pos = off + done as u64;
                    let idx = pos / SPARSE_CHUNK as u64;
                    let in_chunk = (pos % SPARSE_CHUNK as u64) as usize;
                    let k = (SPARSE_CHUNK - in_chunk).min(n - done);
                    let c = chunks.entry(idx).or_insert_with(|| {
                        // First write to this chunk: start from the file's contents.
                        let mut c: Box<[u8; SPARSE_CHUNK]> =
                            vec![0u8; SPARSE_CHUNK].into_boxed_slice().try_into().unwrap();
                        let start = idx * SPARSE_CHUNK as u64;
                        let m = ((*len - start) as usize).min(SPARSE_CHUNK);
                        if file.seek(SeekFrom::Start(start)).is_ok() {
                            let _ = file.read_exact(&mut c[..m]);
                        }
                        c
                    });
                    c[in_chunk..in_chunk + k].copy_from_slice(&buf[done..done + k]);
                    done += k;
                }
            }
            Storage::Sparse { chunks, .. } => {
                let mut done = 0;
                while done < n {
                    let pos = off + done as u64;
                    let in_chunk = (pos % SPARSE_CHUNK as u64) as usize;
                    let k = (SPARSE_CHUNK - in_chunk).min(n - done);
                    let c = chunks
                        .entry(pos / SPARSE_CHUNK as u64)
                        .or_insert_with(|| vec![0u8; SPARSE_CHUNK].into_boxed_slice().try_into().unwrap());
                    c[in_chunk..in_chunk + k].copy_from_slice(&buf[done..done + k]);
                    done += k;
                }
            }
        }
    }
}

// ----------------------------------------------------------------------------
// Card model
// ----------------------------------------------------------------------------

/// `DataPhase::Write` targets of the game card ASIC: the operation block
/// (CMD60) and the operation's data pages.
const GC_OPERATION: usize = usize::MAX;
const GC_PAGES: usize = usize::MAX - 1;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CardKind {
    Sd,
    Emmc,
    /// The game card ASIC (see `gcasic`).
    GcAsic,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum CardState {
    Idle,
    Ready,
    Ident,
    Stby,
    Tran,
    Data,
    Rcv,
}

impl CardState {
    fn code(self) -> u32 {
        match self {
            CardState::Idle => 0,
            CardState::Ready => 1,
            CardState::Ident => 2,
            CardState::Stby => 3,
            CardState::Tran => 4,
            CardState::Data => 5,
            CardState::Rcv => 6,
        }
    }
}

pub struct Card {
    pub kind: CardKind,
    /// Partitions: [user, boot0, boot1] (eMMC) or [user] (SD).
    pub parts: Vec<Storage>,
    current_part: usize,
    state: CardState,
    rca: u16,
    app_cmd: bool,
    ext_csd: [u8; 512],
    block_count_preset: Option<u32>,
    /// Kept guest writes to the user partition (see `Journal`).
    pub journal: Option<Journal>,
    /// Saved writes of the boot partitions (BOOT0, BOOT1): a system update
    /// writes the BCTs and package1 there.
    pub boot_journals: [Option<Journal>; 2],
    /// The ASIC state of a `CardKind::GcAsic` card.
    pub gc: Option<Box<super::gcasic::GcAsic>>,
}

/// Guest writes to a generated (in-memory) user partition, saved to a file
/// and applied again on the next start, so what the console stores (its
/// settings, users, the end of system setup) is kept between runs.
pub struct Journal {
    pub path: std::path::PathBuf,
    /// Fingerprint of the partition as generated: a file saved over a
    /// different one (other firmware) is not applied.
    pub base: u64,
    /// 512-byte sectors written.
    pub sectors: std::collections::BTreeSet<u64>,
    /// Sectors written since the last save.
    pub dirty: bool,
}

const JOURNAL_MAGIC: &[u8; 8] = b"SLNWRT01";

impl Journal {
    /// Start a journal for `part` (just generated): apply a saved file if it
    /// belongs to this partition.
    pub fn open(path: std::path::PathBuf, part: &mut Storage) -> Journal {
        let base = part.fingerprint();
        let mut j = Journal { path, base, sectors: Default::default(), dirty: false };
        let Ok(data) = std::fs::read(&j.path) else { return j };
        if data.len() < 24 || &data[..8] != JOURNAL_MAGIC {
            crate::warn!("{}: not a saved-writes file; ignored", j.path.display());
            return j;
        }
        let saved_base = u64::from_le_bytes(data[8..16].try_into().unwrap());
        if saved_base != base {
            crate::warn!(
                "{}: saved for different system files (firmware changed?); not applied, the console starts fresh",
                j.path.display()
            );
            return j;
        }
        let n = u64::from_le_bytes(data[16..24].try_into().unwrap()) as usize;
        let mut o = 24;
        for _ in 0..n {
            let Some(rec) = data.get(o..o + 8 + 512) else { break };
            let sector = u64::from_le_bytes(rec[..8].try_into().unwrap());
            part.write_at(sector * 512, &rec[8..]);
            j.sectors.insert(sector);
            o += 8 + 512;
        }
        crate::info!("{}: applied {} saved sectors ({} KiB)", j.path.display(), j.sectors.len(), j.sectors.len() / 2);
        j
    }

    /// Write the saved-writes file (to a temporary name, then renamed, so an
    /// interrupted save leaves the old file).
    pub fn save(&mut self, part: &mut Storage) {
        if !self.dirty {
            return;
        }
        let mut out = Vec::with_capacity(24 + self.sectors.len() * 520);
        out.extend_from_slice(JOURNAL_MAGIC);
        out.extend_from_slice(&self.base.to_le_bytes());
        out.extend_from_slice(&(self.sectors.len() as u64).to_le_bytes());
        let mut sector = [0u8; 512];
        for &s in &self.sectors {
            part.read_at(s * 512, &mut sector);
            out.extend_from_slice(&s.to_le_bytes());
            out.extend_from_slice(&sector);
        }
        let tmp = self.path.with_extension("tmp");
        match std::fs::write(&tmp, &out).and_then(|_| std::fs::rename(&tmp, &self.path)) {
            Ok(()) => {
                self.dirty = false;
                crate::info!("{}: saved {} written sectors", self.path.display(), self.sectors.len());
            }
            Err(e) => crate::warn!("{}: cannot save: {}", self.path.display(), e),
        }
    }
}

/// Responses produced by a command.
enum Resp {
    None,
    R1(u32),
    R1b(u32),
    R2([u32; 4]),
    R3(u32),
    R6(u32),
    R7(u32),
}

/// Data phase requested by a command.
enum DataPhase {
    None,
    Read(Vec<u8>),
    Write { part: usize, addr: u64, len: usize },
}

impl Card {
    pub fn new(kind: CardKind, parts: Vec<Storage>) -> Card {
        let mut c = Card {
            kind,
            parts,
            current_part: 0,
            state: CardState::Idle,
            rca: 0,
            app_cmd: false,
            ext_csd: [0; 512],
            block_count_preset: None,
            journal: None,
            boot_journals: [None, None],
            gc: None,
        };
        c.init_ext_csd();
        c
    }

    /// The game card ASIC, with the card image `xci` inserted (or none).
    pub fn gc_asic(xci: Option<Storage>) -> Card {
        let mut c = Card::new(CardKind::GcAsic, Vec::new());
        // The ASIC needs no identification: it takes commands after tuning.
        c.state = CardState::Tran;
        c.gc = Some(Box::new(super::gcasic::GcAsic::new(xci)));
        c
    }

    /// The same card after a power cycle: its contents (and journal) with
    /// the protocol state reset.
    pub fn power_cycled(self) -> Card {
        if self.kind == CardKind::GcAsic {
            return Card::gc_asic(self.gc.and_then(|g| g.xci));
        }
        let mut c = Card::new(self.kind, self.parts);
        c.journal = self.journal;
        c.boot_journals = self.boot_journals;
        c
    }

    /// A guest write to partition `part` at byte `addr`.
    fn write(&mut self, part: usize, addr: u64, buf: &[u8]) {
        if let Some(gc) = self.gc.as_mut() {
            if part == GC_OPERATION {
                gc.write_operation(buf);
            } else {
                gc.write_pages(buf);
            }
            return;
        }
        if part != 0 && self.kind == CardKind::Emmc {
            // The boot partitions hold the BCT and package1: worth seeing.
            crate::info!("eMMC: write to {} at {:#x} ({} bytes)", ["USER", "BOOT0", "BOOT1"][part.min(2)], addr, buf.len());
        }
        if let Some(p) = self.parts.get_mut(part) {
            p.write_at(addr, buf);
        }
        let j = match part {
            0 => self.journal.as_mut(),
            1 | 2 if self.kind == CardKind::Emmc => self.boot_journals[part - 1].as_mut(),
            _ => None,
        };
        if let Some(j) = j {
            let (first, last) = (addr / 512, (addr + buf.len().max(1) as u64 - 1) / 512);
            j.sectors.extend(first..=last);
            j.dirty = true;
        }
    }

    /// Save the journal, if any (see `Journal::save`).
    pub fn save_journal(&mut self) {
        if let (Some(j), Some(p)) = (self.journal.as_mut(), self.parts.get_mut(0)) {
            j.save(p);
        }
        for (i, j) in self.boot_journals.iter_mut().enumerate() {
            if let (Some(j), Some(p)) = (j.as_mut(), self.parts.get_mut(i + 1)) {
                j.save(p);
            }
        }
    }

    fn user_sectors(&self) -> u64 {
        self.parts[0].len() / 512
    }

    fn init_ext_csd(&mut self) {
        let e = &mut self.ext_csd;
        let sectors = (self.parts.first().map(|p| p.len()).unwrap_or(0) / 512) as u32;
        e[212..216].copy_from_slice(&sectors.to_le_bytes()); // SEC_COUNT
        e[192] = 8; // EXT_CSD_REV: 5.1
        e[196] = 0x57; // DEVICE_TYPE: HS400/HS200/DDR/HS
        e[160] = 0x01; // PARTITIONING_SUPPORT
        let boot_size = self.parts.get(1).map(|p| p.len()).unwrap_or(0x40_0000);
        e[226] = (boot_size / (128 * 1024)) as u8; // BOOT_SIZE_MULT
        e[175] = 1; // ERASE_GROUP_DEF
        e[224] = 0x10; // HC_ERASE_GRP_SIZE
        e[221] = 0x10; // HC_WP_GRP_SIZE
        e[179] = 0; // PARTITION_CONFIG
        e[185] = 1; // HS_TIMING
        e[183] = 0; // BUS_WIDTH
        e[504] = 0x01; // S_CMD_SET
        e[502] = 0x02; // MAX_PACKED_READS
        e[57] = 0; // CACHE_CTRL (n/a)
    }

    fn status(&self) -> u32 {
        // READY_FOR_DATA | CURRENT_STATE | APP_CMD
        (1 << 8) | (self.state.code() << 9) | if self.app_cmd { 1 << 5 } else { 0 }
    }

    /// Split a 128-bit register (CID/CSD) into the SDHCI R2 response
    /// layout: the response registers hold bits [127:8] (no CRC) shifted
    /// down by 8.
    fn r2(reg: u128) -> [u32; 4] {
        let v = reg >> 8;
        [v as u32, (v >> 32) as u32, (v >> 64) as u32, (v >> 96) as u32]
    }

    fn cid(&self) -> [u32; 4] {
        let reg: u128 = match self.kind {
            // MID, OEM/application ID, product name, revision, serial, date
            CardKind::Sd => {
                (0x03u128 << 120)
                    | ((u16::from_be_bytes(*b"SL") as u128) << 104)
                    | ((u64::from_be_bytes(*b"\0\0\0SLLE0") as u128 & 0xff_ffff_ffff) << 64)
                    | (0x10u128 << 56)
                    | (0x1234_5678u128 << 24)
                    | (((26u128 << 4) | 1) << 8) // 2026-01
                    | 1
            }
            CardKind::Emmc | CardKind::GcAsic => {
                (0x15u128 << 120)            // MID
                    | (0x01u128 << 112)      // CBX: BGA
                    | (0x00u128 << 104)      // OID
                    | ((u64::from_be_bytes(*b"\0\0SLLE01") as u128 & 0xffff_ffff_ffff) << 56)
                    | (0x10u128 << 48)       // PRV
                    | (0x8765_4321u128 << 16) // PSN
                    | (0x1au128 << 8)        // MDT
                    | 1
            }
        };
        Self::r2(reg)
    }

    fn csd(&self) -> [u32; 4] {
        let reg: u128 = match self.kind {
            CardKind::Sd => {
                // CSD version 2.0 (SDHC/SDXC): capacity = (C_SIZE + 1) * 512 KiB
                let c_size = ((self.user_sectors() / 1024).saturating_sub(1) as u128) & 0x3f_ffff;
                (1u128 << 126)                // CSD_STRUCTURE = 1
                    | (0x0eu128 << 112)       // TAAC
                    | (0x32u128 << 96)        // TRAN_SPEED 25 MHz
                    | (0x5b5u128 << 84)       // CCC
                    | (9u128 << 80)           // READ_BL_LEN = 512
                    | (c_size << 48)          // C_SIZE
                    | (1u128 << 46)           // ERASE_BLK_EN
                    | (0x7fu128 << 39)        // SECTOR_SIZE
                    | (2u128 << 26)           // R2W_FACTOR
                    | (9u128 << 22)           // WRITE_BL_LEN = 512
                    | 1
            }
            CardKind::Emmc | CardKind::GcAsic => {
                // CSD_STRUCTURE 3 / SPEC_VERS 4; C_SIZE = 0xFFF means the
                // real capacity is in EXT_CSD SEC_COUNT (> 2 GiB devices).
                (3u128 << 126)
                    | (4u128 << 122)
                    | (0x27u128 << 112)       // TAAC
                    | (0x01u128 << 104)       // NSAC
                    | (0x32u128 << 96)        // TRAN_SPEED
                    | (0x8f5u128 << 84)       // CCC
                    | (9u128 << 80)           // READ_BL_LEN
                    | (0xfffu128 << 62)       // C_SIZE
                    | (7u128 << 47)           // C_SIZE_MULT
                    | (0x1fu128 << 42)        // ERASE_GRP_SIZE
                    | (0x1fu128 << 37)        // ERASE_GRP_MULT
                    | (2u128 << 26)           // R2W_FACTOR
                    | (9u128 << 22)           // WRITE_BL_LEN
                    | 1
            }
        };
        Self::r2(reg)
    }

    fn part_offset_ok(&self, part: usize, addr: u64, len: usize) -> bool {
        self.parts.get(part).map(|p| addr + len as u64 <= p.len()).unwrap_or(false)
    }

    /// Execute a command. Returns the response, data phase and whether the
    /// command index is unknown / timed out.
    fn command(&mut self, idx: u8, arg: u32, blk_size: usize, blk_count: usize) -> Result<(Resp, DataPhase), ()> {
        if self.kind == CardKind::GcAsic {
            return self.gc_command(idx, arg, blk_size, blk_count);
        }
        let app = std::mem::take(&mut self.app_cmd);
        if app && self.kind == CardKind::Sd {
            return self.app_command(idx, arg, blk_size);
        }
        let st = self.status();
        // High capacity SD and sector-mode eMMC: the argument is a block number.
        let addr = |_: &Card| arg as u64 * 512;
        let r = match idx {
            0 => {
                self.state = CardState::Idle;
                self.current_part = 0;
                (Resp::None, DataPhase::None)
            }
            1 if self.kind == CardKind::Emmc => {
                // OCR: power up done, sector addressing, 1.8V + 2.7-3.6V
                self.state = CardState::Ready;
                (Resp::R3(0xc0ff_8080), DataPhase::None)
            }
            2 => {
                self.state = CardState::Ident;
                (Resp::R2(self.cid()), DataPhase::None)
            }
            3 => {
                self.state = CardState::Stby;
                if self.kind == CardKind::Sd {
                    self.rca = 0x0001;
                    (Resp::R6(((self.rca as u32) << 16) | (st & 0x1fff)), DataPhase::None)
                } else {
                    self.rca = (arg >> 16) as u16;
                    (Resp::R1(st), DataPhase::None)
                }
            }
            5 => (Resp::R1b(st), DataPhase::None),
            6 if self.kind == CardKind::Emmc => {
                // SWITCH: [25:24] access (3 = write byte), [23:16] index, [15:8] value
                let access = (arg >> 24) & 3;
                let index = ((arg >> 16) & 0xff) as usize;
                let value = ((arg >> 8) & 0xff) as u8;
                match access {
                    1 => self.ext_csd[index] |= value,
                    2 => self.ext_csd[index] &= !value,
                    3 => self.ext_csd[index] = value,
                    _ => {}
                }
                if index == 179 {
                    self.current_part = match value & 7 {
                        1 => 1,
                        2 => 2,
                        _ => 0,
                    };
                    crate::debug!("eMMC: partition {} selected", ["USER", "BOOT0", "BOOT1"][self.current_part]);
                }
                (Resp::R1b(st), DataPhase::None)
            }
            6 => {
                // SD SWITCH_FUNC: 64-byte status, report all functions supported
                let mut d = vec![0u8; 64];
                d[0] = 0x01; // max current
                d[1] = 0x90;
                for g in 0..6 {
                    d[2 + 2 * (5 - g)] = 0x80;
                    d[3 + 2 * (5 - g)] = 0x1f;
                }
                d[13] = 0x1f; // group 1 support (SDR12..SDR104/DDR50)
                              // selected function per group in bytes 14..16 (4 bits each)
                let sel = arg & 0x00ff_ffff;
                d[16] = (sel & 0xf) as u8 | (((sel >> 4) & 0xf) as u8) << 4;
                d[15] = ((sel >> 8) & 0xf) as u8 | (((sel >> 12) & 0xf) as u8) << 4;
                d[14] = ((sel >> 16) & 0xf) as u8 | (((sel >> 20) & 0xf) as u8) << 4;
                for b in d[14..17].iter_mut() {
                    // 0xF ("no change") reads back as the current function 0
                    if *b & 0x0f == 0x0f {
                        *b &= 0xf0;
                    }
                    if *b & 0xf0 == 0xf0 {
                        *b &= 0x0f;
                    }
                }
                d[17] = 1; // data structure version
                (Resp::R1(st), DataPhase::Read(d))
            }
            7 => {
                if (arg >> 16) as u16 == self.rca {
                    self.state = CardState::Tran;
                } else {
                    self.state = CardState::Stby;
                }
                (Resp::R1b(st), DataPhase::None)
            }
            8 if self.kind == CardKind::Sd => (Resp::R7(arg & 0xfff), DataPhase::None),
            8 => (Resp::R1(st), DataPhase::Read(self.ext_csd.to_vec())),
            9 => (Resp::R2(self.csd()), DataPhase::None),
            10 => (Resp::R2(self.cid()), DataPhase::None),
            11 => (Resp::R1(st), DataPhase::None), // voltage switch
            12 => {
                self.state = CardState::Tran;
                (Resp::R1b(st), DataPhase::None)
            }
            13 => (Resp::R1(st), DataPhase::None),
            15 => {
                self.state = CardState::Idle;
                (Resp::None, DataPhase::None)
            }
            16 => (Resp::R1(st), DataPhase::None),
            17 | 18 => {
                let count =
                    if idx == 17 { 1 } else { self.block_count_preset.take().map(|c| c as usize).unwrap_or(blk_count) };
                let a = addr(self);
                let len = count * blk_size.max(1);
                let part = self.current_part;
                if !self.part_offset_ok(part, a, len) {
                    crate::warn!("SDMMC: read beyond end of medium ({:#x} + {:#x})", a, len);
                    return Ok((Resp::R1(st | (1 << 31)), DataPhase::None));
                }
                let mut d = vec![0u8; len];
                self.parts[part].read_at(a, &mut d);
                crate::debug!("{:?}: read part {} offset {:#x} len {:#x}", self.kind, part, a, len);
                self.state = CardState::Data;
                (Resp::R1(st), DataPhase::Read(d))
            }
            19 | 21 => {
                // Tuning block (HS200 / SD SDR104). Content does not matter
                // to the emulated sampler.
                (Resp::R1(st), DataPhase::Read(vec![0xff; blk_size.max(64)]))
            }
            23 => {
                self.block_count_preset = Some(arg & 0xffff);
                (Resp::R1(st), DataPhase::None)
            }
            24 | 25 => {
                let count =
                    if idx == 24 { 1 } else { self.block_count_preset.take().map(|c| c as usize).unwrap_or(blk_count) };
                let a = addr(self);
                let len = count * blk_size.max(1);
                self.state = CardState::Rcv;
                (Resp::R1(st), DataPhase::Write { part: self.current_part, addr: a, len })
            }
            32 | 33 | 35 | 36 | 38 => (Resp::R1b(st), DataPhase::None), // erase group (no-op)
            55 => {
                self.app_cmd = true;
                (Resp::R1(st | (1 << 5)), DataPhase::None)
            }
            _ => {
                crate::debug!("SDMMC: unsupported {:?} command CMD{} arg {:#x}", self.kind, idx, arg);
                return Err(());
            }
        };
        Ok(r)
    }

    /// The game card ASIC's commands (see `gcasic`).
    fn gc_command(&mut self, idx: u8, arg: u32, blk_size: usize, blk_count: usize) -> Result<(Resp, DataPhase), ()> {
        let gc = self.gc.as_mut().ok_or(())?;
        let st = (1 << 8) | (self.state.code() << 9) | gc.status_bits();
        let count = self.block_count_preset.take().map(|c| c as usize).unwrap_or(blk_count);
        let len = |n: usize| n * blk_size.max(1);
        Ok(match idx {
            12 => (Resp::R1b(st), DataPhase::None),
            13 => (Resp::R1(st), DataPhase::None),
            21 => (Resp::R1(st), DataPhase::Read(vec![0xff; blk_size.max(128)])),
            23 => {
                self.block_count_preset = Some(arg & 0xffff);
                (Resp::R1(st), DataPhase::None)
            }
            17 | 18 => {
                let n = if idx == 17 { 1 } else { count };
                (Resp::R1(st), DataPhase::Read(gc.read_pages(len(n))))
            }
            24 | 25 => {
                let n = if idx == 24 { 1 } else { count };
                (Resp::R1(st), DataPhase::Write { part: GC_PAGES, addr: arg as u64, len: len(n) })
            }
            60 => (Resp::R1(st), DataPhase::Write { part: GC_OPERATION, addr: 0, len: super::gcasic::OP_SIZE }),
            61 => {
                gc.finish_operation();
                (Resp::R1b(st), DataPhase::None)
            }
            62 => {
                crate::info!("GC ASIC: sleep");
                gc.asleep = true;
                (Resp::R1b(st), DataPhase::None)
            }
            63 => {
                crate::info!("GC ASIC: update key");
                (Resp::R1b(st), DataPhase::None)
            }
            _ => {
                crate::info!("GC ASIC: unsupported CMD{} arg {:#x}", idx, arg);
                return Err(());
            }
        })
    }

    fn app_command(&mut self, idx: u8, arg: u32, _blk_size: usize) -> Result<(Resp, DataPhase), ()> {
        let st = self.status() | (1 << 5);
        Ok(match idx {
            6 => (Resp::R1(st), DataPhase::None), // SET_BUS_WIDTH
            13 => {
                let mut d = vec![0u8; 64];
                d[0] = 0x80; // 4-bit bus
                d[8] = 0x04; // speed class 10
                d[10] = 0x90; // AU size
                (Resp::R1(st), DataPhase::Read(d))
            }
            22 => (Resp::R1(st), DataPhase::Read(vec![0, 0, 0, 0])),
            23 => (Resp::R1(st), DataPhase::None),
            41 => {
                self.state = CardState::Ready;
                // OCR: busy done, CCS (SDHC/SDXC), S18A if requested
                let s18 = if arg & (1 << 24) != 0 { 1 << 24 } else { 0 };
                (Resp::R3(0xc0ff_8000 | s18), DataPhase::None)
            }
            42 => (Resp::R1(st), DataPhase::None),
            51 => {
                // SCR: v3.0, 1+4 bit bus, CMD23 support
                (Resp::R1(st), DataPhase::Read(vec![0x02, 0x35, 0x80, 0x03, 0, 0, 0, 0]))
            }
            _ => return self.command(idx, arg, 512, 1).map_err(|_| ()),
        })
    }
}

// ----------------------------------------------------------------------------
// Host controller
// ----------------------------------------------------------------------------

pub struct Sdmmc {
    pub index: u8,
    regs: [u8; 0x300],
    pub card: Option<Card>,
    norm_int: u16,
    err_int: u16,
    /// PIO read buffer and position.
    pio_read: Vec<u8>,
    pio_read_pos: usize,
    /// Pending PIO write: (part, addr, buffer, filled).
    pio_write: Option<(usize, u64, Vec<u8>, usize)>,
    /// Clock tick at which the DMA transfer in flight completes.
    xfer_done_at: Option<u64>,
}

/// Time a DMA transfer takes on the card, in microseconds: a command
/// overhead plus the bytes at the card's bus speed (eMMC HS400-ish reads,
/// flash programming for writes).
fn transfer_us(bytes: usize, write: bool) -> u64 {
    let (base, mb_per_s) = if write { (500, 50) } else { (100, 200) };
    base + bytes as u64 / mb_per_s
}

impl Sdmmc {
    pub fn new(index: u8) -> Sdmmc {
        let mut s = Sdmmc {
            index,
            regs: [0; 0x300],
            card: None,
            norm_int: 0,
            err_int: 0,
            pio_read: Vec::new(),
            pio_read_pos: 0,
            pio_write: None,
            xfer_done_at: None,
        };
        s.reset_regs();
        s
    }

    fn reset_regs(&mut self) {
        self.regs[..0x100].fill(0);
        // CAPABILITIES: 64-bit system bus, ADMA2, SDMA, high speed,
        // 1.8/3.3V, 8-bit (eMMC); base clock 200 MHz; timeout clock.
        let caps: u32 = 0x376c_c8b2;
        let caps_hi: u32 = 0x0000_0077 | (1 << 13); // SDR50/SDR104/DDR50, tuning for SDR50
        self.regs[CAPABILITIES as usize..CAPABILITIES as usize + 4].copy_from_slice(&caps.to_le_bytes());
        self.regs[CAPABILITIES as usize + 4..CAPABILITIES as usize + 8].copy_from_slice(&caps_hi.to_le_bytes());
        // Host controller spec v4.00, vendor version
        self.regs[HOST_VERSION as usize] = 0x03;
        self.regs[HOST_VERSION as usize + 1] = 0x05;
        self.norm_int = 0;
        self.err_int = 0;
    }

    pub fn attach(&mut self, card: Card) {
        self.card = Some(card);
    }

    fn r8(&self, off: u32) -> u8 {
        self.regs[off as usize]
    }
    fn r16(&self, off: u32) -> u16 {
        u16::from_le_bytes([self.regs[off as usize], self.regs[off as usize + 1]])
    }
    fn r32(&self, off: u32) -> u32 {
        u32::from_le_bytes(self.regs[off as usize..off as usize + 4].try_into().unwrap())
    }
    fn w32(&mut self, off: u32, v: u32) {
        self.regs[off as usize..off as usize + 4].copy_from_slice(&v.to_le_bytes());
    }

    fn present_state(&self) -> u32 {
        let mut v = 0u32;
        if self.card.is_some() {
            v |= (1 << 16) | (1 << 17) | (1 << 18); // inserted, stable, CD pin
        }
        v |= 1 << 19; // not write protected
        v |= 0xf << 20; // DAT[3:0] high
        v |= 1 << 24; // CMD line high
        if !self.pio_read.is_empty() && self.pio_read_pos < self.pio_read.len() {
            v |= (1 << 11) | (1 << 9); // buffer read enable, read active
        }
        if self.pio_write.is_some() {
            v |= (1 << 10) | (1 << 8); // buffer write enable, write active
        }
        if self.xfer_done_at.is_some() {
            v |= 1 << 1; // DAT line busy
        }
        v
    }

    fn set_response(&mut self, r: &Resp) {
        let words: [u32; 4] = match *r {
            Resp::None => [0; 4],
            Resp::R1(v) | Resp::R1b(v) | Resp::R3(v) | Resp::R6(v) | Resp::R7(v) => [v, 0, 0, 0],
            Resp::R2(w) => w,
        };
        for (i, w) in words.iter().enumerate() {
            self.w32(RESPONSE + 4 * i as u32, *w);
        }
    }

    fn blk_size(&self) -> usize {
        match (self.r16(BLOCK_SIZE) & 0xfff) as usize {
            0 => 512,
            n => n,
        }
    }

    fn do_command(&mut self, ctx: &mut Ctx) {
        let cmd = self.r16(COMMAND);
        let idx = (cmd >> 8) as u8 & 0x3f;
        let arg = self.r32(ARGUMENT);
        let tm = self.r16(TRANSFER_MODE);
        let data_present = cmd & (1 << 5) != 0;
        let blk_size = self.blk_size();
        let blk_count = if tm & TM_MULTI != 0 {
            if tm & TM_BLK_CNT_EN != 0 {
                let c16 = self.r16(BLOCK_COUNT) as usize;
                if self.host_v4() && c16 == 0 {
                    self.r32(SDMA_ADDR) as usize // 32-bit block count
                } else {
                    c16
                }
            } else {
                1
            }
        } else {
            1
        };

        let host_ctrl2 = self.r16(HOST_CONTROL2);
        let (dma_addr, hc1) = (self.sdma_addr(), self.r8(HOST_CONTROL));
        let Some(card) = self.card.as_mut() else {
            self.err_int |= ERR_CMD_TIMEOUT;
            self.norm_int |= INT_ERROR;
            return;
        };
        crate::trace!(
            "SDMMC{}: CMD{} arg {:#010x} tm {:#x} blksz {} blkcnt {} dma {:#x} hc1 {:#x} hc2 {:#x}",
            self.index,
            idx,
            arg,
            tm,
            blk_size,
            blk_count,
            dma_addr,
            hc1,
            host_ctrl2
        );
        if card.kind == CardKind::GcAsic && idx != 13 {
            crate::info!("GC ASIC: CMD{} arg {:#x} blksz {} blkcnt {}", idx, arg, blk_size, blk_count);
        }
        let result = card.command(idx, arg, blk_size, blk_count);
        let (resp, data) = match result {
            Ok(r) => r,
            Err(()) => {
                self.err_int |= ERR_CMD_TIMEOUT | ERR_CMD_INDEX;
                self.norm_int |= INT_ERROR;
                return;
            }
        };
        self.set_response(&resp);
        self.norm_int |= INT_CMD_COMPLETE;

        // Tuning commands finish the tuning procedure in HOST_CONTROL2.
        if (idx == 19 || idx == 21) && host_ctrl2 & HOST_CONTROL2_EXEC_TUNING != 0 {
            let v = (host_ctrl2 & !HOST_CONTROL2_EXEC_TUNING) | HOST_CONTROL2_SAMPLING_CLK;
            self.regs[HOST_CONTROL2 as usize..HOST_CONTROL2 as usize + 2].copy_from_slice(&v.to_le_bytes());
            self.norm_int |= INT_BUF_READ_READY;
            return;
        }

        if !data_present {
            return;
        }
        let dma = tm & TM_DMA_EN != 0;
        match data {
            DataPhase::Read(buf) => {
                if dma {
                    self.dma_to_memory(ctx, &buf);
                    self.finish_data(ctx, tm);
                    self.delay_completion(ctx, buf.len(), false);
                } else {
                    self.pio_read = buf;
                    self.pio_read_pos = 0;
                    self.norm_int |= INT_BUF_READ_READY;
                }
            }
            DataPhase::Write { part, addr, len } => {
                if dma {
                    let buf = self.dma_from_memory(ctx, len);
                    if let Some(c) = self.card.as_mut() {
                        c.write(part, addr, &buf);
                    }
                    self.finish_data(ctx, tm);
                    self.delay_completion(ctx, len, true);
                } else {
                    self.pio_write = Some((part, addr, vec![0; len], 0));
                    self.norm_int |= INT_BUF_WRITE_READY;
                }
            }
            DataPhase::None => {}
        }
    }

    fn finish_data(&mut self, _ctx: &mut Ctx, tm: u16) {
        self.norm_int |= INT_XFER_COMPLETE;
        if let Some(c) = self.card.as_mut() {
            c.state = CardState::Tran;
        }
        if tm & (TM_AUTO_CMD12 | TM_AUTO_CMD23) == TM_AUTO_CMD12 {
            // Auto CMD12 response goes to RESPONSE[3]
            let st = self.card.as_ref().map(|c| c.status()).unwrap_or(0);
            self.w32(RESPONSE + 12, st);
        }
    }

    /// Hold back the transfer-complete interrupt of a DMA transfer for as
    /// long as the card would take.
    fn delay_completion(&mut self, ctx: &mut Ctx, bytes: usize, write: bool) {
        self.norm_int &= !INT_XFER_COMPLETE;
        self.xfer_done_at = Some(ctx.clock.ticks + transfer_us(bytes, write) * ctx.clock.ticks_per_us);
    }

    /// Raise the transfer-complete interrupt once its time has come.
    /// Returns whether it was raised.
    pub fn tick(&mut self, now: u64) -> bool {
        match self.xfer_done_at {
            Some(t) if now >= t => {
                self.xfer_done_at = None;
                self.norm_int |= INT_XFER_COMPLETE;
                true
            }
            _ => false,
        }
    }

    /// Clock tick of the next transfer completion, if one is in flight.
    pub fn next_event(&self) -> Option<u64> {
        self.xfer_done_at
    }

    /// Host Control 1 bits 4:3 select the DMA engine: 0 SDMA, 2 ADMA2 (32-bit), 3 ADMA2 64-bit.
    fn dma_mode(&self) -> u8 {
        (self.r8(HOST_CONTROL) >> 3) & 3
    }

    /// SDHCI v4: with Host Version 4 Enable set, SDMA uses the ADMA System
    /// Address register and register 0x00 becomes a 32-bit block count.
    fn host_v4(&self) -> bool {
        self.r16(HOST_CONTROL2) & (1 << 12) != 0
    }

    fn sdma_addr(&self) -> u64 {
        if self.host_v4() {
            let lo = self.r32(ADMA_ADDR) as u64;
            if self.r16(HOST_CONTROL2) & (1 << 13) != 0 {
                lo | ((self.r32(ADMA_ADDR + 4) as u64) << 32)
            } else {
                lo
            }
        } else {
            self.r32(SDMA_ADDR) as u64
        }
    }

    fn set_sdma_addr(&mut self, a: u64) {
        if self.host_v4() {
            self.w32(ADMA_ADDR, a as u32);
            if self.r16(HOST_CONTROL2) & (1 << 13) != 0 {
                self.w32(ADMA_ADDR + 4, (a >> 32) as u32);
            }
        } else {
            self.w32(SDMA_ADDR, a as u32);
        }
    }

    fn adma_descriptors(&self, ctx: &mut Ctx) -> Vec<(u64, usize)> {
        let mut out = Vec::new();
        let is64 = self.dma_mode() == 3 || self.r16(HOST_CONTROL2) & (1 << 13) != 0;
        let mut desc = self.r32(ADMA_ADDR) as u64 | ((self.r32(ADMA_ADDR + 4) as u64) << 32);
        if !is64 {
            desc &= 0xffff_ffff;
        }
        let desc_len = if self.r16(HOST_CONTROL2) & (1 << 12) != 0 && is64 {
            16
        } else if is64 {
            12
        } else {
            8
        };
        for _ in 0..4096 {
            let mut d = [0u8; 16];
            ctx.dma_read(desc, &mut d[..desc_len]);
            let attr = u16::from_le_bytes([d[0], d[1]]);
            let len = u16::from_le_bytes([d[2], d[3]]) as usize;
            let len = if len == 0 { 65536 } else { len };
            let addr = if is64 {
                u64::from_le_bytes(d[4..12].try_into().unwrap())
            } else {
                u32::from_le_bytes(d[4..8].try_into().unwrap()) as u64
            };
            let valid = attr & 1 != 0;
            let end = attr & 2 != 0;
            let act = (attr >> 4) & 3;
            if !valid {
                break;
            }
            match act {
                2 => out.push((addr, len)), // TRAN
                3 => {
                    // LINK
                    desc = addr;
                    if end {
                        break;
                    }
                    continue;
                }
                _ => {}
            }
            if end {
                break;
            }
            desc += desc_len as u64;
        }
        out
    }

    fn dma_to_memory(&mut self, ctx: &mut Ctx, data: &[u8]) {
        if self.dma_mode() >= 2 {
            let mut off = 0;
            for (addr, len) in self.adma_descriptors(ctx) {
                if off >= data.len() {
                    break;
                }
                let n = len.min(data.len() - off);
                ctx.dma_write(addr, &data[off..off + n]);
                off += n;
            }
        } else {
            let addr = self.sdma_addr();
            crate::trace!("SDMMC{}: SDMA {} bytes -> {:#x}", self.index, data.len(), addr);
            ctx.dma_write(addr, data);
            self.set_sdma_addr(addr + data.len() as u64);
        }
    }

    fn dma_from_memory(&mut self, ctx: &mut Ctx, len: usize) -> Vec<u8> {
        let mut buf = vec![0u8; len];
        if self.dma_mode() >= 2 {
            let mut off = 0;
            for (addr, dlen) in self.adma_descriptors(ctx) {
                if off >= len {
                    break;
                }
                let n = dlen.min(len - off);
                ctx.dma_read(addr, &mut buf[off..off + n]);
                off += n;
            }
        } else {
            let addr = self.sdma_addr();
            ctx.dma_read(addr, &mut buf);
            self.set_sdma_addr(addr + len as u64);
        }
        buf
    }

    fn pio_read_word(&mut self, ctx: &mut Ctx) -> u32 {
        let mut w = [0u8; 4];
        for b in w.iter_mut() {
            if self.pio_read_pos < self.pio_read.len() {
                *b = self.pio_read[self.pio_read_pos];
                self.pio_read_pos += 1;
            }
        }
        if !self.pio_read.is_empty() && self.pio_read_pos >= self.pio_read.len() {
            self.pio_read.clear();
            self.pio_read_pos = 0;
            let tm = self.r16(TRANSFER_MODE);
            self.finish_data(ctx, tm);
        }
        u32::from_le_bytes(w)
    }

    fn pio_write_word(&mut self, v: u32, ctx: &mut Ctx) {
        let mut done = false;
        if let Some((_, _, buf, filled)) = self.pio_write.as_mut() {
            for b in v.to_le_bytes() {
                if *filled < buf.len() {
                    buf[*filled] = b;
                    *filled += 1;
                }
            }
            done = *filled >= buf.len();
        }
        if done {
            let (part, addr, buf, _) = self.pio_write.take().unwrap();
            if let Some(c) = self.card.as_mut() {
                c.write(part, addr, &buf);
            }
            let tm = self.r16(TRANSFER_MODE);
            self.finish_data(ctx, tm);
        }
    }

    /// Byte-granular register write; returns after applying side effects.
    fn write_bytes(&mut self, off: u32, data: &[u8], ctx: &mut Ctx) {
        if (self.index == 2 || self.index == 3) && std::env::var_os("SL_GC_REGS").is_some() {
            crate::info!("SDMMC{} write {:#x} = {:02x?}", self.index, off, data);
        }
        let end = off + data.len() as u32;
        let touches = |reg: u32, len: u32| off < reg + len && end > reg;
        // W1C interrupt status registers
        if touches(NORMAL_INT_STATUS, 4) {
            for (i, &b) in data.iter().enumerate() {
                let o = off + i as u32;
                match o {
                    0x30 => self.norm_int &= !(b as u16),
                    0x31 => self.norm_int &= !((b as u16) << 8),
                    0x32 => self.err_int &= !(b as u16),
                    0x33 => self.err_int &= !((b as u16) << 8),
                    _ => self.regs[o as usize] = b,
                }
            }
            if self.err_int == 0 {
                self.norm_int &= !INT_ERROR;
            }
            return;
        }
        if off == BUFFER_DATA_PORT {
            let mut w = [0u8; 4];
            w[..data.len()].copy_from_slice(data);
            self.pio_write_word(u32::from_le_bytes(w), ctx);
            return;
        }
        for (i, &b) in data.iter().enumerate() {
            let o = (off + i as u32) as usize;
            if o < self.regs.len() {
                self.regs[o] = b;
            }
        }
        if touches(SOFTWARE_RESET, 1) {
            let v = self.r8(SOFTWARE_RESET);
            if v & 1 != 0 {
                // full reset keeps the card but clears host state
                let caps = self.regs[0x40..0x50].to_vec();
                self.reset_regs();
                self.regs[0x40..0x50].copy_from_slice(&caps);
                self.pio_read.clear();
                self.pio_write = None;
            }
            if v & 2 != 0 {
                self.norm_int &= !INT_CMD_COMPLETE;
            }
            if v & 4 != 0 {
                self.pio_read.clear();
                self.pio_write = None;
            }
            self.regs[SOFTWARE_RESET as usize] = 0;
        }
        if touches(CLOCK_CONTROL, 2) {
            // internal clock stable mirrors enable
            let v = self.regs[CLOCK_CONTROL as usize];
            self.regs[CLOCK_CONTROL as usize] = if v & 1 != 0 { v | 2 } else { v & !2 };
        }
        if touches(VENDOR_DLLCAL_CFG, 4) {
            // CALIBRATE (bit 31) self clears: DLL calibration is instant.
            self.regs[VENDOR_DLLCAL_CFG as usize + 3] &= !0x80;
        }
        if touches(AUTO_CAL_CONFIG, 4) {
            // START bit (31) self clears
            self.regs[AUTO_CAL_CONFIG as usize + 3] &= !0x80;
        }
        if touches(HOST_CONTROL2, 2) && self.r16(HOST_CONTROL2) & HOST_CONTROL2_EXEC_TUNING != 0 {
            // Tuning will be completed by the next CMD19/21.
        }
        // Writing the upper byte of COMMAND issues the command.
        if off <= COMMAND + 1 && end > COMMAND + 1 {
            self.do_command(ctx);
        }
    }

    fn read_bytes(&mut self, off: u32, len: usize, ctx: &mut Ctx) -> u32 {
        if (self.index == 2 || self.index == 3) && std::env::var_os("SL_GC_REGS").is_some() {
            crate::info!("SDMMC{} read {:#x} ({} bytes)", self.index, off, len);
        }
        self.tick(ctx.clock.ticks);
        if off == BUFFER_DATA_PORT {
            return self.pio_read_word(ctx);
        }
        let mut v = 0u32;
        for i in 0..len {
            let o = off + i as u32;
            let b = match o {
                0x24..=0x27 => self.present_state().to_le_bytes()[(o - 0x24) as usize],
                0x30 => self.norm_int as u8,
                0x31 => (self.norm_int >> 8) as u8,
                0x32 => self.err_int as u8,
                0x33 => (self.err_int >> 8) as u8,
                // DLL calibration / auto-calibration never busy
                o if (VENDOR_DLLCAL_STA..VENDOR_DLLCAL_STA + 4).contains(&o) => 0,
                // Auto-calibration done ([31] ACTIVE clear) with a pull-up
                // code in range: hekate/Nyx report 0x20 (and 0) as an open
                // pad and 0x7F as shorted, 0x55 is accepted.
                o if (AUTO_CAL_STATUS..AUTO_CAL_STATUS + 4).contains(&o) => {
                    AUTO_CAL_STATUS_VALUE.to_le_bytes()[(o - AUTO_CAL_STATUS) as usize]
                }
                o if (VENDOR_TUNING_STATUS0..VENDOR_TUNING_STATUS0 + 4).contains(&o) => 0xff,
                o if (o as usize) < self.regs.len() => self.regs[o as usize],
                _ => 0,
            };
            v |= (b as u32) << (8 * i);
        }
        v
    }

    pub fn interrupt_line(&self) -> bool {
        let en = self.r16(NORMAL_INT_SIGNAL_EN);
        let err_en = self.r16(NORMAL_INT_SIGNAL_EN + 2);
        self.norm_int & en != 0 || self.err_int & err_en != 0
    }

    /// Sized access entry points used by the bus (SDHCI has byte/word registers).
    pub fn read_sized(&mut self, off: u32, size: usize, ctx: &mut Ctx) -> u32 {
        self.read_bytes(off, size, ctx)
    }

    pub fn write_sized(&mut self, off: u32, size: usize, val: u32, ctx: &mut Ctx) {
        let b = val.to_le_bytes();
        self.write_bytes(off, &b[..size], ctx);
    }
}

impl Mmio for Sdmmc {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        self.read_bytes(off, 4, ctx)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        self.write_bytes(off, &val.to_le_bytes(), ctx);
    }

    fn peek(&self, off: u32) -> u32 {
        if (off as usize) + 4 <= self.regs.len() {
            self.r32(off)
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::Bus;
    use crate::soc::map::SDMMC4_BASE;

    const B: u64 = SDMMC4_BASE;

    fn w32(bus: &mut Bus, off: u32, v: u32) {
        bus.write(B + off as u64, 4, v as u64, 4);
    }
    fn w16(bus: &mut Bus, off: u32, v: u16) {
        bus.write(B + off as u64, 2, v as u64, 4);
    }
    fn r32(bus: &mut Bus, off: u32) -> u32 {
        bus.read(B + off as u64, 4, 4) as u32
    }

    /// Issue a command the way the Tegra drivers do: argument, then a
    /// combined 32-bit TRANSFER_MODE | COMMAND << 16 write.
    fn cmd(bus: &mut Bus, idx: u32, arg: u32, flags: u32, tm: u32) -> u32 {
        w32(bus, 0x30, 0xffff_ffff); // clear all interrupts
        w32(bus, ARGUMENT, arg);
        w32(bus, TRANSFER_MODE, tm | (((idx << 8) | flags) << 16));
        let st = r32(bus, 0x30);
        assert_eq!(st & 1, 1, "CMD{} did not complete (status {:#x})", idx, st);
        r32(bus, RESPONSE)
    }

    fn setup() -> Bus {
        let mut bus = Bus::new(false, 16 << 20);
        let boot0: Vec<u8> = (0..4 << 20).map(|i| (i / 512) as u8 ^ (i as u8)).collect();
        let user: Vec<u8> = vec![0x5a; 1 << 20];
        bus.dev.sdmmc[3].attach(Card::new(
            CardKind::Emmc,
            vec![Storage::Memory(user), Storage::Memory(boot0), Storage::Memory(vec![0; 4 << 20])],
        ));
        bus
    }

    fn expected_boot0(lba: usize, len: usize) -> Vec<u8> {
        (lba * 512..lba * 512 + len).map(|i| (i / 512) as u8 ^ (i as u8)).collect()
    }

    #[test]
    fn emmc_init_and_transfers() {
        let mut bus = setup();
        w16(&mut bus, CLOCK_CONTROL, 1);
        assert_eq!(r32(&mut bus, CLOCK_CONTROL) & 2, 2, "internal clock stable");
        assert_ne!(r32(&mut bus, 0x24) & (1 << 16), 0, "card present");

        cmd(&mut bus, 0, 0, 0, 0);
        let ocr = cmd(&mut bus, 1, 0x40ff_8080, 0x02, 0);
        assert_ne!(ocr & (1 << 31), 0, "power-up done");
        cmd(&mut bus, 2, 0, 0x09, 0);
        cmd(&mut bus, 3, 1 << 16, 0x1a, 0);
        cmd(&mut bus, 7, 1 << 16, 0x1b, 0);
        // EXT_CSD via PIO
        w16(&mut bus, BLOCK_SIZE, 512);
        cmd(&mut bus, 8, 0, 0x3a, TM_READ_FLAG);
        let mut ext = vec![];
        for _ in 0..128 {
            ext.extend_from_slice(&r32(&mut bus, BUFFER_DATA_PORT).to_le_bytes());
        }
        assert_eq!(u32::from_le_bytes(ext[212..216].try_into().unwrap()), 2048, "SEC_COUNT");
        assert_ne!(r32(&mut bus, 0x30) & 2, 0, "transfer complete after PIO");

        // Select BOOT0 and read LBA 3 with SDMA.
        cmd(&mut bus, 6, (3 << 24) | (179 << 16) | (1 << 8), 0x1b, 0);
        w32(&mut bus, SDMA_ADDR, 0x8000_1000);
        cmd(&mut bus, 17, 3, 0x3a, TM_READ_FLAG | TM_DMA_EN as u32);
        let mut buf = vec![0u8; 512];
        bus.read_bytes(0x8000_1000, &mut buf);
        assert_eq!(buf, expected_boot0(3, 512));

        // Two blocks with ADMA2 (32-bit descriptors), split over two buffers.
        let desc: Vec<u8> = [
            (0x0021u16, 512u16, 0x8000_2000u32), // valid, tran
            (0x0023, 512, 0x8000_3000),          // valid, end, tran
        ]
        .iter()
        .flat_map(|&(attr, len, addr)| {
            let mut d = attr.to_le_bytes().to_vec();
            d.extend_from_slice(&len.to_le_bytes());
            d.extend_from_slice(&addr.to_le_bytes());
            d
        })
        .collect();
        bus.load(0x8000_0800, &desc);
        bus.write(B + HOST_CONTROL as u64, 1, 2 << 3, 4); // ADMA2 32-bit
        w32(&mut bus, ADMA_ADDR, 0x8000_0800);
        w16(&mut bus, BLOCK_COUNT, 2);
        cmd(&mut bus, 18, 10, 0x3a, TM_READ_FLAG | (TM_DMA_EN | TM_BLK_CNT_EN | TM_MULTI) as u32);
        bus.read_bytes(0x8000_2000, &mut buf);
        assert_eq!(buf, expected_boot0(10, 512));
        bus.read_bytes(0x8000_3000, &mut buf);
        assert_eq!(buf, expected_boot0(11, 512));

        // PIO write to BOOT0 LBA 7, then read it back by DMA.
        bus.write(B + HOST_CONTROL as u64, 1, 0, 4);
        cmd(&mut bus, 24, 7, 0x3a, 0);
        for k in 0..128u32 {
            w32(&mut bus, BUFFER_DATA_PORT, 0xa5a5_0000 | k);
        }
        w32(&mut bus, SDMA_ADDR, 0x8000_4000);
        cmd(&mut bus, 17, 7, 0x3a, TM_READ_FLAG | TM_DMA_EN as u32);
        bus.read_bytes(0x8000_4000, &mut buf);
        assert_eq!(u32::from_le_bytes(buf[4..8].try_into().unwrap()), 0xa5a5_0001);

        // SDHCI v4 mode: SDMA takes its address from the ADMA address register.
        w16(&mut bus, HOST_CONTROL2, 1 << 12);
        w32(&mut bus, ADMA_ADDR, 0x8000_5000);
        cmd(&mut bus, 17, 3, 0x3a, TM_READ_FLAG | TM_DMA_EN as u32);
        bus.read_bytes(0x8000_5000, &mut buf);
        assert_eq!(buf, expected_boot0(3, 512));
        assert_eq!(r32(&mut bus, ADMA_ADDR), 0x8000_5200, "address advances past the transfer");
        w16(&mut bus, HOST_CONTROL2, 0);

        // Unknown command reports a timeout error.
        w32(&mut bus, 0x30, 0xffff_ffff);
        w32(&mut bus, TRANSFER_MODE, (60 << 8 | 0x1a) << 16);
        assert_ne!(r32(&mut bus, 0x30) & ((ERR_CMD_TIMEOUT as u32) << 16), 0);
    }

    const TM_READ_FLAG: u32 = 1 << 4;

    #[test]
    fn sd_csd_reports_capacity() {
        let card = Card::new(CardKind::Sd, vec![Storage::Memory(vec![0; 1 << 30])]);
        let r = card.csd();
        // Reassemble CSD[127:8] from the response words.
        let v = (r[0] as u128) | ((r[1] as u128) << 32) | ((r[2] as u128) << 64) | ((r[3] as u128) << 96);
        let csd = v << 8;
        assert_eq!(csd >> 126, 1);
        let c_size = ((csd >> 48) & 0x3f_ffff) as u64;
        assert_eq!((c_size + 1) * 512 * 1024, 1 << 30);
        assert_eq!((csd >> 80) & 0xf, 9);
    }
}

#[cfg(test)]
mod storage_tests {
    use super::*;

    #[test]
    fn read_only_image_keeps_guest_writes_in_memory() {
        let path = std::env::temp_dir().join(format!("sl-ro-{}.img", std::process::id()));
        std::fs::write(&path, vec![0x11u8; 3 * SPARSE_CHUNK]).unwrap();
        let mut s = Storage::open(&path, false).unwrap();
        s.write_at(SPARSE_CHUNK as u64 - 2, &[1, 2, 3, 4]);
        let mut b = [0u8; 6];
        s.read_at(SPARSE_CHUNK as u64 - 3, &mut b);
        assert_eq!(b, [0x11, 1, 2, 3, 4, 0x11]);
        assert!(std::fs::read(&path).unwrap().iter().all(|&x| x == 0x11), "file must stay untouched");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn split_image_reads_and_writes_across_parts() {
        let dir = std::env::temp_dir().join(format!("sl-split-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let parts: Vec<_> = (0..3).map(|i| dir.join(format!("disk.bin.{:02}", i))).collect();
        for (i, p) in parts.iter().enumerate() {
            std::fs::write(p, vec![i as u8; 10]).unwrap();
        }
        let mut s = Storage::open_parts(&parts, true).unwrap();
        assert_eq!(s.len(), 30);
        let mut b = [0u8; 14];
        s.read_at(8, &mut b);
        assert_eq!(b, [0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2]);
        s.write_at(9, &[7; 12]);
        drop(s);
        assert_eq!(std::fs::read(&parts[0]).unwrap()[9], 7);
        assert_eq!(std::fs::read(&parts[1]).unwrap(), vec![7; 10]);
        assert_eq!(std::fs::read(&parts[2]).unwrap()[..2], [7, 2]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn journal_keeps_guest_writes_across_runs() {
        let dir = std::env::temp_dir().join(format!("sl_journal_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("saved_writes.bin");
        let base = || {
            let mut s = Storage::sparse(1 << 20);
            s.write_at(0, b"generated");
            s
        };
        // Run 1: the guest writes two sectors; they are saved.
        let mut card = Card::new(CardKind::Emmc, vec![base()]);
        card.journal = Some(Journal::open(path.clone(), &mut card.parts[0]));
        card.write(0, 512 * 3 + 10, &[0xab; 600]);
        card.save_journal();
        // Run 2: same generated image, the writes come back.
        let mut part = base();
        let j = Journal::open(path.clone(), &mut part);
        assert_eq!(j.sectors.len(), 2);
        let mut b = [0u8; 4];
        part.read_at(512 * 3 + 10, &mut b);
        assert_eq!(b, [0xab; 4]);
        // A different generated image (other firmware): not applied.
        let mut other = Storage::sparse(1 << 20);
        other.write_at(0, b"different");
        let j = Journal::open(path, &mut other);
        assert!(j.sectors.is_empty());
        other.read_at(512 * 3 + 10, &mut b);
        assert_eq!(b, [0; 4]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A raw dump file (read-only, writes in memory) with a journal: the
    /// writes come back on the next run and the dump itself is untouched.
    #[test]
    fn boot_partition_writes_are_saved_too() {
        let dir = std::env::temp_dir().join(format!("sl_bootjournal_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("BOOT0.saved_writes.bin");
        let mk = || Card::new(CardKind::Emmc, vec![Storage::Memory(vec![0; 1 << 20]), Storage::Memory(vec![0; 64 << 10]), Storage::Memory(vec![0; 64 << 10])]);
        let mut card = mk();
        card.boot_journals[0] = Some(Journal::open(path.clone(), &mut card.parts[1]));
        card.write(1, 0x1200, &[0xab; 16]);
        card.save_journal();
        let mut again = mk();
        again.boot_journals[0] = Some(Journal::open(path.clone(), &mut again.parts[1]));
        let mut b = [0u8; 16];
        again.parts[1].read_at(0x1200, &mut b);
        assert_eq!(b, [0xab; 16]);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn journal_over_a_read_only_dump_file() {
        let dir = std::env::temp_dir().join(format!("sl_rawjournal_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let img = dir.join("rawnand.bin");
        let mut data = vec![0u8; 4 << 20];
        data[..8].copy_from_slice(b"EFI PART");
        std::fs::write(&img, &data).unwrap();
        let path = dir.join("rawnand.bin.saved_writes.bin");
        let mut card = Card::new(CardKind::Emmc, vec![Storage::open(&img, false).unwrap()]);
        card.journal = Some(Journal::open(path.clone(), &mut card.parts[0]));
        card.write(0, 512 * 2000, &[0xcd; 1024]);
        card.save_journal();
        assert_eq!(std::fs::read(&img).unwrap(), data, "the dump stays as it was");
        let mut part = Storage::open(&img, false).unwrap();
        let j = Journal::open(path.clone(), &mut part);
        assert_eq!(j.sectors.len(), 2);
        let mut b = [0u8; 4];
        part.read_at(512 * 2001 + 100, &mut b);
        assert_eq!(b, [0xcd; 4]);
        // Another dump of the same size (other GPT): not applied.
        data[100] = 1;
        let other_img = dir.join("other.bin");
        std::fs::write(&other_img, &data).unwrap();
        let mut other = Storage::open(&other_img, false).unwrap();
        assert!(Journal::open(path, &mut other).sectors.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

}
