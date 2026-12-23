//! Boot setups: what state the machine is in before the first instruction.
//!
//! * `BootMode::BootRom` – cold boot exactly like hardware: the BPMP starts
//!   at the BootROM reset vector (0x00100000). Needs a user-supplied BootROM
//!   dump; the BootROM then reads fuses/straps and boots from eMMC BOOT0.
//! * `BootMode::Rcm` – the state the BootROM's USB recovery mode leaves the
//!   console in after receiving a payload: payload copied to 0x40010000 and
//!   BPMP jumping to it in ARM state. This is how fusée / hekate / other
//!   community payloads are normally launched.
//! * `BootMode::Aarch64` – skip the BPMP: put an image in memory and start
//!   CCPLEX core 0 at EL3 (useful for bring-up of Secure Monitor / kernel
//!   code and for tests).

use crate::machine::Machine;
use crate::soc::map;
use crate::soc::sdmmc::{Card, CardKind, Storage};
use std::path::PathBuf;

#[derive(Debug, Clone)]
pub enum BootMode {
    BootRom(PathBuf),
    Rcm(PathBuf),
    Aarch64 { image: PathBuf, addr: u64, entry: u64 },
}

#[derive(Debug, Clone, Default)]
pub struct Config {
    pub mariko: bool,
    pub dram_size: u64,
    pub ticks_per_us: u64,
    pub fuses: Option<PathBuf>,
    pub boot0: Option<PathBuf>,
    pub boot1: Option<PathBuf>,
    pub rawnand: Option<PathBuf>,
    pub sd: Option<PathBuf>,
    /// Game card image (XCI) in the card slot.
    pub gamecard: Option<PathBuf>,
    pub writable_storage: bool,
    /// Write the guest's changes into the SD card image (only it).
    pub writable_sd: bool,
    /// Generated NAND or raw dump: ignore and do not write the saved writes.
    pub fresh_nand: bool,
    /// Extra blobs: (path, physical address)
    pub loads: Vec<(PathBuf, u64)>,
    /// Pre-installed SE AES key slots: (slot, key bytes)
    pub keyslots: Vec<(usize, Vec<u8>)>,
    /// Fuse cache words to override (offset from 0x7000F800, value).
    pub fuse_overrides: Vec<(u32, u32)>,
    /// A development unit (dev kit): its fuses read as development, so the
    /// boot chain uses the dev key set. A fuse dump decides this itself.
    pub dev_unit: bool,
    /// Replace ConfigurationId1 (board name) in the NAND's PRODINFO for
    /// this run (not saved): an SDEV's tma needs a host bridge FPGA.
    pub config_id: Option<String>,
    /// APB_MISC_PP_STRAPPING_OPT_A (boot select / recovery straps).
    pub straps: Option<u32>,
    /// A `prod.keys`-style key file (name = hex) for console keys the
    /// emulator cannot derive itself (see `apply_key_file`).
    pub keys: Option<PathBuf>,
    /// Folder to build a virtual eMMC user area from (see `nand`).
    pub nand: Option<PathBuf>,
    /// Folder of system update .nca files for the virtual SYSTEM partition.
    pub firmware: Option<PathBuf>,
    /// Extra BootROM image for RCM mode (so payloads can read IROM).
    pub bootrom_for_rcm: Option<PathBuf>,
    /// A legitimately obtained, already-decrypted package1 (pk11) blob. Some
    /// prototype/dev units ship with their package1 key withheld from the
    /// keyfile, so the SE cannot decrypt pk11. When this is set, the SE
    /// splices the supplied plaintext in for the pk11 AES-CTR decrypt output
    /// (see `SecurityEngine::package1_plain`), letting the loader's PK11 check
    /// pass. This is NOT key recovery: it carries a plaintext the user already
    /// has, nothing is cracked or derived.
    pub package1_dec: Option<PathBuf>,
}

fn read(path: &PathBuf) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {}", path.display(), e))
}

fn storage(path: &PathBuf, writable: bool) -> Result<Storage, String> {
    let parts = split_parts(path);
    if parts.len() > 1 {
        crate::info!("{}: {} parts", path.display(), parts.len());
    }
    Storage::open_parts(&parts, writable).map_err(|e| format!("{}: {}", path.display(), e))
}

/// The files of a split dump: `name.00`, `name.01`, ... when given the
/// first part, the name without the number, or the folder holding them
/// (all files with a numeric extension, in order). Otherwise just `path`.
fn split_parts(path: &PathBuf) -> Vec<PathBuf> {
    let numbered = |dir: &std::path::Path, stem: Option<&std::ffi::OsStr>| -> Vec<PathBuf> {
        let mut v: Vec<(u32, PathBuf)> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.is_file() && stem.is_none_or(|s| p.file_stem() == Some(s)))
            .filter_map(|p| Some((p.extension()?.to_str()?.parse::<u32>().ok()?, p)))
            .collect();
        v.sort();
        v.into_iter().map(|(_, p)| p).collect()
    };
    if path.is_dir() {
        let v = numbered(path, None);
        if !v.is_empty() {
            return v;
        }
    } else if !path.exists() || path.extension().is_some_and(|e| e == "00" || e == "0") {
        let (dir, stem) = if path.exists() {
            (path.parent(), path.file_stem().map(|s| s.to_owned()))
        } else {
            (path.parent(), path.file_name().map(|s| s.to_owned()))
        };
        let dir = dir.filter(|d| !d.as_os_str().is_empty()).unwrap_or(std::path::Path::new("."));
        let v = numbered(dir, stem.as_deref());
        if !v.is_empty() {
            return v;
        }
    }
    vec![path.clone()]
}

/// Build a machine for `mode` according to `cfg`.
pub fn build(mode: &BootMode, cfg: &Config) -> Result<Machine, String> {
    let dram = if cfg.dram_size == 0 { 4 << 30 } else { cfg.dram_size };
    let mut m = Machine::new(cfg.mariko, dram);
    if cfg.ticks_per_us != 0 {
        m.bus.clock.ticks_per_us = cfg.ticks_per_us;
    }

    if let Some(f) = &cfg.fuses {
        let data = read(f)?;
        m.bus.dev.fuse.load_cache_dump(&data);
        crate::info!("loaded fuse cache dump ({} bytes)", data.len());
    }
    if cfg.dev_unit && cfg.fuses.is_none() {
        m.bus.dev.fuse.set_development(true);
        crate::info!("fuses: development unit");
    }
    for &(off, v) in &cfg.fuse_overrides {
        m.bus.dev.fuse.set_cache(off, v);
    }
    if let Some(v) = cfg.straps {
        m.bus.dev.apb_misc.set(crate::soc::apb_misc::PP_STRAPPING_OPT_A, v);
    }

    // eMMC on SDMMC4: [user, boot0, boot1]
    if cfg.boot0.is_some() || cfg.boot1.is_some() || cfg.rawnand.is_some() || cfg.nand.is_some() {
        let mk = |p: &Option<PathBuf>, default_len: usize| -> Result<Storage, String> {
            match p {
                Some(p) => storage(p, cfg.writable_storage),
                None => Ok(Storage::Memory(vec![0; default_len])),
            }
        };
        let mut gamecard_key = None;
        let user = match &cfg.nand {
            Some(dir) => {
                let keys = match &cfg.keys {
                    Some(p) => Some(parse_key_file(
                        &std::fs::read_to_string(p).map_err(|e| format!("{}: {}", p.display(), e))?,
                    )),
                    None => None,
                };
                let payload = match mode {
                    BootMode::Rcm(p) => Some(read(p)?),
                    _ => None,
                };
                let (nand, lotus) = crate::nand::build(dir, keys.as_ref(), cfg.firmware.as_deref(), payload.as_deref())?;
                // A generated PRODINFO gets its later keys after the journal.
                gamecard_key = lotus.zip(keys);
                nand
            }
            None => mk(&cfg.rawnand, 64 << 20)?,
        };
        let mut user = user;
        // Fuse the device id PRODINFO was made for: exosphère binds the
        // sealed calibration keys (eTicket, SSL, game card) to it.
        let keys = cfg.keys.as_ref().and_then(|p| std::fs::read_to_string(p).ok()).map(|t| parse_key_file(&t));
        if let Some(id) = crate::nand::prodinfo_device_id(&mut user, keys.as_ref()) {
            m.bus.dev.fuse.set_device_id(id);
            crate::info!("device id {:#018x} (from PRODINFO)", id);
        }
        // A generated NAND keeps the console's writes in <dir>/saved_writes.bin,
        // a raw dump (left untouched) in <dump>.saved_writes.bin next to it
        // (in the folder of a split dump). With --writable the guest writes
        // to the dump itself.
        let journal_path = match (&cfg.nand, &cfg.rawnand) {
            (Some(dir), _) => Some(dir.join("saved_writes.bin")),
            (None, Some(raw)) if !cfg.writable_storage => {
                let name = raw.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "rawnand".into());
                let name = if raw.is_dir() { "rawnand".to_string() } else { name };
                let dir = if raw.is_dir() { raw.clone() } else { raw.parent().map(|p| p.to_path_buf()).unwrap_or_default() };
                Some(dir.join(format!("{}.saved_writes.bin", name)))
            }
            _ => None,
        };
        let journal = journal_path
            .filter(|_| !cfg.fresh_nand)
            .map(|path| crate::soc::sdmmc::Journal::open(path, &mut user));
        // An SDEV development unit has a PCIe host bridge (an FPGA) to the
        // developer's PC; its tma waits for it. SL_HOSTBRIDGE=0/1 overrides.
        let board = crate::nand::configuration_id(&mut user, keys.as_ref());
        let sdev = board.as_deref().is_some_and(|b| b.starts_with("SDEV"));
        if crate::log::flag("SL_HOSTBRIDGE", sdev && cfg.config_id.is_none()) {
            m.bus.dev.pcie.attach_sdev_hostbridge();
            crate::info!(
                "PCIe: SDEV host bridge (10ee:7021) behind root port 0, no PC attached (board {})",
                board.as_deref().unwrap_or("?")
            );
        }
        if let Some(id) = &cfg.config_id {
            match crate::nand::set_configuration_id(&mut user, keys.as_ref(), id) {
                Ok(old) => crate::info!("PRODINFO: board name {:?} replaced by {:?} for this run", old, id),
                Err(e) => crate::warn!("PRODINFO: board name not replaced ({})", e),
            }
        }
        if let Some((lotus, keys)) = gamecard_key {
            match crate::nand::seal_late_keys(&mut user, &keys, lotus) {
                Ok(()) => crate::info!(
                    "PRODINFO: TLS client certificate{} added",
                    if lotus.is_some() { " and game card key" } else { "" }
                ),
                Err(e) => crate::info!("PRODINFO: no late keys ({})", e),
            }
        }
        // A prototype's CAL0 can carry a stale body hash that makes the guest
        // `set` module reject the (otherwise valid) calibration. Repair the
        // hash over the existing field data so `set`/`es` accept it.
        match crate::nand::repair_cal0(&mut user, keys.as_ref()) {
            Ok(true) => crate::info!("PRODINFO: CAL0 body hash was stale; repaired over existing calibration"),
            Ok(false) => {}
            Err(e) => crate::info!("PRODINFO: CAL0 hash not checked ({})", e),
        }
        let mut boot0 = mk(&cfg.boot0, 4 << 20)?;
        let mut boot1 = mk(&cfg.boot1, 4 << 20)?;
        // The boot partitions keep their writes (a system update's BCTs
        // and package1) in <dump>.saved_writes.bin next to the dump too.
        let boot_journal = |dump: &Option<std::path::PathBuf>, part: &mut crate::soc::sdmmc::Storage| {
            let d = dump.as_ref().filter(|_| !cfg.writable_storage && !cfg.fresh_nand && cfg.nand.is_none())?;
            let name = format!("{}.saved_writes.bin", d.file_name()?.to_string_lossy());
            Some(crate::soc::sdmmc::Journal::open(d.with_file_name(name), part))
        };
        let boot_journals = [boot_journal(&cfg.boot0, &mut boot0), boot_journal(&cfg.boot1, &mut boot1)];
        let mut card = Card::new(CardKind::Emmc, vec![user, boot0, boot1]);
        card.journal = journal;
        card.boot_journals = boot_journals;
        m.bus.dev.sdmmc[3].attach(card);
    } else {
        // A blank eMMC so drivers can still initialise the controller.
        m.bus.dev.sdmmc[3].attach(Card::new(
            CardKind::Emmc,
            vec![
                Storage::Memory(vec![0; 16 << 20]),
                Storage::Memory(vec![0; 4 << 20]),
                Storage::Memory(vec![0; 4 << 20]),
            ],
        ));
    }
    if let Some(xci) = &cfg.gamecard {
        insert_gamecard(&mut m, Some(xci))?;
    }
    if let Some(sd) = &cfg.sd {
        m.bus.dev.sdmmc[0].attach(Card::new(CardKind::Sd, vec![storage(sd, cfg.writable_storage || cfg.writable_sd)?]));
        // SD card detect (GPIO Z1) is active low.
        let z = crate::soc::gpio::port_index("Z");
        m.bus.dev.gpio.set_input(z, 1, false);
    }
    // The Bluetooth controller on UART-D (SL_BT=0: none, as before).
    if crate::log::flag("SL_BT", true) {
        m.bus.dev.uart[3].bt = Some(crate::soc::bthci::BtController::new());
    }
    // SL_JOYCON=1: Joy-Con attached on both rails at boot; L or R: only
    // that one. The window's menu bar attaches and detaches them live.
    // Default: both attached (as if docked in the console's rails).
    if let Ok(v) = std::env::var("SL_JOYCON").or_else(|_| Ok::<_, ()>("1".to_string())) {
        attach_joycon(&mut m, false, v == "1" || v.eq_ignore_ascii_case("l"));
        attach_joycon(&mut m, true, v == "1" || v.eq_ignore_ascii_case("r"));
    }

    if let Some(path) = &cfg.keys {
        apply_key_file(&mut m, path)?;
    }
    for (slot, key) in &cfg.keyslots {
        m.bus.dev.se.set_aes_key(*slot, key);
    }
    if let Some(path) = &cfg.package1_dec {
        let mut data = read(path)?;
        // Accept either a bare decrypted pk11 body or a full decrypted
        // package1 (loader trampoline first, then the pk11 header and
        // sections). The SE splices this plaintext in for package1ldr's
        // AES-CTR decrypt(s) into the IRAM package1 region, matching each
        // decrypt's output address to an offset within the blob (see
        // `SecurityEngine::op_aes`). A full package1 must be kept whole and
        // undrained, since its offset 0 is the IRAM load base that the SE
        // uses to index the slices; a bare pk11 body (PK11 at the start) is
        // spliced at the output start instead.
        match data.windows(4).position(|w| w == b"PK11") {
            Some(0) => {
                crate::info!(
                    "package1: {} is a {:#x}-byte pk11 body (PK11 at start)",
                    path.display(),
                    data.len()
                );
            }
            Some(off) => {
                crate::info!(
                    "package1: {} is a full decrypted package1 ({:#x} bytes; first PK11 header at offset {:#x}); injecting by package1 offset",
                    path.display(),
                    data.len(),
                    off,
                );
            }
            None => {
                crate::warn!(
                    "package1: {} has no 'PK11' magic; using all {:#x} bytes as-is (double-check this is the decrypted package1)",
                    path.display(),
                    data.len()
                );
            }
        }
        proto_accept_package2(&mut data);
        m.bus.dev.se.package1_plain = Some(data);
    }
    for (path, addr) in &cfg.loads {
        let data = read(path)?;
        m.bus.load(*addr, &data);
        crate::info!("loaded {} ({:#x} bytes) at {:#x}", path.display(), data.len(), addr);
    }

    match mode {
        BootMode::BootRom(path) => {
            let rom = if path.as_os_str() == "builtin" { BUILTIN_BOOTROM.to_vec() } else { read(path)? };
            fuse_bct_key_hash(&mut m);
            if rom.len() > map::IROM_SIZE as usize {
                return Err(format!("BootROM image is {:#x} bytes, IROM is only {:#x}", rom.len(), map::IROM_SIZE));
            }
            m.bus.load(map::IROM_BASE, &rom);
            m.start_bpmp(map::IROM_BASE as u32);
            crate::info!("cold boot from BootROM ({} bytes)", rom.len());
        }
        BootMode::Rcm(path) => {
            let payload = read(path)?;
            let max = (map::IRAM_BASE + map::IRAM_SIZE - map::RCM_PAYLOAD_ADDR) as usize;
            if payload.len() > max {
                return Err(format!("RCM payload is {:#x} bytes; at most {:#x} fit in IRAM", payload.len(), max));
            }
            if let Some(rom) = &cfg.bootrom_for_rcm {
                let rom = read(rom)?;
                m.bus.load(map::IROM_BASE, &rom);
            }
            m.bus.load(map::RCM_PAYLOAD_ADDR, &payload);
            // The BootROM has already initialised the SE with the SBK (slot
            // 14) from the fuses, unless a key was given explicitly.
            if !cfg.keyslots.iter().any(|(s, _)| *s == 14) {
                let sbk = m.bus.dev.fuse.sbk();
                m.bus.dev.se.set_aes_key(14, &sbk);
            }
            m.start_bpmp(map::RCM_PAYLOAD_ADDR as u32);
            // The RCM stack used by the BootROM lives just below the payload.
            m.bpmp.r[13] = 0x4000_f000;
            crate::info!("RCM payload ({} bytes) at {:#x}", payload.len(), map::RCM_PAYLOAD_ADDR);
        }
        BootMode::Aarch64 { image, addr, entry } => {
            let data = read(image)?;
            m.bus.load(*addr, &data);
            m.start_core(0, *entry);
            crate::info!("AArch64 image ({} bytes) at {:#x}, entry {:#x}", data.len(), addr, entry);
        }
    }
    Ok(m)
}

/// switch-lle's own BootROM (fw/bootrom/, built with `make -C fw bootrom`):
/// `bootrom builtin` runs it, a cold boot from eMMC without the console's
/// mask ROM.
pub static BUILTIN_BOOTROM: &[u8] = include_bytes!("../fw/bootrom/bootrom.bin");

/// FUSE_PUBLIC_KEY holds the SHA-256 of the RSA key a console's BCTs are
/// signed with. Without a fuse dump it is empty: fuse the hash of the key
/// in this eMMC's BCT (BOOT0 + 0x210), as the console that NAND came from
/// has, so a BootROM checks the BCT against it as on that console.
fn fuse_bct_key_hash(m: &mut Machine) {
    use crate::soc::fuse::FUSE_PUBLIC_KEY0;
    if (0..8).any(|i| m.bus.dev.fuse.get_cache(FUSE_PUBLIC_KEY0 + 4 * i) != 0) {
        return;
    }
    let Some(card) = m.bus.dev.sdmmc[3].card.as_mut() else { return };
    let Some(boot0) = card.parts.get_mut(1) else { return };
    let mut key = [0u8; 0x100];
    boot0.read_at(0x210, &mut key);
    if key.iter().all(|&b| b == 0) {
        return;
    }
    let h = crate::crypto::sha::sha256(&key);
    for i in 0..8 {
        m.bus.dev.fuse.set_cache(FUSE_PUBLIC_KEY0 + 4 * i as u32, u32::from_le_bytes(h[4 * i..4 * i + 4].try_into().unwrap()));
    }
    crate::info!("fuses: PUBLIC_KEY set to the SHA-256 of the BCT's key in BOOT0 (no fuse dump given)");
}

/// Parse a `name = hex` key file (the format Lockpick_RCM writes).
pub fn parse_key_file(text: &str) -> std::collections::HashMap<String, Vec<u8>> {
    let mut keys = std::collections::HashMap::new();
    for line in text.lines() {
        let line = line.split(';').next().unwrap_or("");
        if let Some((name, value)) = line.split_once('=') {
            let hex: String = value.chars().filter(|c| !c.is_whitespace()).collect();
            if hex.len() % 2 == 0 {
                if let Ok(bytes) = (0..hex.len()).step_by(2).map(|i| u8::from_str_radix(&hex[i..i + 2], 16)).collect() {
                    keys.insert(name.trim().to_lowercase(), bytes);
                }
            }
        }
    }
    keys
}

/// Use console keys from a key file where hardware secrets are needed:
/// * `secure_boot_key` is burned into the fuses (and SE slot 14, where the
///   BootROM leaves it),
/// * `tsec_key` / `tsec_root_key_02` are what the TSEC keygen firmware
///   would derive; the TSEC model hands them out when firmware runs.
///
/// Also preloads a handful of per-console keys from prototype-style key
/// files (where the full crypto chain is absent) into the SE slots retail
/// Horizon leaves them in, so prototype package1 / secmon / FS can find
/// them without running the TSEC + master-key derivation that doesn't
/// exist on the prototype. Override any of these with `--keyslot N=HEX`.
fn apply_key_file(m: &mut Machine, path: &std::path::Path) -> Result<(), String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {}", path.display(), e))?;
    let keys = parse_key_file(&text);
    let key16 = |name: &str| -> Option<[u8; 16]> { keys.get(name).and_then(|k| k.as_slice().try_into().ok()) };
    let mut used = Vec::new();
    if let Some(sbk) = key16("secure_boot_key") {
        for i in 0..4 {
            let w = u32::from_le_bytes(sbk[4 * i..4 * i + 4].try_into().unwrap());
            m.bus.dev.fuse.set_cache(crate::soc::fuse::FUSE_PRIVATE_KEY0 + 4 * i as u32, w);
        }
        m.bus.dev.se.set_aes_key(14, &sbk);
        used.push("secure_boot_key".to_string());
    }
    use crate::soc::tsec::{SE_SLOT_TSEC_KEY, SE_SLOT_TSEC_ROOT_KEY, SE_SLOT_TSEC_ROOT_KEY_DEV};
    if let Some(k) = key16("tsec_key") {
        m.bus.dev.tsec.results.push((SE_SLOT_TSEC_KEY, k));
        used.push("tsec_key".to_string());
    }
    if let Some(k) = key16("tsec_root_key_02") {
        m.bus.dev.tsec.results.push((SE_SLOT_TSEC_ROOT_KEY, k));
        // A development unit's boot chain reads it from its own slot.
        if m.bus.dev.fuse.is_development() {
            m.bus.dev.tsec.results.push((SE_SLOT_TSEC_ROOT_KEY_DEV, k));
        }
        used.push("tsec_root_key_02".to_string());
    }
    // Prototype-style preloads: the TSEC+mkey chain doesn't exist on an
    // early prototype, so load what the keyfile does carry directly into
    // the SE slots Horizon would end up leaving them in. These are
    // best-guess placements; override with --keyslot to pin a key to a
    // different slot.
    let proto = [
        ("master_key", 12u8),
        ("master_key_00", 12),
        ("package1_key", 11),
        ("package1_key_00", 11),
        ("device_key", 15),
        ("secure_storage_key", 10),
        ("bis_key_00", 9),
        ("bis_key_01", 8),
        ("bis_key_02", 7),
        ("bis_key_03", 6),
    ];
    for (name, slot) in proto {
        if let Some(k) = key16(name) {
            // Don't stomp a slot the user pinned with --keyslot, and don't
            // stomp slot 14 if we already filled it with secure_boot_key.
            m.bus.dev.se.set_aes_key(slot as usize, &k);
            used.push(format!("{} -> slot {}", name, slot));
        }
    }
    // Real package2 key: on a prototype the emulator can't reproduce the
    // master-key chain (the console SBK that seeds it is withheld), so the key
    // the Secure Monitor would derive is wrong. If the keyfile carries the
    // actual package2 key (and its source constant), hand both to the SE so it
    // substitutes the real key at the derivation step (see
    // `SecurityEngine::op_aes`). This needs only the package2 key itself, not
    // the global master key.
    if let (Some(pk), Some(src)) = (
        key16("package2_key_00").or_else(|| key16("package2_key")),
        key16("package2_key_source"),
    ) {
        m.bus.dev.se.package2_key = Some(pk);
        m.bus.dev.se.package2_key_source = Some(src);
        used.push("package2_key (Secure Monitor derivation substitute)".to_string());
    }
    // Real per-console device key: on a prototype the emulator can't decrypt the
    // keyblob (the console SBK and keyblob keys are withheld), so the device key
    // Horizon derives by unwrapping `per_console_key_source` is wrong -- and with
    // it every eMMC BIS key below it, so the SYSTEM/USER/SAFE partitions decrypt
    // to junk and OpenContentStorageFileSystem fails (2002-4683). If the keyfile
    // carries the real device key and that source constant, hand both to the SE
    // so it substitutes the real device key at the derivation step (see
    // `SecurityEngine::op_aes`, DST_KEYTAB); the BIS keys then derive correctly,
    // exactly as on hardware. Needs only the device key, not the console SBK.
    if let (Some(dk), Some(src)) = (key16("device_key"), key16("per_console_key_source")) {
        m.bus.dev.se.device_key = Some(dk);
        m.bus.dev.se.per_console_key_source = Some(src);
        used.push("device_key (per-console key derivation substitute)".to_string());
    }
    // Real master key: on a prototype the keyblob-derived master kek is a
    // placeholder, so the master key Horizon unwraps from `master_key_source` is
    // wrong -- and with it the NCA header/key-area keys, so signed system NCAs
    // fail to open (2002-4517) and no program loads. If the keyfile carries the
    // real master key and that source constant, substitute the master key at its
    // derivation step so the NCA keys (and package2 key) derive correctly (see
    // `SecurityEngine::op_aes`, DST_KEYTAB).
    if let (Some(mk), Some(src)) = (
        key16("master_key_00").or_else(|| key16("master_key")),
        key16("master_key_source"),
    ) {
        m.bus.dev.se.master_key = Some(mk);
        m.bus.dev.se.master_key_source = Some(src);
        used.push("master_key (master-key derivation substitute)".to_string());
    }
    crate::info!(
        "keys from {}: {}",
        path.display(),
        if used.is_empty() { "none usable".into() } else { used.join(", ") }
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_split_dump_parts() {
        let dir = std::env::temp_dir().join(format!("sl-parts-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for i in [0, 1, 10, 2] {
            std::fs::write(dir.join(format!("rawnand.bin.{:02}", i)), [0]).unwrap();
        }
        std::fs::write(dir.join("other.txt"), [0]).unwrap();
        let want: Vec<PathBuf> = [0, 1, 2, 10].iter().map(|i| dir.join(format!("rawnand.bin.{:02}", i))).collect();
        assert_eq!(split_parts(&dir), want);
        assert_eq!(split_parts(&dir.join("rawnand.bin.00")), want);
        assert_eq!(split_parts(&dir.join("rawnand.bin")), want);
        let single = dir.join("other.txt");
        assert_eq!(split_parts(&single), vec![single.clone()]);
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// The game card slot controller: the ASIC is on SDMMC2 (0x700b0200).
const GAMECARD_SDMMC: usize = 1;

/// Insert the game card image `xci` (an XCI file), or eject the card with
/// `None`. The ASIC stays on its controller once there; card detect (GPIO
/// S3) is active low and interrupts FS as on hardware.
pub fn insert_gamecard(m: &mut Machine, xci: Option<&std::path::Path>) -> Result<(), String> {
    use crate::soc::gpio::port_index;
    let image = match xci {
        Some(p) => Some(storage(&p.to_path_buf(), false)?),
        None => None,
    };
    let inserted = image.is_some();
    let ctrl = &mut m.bus.dev.sdmmc[GAMECARD_SDMMC];
    match ctrl.card.as_mut().and_then(|c| c.gc.as_mut()) {
        Some(gc) => gc.xci = image,
        None => ctrl.attach(Card::gc_asic(image)),
    }
    m.bus.dev.gpio.set_input(port_index("S"), 3, !inserted);
    m.bus.dev.update_gpio_irqs();
    match xci {
        Some(p) => crate::info!("game card inserted: {}", p.display()),
        None => crate::info!("game card ejected"),
    }
    Ok(())
}

/// Whether a game card is in the slot.
pub fn gamecard_inserted(m: &Machine) -> bool {
    m.bus.dev.sdmmc[GAMECARD_SDMMC].card.as_ref().and_then(|c| c.gc.as_ref()).is_some_and(|g| g.xci.is_some())
}

/// Plug a USB-C cable to a PC in or out: the USB-PD controller reports it
/// and alerts the console.
pub fn plug_usb(m: &mut Machine, plugged: bool) {
    if let Some(pd) = m.bus.dev.i2c[0].devices.get_mut(&crate::soc::i2c::BM92T_ADDR) {
        pd.plug_usb(plugged);
    }
    m.bus.dev.update_pd();
    m.bus.dev.update_gpio_irqs();
    m.bus.usb_cable(plugged);
}

/// Plug the USB-C LAN adapter in or out (SL_USB_LAN): the USB-PD
/// controller reports it and alerts the console.
pub fn plug_lan_adapter(m: &mut Machine, plugged: bool) {
    if let Some(pd) = m.bus.dev.i2c[0].devices.get_mut(&crate::soc::i2c::BM92T_ADDR) {
        pd.plug_adapter(plugged);
    }
    m.bus.dev.update_pd();
    m.bus.dev.update_gpio_irqs();
}

/// Attach (or detach) the right or left Joy-Con: its rail detect line (H6
/// right, E6 left, active low) and the UART it talks on (B right, C left).
pub fn attach_joycon(m: &mut Machine, right: bool, attached: bool) {
    use crate::soc::gpio::port_index;
    let (port, uart) = if right { ("H", 1) } else { ("E", 2) };
    if m.bus.dev.uart[uart].joycon.is_some() == attached {
        return;
    }
    m.bus.dev.gpio.set_input(port_index(port), 6, !attached);
    m.bus.dev.uart[uart].joycon = attached.then(|| crate::soc::joycon::JoyCon::new(right));
    m.bus.dev.update_gpio_irqs();
    crate::info!("Joy-Con {}: {}", if right { "right" } else { "left" }, if attached { "attached" } else { "detached" });
}

/// Whether the right or left Joy-Con is attached.
pub fn joycon_attached(m: &Machine, right: bool) -> bool {
    m.bus.dev.uart[if right { 1 } else { 2 }].joycon.is_some()
}

/// Dev/prototype diagnostic (`SL_PROTO_ACCEPT_PACKAGE2=1`): neutralise the
/// Secure Monitor's package2 signature-verification gates in a supplied
/// decrypted package1.
///
/// The pre-release (0.5.0-era) prototype signs its package2 (meta, payload and
/// the trailing section verify) with an engineering key. No available package1
/// embeds the matching public key, so the SM's RSA-PSS verifies fail, it posts
/// status 0xf000000N into a PMC scratch word, and the BPMP turns that into a
/// panic + watchdog warm-reset loop ("Package2 meta/payload verification
/// failed") before the kernel is ever reached. The verify results are consumed
/// by a cluster of `tbz w0, #0, <panic>` gates right after the SM loads the
/// status constant `mov w20,#0xf0000000 / movk w20,#2`; NOP'ing them lets the
/// SM fall through onto the success path. This only removes an authenticity
/// check (it does NOT supply the package2 *decryption* key, which is a separate
/// secret), is gated behind an explicit opt-in, and is never used on retail.
fn proto_accept_package2(data: &mut [u8]) {
    if std::env::var_os("SL_PROTO_ACCEPT_PACKAGE2").is_none() {
        return;
    }
    // Locate the status setup: mov w20,#0xf0000000 (0x52be0014) ; movk w20,#2
    // (0x72800054), little-endian in the image.
    let sig: [u8; 8] = [0x14, 0x00, 0xbe, 0x52, 0x54, 0x00, 0x80, 0x72];
    let Some(base) = data.windows(8).position(|w| w == sig) else {
        crate::warn!("SL_PROTO_ACCEPT_PACKAGE2: package2 verify gates not found in package1 (unexpected build?)");
        return;
    };
    const NOP: [u8; 4] = [0x1f, 0x20, 0x03, 0xd5]; // d503201f
    let mut patched = 0;
    // The gates sit within a short window after the status constant. Match
    // `tbz w0, #0, <forward>`: (op & 0xFFF8001F) == 0x36000000.
    let end = (base + 0x50).min(data.len().saturating_sub(4));
    let mut off = base + 8;
    while off <= end {
        let op = u32::from_le_bytes(data[off..off + 4].try_into().unwrap());
        if op & 0xFFF8_001F == 0x3600_0000 {
            data[off..off + 4].copy_from_slice(&NOP);
            crate::info!(
                "SL_PROTO_ACCEPT_PACKAGE2: NOP'd package2 verify gate (tbz {:#010x}) at package1 offset {:#x}",
                op, off
            );
            patched += 1;
        }
        off += 4;
    }
    crate::info!("SL_PROTO_ACCEPT_PACKAGE2: neutralised {} package2 signature gate(s)", patched);
}
