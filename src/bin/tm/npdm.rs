//! Reading a program's NPDM out of an NSP on the PC: whether its kernel
//! capabilities allow a debugger to attach (DebugFlags), which decides
//! whether dmnt can launch it through tma (the kernel refuses an attach to
//! a program without "allow debug" unless the debugger may force it).

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use switch_lle::nca::{Keys, Nca};

/// The NCAs of an NSP (a PFS0): (name, offset, size).
fn nsp_entries(f: &mut File) -> Result<Vec<(String, u64, u64)>, String> {
    let io = |e: std::io::Error| e.to_string();
    let mut hdr = [0u8; 16];
    f.read_exact(&mut hdr).map_err(io)?;
    if &hdr[0..4] != b"PFS0" {
        return Err("not an NSP (no PFS0 header)".into());
    }
    let count = u32::from_le_bytes(hdr[4..8].try_into().unwrap()) as usize;
    let strings = u32::from_le_bytes(hdr[8..12].try_into().unwrap()) as usize;
    let mut meta = vec![0u8; 24 * count + strings];
    f.read_exact(&mut meta).map_err(io)?;
    let data_start = 16 + meta.len() as u64;
    let mut out = Vec::new();
    for i in 0..count {
        let e = &meta[24 * i..24 * (i + 1)];
        let off = u64::from_le_bytes(e[0..8].try_into().unwrap());
        let size = u64::from_le_bytes(e[8..16].try_into().unwrap());
        let name_off = 24 * count + u32::from_le_bytes(e[16..20].try_into().unwrap()) as usize;
        let name: Vec<u8> = meta[name_off..].iter().take_while(|&&b| b != 0).copied().collect();
        out.push((String::from_utf8_lossy(&name).into_owned(), data_start + off, size));
    }
    Ok(out)
}

/// The DebugFlags kernel capability in a list of capability words:
/// (allow debug, force debug).
fn debug_flags(caps: &[u8]) -> Option<(bool, bool)> {
    caps.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).find(|&v| v & 0x1ffff == 0xffff).map(|v| (v >> 17 & 1 != 0, v >> 18 & 1 != 0))
}

/// Describe an NPDM's debug permissions.
pub fn describe_npdm(npdm: &[u8]) -> Result<String, String> {
    if npdm.len() < 0x80 || &npdm[0..4] != b"META" {
        return Err("main.npdm has no META header".into());
    }
    let u32_at = |o: usize| u32::from_le_bytes(npdm[o..o + 4].try_into().unwrap()) as usize;
    let name: String = npdm[0x20..0x30].iter().take_while(|&&b| b != 0).map(|&b| b as char).collect();
    let (aci, aci_size, acid, acid_size) = (u32_at(0x70), u32_at(0x74), u32_at(0x78), u32_at(0x7c));
    let mut out = format!("NPDM name {:?}\n", name);
    let show = |what: &str, caps: Option<&[u8]>| match caps.and_then(debug_flags) {
        Some((allow, force)) => format!("  {}: allow debug {}, force debug {}\n", what, allow, force),
        None => format!("  {}: no DebugFlags capability (no debugging allowed)\n", what),
    };
    if aci + 0x40 <= npdm.len() && aci_size >= 0x40 && &npdm[aci..aci + 4] == b"ACI0" {
        let pid = u64::from_le_bytes(npdm[aci + 0x10..aci + 0x18].try_into().unwrap());
        let (ko, ks) = (u32_at(aci + 0x30), u32_at(aci + 0x34));
        out += &format!("  program id {:016x}\n", pid);
        out += &show("ACI0 (what the program asks for)", npdm.get(aci + ko..aci + ko + ks));
    }
    if acid + 0x240 <= npdm.len() && acid_size >= 0x240 && &npdm[acid + 0x200..acid + 0x204] == b"ACID" {
        let flags = u32_at(acid + 0x20c);
        let (ko, ks) = (u32_at(acid + 0x218), u32_at(acid + 0x21c));
        out += &format!("  ACID flags {:#x} (bit 0: production signed)\n", flags);
        out += &show("ACID (what it is allowed)", npdm.get(acid + ko..acid + ko + ks));
    }
    Ok(out)
}

/// Open the NSP at `path` with the key file at `keys_path` and describe the
/// debug permissions of every program NCA's main.npdm.
/// With `out`, also save every ExeFS file of the program NCAs into that
/// folder (main, main.npdm, ...), for looking at locally.
pub fn run_with(path: &str, keys_path: &str, out: Option<&str>) -> Result<(), String> {
    let text = std::fs::read_to_string(keys_path).map_err(|e| format!("{}: {}", keys_path, e))?;
    let map = switch_lle::loader::parse_key_file(&text);
    let mut keys = Keys::new(&map, None);
    let mut f = File::open(path).map_err(|e| format!("{}: {}", path, e))?;
    let entries = nsp_entries(&mut f)?;
    let mut found = false;
    for (name, off, size) in entries {
        if !name.ends_with(".nca") {
            continue;
        }
        // Only the header first: program NCAs are content type 0.
        let mut head = vec![0u8; 0xc00.min(size as usize)];
        f.seek(SeekFrom::Start(off)).map_err(|e| e.to_string())?;
        f.read_exact(&mut head).map_err(|e| e.to_string())?;
        let Ok(probe) = Nca::open(head, &keys) else {
            println!("{}: cannot decrypt the header (wrong keys?)", name);
            continue;
        };
        if probe.content_type != 0 {
            continue;
        }
        let mut data = vec![0u8; size as usize];
        f.seek(SeekFrom::Start(off)).map_err(|e| e.to_string())?;
        f.read_exact(&mut data).map_err(|e| e.to_string())?;
        let nca = Nca::open(data, &keys)?;
        println!("{}: program NCA, program id {:016x}", name, nca.program_id);
        match nca.pfs0_files(&mut keys) {
            Ok(files) => {
                if let Some(dir) = out {
                    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {}", dir, e))?;
                    for (n, d) in &files {
                        let p = std::path::Path::new(dir).join(n);
                        std::fs::write(&p, d).map_err(|e| format!("{}: {}", p.display(), e))?;
                        println!("  saved {} ({} bytes)", p.display(), d.len());
                    }
                }
                match files.iter().find(|(n, _)| n == "main.npdm") {
                Some((_, npdm)) => {
                    print!("{}", describe_npdm(npdm)?);
                    found = true;
                }
                None => println!("  no main.npdm in its ExeFS"),
                }
            }
            Err(e) => println!("  cannot read its ExeFS: {}", e),
        }
    }
    if !found {
        return Err("no program NCA with a main.npdm found".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn debug_flags_capability() {
        // Kernel flags (0b111), then DebugFlags with allow debug set.
        let caps: Vec<u8> = [0x0000_0007u32, 0x0002_ffff].iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(super::debug_flags(&caps), Some((true, false)));
        let caps: Vec<u8> = 0x0004_ffffu32.to_le_bytes().to_vec();
        assert_eq!(super::debug_flags(&caps), Some((false, true)));
        assert_eq!(super::debug_flags(&0x0000_0007u32.to_le_bytes()), None);
    }
}
