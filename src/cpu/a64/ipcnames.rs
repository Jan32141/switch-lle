//! Names for IPC sessions in the SVC trace: a session handle gets the name
//! of the service sm handed it out for (GetService), and sessions returned
//! by a command get "<service>#<command>". The trace then shows each IPC
//! request as `[service#command]`.

use std::collections::HashMap;
use std::sync::Mutex;

/// (address space, handle) -> session name.
static NAMES: Mutex<Option<HashMap<(u64, u32), String>>> = Mutex::new(None);
/// (address space, core) -> name for the handles the pending reply carries.
static PENDING: Mutex<Option<HashMap<(u64, usize), String>>> = Mutex::new(None);

fn words(tls: &[u8]) -> Vec<u32> {
    tls.chunks_exact(4).map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]])).collect()
}

/// The CMIF command of a request in `w` (after the "SFCI" magic and version).
fn cmif_command(w: &[u32]) -> Option<u32> {
    let i = w.iter().position(|&v| v == 0x4943_4653)?;
    w.get(i + 2).copied()
}

/// An IPC request on `handle`: returns the annotation for the trace and
/// remembers what the reply's handles should be called.
pub fn request(asid: u64, core: usize, handle: u32, tls: &[u8]) -> String {
    let w = words(tls);
    let mut names = NAMES.lock().unwrap_or_else(|e| e.into_inner());
    let names = names.get_or_insert_with(HashMap::new);
    let mut pending = PENDING.lock().unwrap_or_else(|e| e.into_inner());
    let pending = pending.get_or_insert_with(HashMap::new);
    // sm's GetService (TIPC command 1): the name is in the request.
    if w.first() == Some(&0x11) && tls.len() >= 16 {
        let name: Vec<u8> = tls[8..16].iter().take_while(|&&c| c != 0).copied().collect();
        let name = String::from_utf8_lossy(&name).into_owned();
        pending.insert((asid, core), name.clone());
        return format!(" [sm:GetService {}]", name);
    }
    let session = names.get(&(asid, handle)).cloned();
    let cmd = cmif_command(&w);
    if let Some(s) = &session {
        pending.insert((asid, core), format!("{}#{}", s, cmd.map_or("?".into(), |c| c.to_string())));
    }
    // The first argument words after the command.
    let args = w
        .iter()
        .position(|&v| v == 0x4943_4653)
        .map(|i| w.iter().skip(i + 4).take(4).map(|a| format!("{:x}", a)).collect::<Vec<_>>().join(","))
        .unwrap_or_default();
    match (session, cmd) {
        (Some(s), Some(c)) => format!(" [{}#{} {}]", s, c, args),
        (Some(s), None) if w.first().map(|v| v & 0xffff) == Some(2) => format!(" [{} close]", s),
        (Some(s), None) => format!(" [{}]", s),
        (None, Some(c)) => format!(" [#{}]", c),
        (None, None) => String::new(),
    }
}

/// The reply to the request made on `core`: names the handles it moves.
pub fn reply(asid: u64, core: usize, tls: &[u8]) {
    let w = words(tls);
    let mut pending = PENDING.lock().unwrap_or_else(|e| e.into_inner());
    let Some(name) = pending.get_or_insert_with(HashMap::new).remove(&(asid, core)) else { return };
    // Header word 1 bit 31: a handle descriptor follows ([0] pid,
    // [4:1] copy handles, [8:5] move handles).
    if w.len() < 4 || w[1] >> 31 == 0 {
        return;
    }
    let desc = w[2];
    let first = 3 + if desc & 1 != 0 { 2 } else { 0 };
    let count = ((desc >> 1) & 0xf) + ((desc >> 5) & 0xf);
    let mut names = NAMES.lock().unwrap_or_else(|e| e.into_inner());
    let names = names.get_or_insert_with(HashMap::new);
    for i in 0..count as usize {
        if let Some(&h) = w.get(first + i) {
            names.insert((asid, h), name.clone());
        }
    }
}

/// The name of handle `h` in address space `asid`, if known.
pub fn name_of(asid: u64, h: u32) -> Option<String> {
    NAMES.lock().unwrap_or_else(|e| e.into_inner()).as_ref()?.get(&(asid, h)).cloned()
}

/// (address space, core) -> out buffers of a pending nvdrv ioctl.
static NV_OUT: Mutex<Option<HashMap<(u64, usize), Vec<(u64, u64)>>>> = Mutex::new(None);

/// The buffers of a HIPC request: (in buffers, out buffers) as
/// (address, size), from the X/A (in) and B/C (out) descriptors.
fn buffers(w: &[u32]) -> (Vec<(u64, u64)>, Vec<(u64, u64)>) {
    let (mut ins, mut outs) = (Vec::new(), Vec::new());
    if w.len() < 2 {
        return (ins, outs);
    }
    let (nx, na, nb) = ((w[0] >> 16) & 0xf, (w[0] >> 20) & 0xf, (w[0] >> 24) & 0xf);
    let mut i = 2;
    if w[1] >> 31 != 0 {
        let d = w.get(2).copied().unwrap_or(0);
        i += 1 + (d & 1) as usize * 2 + ((d >> 1) & 0xf) as usize + ((d >> 5) & 0xf) as usize;
    }
    for _ in 0..nx {
        let (Some(&a), Some(&b)) = (w.get(i), w.get(i + 1)) else { break };
        let addr = b as u64 | (((a >> 12) & 0xf) as u64) << 32 | (((a >> 6) & 7) as u64) << 36;
        ins.push((addr, (a >> 16) as u64));
        i += 2;
    }
    for k in 0..(na + nb) {
        let (Some(&s), Some(&l), Some(&h)) = (w.get(i), w.get(i + 1), w.get(i + 2)) else { break };
        let addr = l as u64 | (((h >> 28) & 0xf) as u64) << 32 | (((h >> 2) & 7) as u64) << 36;
        let size = s as u64 | (((h >> 24) & 0xf) as u64) << 32;
        if k < na { ins.push((addr, size)) } else { outs.push((addr, size)) }
        i += 3;
    }
    // C descriptors sit after the raw data.
    let c = (w[1] >> 10) & 0xf;
    let raw_end = i + (w[1] & 0x3ff) as usize;
    let nc = match c { 0 | 1 => 0, 2 => 1, n => n as usize - 2 };
    for k in 0..nc {
        let (Some(&l), Some(&h)) = (w.get(raw_end + 2 * k), w.get(raw_end + 2 * k + 1)) else { break };
        outs.push((l as u64 | ((h & 0xffff) as u64) << 32, (h >> 16) as u64));
    }
    (ins, outs)
}

/// An nvdrv Ioctl request (commands 1, 11, 12) on `handle`: the in
/// buffers to dump now; the out buffers are kept for the reply.
pub fn nvdrv_ioctl(asid: u64, core: usize, handle: u32, tls: &[u8]) -> Vec<(u64, u64)> {
    let w = words(tls);
    let name = name_of(asid, handle).unwrap_or_default();
    let cmd = cmif_command(&w);
    let is_nv = name.starts_with("nvdrv") && matches!(cmd, Some(1 | 11 | 12));
    // vi's binder relay (IHOSBinderDriver): TransactParcel / TransactParcelAuto.
    let is_binder = name.starts_with("vi:") && name.ends_with("#100") && matches!(cmd, Some(0 | 3));
    // nifm's IGeneralService: EnumerateNetworkProfiles / GetNetworkProfile
    // and GetCurrentNetworkProfile (network profiles the system knows).
    let is_nifm = name.starts_with("nifm") && matches!(cmd, Some(5 | 7 | 8));
    if !is_nv && !is_binder && !is_nifm {
        return Vec::new();
    }
    let (ins, outs) = buffers(&w);
    let outs = outs.into_iter().filter(|b| b.1 != 0).collect();
    NV_OUT.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(HashMap::new).insert((asid, core), outs);
    ins.into_iter().filter(|b| b.1 != 0).collect()
}

/// The out buffers of the nvdrv ioctl pending on `core`.
pub fn nvdrv_reply(asid: u64, core: usize) -> Vec<(u64, u64)> {
    NV_OUT.lock().unwrap_or_else(|e| e.into_inner()).as_mut().and_then(|m| m.remove(&(asid, core))).unwrap_or_default()
}

/// Hex words of an ioctl buffer for the trace.
pub fn hex_words(b: &[u8]) -> String {
    b.chunks(4).map(|w| {
        let mut a = [0u8; 4];
        a[..w.len()].copy_from_slice(w);
        format!("{:x}", u32::from_le_bytes(a))
    }).collect::<Vec<_>>().join(" ")
}

/// The in buffers of a request to a `fatal:u` session (the CPU context of
/// ThrowFatalWithCpuContext), to dump with the trace.
pub fn fatal_context(asid: u64, handle: u32, tls: &[u8]) -> Vec<(u64, u64)> {
    if !name_of(asid, handle).is_some_and(|n| n.starts_with("fatal:u") || n.starts_with("erpt:c")) {
        return Vec::new();
    }
    buffers(&words(tls)).0.into_iter().filter(|b| b.1 != 0).collect()
}
