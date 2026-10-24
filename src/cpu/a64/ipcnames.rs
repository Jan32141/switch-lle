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
