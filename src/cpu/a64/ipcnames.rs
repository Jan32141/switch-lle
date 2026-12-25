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
/// SL_IPC_ERR: (address space, thread TLS) -> the request awaiting its
/// reply, to report replies that carry an error result.
static ERR_WATCH: Mutex<Option<HashMap<(u64, u64), String>>> = Mutex::new(None);
/// ERR_WATCH's size, kept beside it so `err_watch_pending` (asked on every
/// return to EL0) can answer "nothing pending" without taking the lock.
static ERR_WATCH_LEN: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Whether failed IPC replies are reported (SL_IPC_ERR=1, with
/// SL_SVC_STATE=1 for process and service names).
pub fn err_watch() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_IPC_ERR", false) || quest_override().is_some() || lm_log() || !setting_overrides().is_empty() || !program_args().is_empty())
}

/// SL_LM_LOG=1: print what programs send to the log service (lm), as a
/// dev kit's Target Manager would show it. SL_SYSLOG=1 turns this on along
/// with SL_DEBUG_OUT and the process names (SL_SVC_STATE).
pub fn lm_log() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_LM_LOG", false) || crate::log::flag("SL_SYSLOG", false))
}

/// SL_DEBUG_OUT=1: print what programs pass to svcOutputDebugString (what a
/// debugger on the PC would show), as `[dbg] process: text`.
pub fn debug_out() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_DEBUG_OUT", false) || crate::log::flag("SL_SYSLOG", false))
}

/// Text of log packets per (address space, thread id) until a packet
/// with the tail flag.
static LM_TEXT: Mutex<Option<HashMap<(u64, u64), String>>> = Mutex::new(None);

/// A log packet sent to lm (ILogger::Log): its text, once complete.
pub fn lm_packet(asid: u64, p: &[u8]) -> Option<String> {
    if p.len() < 24 {
        return None;
    }
    let tid = u64::from_le_bytes(p[8..16].try_into().unwrap());
    let flags = p[16];
    let size = (u32::from_le_bytes(p[20..24].try_into().unwrap()) as usize).min(p.len() - 24);
    let mut text = String::new();
    let mut i = 24;
    let end = 24 + size;
    while i < end {
        let key = p[i];
        i += 1;
        let mut len = 0usize;
        let mut shift = 0;
        while i < end {
            let b = p[i];
            i += 1;
            len |= ((b & 0x7f) as usize) << shift;
            shift += 7;
            if b & 0x80 == 0 {
                break;
            }
        }
        let data = &p[i.min(end)..(i + len).min(end)];
        // 2 = text.
        if key == 2 {
            text.push_str(&String::from_utf8_lossy(data));
        }
        i += len;
    }
    let mut g = LM_TEXT.lock().unwrap_or_else(|e| e.into_inner());
    let m = g.get_or_insert_with(HashMap::new);
    let acc = m.entry((asid, tid)).or_default();
    acc.push_str(&text);
    // Flags: [0] head, [1] tail.
    if flags & 2 != 0 {
        let t = std::mem::take(acc);
        let t = t.trim_end_matches(['\n', '\r', '\0']).to_string();
        return (!t.is_empty()).then_some(t);
    }
    None
}

/// Whether failed requests are logged (SL_IPC_ERR=1; the watch also runs
/// for SL_QUEST_FLAG).
pub fn err_log() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_IPC_ERR", false))
}

/// SL_QUEST_FLAG=0/1: what set:sys GetQuestFlag (the in-store demo mode
/// switch) answers, whatever the settings say. A way back from a demo mode
/// whose menu does not start: boot with 0, switch the mode off in DevMenu.
pub fn quest_override() -> Option<bool> {
    static V: std::sync::OnceLock<Option<bool>> = std::sync::OnceLock::new();
    *V.get_or_init(|| match std::env::var("SL_QUEST_FLAG").as_deref() {
        Ok("0") => Some(false),
        Ok("1") => Some(true),
        _ => None,
    })
}

/// The request the thread at `tls_addr` awaits the reply to, if watched.
pub fn pending_label(asid: u64, tls_addr: u64) -> Option<String> {
    ERR_WATCH.lock().unwrap_or_else(|e| e.into_inner()).as_ref()?.get(&(asid, tls_addr)).cloned()
}

/// SL_SETTING=<name>!<key>=<value>[,...]: what set:sys GetSettingsItemValue
/// answers for these settings, whatever the console has (or lacks).
/// Values: `u8!0x1`, `u16!..`, `u32!..`, `u64!..` (little endian) or
/// `str!text` / plain text (NUL terminated).
///
/// Unless SL_GAME_RECORDING=1, `am.debug!force_disable_continuous_recording`
/// is answered 1 as well: the video encoder is a stub, and grc's recording
/// worker waits for frames that stop coming once an application goes to
/// the background, so closing it from HOME hung (am waits for grc for
/// good). SL_SETTING's own values come first.
pub fn setting_overrides() -> &'static [(String, String, Vec<u8>)] {
    static V: std::sync::OnceLock<Vec<(String, String, Vec<u8>)>> = std::sync::OnceLock::new();
    V.get_or_init(|| {
        let mut v = std::env::var("SL_SETTING").map(|v| parse_setting_overrides(&v)).unwrap_or_default();
        if !crate::log::flag("SL_GAME_RECORDING", false) {
            v.extend(default_setting_overrides());
        }
        v
    })
}

/// SL_PROGRAM_ARGS=<program id hex>=<arguments>[;...]: whenever a process
/// gives the loader arguments for that program (ldr:shel / ldr:dmnt
/// SetProgramArgument), the loader gets these instead. This stands in for
/// a PC tool that launches a program with arguments through tma: dmnt sets
/// them, and when it cannot attach (the program does not allow debugging)
/// it sets them again, empty, before giving up, so a later normal launch
/// would get none. Example: 01000000000020d4=DevKitUpdater --spmariobootpc
pub fn program_args() -> &'static [(u64, String)] {
    static V: std::sync::OnceLock<Vec<(u64, String)>> = std::sync::OnceLock::new();
    V.get_or_init(|| std::env::var("SL_PROGRAM_ARGS").map(|v| parse_program_args(&v)).unwrap_or_default())
}

fn parse_program_args(spec: &str) -> Vec<(u64, String)> {
    spec.split(';')
        .filter_map(|item| {
            let (id, args) = item.trim().split_once('=')?;
            Some((u64::from_str_radix(id.trim().trim_start_matches("0x"), 16).ok()?, args.to_string()))
        })
        .collect()
}

/// The request's A descriptor (word index), program id and replacement
/// arguments: for a SetProgramArgument request (command 0) naming a
/// program in SL_PROGRAM_ARGS. (The text goes on the sender's stack, below
/// its stack pointer: the kernel refuses IPC buffers in thread local
/// storage.)
pub fn program_args_rewrite(label: &str, msg: &[u8]) -> Option<(usize, u64, &'static str)> {
    let head = label.split(' ').next().unwrap_or("");
    if !head.starts_with("ldr:") || !head.ends_with("#0") {
        return None;
    }
    let w = words(msg);
    let i = w.iter().position(|&v| v == 0x4943_4653)?;
    if *w.get(i + 2)? != 0 {
        return None;
    }
    let id = *w.get(i + 4)? as u64 | (*w.get(i + 5)? as u64) << 32;
    let (_, args) = program_args().iter().find(|(p, _)| *p == id)?;
    let (nx, na) = ((w[0] >> 16) & 0xf, (w[0] >> 20) & 0xf);
    if na != 1 || w[1] >> 31 != 0 {
        return None;
    }
    Some((2 + 2 * nx as usize, id, args.as_str()))
}

/// An A descriptor for `size` bytes at `addr`, keeping `old`'s flags.
pub fn a_descriptor(addr: u64, size: u64, old: u32) -> [u32; 3] {
    [size as u32, addr as u32, (old & 3) | ((addr >> 36 & 7) as u32) << 2 | ((size >> 32 & 0xf) as u32) << 24 | ((addr >> 32 & 0xf) as u32) << 28]
}

/// Settings the emulator answers by default (see `setting_overrides`).
fn default_setting_overrides() -> Vec<(String, String, Vec<u8>)> {
    vec![("am.debug".into(), "force_disable_continuous_recording".into(), vec![1])]
}

fn parse_setting_overrides(spec: &str) -> Vec<(String, String, Vec<u8>)> {
    let mut out = Vec::new();
    for item in spec.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let Some((path, value)) = item.split_once('=') else { continue };
        let Some((name, key)) = path.split_once('!') else { continue };
        let num = |v: &str, n: usize| {
            let v = v.trim();
            let x = match v.strip_prefix("0x") {
                Some(h) => u64::from_str_radix(h, 16).ok(),
                None => v.parse().ok(),
            };
            x.map(|x| x.to_le_bytes()[..n].to_vec())
        };
        let bytes = match value.split_once('!') {
            Some(("u8", v)) => num(v, 1),
            Some(("u16", v)) => num(v, 2),
            Some(("u32", v)) => num(v, 4),
            Some(("u64", v)) => num(v, 8),
            Some(("str", v)) => Some([v.as_bytes(), &[0]].concat()),
            _ => Some([value.as_bytes(), &[0]].concat()),
        };
        if let Some(b) = bytes {
            out.push((name.trim().to_string(), key.trim().to_string(), b));
        }
    }
    out
}

/// GetSettingsItemValue requests to answer: (asid, TLS) -> (out buffer,
/// its size, the value, "name!key").
static SETTING_PENDING: Mutex<Option<HashMap<(u64, u64), (u64, u64, Vec<u8>, String)>>> = Mutex::new(None);

/// A set:sys GetSettingsItemValue (command 38) for `name` / `key` is pending
/// on this thread: if SL_SETTING overrides it, remember where to answer.
pub fn setting_request(asid: u64, tls_addr: u64, tls: &[u8], name: &str, key: &str) {
    let Some((_, _, v)) = setting_overrides().iter().find(|(n, k, _)| n == name && k == key) else { return };
    let Some(&(out, size)) = buffers(&words(tls)).1.first() else { return };
    SETTING_PENDING
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .get_or_insert_with(HashMap::new)
        .insert((asid, tls_addr), (out, size, v.clone(), format!("{}!{}", name, key)));
}

/// The pending override for this thread's request, if any.
pub fn take_setting_request(asid: u64, tls_addr: u64) -> Option<(u64, u64, Vec<u8>, String)> {
    SETTING_PENDING.lock().unwrap_or_else(|e| e.into_inner()).as_mut()?.remove(&(asid, tls_addr))
}

/// Rewrite a CMIF reply as a success carrying `data` (u64 words) as its
/// output; returns the byte offset and new bytes to write back.
pub fn success_reply(tls: &[u8], data: &[u8]) -> Option<(usize, Vec<u8>)> {
    let w = words(tls);
    let i = w.iter().position(|&v| v == 0x4f43_4653)?;
    let mut b = tls.get(i * 4..(i + 4) * 4)?.to_vec();
    b[8..12].copy_from_slice(&0u32.to_le_bytes());
    b.extend_from_slice(data);
    Some((i * 4, b))
}

/// Where a successful CMIF reply's output data starts in TLS (byte offset).
pub fn reply_data_offset(tls: &[u8]) -> Option<usize> {
    let w = words(tls);
    let i = w.iter().position(|&v| v == 0x4f43_4653)?;
    (*w.get(i + 2)? == 0).then_some((i + 4) * 4)
}

/// A request on `handle` from the thread whose TLS is at `tls_addr`.
/// Returns the first in buffer of a file system request (its path, to
/// read and pass to `err_watch_annotate`).
pub fn err_watch_request(asid: u64, tls_addr: u64, handle: u32, tls: &[u8]) -> Vec<(u64, u64)> {
    let w = words(tls);
    let session = name_of(asid, handle).unwrap_or_else(|| format!("handle {:x}", handle));
    let fs = session.starts_with("fsp-");
    let settings = session.starts_with("set");
    let ldr = session.starts_with("ldr:");
    let cmd = cmif_command(&w);
    // ILogger (the session lm's OpenLogger returns) command 0: Log.
    let lm = lm_log() && session == "lm#0" && cmd == Some(0);
    // sm's GetService: name the service asked for (TIPC from 12.0.0, CMIF before).
    let wanted = if w.first() == Some(&0x11) && tls.len() >= 16 {
        let n: Vec<u8> = tls[8..16].iter().take_while(|&&c| c != 0).copied().collect();
        Some(String::from_utf8_lossy(&n).into_owned())
    } else if session.starts_with("handle ") && cmd == Some(1) {
        cmif_service_name(&w)
    } else {
        None
    };
    let label = match (wanted, cmd) {
        (Some(n), _) => format!("sm:GetService \"{}\"", n),
        (None, Some(c)) => format!("{}#{}", session, c),
        (None, None) => session,
    };
    let ins: Vec<(u64, u64)> = buffers(&w).0.into_iter().filter(|b| b.1 != 0).collect();
    // The loader's SetProgramArgument: show the argument's size (and its
    // text below), which tells a set argument from a cleared one.
    let label = if ldr { format!("{} in {:x?}", label, ins.iter().map(|b| b.1).collect::<Vec<_>>()) } else { label };
    {
        let mut g = ERR_WATCH.lock().unwrap_or_else(|e| e.into_inner());
        let m = g.get_or_insert_with(HashMap::new);
        m.insert((asid, tls_addr), label);
        ERR_WATCH_LEN.store(m.len(), std::sync::atomic::Ordering::Relaxed);
    }
    let ins = ins.into_iter();
    if ldr {
        return ins.take(1).collect();
    }
    if lm {
        return ins.take(1).map(|(a, n)| (a | 1 << 63, n)).collect();
    }
    // Settings requests name the setting in their in buffers (GetSettingsItemValue:
    // name, then key), file system requests their path in the first.
    if settings {
        return ins.take(2).collect();
    }
    if !fs {
        return Vec::new();
    }
    ins.take(1).collect()
}

/// (address space, thread TLS) -> where the pending request's message is
/// (TLS, or the user buffer of SendSyncRequestWithUserBuffer).
static MSG_AT: Mutex<Option<HashMap<(u64, u64), u64>>> = Mutex::new(None);

pub fn err_watch_message_at(asid: u64, tls_addr: u64, msg: u64) {
    MSG_AT.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(HashMap::new).insert((asid, tls_addr), msg);
}

/// Where the reply to the thread's pending request will be.
pub fn err_watch_message(asid: u64, tls_addr: u64) -> u64 {
    MSG_AT.lock().unwrap_or_else(|e| e.into_inner()).as_ref().and_then(|m| m.get(&(asid, tls_addr)).copied()).unwrap_or(tls_addr)
}

/// Add `note` (e.g. the path a file system request names) to the request
/// pending on the thread at `tls_addr`.
pub fn err_watch_annotate(asid: u64, tls_addr: u64, note: &str) {
    if let Some(l) = ERR_WATCH.lock().unwrap_or_else(|e| e.into_inner()).as_mut().and_then(|m| m.get_mut(&(asid, tls_addr))) {
        l.push_str(&format!(" \"{}\"", note));
    }
}

/// Whether the thread at `tls_addr` awaits a watched reply.
pub fn err_watch_pending(asid: u64, tls_addr: u64) -> bool {
    if ERR_WATCH_LEN.load(std::sync::atomic::Ordering::Relaxed) == 0 {
        return false;
    }
    ERR_WATCH.lock().unwrap_or_else(|e| e.into_inner()).as_ref().is_some_and(|m| m.contains_key(&(asid, tls_addr)))
}

/// The reply has arrived (back in user mode): the failure line if the
/// kernel (`svc_result`) or the CMIF result in `tls` reports an error.
/// SL_IPC_ALL=<process name or asid>[,...]: those processes' successful
/// requests are reported as well (with SL_IPC_ERR=1). An asid is written
/// in hex with 0x (e.g. 0x37); names need SL_SVC_STATE=1.
pub fn show_all_of(process: &str, asid: u64) -> bool {
    static ALL: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    ALL.get_or_init(|| std::env::var("SL_IPC_ALL").ok()).as_deref().is_some_and(|l| ipc_all_matches(l, process, asid))
}

fn ipc_all_matches(list: &str, process: &str, asid: u64) -> bool {
    list.split(',').map(str::trim).filter(|p| !p.is_empty()).any(|p| match p.strip_prefix("0x") {
        Some(hex) => u64::from_str_radix(hex, 16).is_ok_and(|a| a == asid),
        None => !process.is_empty() && p.eq_ignore_ascii_case(process),
    })
}

pub fn err_watch_reply(asid: u64, tls_addr: u64, svc_result: u64, tls: &[u8], show_ok: bool) -> Option<String> {
    let label = {
        let mut g = ERR_WATCH.lock().unwrap_or_else(|e| e.into_inner());
        let m = g.as_mut()?;
        let l = m.remove(&(asid, tls_addr));
        ERR_WATCH_LEN.store(m.len(), std::sync::atomic::Ordering::Relaxed);
        l?
    };
    let code = |r: u32| format!("{:#x} = {}-{:04}", r, 2000 + (r & 0x1ff), (r >> 9) & 0x1fff);
    if svc_result != 0 {
        return Some(format!("{} -> svcSendSyncRequest failed {}", label, code(svc_result as u32)));
    }
    let w = words(tls);
    // CMIF reply: "SFCO", version, result.
    let i = w.iter().position(|&v| v == 0x4f43_4653)?;
    let r = *w.get(i + 2)?;
    if r == 0 {
        return show_ok.then(|| format!("{} -> ok", label));
    }
    Some(format!("{} -> {}", label, code(r)))
}

fn words(tls: &[u8]) -> Vec<u32> {
    tls.chunks_exact(4).map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]])).collect()
}

/// The CMIF command of a request in `w` (after the "SFCI" magic and version).
fn cmif_command(w: &[u32]) -> Option<u32> {
    let i = w.iter().position(|&v| v == 0x4943_4653)?;
    w.get(i + 2).copied()
}

/// The service name a CMIF GetService request carries (8 bytes, NUL padded,
/// after the command and token words), if it looks like one.
fn cmif_service_name(w: &[u32]) -> Option<String> {
    let i = w.iter().position(|&v| v == 0x4943_4653)?;
    let b: Vec<u8> = [*w.get(i + 4)?, *w.get(i + 5)?].iter().flat_map(|v| v.to_le_bytes()).collect();
    let n = b.iter().position(|&c| c == 0).unwrap_or(8);
    let ok = n >= 2 && b[n..].iter().all(|&c| c == 0) && b[..n].iter().all(|&c| c.is_ascii_lowercase() || c.is_ascii_digit() || b":-_".contains(&c));
    ok.then(|| String::from_utf8_lossy(&b[..n]).into_owned())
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
    // The same in CMIF (sm before 12.0.0, and programs built for it): command
    // 1 on an unnamed session (sm's comes from ConnectToNamedPort) with a
    // service name as its argument.
    if let (None, Some(1), Some(name)) = (&session, cmd, cmif_service_name(&w)) {
        pending.insert((asid, core), name.clone());
        return format!(" [sm:GetService {}]", name);
    }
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

#[cfg(test)]
mod tests {
    #[test]
    fn continuous_recording_is_off_by_default() {
        let d = super::default_setting_overrides();
        assert_eq!(d, vec![("am.debug".to_string(), "force_disable_continuous_recording".to_string(), vec![1])]);
    }

    #[test]
    fn program_arguments_are_replaced() {
        assert_eq!(super::parse_program_args("01000000000020d4=A --b; 0x10=x"), vec![(0x0100_0000_0000_20d4, "A --b".to_string()), (0x10, "x".to_string())]);
        // ldr:dmnt SetProgramArgument as dmnt sends it: one A descriptor
        // (empty, address 0x4c10bfe450), then SFCI, command 0, program id.
        let w: [u32; 16] = [0x0010_0006, 0xa, 0, 0x10bf_e450, 0xc000_0010, 0, 0, 0, 0x4943_4653, 1, 0, 0, 0x20d4, 0x0100_0000, 0, 0];
        let d = super::a_descriptor(0x4c_10bf_e450, 0, w[4]);
        assert_eq!(d, [0, 0x10bf_e450, 0xc000_0010]);
        let msg: Vec<u8> = w.iter().flat_map(|v| v.to_le_bytes()).collect();
        let words = super::words(&msg);
        let i = words.iter().position(|&v| v == 0x4943_4653).unwrap();
        assert_eq!((words[i + 4], words[i + 5]), (0x20d4, 0x0100_0000));
    }

    #[test]
    fn a_cmif_get_service_names_the_session() {
        // HIPC header (type 4, 8 raw words), padding to 16 bytes, SFCI, cmd 1.
        let mut w = vec![4u32, 8, 0, 0, 0x4943_4653, 0, 1, 0];
        w.extend([u32::from_le_bytes(*b"ns:a"), u32::from_le_bytes(*b"m2\0\0"), 0, 0]);
        let tls: Vec<u8> = w.iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(super::request(0x77, 0, 0x1234, &tls).contains("ns:am2"));
        let mut reply = vec![0u32, 0x8000_0000, 2 << 5, 0x5678];
        reply.extend([0, 0x4f43_4653, 0, 0]);
        super::reply(0x77, 0, &reply.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>());
        assert_eq!(super::name_of(0x77, 0x5678).as_deref(), Some("ns:am2"));
        assert_eq!(super::cmif_service_name(&[0x4943_4653, 0, 1, 0, 0xffff_ffff, 0]), None);
    }

    #[test]
    fn a_settings_request_hands_out_both_name_buffers() {
        let words = |w: &[u32]| w.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
        // Name session 0x2222 of asid 0x78 "set:sys" via a CMIF GetService.
        let get = [4u32, 8, 0, 0, 0x4943_4653, 0, 1, 0, u32::from_le_bytes(*b"set:"), u32::from_le_bytes(*b"sys\0"), 0, 0];
        super::request(0x78, 1, 0x1111, &words(&get));
        super::reply(0x78, 1, &words(&[0, 0x8000_0000, 1 << 5, 0x2222, 0, 0x4f43_4653, 0, 0]));
        // GetSettingsItemValue: two X buffers (name at 0x1000, key at 0x2000).
        let req = [4 | 2 << 16, 8, 0x10 << 16, 0x1000, 0x40 << 16, 0x2000, 0x4943_4653, 0, 38, 0];
        assert_eq!(super::err_watch_request(0x78, 0x9000, 0x2222, &words(&req)), vec![(0x1000, 0x10), (0x2000, 0x40)]);
    }

    #[test]
    fn setting_overrides_are_parsed() {
        let v = super::parse_setting_overrides("bsp0!tm_transport=usb, a!b=u32!0x10,c!d=str!x");
        assert_eq!(v[0], ("bsp0".into(), "tm_transport".into(), b"usb\0".to_vec()));
        assert_eq!(v[1].2, vec![0x10, 0, 0, 0]);
        assert_eq!(v[2].2, b"x\0".to_vec());
    }

    #[test]
    fn ipc_all_takes_names_and_asids() {
        use super::ipc_all_matches as m;
        assert!(m("DevMenu", "devmenu", 5));
        assert!(m("qlaunch, 0x37", "", 0x37));
        assert!(!m("0x37", "DevMenu", 0x38));
        assert!(!m("", "", 0));
    }

    #[test]
    fn a_log_packet_gives_its_text_at_the_tail() {
        // Header: process, thread, flags (head), pad, severity, verbosity,
        // payload size; then key 2 (text), length, bytes.
        let packet = |flags: u8, text: &str| {
            let mut p = vec![0u8; 24];
            p[8] = 7;
            p[16] = flags;
            let mut body = vec![2u8, text.len() as u8];
            body.extend_from_slice(text.as_bytes());
            p[20..24].copy_from_slice(&(body.len() as u32).to_le_bytes());
            p.extend_from_slice(&body);
            p
        };
        assert_eq!(super::lm_packet(1, &packet(1, "Hello, ")), None);
        assert_eq!(super::lm_packet(1, &packet(2, "world\n")).as_deref(), Some("Hello, world"));
    }
}
