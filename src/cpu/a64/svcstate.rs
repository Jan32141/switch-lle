//! SL_SVC_STATE=1: remember the last system call of every EL0 thread and
//! report them at exit. A boot that hangs shows which threads wait on what
//! (and since when) without a full `--trace-svc` log.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Mutex;

struct Last {
    line: String,
    at_us: u64,
    calls: u64,
    /// EL0 time run since this call (sampled per slice), and whether the
    /// busy-loop warning was given for it.
    run_us: u64,
    warned: bool,
}

/// A thread running this long without a system call is reported as a
/// busy loop: threads of lower priority on its core get no time.
const BUSY_US: u64 = 1_000_000;

#[derive(Default)]
struct State {
    /// (asid, thread TLS) -> last call
    threads: BTreeMap<(u64, u64), Last>,
    /// asid -> process name (from the CreateProcess that preceded it)
    names: HashMap<u64, String>,
    /// CreateProcess names whose process has not made a call yet
    pending: VecDeque<String>,
    /// asid -> (TTBR0_EL1, pc of its last call): to read its memory later
    spaces: HashMap<u64, (u64, u64)>,
    /// Service names registered with sm, and by which address space.
    registered: HashMap<String, u64>,
    /// The last debug output (svcOutputDebugString) of each address space.
    debug: HashMap<u64, VecDeque<String>>,
}

static STATE: Mutex<Option<State>> = Mutex::new(None);

/// SL_LOG_MOD=<process>:<offset>[,<offset>...][;<process>:...]: tracepoints
/// (as `--log-a64`) at these offsets from the start of the named process's
/// module, wherever this run placed it (address space layouts change from
/// run to run). The module is the one holding the process's system call
/// code, found at its first system call (needs SL_SVC_STATE=1 or
/// SL_SYSLOG=1 for the process names).
fn mod_specs() -> &'static [(String, Vec<u64>)] {
    static V: std::sync::OnceLock<Vec<(String, Vec<u64>)>> = std::sync::OnceLock::new();
    V.get_or_init(|| std::env::var("SL_LOG_MOD").map(|v| parse_mod_specs(&v)).unwrap_or_default())
}

fn parse_mod_specs(spec: &str) -> Vec<(String, Vec<u64>)> {
    spec.split(';')
        .filter_map(|part| {
            let (name, offs) = part.split_once(':')?;
            let offs: Vec<u64> =
                offs.split(',').filter_map(|o| u64::from_str_radix(o.trim().trim_start_matches("0x"), 16).ok()).collect();
            (!offs.is_empty()).then(|| (name.trim().to_string(), offs))
        })
        .collect()
}

/// Resolved SL_LOG_MOD addresses, the processes done, and a generation
/// cores compare against to pick new ones up.
static MOD_TP: Mutex<(Vec<u64>, Vec<String>)> = Mutex::new((Vec::new(), Vec::new()));
pub static MOD_TP_GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Whether SL_LOG_MOD names `process` and its module is not placed yet.
pub fn mod_tracepoint_pending(process: &str) -> bool {
    mod_specs().iter().any(|(n, _)| n == process) && !MOD_TP.lock().unwrap().1.iter().any(|n| n == process)
}

/// `process`'s module starts at `base`: its SL_LOG_MOD tracepoints are set.
pub fn resolve_mod_tracepoints(process: &str, base: u64) {
    let mut g = MOD_TP.lock().unwrap();
    if g.1.iter().any(|n| n == process) {
        return;
    }
    g.1.push(process.to_string());
    let mut set = Vec::new();
    for (_, offs) in mod_specs().iter().filter(|(n, _)| n == process) {
        for o in offs {
            g.0.push(base + o);
            set.push(format!("{:#x}", base + o));
        }
    }
    crate::info!("SL_LOG_MOD: {}'s module at {:#x}: tracepoints at {}", process, base, set.join(", "));
    MOD_TP_GEN.fetch_add(1, Ordering::Relaxed);
}

/// Add a tracepoint at `addr` on every core, as SL_LOG_MOD does once it
/// has placed a module (for tests).
pub fn add_tracepoint(addr: u64) {
    MOD_TP.lock().unwrap().0.push(addr);
    MOD_TP_GEN.fetch_add(1, Ordering::Relaxed);
}

/// Drop a tracepoint `add_tracepoint` placed (for tests: the list is
/// shared by every machine in the process).
pub fn remove_tracepoint(addr: u64) {
    MOD_TP.lock().unwrap().0.retain(|&a| a != addr);
    MOD_TP_GEN.fetch_add(1, Ordering::Relaxed);
}

/// The SL_LOG_MOD tracepoints resolved so far.
pub fn mod_tracepoint_list() -> Vec<u64> {
    MOD_TP.lock().unwrap().0.clone()
}
static ON: AtomicU8 = AtomicU8::new(2);

pub fn enabled() -> bool {
    match ON.load(Ordering::Relaxed) {
        2 => {
            let on = crate::log::flag("SL_SVC_STATE", false) || crate::log::flag("SL_SYSLOG", false);
            ON.store(on as u8, Ordering::Relaxed);
            on
        }
        v => v == 1,
    }
}

/// A process is about to be created under this name.
pub fn created(name: &str) {
    let mut g = STATE.lock().unwrap();
    g.get_or_insert_with(State::default).pending.push_back(name.to_string());
}

/// A thread made a system call (`line` describes it).
pub fn record(asid: u64, thread: u64, now_us: u64, ttbr0: u64, pc: u64, line: String) {
    let mut g = STATE.lock().unwrap();
    let s = g.get_or_insert_with(State::default);
    s.spaces.insert(asid, (ttbr0, pc));
    if !s.names.contains_key(&asid) {
        // Initial processes run before any CreateProcess.
        let n = s.pending.pop_front().unwrap_or_default();
        s.names.insert(asid, n);
    }
    let e = s.threads.entry((asid, thread)).or_insert(Last {
        line: String::new(),
        at_us: 0,
        calls: 0,
        run_us: 0,
        warned: false,
    });
    e.line = line;
    e.at_us = now_us;
    e.calls += 1;
    e.run_us = 0;
    e.warned = false;
}

/// Debug output of a process (svcOutputDebugString): the last few are
/// kept to show with a crash.
pub fn debug_string(asid: u64, text: &str) {
    let mut g = STATE.lock().unwrap();
    let q = g.get_or_insert_with(State::default).debug.entry(asid).or_default();
    if q.len() == 8 {
        q.pop_front();
    }
    q.push_back(text.chars().take(300).collect());
}

pub fn debug_strings(asid: u64) -> Vec<String> {
    let g = STATE.lock().unwrap();
    g.as_ref().and_then(|s| s.debug.get(&asid)).map(|q| q.iter().cloned().collect()).unwrap_or_default()
}

/// A service registration with sm (TIPC RegisterService: header 0x12,
/// name in the next two words), seen in a request's first TLS words.
pub fn note_request(asid: u64, tls: &[u8]) {
    if tls.len() < 16 || u32::from_le_bytes(tls[0..4].try_into().unwrap()) != 0x12 {
        return;
    }
    let name = &tls[8..16];
    let end = name.iter().position(|&c| c == 0).unwrap_or(8);
    let Ok(name) = std::str::from_utf8(&name[..end]) else { return };
    if name.is_empty() {
        return;
    }
    let mut g = STATE.lock().unwrap();
    g.get_or_insert_with(State::default).registered.insert(name.to_string(), asid);
}

/// A core ran `delta_us` in EL0 as thread `thread` of `asid` at `pc`:
/// warn once when a thread runs a second without a system call.
pub fn sample(core: usize, asid: u64, thread: u64, pc: u64, delta_us: u64) {
    let mut g = STATE.lock().unwrap();
    let Some(s) = g.as_mut() else { return };
    let Some(e) = s.threads.get_mut(&(asid, thread)) else { return };
    e.run_us += delta_us;
    if e.run_us >= BUSY_US && !e.warned {
        e.warned = true;
        let name = s.names.get(&asid).cloned().unwrap_or_default();
        crate::warn!(
            "busy loop: core{} asid {:#x} {} thread t{:x} has run {} ms without a system call (pc {:#x}); \
             threads of lower priority on this core get no time",
            core,
            asid,
            name,
            thread & 0xffff_ffff,
            e.run_us / 1000,
            pc
        );
    }
}

/// The page table base and a code address of an address space seen so far.
pub fn space(asid: u64) -> Option<(u64, u64)> {
    let g = STATE.lock().unwrap();
    g.as_ref().and_then(|s| s.spaces.get(&asid).copied())
}

pub fn name_of(asid: u64) -> String {
    let g = STATE.lock().unwrap();
    g.as_ref().and_then(|s| s.names.get(&asid).cloned()).unwrap_or_default()
}

/// Print every thread's last call, oldest asid first.
pub fn report(now_us: u64) {
    let g = STATE.lock().unwrap();
    let Some(s) = g.as_ref() else { return };
    eprintln!("     last system call of each thread (SL_SVC_STATE):");
    for (&(asid, t), e) in &s.threads {
        let name = s.names.get(&asid).map(String::as_str).unwrap_or("");
        let age = now_us.saturating_sub(e.at_us) / 1000;
        eprintln!(
            "       asid {:#x} {:<12} t{:x} {} ms ago ({} calls){}: {}",
            asid,
            name,
            t & 0xffff_ffff,
            age,
            e.calls,
            if e.warned { format!(", BUSY {} ms without a call", e.run_us / 1000) } else { String::new() },
            e.line
        );
    }
    // Services threads wait for that nobody registered (yet).
    let mut waiting: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    for (&(asid, _), e) in &s.threads {
        let Some(i) = e.line.find("[sm:GetService ") else { continue };
        let rest = &e.line[i + 15..];
        let Some(name) = rest.split(']').next() else { continue };
        if !s.registered.contains_key(name) {
            let who = s.names.get(&asid).filter(|n| !n.is_empty()).cloned().unwrap_or(format!("asid {:#x}", asid));
            waiting.entry(name).or_default().push(who);
        }
    }
    if !waiting.is_empty() {
        eprintln!("     services asked for but never registered:");
        for (name, who) in waiting {
            eprintln!("       {:<12} wanted by {}", name, who.join(", "));
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn log_mod_specs_are_parsed() {
        let v = super::parse_mod_specs("tma:0x5d658,36360; pm:0x10");
        assert_eq!(v, vec![("tma".to_string(), vec![0x5d658, 0x36360]), ("pm".to_string(), vec![0x10])]);
    }

    use super::*;

    #[test]
    fn busy_threads_and_missing_services() {
        // An address space of its own: the state is shared by all tests.
        let asid = 0xbee5;
        record(asid, 1, 0, 0, 1, "pc 0x1 svc 0x21 [sm:GetService lm]".into());
        record(asid, 2, 0, 0, 1, "pc 0x1 svc 0x18".into());
        note_request(asid + 1, &[0x12, 0, 0, 0, 4, 0, 0, 0, b'l', b'm', b':', b'g', b'e', b't', 0, 0]);
        sample(3, asid, 2, 0x1, 600_000);
        sample(3, asid, 2, 0x1, 600_000);
        let g = STATE.lock().unwrap();
        let s = g.as_ref().unwrap();
        assert!(s.threads[&(asid, 2)].warned, "a second without a call is a busy loop");
        assert!(!s.threads[&(asid, 1)].warned);
        assert!(s.registered.contains_key("lm:get") && !s.registered.contains_key("lm"));
    }
}

