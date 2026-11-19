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
}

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
}

static STATE: Mutex<Option<State>> = Mutex::new(None);
static ON: AtomicU8 = AtomicU8::new(2);

pub fn enabled() -> bool {
    match ON.load(Ordering::Relaxed) {
        2 => {
            let on = crate::log::flag("SL_SVC_STATE", false);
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
    let e = s.threads.entry((asid, thread)).or_insert(Last { line: String::new(), at_us: 0, calls: 0 });
    e.line = line;
    e.at_us = now_us;
    e.calls += 1;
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
            "       asid {:#x} {:<12} t{:x} {} ms ago ({} calls): {}",
            asid,
            name,
            t & 0xffff_ffff,
            age,
            e.calls,
            e.line
        );
    }
}
