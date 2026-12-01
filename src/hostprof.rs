//! A sampling profiler for the emulator itself (SL_HOST_PROFILE=1): a
//! CPU-time timer signal records the interrupted instruction address; at
//! exit the samples are written as the executable's virtual addresses (as
//! `llvm-symbolizer --obj=<exe>` takes them), with everything outside it
//! (generated code, other libraries) counted separately.

use std::sync::atomic::{AtomicUsize, Ordering};

const MAX_SAMPLES: usize = 1 << 20;
static SAMPLES: [AtomicUsize; MAX_SAMPLES] = [const { AtomicUsize::new(0) }; MAX_SAMPLES];
static COUNT: AtomicUsize = AtomicUsize::new(0);

#[cfg(unix)]
#[repr(C)]
struct SigAction {
    handler: usize,
    mask: [u64; 16],
    flags: i32,
    restorer: usize,
}

#[cfg(unix)]
#[repr(C)]
struct ItimerVal {
    interval: [i64; 2],
    value: [i64; 2],
}

#[cfg(unix)]
extern "C" {
    fn sigaction(sig: i32, act: *const SigAction, old: *mut SigAction) -> i32;
    fn setitimer(which: i32, new: *const ItimerVal, old: *mut ItimerVal) -> i32;
}

#[cfg(unix)]
const SIGPROF: i32 = 27;
#[cfg(unix)]
const ITIMER_PROF: i32 = 2;
#[cfg(unix)]
const SA_SIGINFO: i32 = 4;
#[cfg(unix)]
const SA_RESTART: i32 = 0x1000_0000;
#[cfg(unix)]
/// Offset of the saved RIP in ucontext_t (x86-64 Linux): after uc_flags,
/// uc_link and uc_stack (40 bytes), gregs[REG_RIP = 16].
const UC_RIP: usize = 40 + 16 * 8;

#[cfg(unix)]
extern "C" fn on_sample(_sig: i32, _info: *mut u8, ctx: *mut u8) {
    // SAFETY: the kernel passes a valid ucontext_t.
    let rip = unsafe { *(ctx.add(UC_RIP) as *const usize) };
    let n = COUNT.fetch_add(1, Ordering::Relaxed);
    if n < MAX_SAMPLES {
        SAMPLES[n].store(rip, Ordering::Relaxed);
    }
}

/// JIT code areas by name, so profile samples in generated code can be
/// told apart: (start, end, name).
static REGIONS: std::sync::Mutex<Vec<(usize, usize, &'static str)>> = std::sync::Mutex::new(Vec::new());

/// Name a range of generated code for the profile.
pub fn name_region(start: usize, len: usize, name: &'static str) {
    if COUNT.load(Ordering::Relaxed) == 0 && std::env::var_os("SL_HOST_PROFILE").is_none() {
        return;
    }
    let mut r = REGIONS.lock().unwrap_or_else(|e| e.into_inner());
    if r.len() < 1 << 16 {
        r.push((start, start + len, name));
    }
}

/// Translated A64 blocks: (host code start, end, guest pc, guest words).
static BLOCKS: std::sync::Mutex<Vec<(usize, usize, u64, Vec<u32>)>> = std::sync::Mutex::new(Vec::new());
static ON: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Is the profiler sampling?
pub fn enabled() -> bool {
    ON.load(Ordering::Relaxed)
}

/// Note a translated A64 block, so samples in it can be told apart
/// (hostprof_blocks.txt).
pub fn note_block(start: usize, len: usize, pc: u64, words: Vec<u32>) {
    BLOCKS.lock().unwrap_or_else(|e| e.into_inner()).push((start, start + len, pc, words));
}

/// Start sampling (about every millisecond of CPU time) if SL_HOST_PROFILE=1.
pub fn start() {
    if !cfg!(all(target_arch = "x86_64", target_os = "linux")) || std::env::var("SL_HOST_PROFILE").map_or(true, |v| v != "1") {
        return;
    }
    // (Only on Linux: CPU-time signals.)
    #[cfg(unix)]
    {
    let act = SigAction { handler: on_sample as *const () as usize, mask: [0; 16], flags: SA_SIGINFO | SA_RESTART, restorer: 0 };
    let t = ItimerVal { interval: [0, 1000], value: [0, 1000] };
    // SAFETY: valid structures; the handler only touches atomics.
    unsafe {
        sigaction(SIGPROF, &act, std::ptr::null_mut());
        setitimer(ITIMER_PROF, &t, std::ptr::null_mut());
    }
    ON.store(true, Ordering::Relaxed);
    crate::info!("host profile: sampling (written to hostprof.txt at exit)");
    }
}

/// Stop sampling and write hostprof.txt: "<virtual address in executable> <count>"
/// per address, most frequent first, plus a line for samples elsewhere.
pub fn finish() {
    let n = COUNT.load(Ordering::Relaxed).min(MAX_SAMPLES);
    if n == 0 {
        return;
    }
    #[cfg(unix)]
    {
        let off = ItimerVal { interval: [0, 0], value: [0, 0] };
        // SAFETY: disarms the timer.
        unsafe { setitimer(ITIMER_PROF, &off, std::ptr::null_mut()) };
    }
    // The executable's mappings: (start, end, file offset).
    let exe = std::fs::read_link("/proc/self/exe").ok();
    let maps = std::fs::read_to_string("/proc/self/maps").unwrap_or_default();
    let ranges: Vec<(usize, usize, usize)> = maps
        .lines()
        .filter(|l| exe.as_ref().is_some_and(|e| l.ends_with(&*e.to_string_lossy())))
        .filter_map(|l| {
            let mut f = l.split_whitespace();
            let (a, b) = f.next()?.split_once('-')?;
            let _perms = f.next()?;
            let off = usize::from_str_radix(f.next()?, 16).ok()?;
            Some((usize::from_str_radix(a, 16).ok()?, usize::from_str_radix(b, 16).ok()?, off))
        })
        .collect();
    // Where the executable is loaded: its mapping at file offset 0. A
    // sample's address minus this is the address in the ELF file (file
    // offsets differ from those where segments are not page aligned).
    let base = ranges.iter().filter(|r| r.2 == 0).map(|r| r.0).min();
    // Every mapping, named by its file ("generated code" when anonymous).
    let all: Vec<(usize, usize, String, usize)> = maps
        .lines()
        .filter_map(|l| {
            let mut f = l.split_whitespace();
            let (a, b) = f.next()?.split_once('-')?;
            let _perms = f.next()?;
            let off = usize::from_str_radix(f.next()?, 16).ok()?;
            let name = f.nth(2).unwrap_or("generated code (anonymous)").to_string();
            Some((usize::from_str_radix(a, 16).ok()?, usize::from_str_radix(b, 16).ok()?, name, off))
        })
        .collect();
    // Samples in shared libraries, as (library, file offset) for
    // llvm-symbolizer: hostprof_libs.txt.
    let mut libs: std::collections::HashMap<(String, usize), usize> = std::collections::HashMap::new();
    let mut hist: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
    let mut others: std::collections::HashMap<String, usize> = std::collections::HashMap::new();
    let mut elsewhere = 0;
    for s in SAMPLES.iter().take(n) {
        let rip = s.load(Ordering::Relaxed);
        match ranges.iter().find(|r| (r.0..r.1).contains(&rip)) {
            Some(r) => *hist.entry(base.map_or(rip - r.0 + r.2, |b| rip - b)).or_default() += 1,
            None => {
                elsewhere += 1;
                let named = REGIONS.lock().unwrap_or_else(|e| e.into_inner()).iter().find(|r| (r.0..r.1).contains(&rip)).map(|r| r.2);
                let name = match named {
                    Some(n) => format!("generated code: {}", n),
                    None => match all.iter().find(|m| (m.0..m.1).contains(&rip)) {
                        Some(m) => {
                            if m.2.starts_with('/') {
                                *libs.entry((m.2.clone(), rip - m.0 + m.3)).or_default() += 1;
                            }
                            m.2.clone()
                        }
                        None => "unmapped".to_string(),
                    },
                };
                *others.entry(name).or_default() += 1;
            }
        }
    }
    let mut v: Vec<_> = hist.into_iter().collect();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    let mut out = format!("# {} samples; {} outside the executable\n", n, elsewhere);
    let mut o: Vec<_> = others.into_iter().collect();
    o.sort_by(|a, b| b.1.cmp(&a.1));
    for (name, c) in o {
        out += &format!("# {} {}\n", c, name);
    }
    for (o, c) in v {
        out += &format!("{:#x} {}\n", o, c);
    }
    let _ = std::fs::write("hostprof.txt", out);
    let mut l: Vec<_> = libs.into_iter().collect();
    l.sort_by(|a, b| b.1.cmp(&a.1));
    let out: String = l.iter().map(|((name, off), c)| format!("{} {:#x} {}\n", name, off, c)).collect();
    let _ = std::fs::write("hostprof_libs.txt", out);
    // Samples in translated A64 code, by guest block (the newest block at
    // an address wins: code memory is reused after a flush).
    let mut blocks = std::mem::take(&mut *BLOCKS.lock().unwrap_or_else(|e| e.into_inner()));
    if !blocks.is_empty() {
        let order: Vec<usize> = {
            let mut o: Vec<usize> = (0..blocks.len()).collect();
            o.sort_by_key(|&i| (blocks[i].0, std::cmp::Reverse(i)));
            o
        };
        let mut per: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
        let mut jit_total = 0;
        for smp in SAMPLES.iter().take(n) {
            let rip = smp.load(Ordering::Relaxed);
            let k = order.partition_point(|&i| blocks[i].0 <= rip);
            // The block starting at or before rip that contains it.
            let hit = order[..k].iter().rev().take(64).find(|&&i| rip < blocks[i].1);
            if let Some(&i) = hit {
                *per.entry(i).or_default() += 1;
                jit_total += 1;
            }
        }
        let mut v: Vec<(usize, usize)> = per.into_iter().collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        let mut out = format!("# {} blocks translated\n# {} samples in translated blocks\n", blocks.len(), jit_total) + &format!("# samples, % of those, guest pc, guest instructions, x86 bytes, guest words\n");
        for (i, c) in v.iter().take(60) {
            let b = &mut blocks[*i];
            let words: Vec<String> = b.3.iter().map(|w| format!("{:08x}", w)).collect();
            out += &format!("{} {:.1}% {:#x} {} {} {}\n", c, *c as f64 * 100.0 / jit_total.max(1) as f64, b.2, b.3.len(), b.1 - b.0, words.join(","));
        }
        let _ = std::fs::write("hostprof_blocks.txt", out);
    }
    crate::info!("host profile: {} samples written to hostprof.txt ({} outside the executable)", n, elsewhere);
}
