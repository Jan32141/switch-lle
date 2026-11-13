//! The audio DSP (Cortex-A9 ADSP) on its own host thread (SL_ADSP_THREAD=1).
//!
//! Each scheduling slice the machine hands the DSP its share of the slice
//! and runs the CCPLEX/BPMP meanwhile, then waits for the DSP before the
//! next slice (fork/join per slice, as the real DSP runs alongside the
//! CPUs). The DSP sees memory through `WorkerMem`: DRAM/IRAM directly, the
//! APE through its lock, the SMMU through a page directory captured at the
//! start of the quantum, and the machine's clock as it advances. Its
//! stores do not break CCPLEX exclusive reservations (different coherency
//! domain; nothing relies on it).

use crate::cpu::a9::{A9Mem, A9};
use crate::soc::map::{DRAM_BASE, IRAM_BASE, IRAM_SIZE};
use crate::soc::{ape, mc, Clock, Ctx, PhysMem, Signals, REQ_ADSP};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;

const SMMU_CACHE: usize = 1024;
/// The ADSP OS's log ring (ADSP address), 16 KiB.
const LOG_RING: u32 = 0x8030_2004;

/// Should the DSP get its own thread?
pub fn enabled() -> bool {
    crate::log::flag("SL_ADSP_THREAD", !cfg!(test))
}

/// SL_ADSP_STOP=0: let the DSP finish its whole budget every quantum
/// (the CPUs wait for it) instead of stopping it when they are done.
fn stop_early() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var("SL_ADSP_STOP").map_or(true, |v| v != "0"))
}

/// The DSP's view of the system while it runs on the worker.
pub struct WorkerMem {
    mem: *mut PhysMem,
    ape: ape::Shared,
    pub clock: Clock,
    /// The machine's clock (ticks), updated every slice.
    now: Arc<AtomicU64>,
    sig: Signals,
    /// APE SMMU page directory and generation for this slice.
    pub pd: Option<u64>,
    pub gen: u64,
    cache_gen: u64,
    cache: Vec<(u32, u64)>,
    excl_free: bool,
    log: Vec<u8>,
    unmapped: std::collections::HashSet<u32>,
}

impl WorkerMem {
    fn mem(&self) -> &PhysMem {
        // SAFETY: PhysMem outlives the machine's worker; DRAM is shared
        // the way the GPU worker shares it (plain racy RAM, like hardware).
        unsafe { &*self.mem }
    }

    #[allow(clippy::mut_from_ref)]
    fn mem_mut(&self) -> &mut PhysMem {
        // SAFETY: as `mem`.
        unsafe { &mut *self.mem }
    }

    fn translate(&mut self, ipa: u32) -> Option<u64> {
        if self.cache_gen != self.gen {
            self.cache_gen = self.gen;
            self.cache.fill((0, 0));
        }
        let page = ipa >> 12;
        let slot = page as usize % SMMU_CACHE;
        let (tag, base) = self.cache[slot];
        if tag == page + 1 {
            return Some(base | (ipa & 0xfff) as u64);
        }
        let pa = mc::smmu_translate(self.mem(), self.pd?, ipa as u64 & !0xfff)?;
        self.cache[slot] = (page + 1, pa);
        Some(pa | (ipa & 0xfff) as u64)
    }

    fn unmapped(&mut self, ipa: u32) {
        if self.unmapped.insert(ipa >> 12) {
            crate::warn!("ADSP (thread): access to unmapped IPA {:#x}", ipa);
        }
    }

    /// Catch up with the machine's clock (it runs ahead meanwhile).
    #[inline]
    fn sync_clock(&mut self) {
        self.clock.ticks = self.clock.ticks.max(self.now.load(Ordering::Relaxed));
    }

    fn ctx(&mut self) -> (std::sync::MutexGuard<'_, ape::Ape>, Ctx<'_>) {
        self.sync_clock();
        // SAFETY: as `mem`.
        let mem = unsafe { &mut *self.mem };
        (self.ape.lock(), Ctx { mem, clock: &self.clock, sig: &mut self.sig, cpu: REQ_ADSP, iommu: None })
    }

    fn log_char(&mut self, c: u8) {
        if c == b'\n' {
            let line = String::from_utf8_lossy(&self.log).into_owned();
            if !line.trim().is_empty() {
                crate::info!("[adsp] {}", line.trim_end());
            }
            self.log.clear();
        } else if self.log.len() < 512 {
            self.log.push(c);
        }
    }
}

#[cfg(all(target_arch = "x86_64", unix))]
impl crate::jit::a9::AdspSys for WorkerMem {
    fn code_pages(&self) -> &crate::jit::code_pages::CodePages {
        &self.mem().code_pages_a9
    }
    fn smmu_gen(&self) -> u64 {
        self.gen
    }
    fn exclusive_free(&self) -> *const bool {
        &self.excl_free
    }
}

impl A9Mem for WorkerMem {
    fn read(&mut self, ipa: u32, size: u32) -> u32 {
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&ipa) {
            self.sync_clock();
            let clock = self.clock.clone();
            return self.ape.lock().dsp_priv_read(ipa - ape::ADSP_PERIPH_BASE, &clock);
        }
        if (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&ipa) {
            let (mut ape, mut ctx) = self.ctx();
            return crate::soc::Mmio::read(&mut *ape, ipa - ape::AMISC_BASE as u32, &mut ctx);
        }
        if (crate::soc::ahub::AUDIO_BASE as u32..ape::AMISC_BASE as u32).contains(&ipa) {
            let (mut ape, mut ctx) = self.ctx();
            return ape.audio.read(ipa - crate::soc::ahub::AUDIO_BASE as u32, &mut ctx);
        }
        let Some(pa) = self.translate(ipa) else {
            self.unmapped(ipa);
            return 0;
        };
        let m = self.mem();
        if pa >= DRAM_BASE && pa - DRAM_BASE + size as u64 <= m.dram.size() {
            m.dram.read(pa - DRAM_BASE, size as usize) as u32
        } else if (IRAM_BASE..IRAM_BASE + IRAM_SIZE).contains(&pa) {
            m.iram.read((pa - IRAM_BASE) as usize, size as usize) as u32
        } else {
            self.unmapped(ipa);
            0
        }
    }

    fn write(&mut self, ipa: u32, size: u32, val: u32) {
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&ipa) {
            self.sync_clock();
            let clock = self.clock.clone();
            return self.ape.lock().dsp_priv_write(ipa - ape::ADSP_PERIPH_BASE, val, &clock);
        }
        if (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&ipa) {
            let (mut ape, mut ctx) = self.ctx();
            return crate::soc::Mmio::write(&mut *ape, ipa - ape::AMISC_BASE as u32, val, &mut ctx);
        }
        if (crate::soc::ahub::AUDIO_BASE as u32..ape::AMISC_BASE as u32).contains(&ipa) {
            let (mut ape, mut ctx) = self.ctx();
            return ape.audio.write(ipa - crate::soc::ahub::AUDIO_BASE as u32, val, &mut ctx);
        }
        if size == 1 && (LOG_RING..LOG_RING + 0x4000).contains(&ipa) {
            self.log_char(val as u8);
        }
        let Some(pa) = self.translate(ipa) else {
            return self.unmapped(ipa);
        };
        let m = self.mem_mut();
        let len = size as usize;
        m.code_pages.on_write(pa, len);
        m.code_pages_a64.on_write(pa, len);
        m.code_pages_a9.on_write(pa, len);
        m.gpu_pages.on_write(pa, len);
        if pa >= DRAM_BASE && pa - DRAM_BASE + size as u64 <= m.dram.size() {
            m.dram.write(pa - DRAM_BASE, len, val as u64);
        } else if (IRAM_BASE..IRAM_BASE + IRAM_SIZE).contains(&pa) {
            m.iram.write((pa - IRAM_BASE) as usize, len, val as u64);
        } else {
            self.unmapped(ipa);
        }
    }

    fn host_page(&mut self, page: u32) -> Option<*const u8> {
        if (ape::ADSP_PERIPH_BASE..ape::ADSP_PERIPH_END).contains(&page) || (ape::AMISC_BASE as u32..ape::AGIC_END as u32).contains(&page) {
            return None;
        }
        let pa = self.translate(page)?;
        let off = pa.checked_sub(DRAM_BASE)?;
        let m = self.mem_mut();
        (off + 0x1000 <= m.dram.size()).then(|| m.dram.host_ptr(off) as *const u8)
    }

    fn host_gen(&self) -> u64 {
        self.gen
    }

    fn host_page_w(&mut self, page: u32) -> Option<*mut u8> {
        let p = self.host_page(page)?;
        let ppn = self.translate(page)? >> 12;
        let m = self.mem();
        let code = m.code_pages.is_marked(ppn) || m.code_pages_a64.is_marked(ppn) || m.code_pages_a9.is_marked(ppn) || m.gpu_pages.is_marked(ppn);
        (!code).then_some(p as *mut u8)
    }

    fn host_gen_w(&self) -> u64 {
        let m = self.mem();
        self.gen << 40 ^ (m.code_pages.marks() + m.code_pages_a64.marks() + m.code_pages_a9.marks() + m.gpu_pages.marks())
    }

    fn exclusive_armed(&self) -> bool {
        false
    }

    fn code_page(&mut self, page: u32) -> Option<(u64, *const u8)> {
        let host = self.host_page(page)?;
        let pa = self.translate(page)?;
        Some((pa, host))
    }
}

struct Job {
    cpu: *mut A9,
    #[cfg(all(target_arch = "x86_64", unix))]
    jit: *mut Option<crate::jit::A9Jit>,
    view: *mut WorkerMem,
    slice: u64,
    chunk: u64,
}

const IDLE: u32 = 0;
const POSTED: u32 = 1;
const DONE: u32 = 2;
const QUIT: u32 = 3;

/// The hand-off between the machine and the worker. Slices are short
/// (hundreds of instructions), so both sides spin instead of sleeping; the
/// worker only parks after a long idle stretch (DSP stopped).
struct Handoff {
    state: AtomicU32,
    /// Set by `join`: the machine is done; stop at the next chunk.
    stop: AtomicBool,
    parked: AtomicBool,
    result: AtomicU64,
    job: std::cell::UnsafeCell<Option<Job>>,
}

// SAFETY: `job` is written by the machine only in IDLE and read by the
// worker only after seeing POSTED; the machine does not touch the DSP, its
// JIT or the view between posting a job and seeing DONE.
unsafe impl Sync for Handoff {}
unsafe impl Send for Handoff {}

/// The worker thread and the DSP's memory view.
pub struct AdspWorker {
    pub view: Box<WorkerMem>,
    h: Arc<Handoff>,
    /// The machine's clock as the DSP sees it while it runs.
    pub now: Arc<AtomicU64>,
    thread: std::thread::Thread,
    pending: bool,
}

fn worker(h: Arc<Handoff>) {
    let mut idle = 0u32;
    loop {
        match h.state.load(Ordering::Acquire) {
            POSTED => {
                idle = 0;
                // SAFETY: see `Handoff`.
                let job = unsafe { (*h.job.get()).take() }.expect("posted job");
                let (cpu, view) = unsafe { (&mut *job.cpu, &mut *job.view) };
                // Run in chunks until the budget is spent, the DSP idles,
                // or the machine has finished its side of the quantum.
                let mut n = 0;
                while n < job.slice && !h.stop.load(Ordering::Relaxed) {
                    let chunk = job.chunk.min(job.slice - n);
                    #[cfg(all(target_arch = "x86_64", unix))]
                    let k = match unsafe { &mut *job.jit } {
                        Some(jit) => jit.run(cpu, view, chunk),
                        None => cpu.run(view, chunk),
                    };
                    #[cfg(not(all(target_arch = "x86_64", unix)))]
                    let k = cpu.run(view, chunk);
                    n += k;
                    if k == 0 || cpu.halted || (cpu.waiting && !cpu.irq_line) {
                        break;
                    }
                }
                h.result.store(n, Ordering::Relaxed);
                h.state.store(DONE, Ordering::Release);
            }
            QUIT => return,
            _ => {
                // Spin briefly (the next job usually follows soon), then
                // sleep until posted: spinning and yielding for long took
                // a host core from the CPU and GPU threads.
                idle += 1;
                if idle < 1 << 16 {
                    std::hint::spin_loop();
                } else {
                    h.parked.store(true, Ordering::SeqCst);
                    if h.state.load(Ordering::SeqCst) == IDLE {
                        std::thread::park_timeout(std::time::Duration::from_millis(5));
                    }
                    h.parked.store(false, Ordering::SeqCst);
                }
            }
        }
    }
}

impl AdspWorker {
    pub fn new(mem: *mut PhysMem, ape: ape::Shared) -> AdspWorker {
        let h = Arc::new(Handoff {
            state: AtomicU32::new(IDLE),
            stop: AtomicBool::new(false),
            parked: AtomicBool::new(false),
            result: AtomicU64::new(0),
            job: std::cell::UnsafeCell::new(None),
        });
        let now = Arc::new(AtomicU64::new(0));
        let h2 = h.clone();
        let t = std::thread::Builder::new().name("adsp".into()).spawn(move || worker(h2)).expect("spawn the ADSP thread");
        crate::info!("ADSP: running on its own thread");
        AdspWorker {
            view: Box::new(WorkerMem {
                mem,
                ape,
                clock: Clock { ticks: 0, ticks_per_us: 1 },
                now: now.clone(),
                sig: Signals::default(),
                pd: None,
                gen: 0,
                cache_gen: u64::MAX,
                cache: vec![(0, 0); SMMU_CACHE],
                excl_free: true,
                log: Vec::new(),
                unmapped: Default::default(),
            }),
            h,
            now,
            thread: t.thread().clone(),
            pending: false,
        }
    }

    /// Start the DSP on `slice` ticks. The caller must not touch `cpu` or
    /// `jit` until `join`.
    pub fn start(&mut self, cpu: &mut A9, #[cfg(all(target_arch = "x86_64", unix))] jit: &mut Option<crate::jit::A9Jit>, slice: u64, chunk: u64) {
        debug_assert!(!self.pending);
        let job = Job {
            cpu,
            #[cfg(all(target_arch = "x86_64", unix))]
            jit,
            view: &mut *self.view,
            slice,
            chunk: chunk.max(1),
        };
        self.h.stop.store(false, Ordering::Relaxed);
        // SAFETY: the worker is IDLE (every post is joined).
        unsafe { *self.h.job.get() = Some(job) };
        self.h.state.store(POSTED, Ordering::SeqCst);
        if self.h.parked.load(Ordering::SeqCst) {
            self.thread.unpark();
        }
        self.pending = true;
    }

    /// Wait for the DSP's slice; the number of instructions it ran.
    pub fn join(&mut self) -> Option<u64> {
        if !std::mem::take(&mut self.pending) {
            return None;
        }
        // In step with real hardware the DSP keeps its own pace: what it has
        // not done when the CPUs finish waits for its next quantum.
        if stop_early() {
            self.h.stop.store(true, Ordering::Relaxed);
        }
        let mut spins = 0u32;
        while self.h.state.load(Ordering::Acquire) != DONE {
            spins += 1;
            if spins < 1 << 14 {
                std::hint::spin_loop();
            } else {
                std::thread::yield_now();
            }
        }
        self.h.state.store(IDLE, Ordering::Relaxed);
        Some(self.h.result.load(Ordering::Relaxed))
    }
}

impl Drop for AdspWorker {
    fn drop(&mut self) {
        // The thread borrows the DSP: let it finish before anything goes.
        let _ = self.join();
        self.h.state.store(QUIT, Ordering::SeqCst);
        self.thread.unpark();
    }
}
