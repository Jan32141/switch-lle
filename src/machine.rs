//! The whole console: BPMP + 4×Cortex-A57 + SoC, and the scheduler that
//! interleaves them.
//!
//! Processors run round-robin in small time slices. One processor per slice
//! (the BPMP if it is running, otherwise the first active CCPLEX core) is
//! the "time master" and advances the global clock per instruction so that
//! busy-wait loops on TIMERUS / CNTPCT see time move smoothly.

use crate::bus::{AdspMem, Bus};
use crate::cpu::a9::A9;
use crate::cpu::a64::Core;
use crate::cpu::arm7::Arm7;
use crate::soc::evp;
use crate::soc::gic;

/// Set (e.g. from a Ctrl+C handler) to make `Machine::run` return.
pub static STOP_REQUESTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StopReason {
    /// Stopped on request (Ctrl+C).
    Interrupted,
    InstructionLimit,
    Reboot,
    PowerOff,
    /// Every processor is halted / waiting with no timer that could wake it.
    Idle,
    Breakpoint(String),
    CoreStopped(usize),
}

/// Display refresh period (60 Hz).
const VBLANK_PERIOD_US: u64 = 16_667;

/// PMC power-partition id of each CCPLEX core's CPU-execute (CE) domain:
/// CPU0 = CE0 (14), CPU1 = CE1 (9), CPU2 = CE2 (10), CPU3 = CE3 (11). Only
/// CE0 is powered at cold boot, so only CPU0 runs the single-core secure
/// monitor; the others come up when the kernel powers them to bring the core
/// online.
const CPU_PARTITION: [u32; 4] = [14, 9, 10, 11];

/// The display's refresh period: SL_REFRESH_HZ (default 30). Horizon draws
/// a frame per refresh, so a lower rate leaves more host time per frame
/// when drawing is the bottleneck (on the HOME menu, 30 Hz moves emulated
/// time about 1.6x faster than 60 Hz).
fn vblank_period_us() -> u64 {
    static P: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
    *P.get_or_init(|| {
        let hz: u64 = std::env::var("SL_REFRESH_HZ").ok().and_then(|v| v.parse().ok()).unwrap_or(30).clamp(1, 240);
        1_000_000 / hz
    })
}

pub struct Machine {
    pub bus: Bus,
    pub bpmp: Arm7,
    pub cores: Vec<Core>,
    /// The audio DSP (Cortex-A9), running once the host releases it.
    pub adsp: A9,
    adsp_slices: u64,
    /// Host time spent running the audio DSP (ns).
    pub adsp_ns: u64,
    /// SL_GPIO_AT: scripted GPIO input changes (emulated µs, port, pin,
    /// level), soonest last.
    gpio_script: Vec<(u64, usize, u32, bool)>,
    pub adsp_running: bool,
    /// Emulated time (µs) of the next ADSP PC sample (debug log).
    adsp_sample_us: u64,
    pub slice: u64,
    pub bpmp_started: bool,
    /// Whether each CCPLEX core's reset has been de-asserted but it has not
    /// yet started because its CPU power partition is still off. At cold boot
    /// package1ldr clears all four cores' resets at once, but only CPU0 is
    /// powered; the rest wait here until the kernel powers them on.
    ccplex_start_pending: [bool; 4],
    /// Emulated time (µs) of the next display vertical blank (60 Hz).
    next_vblank_us: u64,
    /// BPMP block translator (None = interpreter only).
    #[cfg(target_arch = "x86_64")]
    pub jit: Option<crate::jit::Jit>,
    #[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
    pub a64_jit: Option<crate::jit::A64Jit>,
    /// ADSP translator (SL_ADSP_JIT=1 while being verified).
    #[cfg(target_arch = "x86_64")]
    pub a9_jit: Option<crate::jit::A9Jit>,
    /// The DSP's own host thread (SL_ADSP_THREAD=1), made on first use.
    adsp_worker: Option<crate::adsp_worker::AdspWorker>,
    /// Slices left in the DSP worker's current quantum (0 = not running).
    adsp_left: u64,
    /// --serial: bytes typed on the host for UART-A. While set, a machine
    /// with nothing to do waits for them instead of stopping.
    pub serial_in: Option<std::sync::mpsc::Receiver<Vec<u8>>>,
    /// --serial: (host time, emulated µs) when pacing began. Idle time is
    /// then not skipped past the real clock, so a guest waiting for a key
    /// does not see hours go by (nor keeps a host core busy).
    serial_t0: Option<(std::time::Instant, u64)>,
}

/// SL_GPIO_AT=<ms>:<port><pin>=<0|1>,...: set GPIO inputs at those
/// emulated times (e.g. 40000:S3=0 pulls PS3 low at 40 s).
fn gpio_script() -> Vec<(u64, usize, u32, bool)> {
    let mut v: Vec<(u64, usize, u32, bool)> = std::env::var("SL_GPIO_AT")
        .unwrap_or_default()
        .split(',')
        .filter_map(|e| {
            let (at, what) = e.trim().split_once(':')?;
            let (pad, lvl) = what.split_once('=')?;
            let split = pad.find(|c: char| c.is_ascii_digit())?;
            let port = crate::soc::gpio::port_index(&pad[..split].to_ascii_uppercase());
            Some((at.parse::<u64>().ok()? * 1000, port, pad[split..].parse().ok()?, lvl == "1"))
        })
        .collect();
    v.sort_by(|a, b| b.0.cmp(&a.0));
    v
}

/// Instructions the DSP thread runs between looks at its stop flag
/// (SL_ADSP_CHUNK, default 128): the CPUs wait up to this long for it at
/// the end of each quantum.
fn adsp_chunk() -> u64 {
    static C: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
    *C.get_or_init(|| std::env::var("SL_ADSP_CHUNK").ok().and_then(|v| v.parse().ok()).unwrap_or(128))
}

impl Machine {
    pub fn new(mariko: bool, dram_size: u64) -> Machine {
        let mut bpmp = Arm7::new();
        bpmp.halted = true;
        let mut bus = Bus::new(mariko, dram_size);
        bus.sig.ccplex_in_reset = [true; 4];
        Machine {
            bus,
            bpmp,
            cores: (0..4).map(Core::new).collect(),
            adsp: A9::new(),
            adsp_slices: 0,
            adsp_ns: 0,
            adsp_running: false,
            adsp_sample_us: 0,
            slice: 256,
            bpmp_started: false,
            ccplex_start_pending: [false; 4],
            next_vblank_us: VBLANK_PERIOD_US,
            #[cfg(target_arch = "x86_64")]
            jit: None,
            #[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
            a64_jit: None,
            #[cfg(target_arch = "x86_64")]
            a9_jit: None,
            adsp_worker: None,
            gpio_script: gpio_script(),
            adsp_left: 0,
            serial_in: None,
            serial_t0: None,
        }
    }

    /// Hand bytes typed on the host to UART-A; with `wait`, block (in real
    /// time) until some arrive. False when the input has ended.
    fn take_serial_input(&mut self, wait: bool) -> bool {
        let Some(rx) = self.serial_in.as_ref() else { return false };
        let first = if wait {
            loop {
                if STOP_REQUESTED.load(std::sync::atomic::Ordering::Relaxed) {
                    return true;
                }
                match rx.recv_timeout(std::time::Duration::from_millis(50)) {
                    Ok(b) => break Some(b),
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => continue,
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => return false,
                }
            }
        } else {
            None
        };
        let mut data: Vec<u8> = first.unwrap_or_default();
        while let Ok(b) = rx.try_recv() {
            data.extend(b);
        }
        if !data.is_empty() {
            self.bus.dev.uart[0].feed(&data);
        }
        true
    }

    /// Translate BPMP code to host code instead of interpreting it.
    pub fn enable_jit(&mut self) {
        #[cfg(target_arch = "x86_64")]
        {
            self.jit = crate::jit::Jit::new();
            self.a64_jit = crate::jit::A64Jit::new();
            if crate::log::flag("SL_ADSP_JIT", true) {
                self.a9_jit = crate::jit::A9Jit::new();
            }
            if self.jit.is_none() || self.a64_jit.is_none() {
                crate::warn!("JIT: cannot map executable memory, using the interpreter");
            }
        }
        // On ARM hosts: the CPU cores only (BPMP and audio DSP interpreted).
        #[cfg(target_arch = "aarch64")]
        if crate::log::flag("SL_A64_JIT", true) {
            self.a64_jit = crate::jit::A64Jit::new();
            if self.a64_jit.is_none() {
                crate::warn!("JIT: cannot map executable memory, using the interpreter");
            }
        }
    }

    /// Start the BPMP at `pc` in ARM state, SVC mode.
    pub fn start_bpmp(&mut self, pc: u32) {
        self.bpmp.reset(pc);
        self.bpmp.halted = false;
        self.bpmp_started = true;
        self.bus.sig.bpmp_in_reset = false;
        self.bus.sig.bpmp_halted = false;
    }

    /// Start a CCPLEX core directly (bypassing the BPMP) at EL3.
    pub fn start_core(&mut self, core: usize, pc: u64) {
        self.cores[core].reset(pc);
        self.bus.sig.ccplex_in_reset[core] = false;
    }

    fn handle_signals(&mut self) {
        // A CCPLEX core released from reset starts at the AArch64 reset
        // vector -- but only once its CPU power partition is also on.
        // De-asserting reset alone is not enough: at cold boot package1ldr
        // clears the reset of all four cores at once, yet only CPU0's
        // partition (CE0) is powered, so CPU1..3 must wait until the Secure
        // Monitor / kernel powers them on (PWRGATE_TOGGLE). Starting them on
        // reset-release alone made all four run the single-core secure-monitor
        // init on one shared stack, corrupting it. A reset-release while
        // unpowered is remembered and honoured when power arrives.
        for c in 0..4 {
            if std::mem::take(&mut self.bus.sig.ccplex_reset_released[c]) {
                self.ccplex_start_pending[c] = true;
            }
            if self.ccplex_start_pending[c]
                && !self.bus.sig.ccplex_in_reset[c]
                && self.bus.dev.pmc.partition_powered(CPU_PARTITION[c])
            {
                let mut pc = self.bus.dev.sysreg.aa64_reset_vector();
                if pc == 0 {
                    pc = self.bus.dev.evp.get(evp::CPU_RESET_VECTOR) as u64;
                }
                crate::info!("CCPLEX core {} starting at {:#x}", c, pc);
                self.cores[c].reset(pc);
                self.ccplex_start_pending[c] = false;
            }
            if self.bus.sig.ccplex_in_reset[c] && !self.cores[c].halted {
                self.cores[c].halted = true;
            }
        }
        if std::mem::take(&mut self.bus.sig.bpmp_reset_released) {
            let pc = self.bus.dev.evp.get(evp::COP_RESET_VECTOR);
            crate::info!("BPMP restarting at {:#x}", pc);
            self.bpmp.reset(pc);
            self.bpmp_started = true;
        }
        if self.bus.sig.bpmp_wake_tick.is_some_and(|t| self.bus.clock.ticks >= t) {
            self.bus.sig.bpmp_wake_tick = None;
            self.bus.sig.bpmp_halted = false;
        }
        self.bpmp.halted = !self.bpmp_started || self.bus.sig.bpmp_in_reset || self.bus.sig.bpmp_halted;
        if std::mem::take(&mut self.bus.sig.adsp_reset_released) {
            let pc = self.bus.sig.adsp_reset_pc;
            crate::info!("ADSP: Cortex-A9 starting at {:#x}", pc);
            self.adsp.reset(pc);
            self.adsp_running = true;
        }

        // SEV / broadcast TLBI
        let sev = self.cores.iter_mut().any(|c| std::mem::take(&mut c.sev_request));
        if sev {
            for c in self.cores.iter_mut() {
                c.event_register = true;
            }
        }
        // Losing an exclusive reservation to another core's store wakes WFE.
        let events = std::mem::take(&mut self.bus.sig.monitor_events);
        for (i, c) in self.cores.iter_mut().enumerate() {
            if events & (1 << i) != 0 {
                c.event_register = true;
            }
        }
        for i in 0..self.cores.len() {
            if self.cores[i].tlbi_request.is_empty() {
                continue;
            }
            let ops = std::mem::take(&mut self.cores[i].tlbi_request);
            for (j, c) in self.cores.iter_mut().enumerate() {
                if j != i {
                    for &op in &ops {
                        c.tlb_invalidate(op);
                    }
                }
            }
        }
    }

    fn update_interrupts(&mut self) {
        self.bus.service_dma();
        for i in 0..self.bus.dev.sdmmc.len() {
            if self.bus.dev.sdmmc[i].tick(self.bus.clock.ticks) {
                self.bus.dev.update_sdmmc_irq(i);
            }
        }
        if self.bus.dev.gpu.finished_work() {
            self.bus.dev.update_syncpts();
        }
        let now = self.bus.clock.us();
        if now >= self.next_vblank_us {
            self.next_vblank_us = now + vblank_period_us();
            self.bus.dev.vblank();
        }
        // The TMR timers' interrupts (Linux' per-CPU clock events among them).
        if !crate::legacy!("TMR") {
            let tmr = self.bus.dev.timer.pending_mask(&self.bus.clock);
            for (n, &spi) in crate::soc::timer::SPI.iter().enumerate() {
                self.bus.dev.gic.set_spi(spi, tmr >> n & 1 != 0);
            }
        }
        let count = self.bus.clock.cntpct();
        for (i, core) in self.cores.iter().enumerate() {
            let t = core.timer_outputs(count);
            self.bus.dev.gic.set_ppi(i, gic::PPI_NS_PHYS_TIMER, t[0]);
            self.bus.dev.gic.set_ppi(i, gic::PPI_VIRT_TIMER, t[1]);
            self.bus.dev.gic.set_ppi(i, gic::PPI_HYP_TIMER, t[2]);
            self.bus.dev.gic.set_ppi(i, gic::PPI_SEC_PHYS_TIMER, t[3]);
        }
        for (i, core) in self.cores.iter_mut().enumerate() {
            let (irq, fiq) = self.bus.dev.gic.outputs(i);
            core.irq_line = irq;
            core.fiq_line = fiq;
        }
        let (irq, fiq) = self.bus.dev.ictlr.cop_outputs();
        self.bus.sig.bpmp_irq = irq;
        self.bus.sig.bpmp_fiq = fiq;
    }

    fn core_runnable(c: &Core) -> bool {
        !c.halted && !c.stopped && (!c.waiting || c.wakeup_pending() || c.event_register)
    }

    /// Wait for the DSP worker's quantum, if one is running; the
    /// instructions it ran. Afterwards the DSP's state may be used again.
    pub fn adsp_join(&mut self) -> u64 {
        self.adsp_left = 0;
        let t = std::time::Instant::now();
        let Some(n) = self.adsp_worker.as_mut().and_then(|w| w.join()) else {
            return 0;
        };
        // Only the time the CPUs wait for the DSP counts here.
        self.adsp_ns += t.elapsed().as_nanos() as u64;
        let line = self.bus.dev.ape.lock().host_irq_line();
        self.bus.dev.gic.set_spi(crate::soc::ape::HOST_IRQ, line);
        n
    }

    /// Run one scheduling slice. Returns false if nothing could run.
    pub fn run_slice(&mut self) -> bool {
        while self.gpio_script.last().is_some_and(|e| e.0 <= self.bus.clock.us()) {
            let (_, port, pin, level) = self.gpio_script.pop().unwrap();
            self.bus.dev.gpio.set_input(port, pin, level);
            // The bank's interrupt line follows (else it waits for the next
            // GPIO register write).
            self.bus.dev.update_gpio_irqs();
            let g = &self.bus.dev.gpio;
            crate::info!(
                "GPIO: input port {} pin {} set {} (SL_GPIO_AT): CNF {:#x} OE {:#x} INT_ENB {:#x} INT_LVL {:#x} INT_STA {:#x}",
                port, pin, if level { "high" } else { "low" }, g.regs[0][port], g.regs[1][port], g.regs[5][port], g.regs[6][port], g.regs[4][port]
            );
        }
        if self.bus.sig.adsp_reset_released {
            self.adsp_join();
        }
        self.handle_signals();
        self.update_interrupts();
        let start = self.bus.clock.ticks;
        let mut ran_any = false;
        let mut master_ticks = None;
        // SL_ADSP_DIV=n: give the ADSP only every n-th slice (it busy-polls
        // once booted, and nothing on screen depends on its speed).
        static ADSP_DIV: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
        let div = *ADSP_DIV.get_or_init(|| std::env::var("SL_ADSP_DIV").ok().and_then(|v| v.parse().ok()).unwrap_or(1).max(1));
        self.adsp_slices += 1;
        // On its own thread the DSP runs several slices at a time alongside
        // the CPUs (SL_ADSP_QUANTUM slices, default 8), joined afterwards.
        static ADSP_THREAD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        static ADSP_QUANTUM: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
        let threaded = *ADSP_THREAD.get_or_init(crate::adsp_worker::enabled);
        let quantum = *ADSP_QUANTUM.get_or_init(|| std::env::var("SL_ADSP_QUANTUM").ok().and_then(|v| v.parse().ok()).unwrap_or(8).max(1));
        if let Some(w) = &self.adsp_worker {
            w.now.store(start, std::sync::atomic::Ordering::Relaxed);
        }
        let adsp_turn = self.adsp_left == 0 && self.adsp_running && !self.adsp.halted && (threaded || self.adsp_slices % div == 0);
        if threaded && adsp_turn {
            self.bus.dev.ape.lock().update_timers(&self.bus.clock);
            self.adsp.irq_line = self.bus.dev.ape.lock().adsp_irq_line();
        }
        // A DSP waiting for an interrupt that is not there would only
        // return at once: no job for the worker this time.
        let adsp_turn = adsp_turn && !(threaded && self.adsp.waiting && !self.adsp.irq_line);
        if threaded && adsp_turn {
            if self.adsp_worker.is_none() {
                self.adsp_worker = Some(crate::adsp_worker::AdspWorker::new(&mut self.bus.mem, self.bus.dev.ape.clone()));
            }
            let budget = self.slice * quantum;
            let w = self.adsp_worker.as_mut().unwrap();
            w.view.clock = self.bus.clock.clone();
            w.view.pd = self.bus.dev.mc.smmu_client_pd(crate::soc::mc::MC_SMMU_APE_ASID).map(|p| p[0]);
            w.view.gen = self.bus.dev.mc.smmu_gen;
            #[cfg(target_arch = "x86_64")]
            w.start(&mut self.adsp, &mut self.a9_jit, budget, adsp_chunk());
            #[cfg(not(target_arch = "x86_64"))]
            w.start(&mut self.adsp, budget, adsp_chunk());
            self.adsp_left = quantum;
        }

        if !self.bpmp.halted {
            let n = self.run_bpmp_master();
            master_ticks = Some(n);
            ran_any |= n > 0;
        }
        for i in 0..self.cores.len() {
            if !Self::core_runnable(&self.cores[i]) {
                continue;
            }
            let n = if master_ticks.is_none() {
                let n = self.run_core_master(i);
                master_ticks = Some(n);
                n
            } else {
                self.run_core(i, self.slice)
            };
            // The SGI-yield flag applies only to the core that set it; don't
            // let it carry over and cut short the next core's turn.
            self.bus.sig.yield_master = false;
            ran_any |= n > 0;
        }
        // APE timers also interrupt the host (the AMISC timer).
        self.bus.dev.ape.lock().update_timers(&self.bus.clock);
        self.bus.dev.gic.set_spi(crate::soc::ape::HOST_IRQ, self.bus.dev.ape.lock().host_irq_line());
        if self.adsp_left > 0 {
            self.adsp_left -= 1;
            if self.adsp_left > 0 {
                // The DSP is still on its quantum: count it as running.
                ran_any = true;
            } else {
                let n = self.adsp_join();
                ran_any |= n > 0;
            }
        } else if adsp_turn {
            let t_adsp = std::time::Instant::now();
            let n = {
                self.adsp.irq_line = self.bus.dev.ape.lock().adsp_irq_line();
                #[cfg(target_arch = "x86_64")]
                let n = match &mut self.a9_jit {
                    Some(jit) => jit.run(&mut self.adsp, &mut AdspMem(&mut self.bus), self.slice),
                    None => self.adsp.run(&mut AdspMem(&mut self.bus), self.slice),
                };
                #[cfg(not(target_arch = "x86_64"))]
                let n = self.adsp.run(&mut AdspMem(&mut self.bus), self.slice);
                n
            };
            self.adsp_ns += t_adsp.elapsed().as_nanos() as u64;
            ran_any |= n > 0;
            let now = self.bus.clock.us();
            if now >= self.adsp_sample_us {
                self.adsp_sample_us = now + 50_000;
                crate::debug!(
                    "ADSP: sample pc {:#x}{} lr {:#x} cpsr {:#x} instr {} irq {}",
                    self.adsp.r[15],
                    if self.adsp.waiting { " (wfi)" } else { "" },
                    self.adsp.r[14],
                    self.adsp.cpsr,
                    self.adsp.instructions,
                    self.adsp.irq_line
                );
            }
        }
        // Keep time moving at one slice per round even if the master stopped early.
        let target = start + self.slice;
        if ran_any && self.bus.clock.ticks < target {
            self.bus.clock.ticks = target;
        }
        ran_any
    }

    fn run_bpmp_master(&mut self) -> u64 {
        #[cfg(target_arch = "x86_64")]
        let n = match &mut self.jit {
            Some(jit) if !self.bpmp.trace && self.bpmp.breakpoints.is_empty() => {
                jit.run(&mut self.bpmp, &mut self.bus, self.slice)
            }
            _ => self.bpmp.run_ticking(&mut self.bus, self.slice, true),
        };
        #[cfg(not(target_arch = "x86_64"))]
        let n = self.bpmp.run_ticking(&mut self.bus, self.slice, true);
        if self.bus.sig.bpmp_halted || self.bus.sig.bpmp_in_reset {
            self.bpmp.halted = true;
        }
        n
    }

    /// Run core `i` for about `n` instructions (translated when possible).
    fn run_core(&mut self, i: usize, n: u64) -> u64 {
        #[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
        let k = match &mut self.a64_jit {
            Some(jit) => jit.run(&mut self.cores[i], &mut self.bus, n),
            None => self.cores[i].run(&mut self.bus, n),
        };
        #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
        let k = self.cores[i].run(&mut self.bus, n);
        if !self.bus.dev.gic.sgi_log.is_empty() {
            self.log_sgis();
        }
        k
    }

    /// SL_SGI_LOG: the SGIs a core sent, with what it was doing (its last
    /// exception: for a system call, ESR_EL1 holds the SVC number).
    fn log_sgis(&mut self) {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        for (src, id, mask) in std::mem::take(&mut self.bus.dev.gic.sgi_log) {
            // Only those to the cores applications run on (0-2).
            if mask & 7 == 0 || N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) >= 20000 {
                continue;
            }
            let c = &self.cores[src];
            let asid = c.ttbr0[1] >> 48;
            let esr = c.esr[1];
            let what = if esr >> 26 == 0x15 { format!("svc {:#x}", esr & 0xffff) } else { format!("esr {:#x}", esr) };
            crate::info!(
                "SGI {} core{} -> {:#06b} at {} ms: from {} (asid {:#x}) {}, elr {:#x}, pc {:#x} EL{}",
                id,
                src,
                mask,
                self.bus.clock.us() / 1000,
                crate::cpu::a64::svcstate::name_of(asid),
                asid,
                what,
                c.elr[1],
                c.pc,
                c.el
            );
        }
    }

    /// Run the master core for a slice, in chunks of SL_CHUNK instructions
    /// (default: the whole slice) with the clock advanced after each.
    fn run_core_master(&mut self, i: usize) -> u64 {
        fn chunk() -> u64 {
            static C: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
            *C.get_or_init(|| std::env::var("SL_CHUNK").ok().and_then(|v| v.parse().ok()).unwrap_or(u64::MAX))
        }
        let mut n = 0;
        while n < self.slice {
            let k = self.run_core(i, chunk().min(self.slice - n));
            // Stopped on a breakpoint: running it again would step past.
            if k == 0 || self.cores[i].hit_breakpoint {
                break;
            }
            n += k;
            self.bus.clock.ticks += k;
            // The core sent an inter-core SGI and yielded: end its turn so
            // this slice goes on to run the target cores, which take the SGI
            // before the sender runs again.
            if self.bus.sig.yield_master {
                self.bus.sig.yield_master = false;
                break;
            }
        }
        n
    }

    /// Cores spinning on a register that only time changes (a syncpoint
    /// the display or GPU will advance): when nothing else can run, move
    /// the clock on to the next event (display refresh, timer, storage,
    /// audio DSP timer), as if the loop had run until then.
    fn skip_poll_wait(&mut self) {
        let waiting = std::mem::take(&mut self.bus.sig.poll_wait);
        if !self.bpmp.halted {
            return;
        }
        let others_busy = self.cores.iter().enumerate().any(|(i, c)| waiting & (1 << i) == 0 && Self::core_runnable(c));
        if others_busy {
            return;
        }
        let now = self.bus.clock.ticks;
        let vblank = self.next_vblank_us * self.bus.clock.ticks_per_us;
        let timer = self
            .cores
            .iter()
            .filter(|c| !c.halted && !c.stopped)
            .filter_map(|c| c.next_timer_deadline())
            .map(|d| now + self.bus.clock.ticks_until_cnt(d))
            .min();
        let storage = self.bus.dev.sdmmc.iter().filter_map(|s| s.next_event()).min();
        let adsp = self.bus.dev.ape.lock().next_timer_tick(&self.bus.clock);
        let next = [Some(vblank), timer, storage, adsp].into_iter().flatten().min().unwrap_or(now);
        if next > now {
            self.bus.clock.ticks = next;
        }
    }

    /// When everything waits, jump the clock forward to the next timer event.
    fn fast_forward(&mut self) -> bool {
        if !self.bpmp.halted {
            return false;
        }
        let deadline =
            self.cores.iter().filter(|c| !c.halted && !c.stopped).filter_map(|c| c.next_timer_deadline()).min();
        let timer = deadline.map(|d| self.bus.clock.ticks_until_cnt(d));
        // A storage transfer finishing also wakes things up.
        let storage = self.bus.dev.sdmmc.iter().filter_map(|s| s.next_event()).min();
        let storage = storage.map(|t| t.saturating_sub(self.bus.clock.ticks));
        let adsp = self.bus.dev.ape.lock().next_timer_tick(&self.bus.clock);
        let adsp = adsp.map(|t| t.saturating_sub(self.bus.clock.ticks));
        // A TMR timer expiring (its interrupt may wake a core).
        let tmr = if crate::legacy!("TMR") { None } else { self.bus.dev.timer.next_expiry(&self.bus.clock) };
        let timer = [timer, tmr].into_iter().flatten().min();
        // A byte arriving on a serial line.
        let rx = self.bus.dev.uart.iter().filter_map(|u| u.next_rx_us()).min();
        let rx = rx.map(|t| (t * self.bus.clock.ticks_per_us).saturating_sub(self.bus.clock.ticks));
        let timer = [timer, rx].into_iter().flatten().min();
        // A timed BPMP halt ending.
        let bpmp = self.bus.sig.bpmp_wake_tick.filter(|_| self.bus.sig.bpmp_halted).map(|t| t.saturating_sub(self.bus.clock.ticks));
        match [timer, storage, adsp, bpmp].into_iter().flatten().min() {
            Some(wait) => {
                self.bus.clock.ticks += wait.max(1);
                true
            }
            None => false,
        }
    }

    pub fn run(&mut self, max_instructions: Option<u64>) -> StopReason {
        let r = self.run_inner(max_instructions);
        // The caller may look at the DSP: finish its quantum.
        self.adsp_join();
        r
    }

    fn run_inner(&mut self, max_instructions: Option<u64>) -> StopReason {
        loop {
            if STOP_REQUESTED.load(std::sync::atomic::Ordering::Relaxed) {
                return StopReason::Interrupted;
            }
            if self.bus.sig.reboot_requested {
                return StopReason::Reboot;
            }
            if self.bus.sig.poweroff_requested {
                return StopReason::PowerOff;
            }
            // A watchdog fires its system reset once its timeout elapses, even
            // while a core busy-spins (`b .`) rather than halting. PMC scratch
            // is preserved and RST_STATUS reports a watchdog reset, so the next
            // boot phase resumes.
            if self.bus.dev.timer.watchdog_reset_due(&self.bus.clock) {
                self.bus.dev.timer.disarm_watchdogs();
                self.bus.sig.watchdog_reset = true;
                return StopReason::Reboot;
            }
            if let Some(max) = max_instructions {
                if self.total_instructions() >= max {
                    return StopReason::InstructionLimit;
                }
            }
            if self.serial_in.is_some() {
                self.take_serial_input(false);
            }
            crate::soc::uart::net::take_input(&mut self.bus.dev.uart);
            let slice_start = self.bus.clock.us();
            let ran = self.run_slice();
            // SL_SVC_STATE: charge the slice to the thread each core runs
            // in EL0, to spot busy loops.
            if crate::cpu::a64::svcstate::enabled() {
                let delta = self.bus.clock.us().saturating_sub(slice_start);
                for c in &self.cores {
                    if c.el == 0 && !c.halted && !c.waiting {
                        crate::cpu::a64::svcstate::sample(c.id, c.ttbr0[1] >> 48, c.tpidrro_el0, c.pc, delta);
                    }
                }
            }
            if self.bus.sig.poll_wait != 0 {
                self.skip_poll_wait();
            }
            if self.bpmp.hit_breakpoint {
                return StopReason::Breakpoint(format!("BPMP at {:#x}", self.bpmp.pc()));
            }
            for c in &self.cores {
                if c.hit_breakpoint {
                    return StopReason::Breakpoint(format!("core{} at {:#x}", c.id, c.pc));
                }
                if c.stopped {
                    return StopReason::CoreStopped(c.id);
                }
            }
            if !ran {
                self.handle_signals();
                self.update_interrupts();
                self.bus.dev.ape.lock().update_timers(&self.bus.clock);
                self.bus.dev.gic.set_spi(crate::soc::ape::HOST_IRQ, self.bus.dev.ape.lock().host_irq_line());
                self.adsp.irq_line = self.bus.dev.ape.lock().adsp_irq_line();
                let adsp_runnable = self.adsp_running && !self.adsp.halted && (!self.adsp.waiting || self.adsp.irq_line);
                let any_runnable = !self.bpmp.halted || self.cores.iter().any(Self::core_runnable) || adsp_runnable;
                if any_runnable {
                    continue;
                }
                // Everything waits, likely on the GPU: let it finish before
                // time jumps ahead (drawing takes no emulated time).
                if self.bus.dev.gpu.busy() {
                    self.bus.dev.gpu.wait_idle();
                    continue;
                }
                if self.serial_in.is_some() {
                    // Interactive: idle time passes no faster than real time.
                    let now = self.bus.clock.us();
                    let (t0, e0) = *self.serial_t0.get_or_insert((std::time::Instant::now(), now));
                    let real = e0 + t0.elapsed().as_micros() as u64;
                    if now > real {
                        let wait = std::time::Duration::from_micros((now - real).min(50_000));
                        if let Some(rx) = self.serial_in.as_ref() {
                            match rx.recv_timeout(wait) {
                                Ok(b) => self.bus.dev.uart[0].feed(&b),
                                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                                    self.serial_in = None; // input ended: run on unpaced
                                }
                                Err(_) => {}
                            }
                        }
                        continue;
                    }
                }
                if !self.fast_forward() {
                    // Waiting for someone to type?
                    if self.serial_in.is_some() && self.take_serial_input(true) {
                        continue;
                    }
                    // Nothing can make progress. If a system watchdog was
                    // armed and never disabled or pet, it fires now: a
                    // bootloader phase that armed it and then halted gets the
                    // reset it was waiting for (PMC scratch preserved,
                    // RST_STATUS = watchdog) so its next phase can resume.
                    if self.bus.dev.timer.any_watchdog_armed() {
                        self.bus.dev.timer.disarm_watchdogs();
                        self.bus.sig.watchdog_reset = true;
                        return StopReason::Reboot;
                    }
                    return StopReason::Idle;
                }
            }
        }
    }

    pub fn total_instructions(&self) -> u64 {
        self.bpmp.instructions + self.cores.iter().map(|c| c.instructions).sum::<u64>()
    }

    /// All text written to a UART so far.
    pub fn uart_output(&self, port: usize) -> String {
        String::from_utf8_lossy(&self.bus.dev.uart[port].output).into_owned()
    }

    pub fn flush_uarts(&mut self) {
        for u in self.bus.dev.uart.iter_mut() {
            u.flush_line();
        }
    }
}
