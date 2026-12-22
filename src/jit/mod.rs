//! Dynamic binary translation for the BPMP and the Cortex-A57 cores.
//!
//! Guest code is translated block by block into host code (x86-64 only) and
//! cached. The JIT produces exactly the same architectural state and device
//! timing as the interpreter; it only removes decode and dispatch overhead.

pub mod code_pages;

#[cfg(target_arch = "x86_64")]
pub mod a64;
#[cfg(target_arch = "x86_64")]
pub mod a9;
#[cfg(target_arch = "x86_64")]
pub mod arm7;
#[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
pub mod exec_mem;
#[cfg(target_arch = "aarch64")]
pub mod arm64;
#[cfg(target_arch = "aarch64")]
pub use arm64::A64Jit;
#[cfg(target_arch = "x86_64")]
pub mod x86;

#[cfg(all(target_arch = "x86_64", test))]
mod tests;

#[cfg(target_arch = "x86_64")]
pub use imp::{fast_miss_report, A64Jit, A9Jit, Jit};

#[cfg(target_arch = "x86_64")]
mod imp {
    use super::a64::{self, A64BlockFn, A64Ctx, HEntry, HostTlb, LinkCell, LinkCells, HTLB_ENTRIES, HTLB_SETS};
    use super::arm7::{cache_index, compile, BlockFn, CacheEntry, JitCtx, CACHE_BITS, CACHE_EMPTY};
    use crate::cpu::a64::mmu::Access;
    use crate::cpu::a64::Core;
    use crate::cpu::a9::A9;
    use super::exec_mem::ExecMem;
    use crate::bus::Bus;
    use crate::cpu::arm7::Arm7;
    use crate::soc::map::{DRAM_BASE, IRAM_BASE, IRAM_SIZE, TZRAM_BASE, TZRAM_SIZE};
    use crate::soc::IntMap;

    const CODE_SIZE: usize = 64 << 20;
    /// A64 code memory (reserved; pages are only backed once written).
    /// A full system boot translates ~260k distinct blocks (~700 bytes
    /// each): with 64 MiB the cache filled and was thrown away five times
    /// before the HOME menu, every hot block translated again each time.
    const A64_CODE_SIZE: usize = 512 << 20;

    #[derive(Clone, Copy)]
    struct Block {
        code: *const u8,
        body: *const u8,
    }

    pub struct Jit {
        mem: ExecMem,
        /// Keyed by guest PC with bit 0 set for Thumb.
        blocks: IntMap<u32, Block>,
        /// Blocks starting in each 4 KiB guest page (blocks never cross pages).
        page_blocks: IntMap<u32, Vec<u32>>,
        /// Direct-mapped cache in front of `blocks`; generated code uses it
        /// to jump from block to block without returning here.
        cache: Box<[CacheEntry]>,
        prologue_len: usize,
        pub blocks_compiled: u64,
    }

    impl Jit {
        /// None when executable memory cannot be mapped.
        pub fn new() -> Option<Jit> {
            let empty = CacheEntry { key: CACHE_EMPTY, _pad: 0, body: 0 };
            Some(Jit {
                mem: ExecMem::named(CODE_SIZE, "BPMP JIT")?,
                blocks: IntMap::default(),
                page_blocks: IntMap::default(),
                cache: vec![empty; 1 << CACHE_BITS].into_boxed_slice(),
                prologue_len: 0,
                blocks_compiled: 0,
            })
        }

        fn flush(&mut self, bus: &mut Bus) {
            self.blocks.clear();
            self.page_blocks.clear();
            self.cache.iter_mut().for_each(|e| e.key = CACHE_EMPTY);
            bus.mem.code_pages.clear_all();
            self.mem.reset();
        }

        fn invalidate_dirty(&mut self, bus: &mut Bus) {
            for page in bus.mem.code_pages.take_dirty() {
                if let Some(keys) = self.page_blocks.remove(&page) {
                    for k in keys {
                        self.blocks.remove(&k);
                        let e = &mut self.cache[cache_index(k)];
                        if e.key == k {
                            e.key = CACHE_EMPTY;
                        }
                    }
                }
            }
        }

        fn translatable(bus: &Bus, pc: u32) -> bool {
            let a = pc as u64;
            (IRAM_BASE..IRAM_BASE + IRAM_SIZE).contains(&a) || (a >= DRAM_BASE && a < DRAM_BASE + bus.mem.dram.size())
        }

        fn lookup(&mut self, bus: &mut Bus, pc: u32, thumb: bool) -> Option<*const u8> {
            let key = pc | thumb as u32;
            let slot = cache_index(key);
            if self.cache[slot].key == key {
                // Every block starts with the same prologue.
                return Some((self.cache[slot].body as usize - self.prologue_len) as *const u8);
            }
            let block = match self.blocks.get(&key) {
                Some(b) => *b,
                None => {
                    if !Self::translatable(bus, pc) {
                        return None;
                    }
                    let c = compile(bus, pc, thumb, self.cache.as_ptr());
                    debug_assert!(self.prologue_len == 0 || self.prologue_len == c.body);
                    self.prologue_len = c.body;
                    let code = match self.mem.push(&c.code) {
                        Some(p) => p,
                        None => {
                            self.flush(bus);
                            self.mem.push(&c.code)?
                        }
                    };
                    // SAFETY: body is an offset inside the pushed code.
                    let block = Block { code, body: unsafe { code.add(c.body) } };
                    self.blocks.insert(key, block);
                    let page = pc >> 12;
                    self.page_blocks.entry(page).or_default().push(key);
                    bus.mem.code_pages.mark(page);
                    self.blocks_compiled += 1;
                    block
                }
            };
            self.cache[slot] = CacheEntry { key, _pad: 0, body: block.body as u64 };
            Some(block.code)
        }

        /// Run up to `budget` BPMP instructions, ticking the clock once per
        /// instruction (same contract as `Arm7::run_ticking(.., true)`).
        pub fn run(&mut self, cpu: &mut Arm7, bus: &mut Bus, budget: u64) -> u64 {
            let mut done = 0u64;
            // Exclusive monitors are only armed by the A57 cores, which do
            // not run during this call.
            let fast_stores = bus.exclusive.iter().all(|&e| e == crate::bus::NO_EXCLUSIVE) as u32;
            while done < budget {
                if cpu.halted || bus.sig.bpmp_halted || bus.sig.bpmp_in_reset {
                    break;
                }
                if (bus.sig.bpmp_irq || bus.sig.bpmp_fiq) && cpu.check_interrupts(bus) {
                    continue;
                }
                if bus.mem.code_pages.has_dirty() {
                    self.invalidate_dirty(bus);
                }
                let pc = cpu.r[15];
                match self.lookup(bus, pc, cpu.thumb()) {
                    Some(code) => {
                        let mut ctx = JitCtx { cpu, bus, fast_stores };
                        let left = (budget - done).min(u32::MAX as u64) as u32;
                        // SAFETY: the code was generated by `compile` for this
                        // CPU state layout; ctx outlives the call.
                        let n = unsafe {
                            let f: BlockFn = std::mem::transmute(code);
                            f(&mut ctx, left)
                        };
                        done += n as u64;
                    }
                    None => {
                        cpu.step(bus);
                        bus.clock.ticks += 1;
                        done += 1;
                    }
                }
            }
            cpu.instructions += done;
            done
        }
    }

    const FAST_ENTRIES: usize = 1 << 15;

    /// SL_JIT_STATS=1: count A64 fast-table misses by reason (see
    /// `fast_miss_report`).
    fn stats_enabled() -> bool {
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *ON.get_or_init(|| std::env::var_os("SL_JIT_STATS").is_some())
    }

    static FAST_MISSES: [std::sync::atomic::AtomicU64; 12] = [const { std::sync::atomic::AtomicU64::new(0) }; 12];

    /// A64 fast-table misses: other pc in the slot, other mode or ASID,
    /// ASID invalidated, TLB generation, JIT epoch.
    pub fn fast_miss_report() -> [u64; 12] {
        std::array::from_fn(|i| FAST_MISSES[i].load(std::sync::atomic::Ordering::Relaxed))
    }

    #[derive(Clone, Copy)]
    struct FastEntry {
        pc: u64,
        mode: u8,
        asid: u16,
        /// `asid_epoch[asid]` when the entry was made.
        aepoch: u32,
        tlb_gen: u64,
        epoch: u64,
        code: *const u8,
        /// The physical address the block was translated from.
        pa: u64,
    }

    impl Default for FastEntry {
        fn default() -> Self {
            FastEntry { pc: u64::MAX, mode: 0, asid: 0, aepoch: 0, tlb_gen: 0, epoch: 0, code: std::ptr::null(), pa: u64::MAX }
        }
    }

    /// Translated code for the A57 cores (shared by all four).
    pub struct A64Jit {
        mem: ExecMem,
        /// Keyed by (VA, PA, EL | SPSel << 2).
        blocks: crate::soc::FxMap<(u64, u64, u8), *const u8>,
        /// Block keys per physical page (blocks never cross pages).
        page_blocks: crate::soc::FxMap<u64, Vec<(u64, u64, u8)>>,
        /// Host TLB per core.
        /// Host TLBs per core, one per recently run address space (ASID):
        /// switching processes picks the matching one instead of emptying
        /// the only one.
        htlb: Vec<Vec<Box<HostTlb>>>,
        /// Per core: the next host TLB to reuse.
        htlb_next: [usize; 4],
        /// Per core: indirect branch targets (see `a64::JEntry`).
        jtable: Vec<Box<[a64::JEntry]>>,
        /// Direct-mapped block cache per core in front of the translation
        /// and the map: valid while the core's TLB generation and `epoch`
        /// (bumped whenever blocks are dropped) are unchanged.
        fast: Vec<Vec<FastEntry>>,
        /// Per core, per ASID: bumped by TLBI ASIDE1 to retire fast entries.
        asid_epoch: Vec<Vec<u32>>,
        /// Per core and ASID: the code pages translated blocks came from
        /// (VA page -> PA page), to tell whether a TLB invalidate of the
        /// address space moved any code.
        asid_code: Vec<crate::soc::FxMap<u16, crate::soc::FxMap<u64, u64>>>,
        epoch: u64,
        /// Code-page marks seen (new code pages drop all write entries).
        pub blocks_compiled: u64,
        /// Direct-exit link cells of the translated blocks.
        cells: LinkCells,
        chain_offset: usize,
    }

    /// Instructions a chain of linked blocks may run before returning to
    /// the dispatcher (bounds interrupt latency).
    const CHAIN_BUDGET: u64 = 4096;

    impl A64Jit {
        pub fn new() -> Option<A64Jit> {
            Some(A64Jit {
                mem: ExecMem::named(A64_CODE_SIZE, "CPU (A64) JIT")?,
                blocks: Default::default(),
                page_blocks: Default::default(),
                htlb: (0..4).map(|_| (0..HTLB_SETS).map(|_| HostTlb::new()).collect()).collect(),
                htlb_next: [0; 4],
                jtable: (0..4).map(|_| vec![a64::JEntry::default(); a64::JTABLE_ENTRIES].into_boxed_slice()).collect(),
                fast: (0..4).map(|_| vec![FastEntry::default(); FAST_ENTRIES]).collect(),
                asid_epoch: (0..4).map(|_| vec![0; 1 << 16]).collect(),
                asid_code: (0..4).map(|_| Default::default()).collect(),
                epoch: 1,
                blocks_compiled: 0,
                cells: LinkCells::new(1 << 20),
                chain_offset: a64::chain_offset(),
            })
        }

        fn flush(&mut self, bus: &mut Bus) {
            self.epoch += 1;
            for t in self.htlb.iter_mut().flatten() {
                t.clear();
            }
            self.blocks.clear();
            self.page_blocks.clear();
            bus.mem.code_pages_a64.clear_all();
            for m in self.asid_code.iter_mut() {
                m.clear();
            }
            self.mem.reset();
            self.cells.reset();
        }

        fn invalidate_dirty(&mut self, bus: &mut Bus) {
            let mut dropped = false;
            for page in bus.mem.code_pages_a64.take_dirty() {
                if let Some(keys) = self.page_blocks.remove(&(page as u64)) {
                    dropped |= !keys.is_empty();
                    for k in keys {
                        self.blocks.remove(&k);
                    }
                }
            }
            // The fast caches stay valid unless blocks were dropped.
            if dropped {
                self.epoch += 1;
            }
        }

        /// TLBI by VA: forget the host TLB entries and fast-table blocks of
        /// those pages (the TLB generation is not bumped for these).
        fn invalidate_va_pages(&mut self, core: &mut Core) {
            let id = core.id & 3;
            for page in std::mem::take(&mut core.tlbi_pages) {
                let idx = (page as usize) & (HTLB_ENTRIES - 1);
                for t in self.htlb[id].iter_mut() {
                    t.r[idx] = HEntry::default();
                    t.w[idx] = HEntry::default();
                }
                // The fast-table slots of every pc in the page.
                for k in 0..1024u64 {
                    let low = (page << 12 | k << 2) & ((1 << 56) - 1);
                    for pc in [low, low | 0xff00_0000_0000_0000] {
                        let slot = (((pc >> 2) ^ (pc >> 16) ^ (pc >> 30)) as usize) & (FAST_ENTRIES - 1);
                        let f = &mut self.fast[id][slot];
                        if (f.pc >> 12) & ((1 << 44) - 1) == page {
                            f.pc = u64::MAX;
                        }
                    }
                }
            }
        }

        /// What decides which block a pc runs: JIT epoch, mode (EL, SP
        /// selection), address space and its invalidation epoch, TLB
        /// generation.
        fn stamp(&self, core: &Core) -> u64 {
            // As in `lookup`: only user-space code depends on the address
            // space; kernel code (high VAs, shared by every process) links
            // under any ASID. Chains never cross between the two (that
            // takes an exception or ERET, which end blocks).
            let asid = if core.pc >> 63 == 0 && core.el <= 1 { core.cur_asid() } else { 0xffff };
            let mut h = self.epoch;
            for v in [(core.el | (core.spsel as u8) << 2) as u64, asid as u64, self.asid_epoch[core.id & 3][asid as usize] as u64, core.tlb.gen] {
                h = (h ^ v).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(29);
            }
            h | 1
        }

        fn lookup(&mut self, core: &mut Core, bus: &mut Bus) -> Option<A64BlockFn> {
            if stats_enabled() {
                FAST_MISSES[5].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
            let pc = core.pc;
            if pc & 3 != 0 {
                return None;
            }
            // No block (nor fast-table entry, which translated code jumps
            // through) at or just before a breakpoint: the interpreter
            // steps there and stops on it.
            if core.breakpoints.iter().any(|&t| t.wrapping_sub(pc) < (a64::MAX_BLOCK * 4) as u64) {
                return None;
            }
            let mode = core.el | (core.spsel as u8) << 2;
            let slot = (((pc >> 2) ^ (pc >> 16) ^ (pc >> 30)) as usize) & (FAST_ENTRIES - 1);
            let f = self.fast[core.id & 3][slot];
            // User code is per address space; kernel code is shared.
            let asid = if pc >> 63 == 0 && core.el <= 1 { core.cur_asid() } else { 0xffff };
            let aepoch = self.asid_epoch[core.id & 3][asid as usize];
            if f.pc == pc && f.mode == mode && f.asid == asid && f.aepoch == aepoch && f.tlb_gen == core.tlb.gen && f.epoch == self.epoch {
                // SAFETY: generated by `a64::compile` with this signature.
                return Some(unsafe { std::mem::transmute::<*const u8, A64BlockFn>(f.code) });
            }
            if stats_enabled() {
                use std::sync::atomic::Ordering::Relaxed;
                let reason = if f.pc != pc {
                    0
                } else if f.mode != mode || f.asid != asid {
                    1
                } else if f.aepoch != aepoch {
                    2
                } else if f.tlb_gen != core.tlb.gen {
                    3
                } else {
                    4
                };
                FAST_MISSES[reason].fetch_add(1, Relaxed);
            }
            let pa = core.translate_raw(bus, pc, Access::Exec, core.el).ok()?;
            // Only the address space's TLB was invalidated (Horizon does that
            // whenever it changes a mapping): if this pc still translates to
            // the same place, the block holds.
            if f.pc == pc && f.mode == mode && f.asid == asid && f.tlb_gen == core.tlb.gen && f.epoch == self.epoch && f.pa == pa {
                self.fast[core.id & 3][slot].aepoch = aepoch;
                // SAFETY: as above.
                return Some(unsafe { std::mem::transmute::<*const u8, A64BlockFn>(f.code) });
            }
            if !bus.is_ram(pa) && !(TZRAM_BASE..TZRAM_BASE + TZRAM_SIZE).contains(&pa) {
                return None;
            }
            let key = (pc, pa, mode);
            let code = match self.blocks.get(&key) {
                Some(c) => *c,
                None => {
                    let mut c = a64::compile(core, bus, pc, pa, &mut self.cells);
                    let code = match self.mem.push(&c.code) {
                        Some(p) => p,
                        None => {
                            crate::info!("A64 JIT: code memory full after {} blocks; starting over", self.blocks_compiled);
                            self.flush(bus);
                            c = a64::compile(core, bus, pc, pa, &mut self.cells);
                            self.mem.push(&c.code)?
                        }
                    };
                    if stats_enabled() {
                        use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
                        static SEEN: std::sync::Mutex<Option<std::collections::HashSet<(u64, u64, u8)>>> = std::sync::Mutex::new(None);
                        static AGAIN: AtomicU64 = AtomicU64::new(0);
                        let mut g = SEEN.lock().unwrap();
                        let set = g.get_or_insert_with(Default::default);
                        if !set.insert(key) {
                            AGAIN.fetch_add(1, Relaxed);
                        }
                        if self.blocks_compiled % 50000 == 0 {
                            eprintln!("JITSTAT compiled {} distinct {} again {}", self.blocks_compiled, set.len(), AGAIN.load(Relaxed));
                        }
                    }
                    if crate::hostprof::enabled() {
                        let words = (0..c.len as u64).map(|k| bus.read(pa + 4 * k, 4, core.id) as u32).collect();
                        crate::hostprof::note_block(code as usize, c.code.len(), pc, words);
                    }
                    self.blocks.insert(key, code);
                    self.page_blocks.entry(pa >> 12).or_default().push(key);
                    bus.mem.code_pages_a64.mark((pa >> 12) as u32);
                    self.blocks_compiled += 1;
                    code
                }
            };
            self.fast[core.id & 3][slot] = FastEntry { pc, mode, asid, aepoch, tlb_gen: core.tlb.gen, epoch: self.epoch, code, pa };
            if asid != 0xffff {
                self.asid_code[core.id & 3].entry(asid).or_default().insert(pc >> 12, pa >> 12);
            }
            // SAFETY: generated by `a64::compile` with this signature.
            Some(unsafe { std::mem::transmute::<*const u8, A64BlockFn>(code) })
        }

        /// Run up to about `n` instructions (blocks run to their end), with
        /// the same contract as `Core::run`.
        pub fn run(&mut self, core: &mut Core, bus: &mut Bus, n: u64) -> u64 {
            if core.sync_mod_tracepoints() {
                // Blocks chained past the new tracepoints: start over.
                self.flush(bus);
            }
            if core.trace || core.trace_el0.is_some() || !core.watch.is_empty()
                || core.trace_el0_at.is_some_and(|(pc, _)| {
                    pc != 0 || crate::soc::brcm_fw::TRACE_REQUESTED.load(std::sync::atomic::Ordering::Relaxed)
                })
            {
                return core.run(bus, n);
            }
            // Debugging hooks need the interpreter around their pcs (usually
            // there are none: then nothing is collected).
            use crate::cpu::a64::alloc_hack;
            let any_hooks = !(core.tracepoints.is_empty()
                && core.breakpoints.is_empty()
                && core.dumps.is_empty()
                && alloc_hack::pcs().is_empty()
                && alloc_hack::skip_pcs().is_empty()
                && alloc_hack::ret_pcs().is_empty()
                && alloc_hack::jumps().is_empty());
            let hooks: Vec<u64> = if !any_hooks { Vec::new() } else { core
                .tracepoints
                .iter()
                // Breakpoints too: translated code runs up to them.
                .chain(core.breakpoints.iter())
                .chain(core.dumps.iter().map(|d| &d.0))
                .chain(crate::cpu::a64::alloc_hack::pcs())
                .chain(crate::cpu::a64::alloc_hack::skip_pcs())
                .chain(crate::cpu::a64::alloc_hack::ret_pcs())
                .chain(crate::cpu::a64::alloc_hack::jumps().iter().map(|j| &j.0))
                .copied()
                .collect() };
            let mut done = 0;
            while done < n && !core.stopped {
                if core.halted {
                    break;
                }
                // Yield after sending an inter-core SGI so the targets can
                // take it (the scheduler clears the flag before running them).
                if bus.sig.yield_master {
                    break;
                }
                // A trace switched on meanwhile (SL_TRACE_SVC): interpret.
                if core.trace {
                    done += core.run(bus, n - done);
                    break;
                }
                if core.fault_dump.is_some() {
                    core.log_fault_dump(bus);
                }
                if core.waiting {
                    if core.wakeup_pending() || core.event_register {
                        core.waiting = false;
                        core.event_register = false;
                    } else {
                        break;
                    }
                }
                if core.irq_line || core.fiq_line || bus.dev.gic.changes() != core.gic_seen {
                    core.refresh_irq_lines(bus);
                    if core.check_interrupts() {
                        continue;
                    }
                }
                if bus.mem.code_pages_a64.has_dirty() {
                    self.invalidate_dirty(bus);
                }
                if !core.tlbi_pages.is_empty() {
                    self.invalidate_va_pages(core);
                }
                if !core.tlbi_asids.is_empty() {
                    let id = core.id & 3;
                    for a in std::mem::take(&mut core.tlbi_asids) {
                        // Horizon invalidates an address space whenever it
                        // changes a mapping, rarely one holding code: when
                        // the running address space's code pages still
                        // translate as when their blocks were made, its
                        // blocks and links hold.
                        let moved = a != core.cur_asid()
                            || self.asid_code[id].get(&a).is_some_and(|pages| {
                                pages.iter().any(|(&va, &pa)| core.translate_raw(bus, va << 12, Access::Exec, 0).map_or(true, |p| p >> 12 != pa))
                            });
                        if moved {
                            self.asid_epoch[id][a as usize] = self.asid_epoch[id][a as usize].wrapping_add(1);
                            self.asid_code[id].remove(&a);
                        }
                        for t in self.htlb[id].iter_mut().filter(|t| t.asid == a) {
                            t.clear();
                        }
                    }
                }
                // Near a tracepoint, step in the interpreter so it fires
                // (a block starting here could run across it).
                let window = (a64::MAX_BLOCK * 4) as u64;
                if !hooks.is_empty() && hooks.iter().any(|&t| t.wrapping_sub(core.pc) < window) {
                    done += core.run(bus, 1);
                    if core.hit_breakpoint {
                        // Stopped on it: hand back to the machine (another
                        // step here would clear it and run on).
                        break;
                    }
                    continue;
                }
                let el = core.el as usize & 3;
                let k = match self.lookup(core, bus) {
                    Some(f) => {
                        let marks = bus.mem.code_pages.marks() + bus.mem.code_pages_a64.marks() + bus.mem.gpu_pages.marks();
                        let id = core.id & 3;
                        let asid = core.cur_asid();
                        // This address space's host TLB, or the next one to
                        // reuse; entries from before a TLB invalidate are
                        // dropped.
                        let k = match self.htlb[id].iter().position(|t| t.asid == asid) {
                            Some(k) => k,
                            None => {
                                let k = self.htlb_next[id];
                                self.htlb_next[id] = (k + 1) % HTLB_SETS;
                                let t = &mut self.htlb[id][k];
                                t.clear();
                                t.asid = asid;
                                t.gen = core.tlb.gen;
                                k
                            }
                        };
                        let t = &mut self.htlb[id][k];
                        if t.gen != core.tlb.gen {
                            t.clear();
                            t.gen = core.tlb.gen;
                        }
                        // Pages watched since this TLB's write entries were
                        // filled: drop those entries (only this TLB's, when
                        // it is used: the others catch up the same way).
                        if t.wmarks != marks {
                            t.w = [HEntry::default(); HTLB_ENTRIES];
                            t.wmarks = marks;
                        }
                        let htlb: *mut HostTlb = &mut **t;
                        let budget = CHAIN_BUDGET.min(n - done);
                        // Chained jumps check this stamp: blocks linked under
                        // another JIT epoch, mode, address space or TLB
                        // generation are not entered (so jumps to other
                        // pages can be chained too).
                        let stamp = self.stamp(core);
                        // Indirect branches find this block from now on.
                        let jt = &mut self.jtable[core.id & 3];
                        jt[a64::jtable_slot(core.pc)] = a64::JEntry::new(core.pc, stamp, f as usize as u64 + self.chain_offset as u64);
                        let jtable = jt.as_ptr();
                        let mut ctx = A64Ctx { core, bus, htlb, epoch: stamp, budget, last_cell: std::ptr::null_mut(), jtable, jmisses: 0, memo: 0 };
                        // SAFETY: ctx points at live, exclusively borrowed state.
                        let k = (unsafe { f(&mut ctx) }) as u64;
                        let cell = ctx.last_cell;
                        if stats_enabled() {
                            FAST_MISSES[11].fetch_add(ctx.jmisses, std::sync::atomic::Ordering::Relaxed);
                        }
                        if stats_enabled() {
                            // Exits that could chain (not linked yet, stale,
                            // budget spent) and those that cannot.
                            FAST_MISSES[if cell.is_null() { 7 } else { 6 }].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            if !cell.is_null() {
                                // Why it did not chain: budget spent, never
                                // linked, or linked under another stamp.
                                // SAFETY: cells live as long as the JIT.
                                let c = unsafe { *cell };
                                let why = if k >= budget { 8 } else if c.code == 0 { 9 } else { 10 };
                                FAST_MISSES[why].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            }
                        }
                        // Blocks near debugging hooks are only entered from here.
                        let near_hook = hooks.iter().any(|&t| t.wrapping_sub(core.pc) < window);
                        if !cell.is_null() && !near_hook {
                            // Link the exit to the block at the new pc.
                            if let Some(next) = self.lookup(core, bus) {
                                // SAFETY: cells live as long as the JIT; the
                                // lookup may have flushed, which the epoch shows.
                                let stamp = self.stamp(core);
                                unsafe { *cell = LinkCell { code: next as u64 + self.chain_offset as u64, epoch: stamp } };
                            }
                        }
                        k
                    }
                    None => {
                        core.step(bus);
                        1
                    }
                };
                core.el_instructions[el] += k;
                done += k;
            }
            core.instructions += done;
            done
        }
    }

    /// Translated-code cache and dispatcher for the ADSP (Cortex-A9).
    pub struct A9Jit {
        mem: ExecMem,
        /// Keyed by (VA, physical page, Thumb).
        blocks: crate::soc::FxMap<(u32, u64, bool), *const u8>,
        page_blocks: crate::soc::FxMap<u64, Vec<(u32, u64, bool)>>,
        /// Direct-mapped cache: (pc, thumb, translation generations, epoch, code).
        fast: Vec<(u32, bool, u64, u64, u64, *const u8)>,
        epoch: u64,
        pub blocks_compiled: u64,
        /// Instructions run in translated blocks / in the interpreter.
        pub jit_instructions: u64,
        pub interp_instructions: u64,
    }

    const A9_FAST: usize = 1 << 12;

    impl A9Jit {
        pub fn new() -> Option<A9Jit> {
            Some(A9Jit {
                mem: ExecMem::named(16 << 20, "audio DSP JIT")?,
                blocks: Default::default(),
                page_blocks: Default::default(),
                fast: vec![(u32::MAX, false, 0, 0, 0, std::ptr::null()); A9_FAST],
                epoch: 1,
                blocks_compiled: 0,
                jit_instructions: 0,
                interp_instructions: 0,
            })
        }

        fn flush<M: super::a9::AdspSys>(&mut self, mem: &mut M) {
            self.epoch += 1;
            self.blocks.clear();
            self.page_blocks.clear();
            mem.code_pages().clear_all();
            self.mem.reset();
        }

        fn invalidate_dirty<M: super::a9::AdspSys>(&mut self, mem: &mut M) {
            for page in mem.code_pages().take_dirty() {
                if let Some(keys) = self.page_blocks.remove(&(page as u64)) {
                    for k in keys {
                        self.blocks.remove(&k);
                    }
                    self.epoch += 1;
                }
            }
        }

        fn lookup<M: super::a9::AdspSys>(&mut self, cpu: &mut A9, mem: &mut M) -> Option<super::a9::A9BlockFn> {
            let pc = cpu.r[15];
            let thumb = cpu.thumb();
            let slot = ((pc >> 1) as usize ^ (pc >> 13) as usize) & (A9_FAST - 1);
            let smmu = mem.smmu_gen();
            let f = self.fast[slot];
            if f.0 == pc && f.1 == thumb && f.2 == cpu.xlat_gen && f.3 == smmu && f.4 == self.epoch {
                // SAFETY: generated by `a9::compile` with this signature.
                return Some(unsafe { std::mem::transmute::<*const u8, super::a9::A9BlockFn>(f.5) });
            }
            let (pa, host) = cpu.code_page(mem, pc)?;
            let key = (pc, pa, thumb);
            let code = match self.blocks.get(&key) {
                Some(c) => *c,
                None => {
                    let c = super::a9::compile(pc, thumb, host)?;
                    let code = match self.mem.push(&c.code) {
                        Some(p) => p,
                        None => {
                            self.flush(mem);
                            self.mem.push(&c.code)?
                        }
                    };
                    self.blocks.insert(key, code);
                    self.page_blocks.entry(pa >> 12).or_default().push(key);
                    mem.code_pages().mark((pa >> 12) as u32);
                    self.blocks_compiled += 1;
                    code
                }
            };
            self.fast[slot] = (pc, thumb, cpu.xlat_gen, smmu, self.epoch, code);
            // SAFETY: generated by `a9::compile` with this signature.
            Some(unsafe { std::mem::transmute::<*const u8, super::a9::A9BlockFn>(code) })
        }

        /// Run up to about `n` instructions, with the same contract as
        /// `A9::run`.
        pub fn run<M: super::a9::AdspSys>(&mut self, cpu: &mut A9, mem: &mut M, n: u64) -> u64 {
            if cpu.trace || !cpu.watch.is_empty() {
                return cpu.run(mem, n);
            }
            let mut done = 0;
            while done < n && !cpu.halted {
                if cpu.waiting {
                    if !(cpu.irq_line || cpu.fiq_line) {
                        break;
                    }
                    cpu.waiting = false;
                }
                if (cpu.irq_line || cpu.fiq_line) && cpu.check_interrupts() {
                    continue;
                }
                if mem.code_pages().has_dirty() {
                    self.invalidate_dirty(mem);
                }
                let f = if cpu.it_active() { None } else { self.lookup(cpu, mem) };
                let k = match f {
                    Some(f) => {
                        let mut ctx = super::a9::A9Ctx::new(cpu, mem);
                        // SAFETY: ctx points at live, exclusively borrowed state.
                        let k = unsafe { f(&mut ctx) } as u64;
                        cpu.instructions += k;
                        self.jit_instructions += k;
                        k
                    }
                    None => {
                        let k = cpu.run(mem, 1);
                        self.interp_instructions += k;
                        k
                    }
                };
                done += k;
            }
            done
        }
    }
}
