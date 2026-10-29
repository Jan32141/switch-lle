//! Dynamic binary translation for the BPMP and the Cortex-A57 cores.
//!
//! Guest code is translated block by block into host code (x86-64 only) and
//! cached. The JIT produces exactly the same architectural state and device
//! timing as the interpreter; it only removes decode and dispatch overhead.

pub mod code_pages;

#[cfg(all(target_arch = "x86_64", unix))]
pub mod a64;
#[cfg(all(target_arch = "x86_64", unix))]
pub mod arm7;
#[cfg(all(target_arch = "x86_64", unix))]
pub mod exec_mem;
#[cfg(all(target_arch = "x86_64", unix))]
pub mod x86;

#[cfg(all(target_arch = "x86_64", unix, test))]
mod tests;

#[cfg(all(target_arch = "x86_64", unix))]
pub use imp::{A64Jit, Jit};

#[cfg(all(target_arch = "x86_64", unix))]
mod imp {
    use super::a64::{self, A64BlockFn, A64Ctx, HEntry, HostTlb, LinkCell, LinkCells, HTLB_ENTRIES};
    use super::arm7::{cache_index, compile, BlockFn, CacheEntry, JitCtx, CACHE_BITS, CACHE_EMPTY};
    use crate::cpu::a64::mmu::Access;
    use crate::cpu::a64::Core;
    use super::exec_mem::ExecMem;
    use crate::bus::Bus;
    use crate::cpu::arm7::Arm7;
    use crate::soc::map::{DRAM_BASE, IRAM_BASE, IRAM_SIZE, TZRAM_BASE, TZRAM_SIZE};
    use crate::soc::IntMap;

    const CODE_SIZE: usize = 64 << 20;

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
                mem: ExecMem::new(CODE_SIZE)?,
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
            for page in std::mem::take(&mut bus.mem.code_pages.dirty) {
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
                if !bus.mem.code_pages.dirty.is_empty() {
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

    const FAST_ENTRIES: usize = 1 << 14;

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
    }

    impl Default for FastEntry {
        fn default() -> Self {
            FastEntry { pc: u64::MAX, mode: 0, asid: 0, aepoch: 0, tlb_gen: 0, epoch: 0, code: std::ptr::null() }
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
        htlb: Vec<Box<HostTlb>>,
        /// Direct-mapped block cache per core in front of the translation
        /// and the map: valid while the core's TLB generation and `epoch`
        /// (bumped whenever blocks are dropped) are unchanged.
        fast: Vec<Vec<FastEntry>>,
        /// Per core, per ASID: bumped by TLBI ASIDE1 to retire fast entries.
        asid_epoch: Vec<Vec<u32>>,
        epoch: u64,
        /// Code-page marks seen (new code pages drop all write entries).
        marks_seen: u64,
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
                mem: ExecMem::new(CODE_SIZE)?,
                blocks: Default::default(),
                page_blocks: Default::default(),
                htlb: (0..4).map(|_| HostTlb::new()).collect(),
                fast: (0..4).map(|_| vec![FastEntry::default(); FAST_ENTRIES]).collect(),
                asid_epoch: (0..4).map(|_| vec![0; 1 << 16]).collect(),
                epoch: 1,
                marks_seen: 0,
                blocks_compiled: 0,
                cells: LinkCells::new(1 << 20),
                chain_offset: a64::chain_offset(),
            })
        }

        fn flush(&mut self, bus: &mut Bus) {
            self.epoch += 1;
            for t in self.htlb.iter_mut() {
                t.clear();
            }
            self.blocks.clear();
            self.page_blocks.clear();
            bus.mem.code_pages_a64.clear_all();
            self.mem.reset();
            self.cells.reset();
        }

        fn invalidate_dirty(&mut self, bus: &mut Bus) {
            let mut dropped = false;
            for page in std::mem::take(&mut bus.mem.code_pages_a64.dirty) {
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
                let t = &mut self.htlb[id];
                t.r[idx] = HEntry::default();
                t.w[idx] = HEntry::default();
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

        fn lookup(&mut self, core: &mut Core, bus: &mut Bus) -> Option<A64BlockFn> {
            let pc = core.pc;
            if pc & 3 != 0 {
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
            let pa = core.translate_raw(bus, pc, Access::Exec, core.el).ok()?;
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
                            self.flush(bus);
                            c = a64::compile(core, bus, pc, pa, &mut self.cells);
                            self.mem.push(&c.code)?
                        }
                    };
                    self.blocks.insert(key, code);
                    self.page_blocks.entry(pa >> 12).or_default().push(key);
                    bus.mem.code_pages_a64.mark((pa >> 12) as u32);
                    self.blocks_compiled += 1;
                    code
                }
            };
            self.fast[core.id & 3][slot] = FastEntry { pc, mode, asid, aepoch, tlb_gen: core.tlb.gen, epoch: self.epoch, code };
            // SAFETY: generated by `a64::compile` with this signature.
            Some(unsafe { std::mem::transmute::<*const u8, A64BlockFn>(code) })
        }

        /// Run up to about `n` instructions (blocks run to their end), with
        /// the same contract as `Core::run`.
        pub fn run(&mut self, core: &mut Core, bus: &mut Bus, n: u64) -> u64 {
            if core.trace || core.trace_el0.is_some() || !core.breakpoints.is_empty() || !core.watch.is_empty() || core.trace_el0_at.is_some() {
                return core.run(bus, n);
            }
            // Debugging hooks need the interpreter around their pcs.
            let hooks: Vec<u64> = core
                .tracepoints
                .iter()
                .chain(core.dumps.iter().map(|d| &d.0))
                .chain(crate::cpu::a64::alloc_hack::pcs())
                .chain(crate::cpu::a64::alloc_hack::skip_pcs())
                .chain(crate::cpu::a64::alloc_hack::ret_pcs())
                .chain(crate::cpu::a64::alloc_hack::jumps().iter().map(|j| &j.0))
                .copied()
                .collect();
            let mut done = 0;
            while done < n && !core.stopped {
                if core.halted {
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
                if !bus.mem.code_pages_a64.dirty.is_empty() {
                    self.invalidate_dirty(bus);
                }
                if !core.tlbi_pages.is_empty() {
                    self.invalidate_va_pages(core);
                }
                if !core.tlbi_asids.is_empty() {
                    let id = core.id & 3;
                    for a in std::mem::take(&mut core.tlbi_asids) {
                        self.asid_epoch[id][a as usize] = self.asid_epoch[id][a as usize].wrapping_add(1);
                        if a == core.cur_asid() {
                            self.htlb[id].clear();
                        }
                    }
                }
                // Near a tracepoint, step in the interpreter so it fires
                // (a block starting here could run across it).
                let window = (a64::MAX_BLOCK * 4) as u64;
                if !hooks.is_empty() && hooks.iter().any(|&t| t.wrapping_sub(core.pc) < window) {
                    done += core.run(bus, 1);
                    continue;
                }
                let el = core.el as usize & 3;
                let k = match self.lookup(core, bus) {
                    Some(f) => {
                        let marks = bus.mem.code_pages.marks + bus.mem.code_pages_a64.marks;
                        if marks != self.marks_seen {
                            self.marks_seen = marks;
                            for t in self.htlb.iter_mut() {
                                t.w = [HEntry::default(); HTLB_ENTRIES];
                            }
                        }
                        let t = &mut self.htlb[core.id & 3];
                        let asid = core.cur_asid();
                        if t.gen != core.tlb.gen || t.asid != asid {
                            t.clear();
                            t.gen = core.tlb.gen;
                            t.asid = asid;
                        }
                        let htlb: *mut HostTlb = &mut **t;
                        let budget = CHAIN_BUDGET.min(n - done);
                        let mut ctx = A64Ctx { core, bus, htlb, epoch: self.epoch, budget, last_cell: std::ptr::null_mut() };
                        // SAFETY: ctx points at live, exclusively borrowed state.
                        let k = (unsafe { f(&mut ctx) }) as u64;
                        let cell = ctx.last_cell;
                        // Blocks near debugging hooks are only entered from here.
                        let near_hook = hooks.iter().any(|&t| t.wrapping_sub(core.pc) < window);
                        if !cell.is_null() && !near_hook {
                            // Link the exit to the block at the new pc.
                            if let Some(next) = self.lookup(core, bus) {
                                // SAFETY: cells live as long as the JIT; the
                                // lookup may have flushed, which the epoch shows.
                                unsafe { *cell = LinkCell { code: next as u64 + self.chain_offset as u64, epoch: self.epoch } };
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
}
