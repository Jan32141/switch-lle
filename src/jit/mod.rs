//! Dynamic binary translation for the BPMP.
//!
//! Guest code is translated block by block into host code (x86-64 only) and
//! cached. The JIT produces exactly the same architectural state and device
//! timing as the interpreter; it only removes decode and dispatch overhead.

pub mod code_pages;

#[cfg(all(target_arch = "x86_64", unix))]
pub mod arm7;
#[cfg(all(target_arch = "x86_64", unix))]
pub mod exec_mem;
#[cfg(all(target_arch = "x86_64", unix))]
pub mod x86;

#[cfg(all(target_arch = "x86_64", unix, test))]
mod tests;

#[cfg(all(target_arch = "x86_64", unix))]
pub use imp::Jit;

#[cfg(all(target_arch = "x86_64", unix))]
mod imp {
    use super::arm7::{cache_index, compile, BlockFn, CacheEntry, JitCtx, CACHE_BITS, CACHE_EMPTY};
    use super::exec_mem::ExecMem;
    use crate::bus::Bus;
    use crate::cpu::arm7::Arm7;
    use crate::soc::map::{DRAM_BASE, IRAM_BASE, IRAM_SIZE};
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
            let fast_stores = bus.exclusive.iter().all(|e| e.is_none()) as u32;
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
}
