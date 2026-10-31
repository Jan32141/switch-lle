//! Cortex-A9 (ARMv7-A with VFPv3 and NEON) interpreter for the audio DSP.
//!
//! The ADSP in the APE is a single Cortex-A9 that runs NVIDIA's ADSP OS,
//! which the audio sysmodule loads into DRAM. The core sees memory through
//! `A9Mem`; the SoC side (SMMU translation, APE registers, ARAM) lives in
//! `soc::ape`.
//!
//! Modelled: ARM and Thumb-2 (with IT blocks), the system instructions an
//! OS uses (CPS, SRS/RFE, banked modes, exceptions with VBAR / high vectors
//! and SCTLR.TE), CP15 (identification, SCTLR, TTBR/DACR/FSR/FAR, VBAR,
//! cache and TLB maintenance as no-ops), the short-descriptor MMU, an
//! exclusive monitor and VFP/NEON (see `vfp`). Caches are not modelled.

mod arm;
mod fp;
mod neon;
mod thumb;
mod vfp;

pub const MODE_USR: u32 = 0x10;
pub const MODE_FIQ: u32 = 0x11;
pub const MODE_IRQ: u32 = 0x12;
pub const MODE_SVC: u32 = 0x13;
pub const MODE_ABT: u32 = 0x17;
pub const MODE_UND: u32 = 0x1b;
pub const MODE_SYS: u32 = 0x1f;

pub const FLAG_N: u32 = 1 << 31;
pub const FLAG_Z: u32 = 1 << 30;
pub const FLAG_C: u32 = 1 << 29;
pub const FLAG_V: u32 = 1 << 28;
pub const FLAG_Q: u32 = 1 << 27;
pub const FLAG_A: u32 = 1 << 8;
pub const FLAG_I: u32 = 1 << 7;
pub const FLAG_F: u32 = 1 << 6;
pub const FLAG_T: u32 = 1 << 5;
/// CPSR IT state bits: [15:10] and [26:25].
const IT_MASK: u32 = 0x0600_fc00;

const VEC_UNDEF: u32 = 0x04;
const VEC_SVC: u32 = 0x08;
const VEC_PABT: u32 = 0x0c;
const VEC_DABT: u32 = 0x10;
const VEC_IRQ: u32 = 0x18;
const VEC_FIQ: u32 = 0x1c;

/// MIDR of a Cortex-A9 r4p1.
const MIDR: u32 = 0x414f_c091;

const SCTLR_M: u32 = 1 << 0;
const SCTLR_V: u32 = 1 << 13;
const SCTLR_TE: u32 = 1 << 30;

/// The core's view of memory: physical (bus) addresses after the MMU.
pub trait A9Mem {
    fn read(&mut self, addr: u32, size: u32) -> u32;
    fn write(&mut self, addr: u32, size: u32, val: u32);
    /// Host address of the plain-RAM page at physical `page` (4 KiB
    /// aligned), if reads of it have no side effects. Valid while
    /// `host_gen` is unchanged.
    fn host_page(&mut self, _page: u32) -> Option<*const u8> {
        None
    }
    fn host_gen(&self) -> u64 {
        0
    }
    /// As `host_page`, for writes: plain RAM whose writes need no
    /// bookkeeping (no translated code in it). Valid while `host_gen_w` is
    /// unchanged and no other processor has an exclusive monitor armed.
    fn host_page_w(&mut self, _page: u32) -> Option<*mut u8> {
        None
    }
    fn host_gen_w(&self) -> u64 {
        0
    }
    fn exclusive_armed(&self) -> bool {
        true
    }
    /// Physical page and host address of the RAM page at `page` that code
    /// may be translated from (None: interpret only).
    fn code_page(&mut self, _page: u32) -> Option<(u64, *const u8)> {
        None
    }
}

/// Read cache: virtual page -> host page, in front of the MMU and the bus.
const HCACHE: usize = 256;

/// A translation fault: the fault status and address for the abort.
struct Fault {
    fsr: u32,
    addr: u32,
}

fn bank_of(mode: u32) -> usize {
    match mode {
        MODE_FIQ => 1,
        MODE_IRQ => 2,
        MODE_SVC => 3,
        MODE_ABT => 4,
        MODE_UND => 5,
        _ => 0,
    }
}

pub struct A9 {
    /// Current register view. r[15] is the address of the next instruction.
    pub r: [u32; 16],
    pub cpsr: u32,
    spsr: [u32; 6],
    r13_bank: [u32; 6],
    r14_bank: [u32; 6],
    fiq_r8_12: [u32; 5],
    usr_r8_12: [u32; 5],
    /// Address of the instruction being executed.
    pub cur_pc: u32,
    /// Width of the instruction being executed (2 or 4).
    cur_len: u32,
    pub instructions: u64,
    pub halted: bool,
    /// WFI: sleeping until an interrupt is pending.
    pub waiting: bool,
    /// The event register (WFE/SEV).
    event: bool,
    pub irq_line: bool,
    pub fiq_line: bool,
    // CP15
    sctlr: u32,
    actlr: u32,
    cpacr: u32,
    ttbr0: u32,
    ttbr1: u32,
    ttbcr: u32,
    dacr: u32,
    dfsr: u32,
    ifsr: u32,
    dfar: u32,
    ifar: u32,
    vbar: u32,
    prrr: u32,
    nmrr: u32,
    contextidr: u32,
    tpidr: [u32; 3],
    /// CBAR: base of the private memory region (SCU, GIC, timers).
    pub periphbase: u32,
    c15_power: u32,
    c15_diag: u32,
    /// MMU translations: virtual page -> physical page (one-entry-per-page cache).
    tlb: Tlb,
    /// (virtual page + 1, host page address); see `fast_read`.
    hcache: Box<[[usize; 2]; HCACHE]>,
    /// `A9Mem::host_gen` the read cache was filled under.
    hgen: u64,
    /// Bumped whenever the ARM MMU configuration changes (translated code
    /// is looked up by virtual address under this generation).
    pub xlat_gen: u64,
    /// The same for writes (`A9Mem::host_page_w`).
    wcache: Box<[[usize; 2]; HCACHE]>,
    wgen: u64,
    /// Exclusive monitor: the address of the last LDREX, if still open.
    exclusive: Option<u32>,
    /// `exclusive` for translated code: the address with bits 2:0 clear,
    /// or 1 (never an aligned address) when none is held.
    pub excl_tag: u32,
    pub vfp: vfp::Vfp,
    /// Unimplemented encodings already reported (encoding -> count).
    reported: std::collections::HashMap<u32, u32>,
    pub trace: bool,
    /// Addresses whose execution is logged (with a hit count).
    pub watch: Vec<(u32, u64)>,
    /// Translation faults so far (only the first few are logged).
    faults: u64,
    /// SL_A9_HIST=1: executed instruction classes (see `hist_key`).
    pub hist: Option<Box<std::collections::HashMap<u32, u64>>>,
    /// Undefined-instruction and abort exceptions so far.
    aborts: u64,
}

impl Default for A9 {
    fn default() -> Self {
        Self::new()
    }
}

impl A9 {
    pub fn new() -> A9 {
        A9 {
            r: [0; 16],
            cpsr: MODE_SVC | FLAG_A | FLAG_I | FLAG_F,
            spsr: [0; 6],
            r13_bank: [0; 6],
            r14_bank: [0; 6],
            fiq_r8_12: [0; 5],
            usr_r8_12: [0; 5],
            cur_pc: 0,
            cur_len: 4,
            instructions: 0,
            halted: true,
            waiting: false,
            event: false,
            irq_line: false,
            fiq_line: false,
            sctlr: 0x00c5_0078,
            actlr: 0,
            cpacr: 0,
            ttbr0: 0,
            ttbr1: 0,
            ttbcr: 0,
            dacr: 0,
            dfsr: 0,
            ifsr: 0,
            dfar: 0,
            ifar: 0,
            vbar: 0,
            prrr: 0,
            nmrr: 0,
            contextidr: 0,
            tpidr: [0; 3],
            periphbase: 0,
            c15_power: 0,
            c15_diag: 0,
            tlb: Default::default(),
            hcache: Box::new([[0, 0]; HCACHE]),
            hgen: u64::MAX,
            wcache: Box::new([[0, 0]; HCACHE]),
            xlat_gen: 0,
            wgen: u64::MAX,
            exclusive: None,
            excl_tag: 1,
            vfp: Default::default(),
            reported: Default::default(),
            trace: false,
            watch: Vec::new(),
            faults: 0,
            hist: std::env::var("SL_A9_HIST").is_ok_and(|v| v == "1").then(Default::default),
            aborts: 0,
        }
    }

    /// Grant CP10/11 access (as an OS does with CPACR) for test harnesses.
    pub fn enable_fpu(&mut self) {
        self.cpacr |= 0xf << 20;
        self.vfp.fpexc |= 1 << 30;
    }

    /// Reset into ARM state, SVC mode, interrupts masked, at `pc`.
    pub fn reset(&mut self, pc: u32) {
        let (periphbase, trace, watch) = (self.periphbase, self.trace, std::mem::take(&mut self.watch));
        *self = A9::new();
        self.periphbase = periphbase;
        self.trace = trace;
        self.watch = watch;
        self.halted = false;
        self.r[15] = pc & !3;
    }

    #[inline]
    pub fn mode(&self) -> u32 {
        self.cpsr & 0x1f
    }

    #[inline]
    pub fn thumb(&self) -> bool {
        self.cpsr & FLAG_T != 0
    }

    fn privileged(&self) -> bool {
        self.mode() != MODE_USR
    }

    /// Switch processor mode, swapping banked registers.
    fn switch_mode(&mut self, new: u32) {
        let old = self.mode();
        let (ob, nb) = (bank_of(old), bank_of(new));
        if ob != nb {
            self.r13_bank[ob] = self.r[13];
            self.r14_bank[ob] = self.r[14];
            if old == MODE_FIQ {
                self.fiq_r8_12.copy_from_slice(&self.r[8..13]);
                self.r[8..13].copy_from_slice(&self.usr_r8_12);
            }
            if new == MODE_FIQ {
                self.usr_r8_12.copy_from_slice(&self.r[8..13]);
                self.r[8..13].copy_from_slice(&self.fiq_r8_12);
            }
            self.r[13] = self.r13_bank[nb];
            self.r[14] = self.r14_bank[nb];
        }
        self.cpsr = (self.cpsr & !0x1f) | new;
    }

    fn spsr(&self) -> u32 {
        match bank_of(self.mode()) {
            0 => self.cpsr,
            b => self.spsr[b],
        }
    }

    fn set_spsr(&mut self, v: u32) {
        let b = bank_of(self.mode());
        if b != 0 {
            self.spsr[b] = v;
        }
    }

    /// Write the whole CPSR (exception return, MSR with all fields).
    fn write_cpsr(&mut self, v: u32) {
        let mode = v & 0x1f;
        if mode != self.mode() && bank_of(mode) != usize::MAX {
            self.switch_mode(mode);
        }
        self.cpsr = v;
    }

    /// Return from an exception: CPSR from SPSR, then branch.
    fn exception_return(&mut self, pc: u32) {
        let sp = self.spsr();
        self.write_cpsr(sp);
        self.r[15] = if self.thumb() { pc & !1 } else { pc & !3 };
    }

    /// Enter an exception. `ret` is the value of LR in the new mode.
    fn exception(&mut self, vector: u32, ret: u32) {
        let mode = match vector {
            VEC_UNDEF => MODE_UND,
            VEC_SVC => MODE_SVC,
            VEC_PABT | VEC_DABT => MODE_ABT,
            VEC_IRQ => MODE_IRQ,
            VEC_FIQ => MODE_FIQ,
            _ => MODE_SVC,
        };
        if matches!(vector, VEC_UNDEF | VEC_PABT | VEC_DABT) {
            self.aborts += 1;
            if self.aborts <= 8 {
                crate::info!(
                    "ADSP: exception {:#x} at {:#x} (dfar {:#x} dfsr {:#x} ifar {:#x} ifsr {:#x}) {}",
                    vector, self.cur_pc, self.dfar, self.dfsr, self.ifar, self.ifsr, self.reg_summary()
                );
            }
        }
        let old = self.cpsr;
        self.switch_mode(mode);
        self.set_spsr(old);
        self.r[14] = ret;
        self.cpsr &= !(IT_MASK | FLAG_T);
        self.cpsr |= FLAG_I;
        if matches!(vector, VEC_FIQ) {
            self.cpsr |= FLAG_F;
        }
        if !matches!(vector, VEC_UNDEF | VEC_SVC) {
            self.cpsr |= FLAG_A;
        }
        if self.sctlr & SCTLR_TE != 0 {
            self.cpsr |= FLAG_T;
        }
        let base = if self.sctlr & SCTLR_V != 0 { 0xffff_0000 } else { self.vbar };
        self.r[15] = base.wrapping_add(vector);
        self.set_exclusive(None);
    }

    // ---- support for the translator (jit/a9.rs) ----

    /// Execute one instruction for translated code: `kind` 0 = ARM, 1 =
    /// Thumb 16-bit, 2 = Thumb 32-bit. Returns true if the block must end
    /// (the PC, mode, state or interrupt masks changed, or the core stopped).
    pub fn jit_exec(&mut self, mem: &mut impl A9Mem, op: u32, pc: u32, kind: u32) -> bool {
        let len = if kind == 1 { 2 } else { 4 };
        self.cur_pc = pc;
        self.cur_len = len;
        let next = pc.wrapping_add(len);
        self.r[15] = next;
        let mask = FLAG_T | FLAG_I | FLAG_F | 0x1f | IT_MASK;
        let before = self.cpsr & mask;
        let xlat = self.xlat_gen;
        match kind {
            1 => self.exec_thumb16(mem, op as u16),
            2 => self.exec_thumb32(mem, op),
            _ if op >> 28 == 0xf => self.exec_arm_uncond(mem, op),
            _ => {
                if self.cond_passed(op >> 28) {
                    self.exec_arm(mem, op)
                }
            }
        }
        self.r[15] != next || self.cpsr & mask != before || self.waiting || self.halted || self.xlat_gen != xlat
    }

    /// The write cache for translated code ([virtual page + 1, host page]
    /// as `jit_hcache`), synchronised with `A9Mem::host_gen_w`. Translated
    /// stores use it only while no other processor has a monitor armed
    /// and not on the page of this core's own monitor (`excl_tag`).
    pub fn jit_wcache(&mut self, mem: &impl A9Mem) -> *const [usize; 2] {
        let gen = mem.host_gen_w();
        if gen != self.wgen {
            self.wcache.fill([0, 0]);
            self.wgen = gen;
        }
        self.wcache.as_ptr()
    }

    /// Arm or clear the exclusive monitor (keeping `excl_tag` in step).
    fn set_exclusive(&mut self, e: Option<u32>) {
        self.exclusive = e;
        self.excl_tag = e.map_or(1, |a| a & !7);
    }

    /// The read cache for translated code: [virtual page + 1, host page]
    /// per entry, indexed by virtual page % 256; valid for the block about
    /// to run (synchronised with `A9Mem::host_gen` here).
    pub fn jit_hcache(&mut self, mem: &impl A9Mem) -> *const [usize; 2] {
        let gen = mem.host_gen();
        if gen != self.hgen {
            self.hcache.fill([0, 0]);
            self.hgen = gen;
        }
        self.hcache.as_ptr()
    }

    /// A load for translated code (`size` 1/2/4, `signed`): fills the read
    /// cache on the way. None if it aborted (the exception is taken, as by
    /// the instruction at `pc` of length `len`).
    pub fn jit_load(&mut self, mem: &mut impl A9Mem, va: u32, size: u32, signed: bool, pc: u32, len: u32) -> Option<u32> {
        self.cur_pc = pc;
        self.cur_len = len;
        let v = self.read_mem(mem, va, size).ok()?;
        Some(match (size, signed) {
            (1, true) => v as u8 as i8 as i32 as u32,
            (2, true) => v as u16 as i16 as i32 as u32,
            _ => v,
        })
    }

    /// A store for translated code. False if it aborted.
    pub fn jit_store(&mut self, mem: &mut impl A9Mem, va: u32, size: u32, val: u32, pc: u32, len: u32) -> bool {
        self.cur_pc = pc;
        self.cur_len = len;
        self.write_mem(mem, va, size, val).is_ok()
    }

    /// Inside an IT block (translated code never is).
    pub fn it_active(&self) -> bool {
        self.cpsr & IT_MASK != 0
    }

    /// Physical page and host page of the code at `va`.
    pub fn code_page(&mut self, mem: &mut impl A9Mem, va: u32) -> Option<(u64, *const u8)> {
        let pa = self.translate(mem, va).ok()?;
        mem.code_page(pa & !0xfff)
    }

    /// Offset from the executing instruction to the next one.
    fn next_pc(&self) -> u32 {
        self.cur_pc.wrapping_add(self.cur_len)
    }

    fn undefined(&mut self, op: u32) {
        let first = *self.reported.get(&op).unwrap_or(&0) == 0;
        *self.reported.entry(op).or_insert(0) += 1;
        if first {
            crate::warn!(
                "ADSP: undefined instruction {:#010x} at {:#010x} ({})",
                op,
                self.cur_pc,
                if self.thumb() { "Thumb" } else { "ARM" }
            );
        }
        let ret = self.next_pc();
        self.exception(VEC_UNDEF, ret);
    }

    /// Log a hit on a watched address (the first 8 hits of each, then
    /// every 1000th).
    #[cold]
    fn check_watch(&mut self, pc: u32) {
        let Some(i) = self.watch.iter().position(|w| w.0 == pc) else { return };
        self.watch[i].1 += 1;
        let n = self.watch[i].1;
        if n <= 8 || n % 1000 == 0 {
            crate::info!("ADSP watch {:#x} hit {}: {}", pc, n, self.reg_summary());
        }
    }

    fn data_abort(&mut self, f: Fault) {
        self.dfsr = f.fsr;
        self.dfar = f.addr;
        let ret = self.cur_pc.wrapping_add(8);
        self.exception(VEC_DABT, ret);
    }

    /// Take a pending interrupt. Returns true if one was taken.
    pub(crate) fn check_interrupts(&mut self) -> bool {
        if self.fiq_line && self.cpsr & FLAG_F == 0 {
            let ret = self.r[15].wrapping_add(4);
            self.exception(VEC_FIQ, ret);
            return true;
        }
        if self.irq_line && self.cpsr & FLAG_I == 0 {
            let ret = self.r[15].wrapping_add(4);
            self.exception(VEC_IRQ, ret);
            return true;
        }
        false
    }

    /// Execute up to `n` instructions; returns how many ran.
    pub fn run(&mut self, mem: &mut impl A9Mem, n: u64) -> u64 {
        let mut done = 0;
        while done < n && !self.halted {
            if self.waiting {
                if !(self.irq_line || self.fiq_line) {
                    break;
                }
                self.waiting = false;
            }
            if (self.irq_line || self.fiq_line) && self.check_interrupts() {
                continue;
            }
            self.step(mem);
            done += 1;
        }
        self.instructions += done;
        done
    }

    pub fn step(&mut self, mem: &mut impl A9Mem) {
        let pc = self.r[15];
        self.cur_pc = pc;
        if !self.watch.is_empty() {
            self.check_watch(pc & !1);
        }
        if self.thumb() {
            let Ok(hw) = self.fetch16(mem, pc) else { return };
            if hw >> 11 >= 0x1d {
                let Ok(hw2) = self.fetch16(mem, pc.wrapping_add(2)) else { return };
                let op = (hw as u32) << 16 | hw2 as u32;
                self.cur_len = 4;
                self.r[15] = pc.wrapping_add(4);
                if self.trace {
                    crate::info!("ADSP T {:08x}: {:08x}  {}", pc, op, self.reg_summary());
                }
                if let Some(h) = self.hist.as_mut() {
                    *h.entry(0x2000_0000 | (op >> 20) << 1 | (op >> 15) & 1).or_default() += 1;
                }
                if self.it_condition_passed() {
                    self.exec_thumb32(mem, op);
                }
            } else {
                self.cur_len = 2;
                self.r[15] = pc.wrapping_add(2);
                if self.trace {
                    crate::info!("ADSP T {:08x}: {:04x}  {}", pc, hw, self.reg_summary());
                }
                if hw & 0xff00 == 0xbf00 && hw & 0xf != 0 {
                    // IT starts a block; it is not itself conditional.
                    self.set_itstate((hw & 0xff) as u32);
                    return;
                }
                if let Some(h) = self.hist.as_mut() {
                    *h.entry(0x1000_0000 | (hw as u32) >> 6).or_default() += 1;
                }
                if self.it_condition_passed() {
                    self.exec_thumb16(mem, hw);
                }
            }
            self.advance_it();
        } else {
            let op = match self.fast_read(mem, pc, 4) {
                Some(op) => op,
                None => match self.translate(mem, pc) {
                    Ok(pa) => mem.read(pa, 4),
                    Err(f) => return self.prefetch_abort(f),
                },
            };
            self.cur_len = 4;
            self.r[15] = pc.wrapping_add(4);
            if self.trace {
                crate::info!("ADSP A {:08x}: {:08x}  {}", pc, op, self.reg_summary());
            }
            if let Some(h) = self.hist.as_mut() {
                *h.entry(0x3000_0000 | (op >> 20 & 0xff) << 4 | (op >> 4) & 0xf).or_default() += 1;
            }
            let cond = op >> 28;
            if cond == 0xf {
                self.exec_arm_uncond(mem, op);
            } else if self.cond_passed(cond) {
                self.exec_arm(mem, op);
            }
        }
    }

    fn fetch16(&mut self, mem: &mut impl A9Mem, va: u32) -> Result<u16, ()> {
        if let Some(v) = self.fast_read(mem, va, 2) {
            return Ok(v as u16);
        }
        match self.translate(mem, va) {
            Ok(pa) => Ok(mem.read(pa, 2) as u16),
            Err(f) => {
                self.prefetch_abort(f);
                Err(())
            }
        }
    }

    fn prefetch_abort(&mut self, f: Fault) {
        self.ifsr = f.fsr;
        self.ifar = f.addr;
        let ret = self.cur_pc.wrapping_add(4);
        self.exception(VEC_PABT, ret);
    }

    /// The most executed instruction classes (SL_A9_HIST=1): T16 = top 10
    /// bits, T32 = top 12 bits of the first halfword + bit 15 of the
    /// second, A = bits 27..20 and 7..4.
    pub fn hist_report(&self) -> String {
        let Some(h) = &self.hist else { return String::new() };
        let total: u64 = h.values().sum();
        let mut v: Vec<_> = h.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        let mut s = format!("ADSP instruction classes ({} executed):\n", total);
        for (k, n) in v.iter().take(60) {
            let d = match *k >> 28 {
                1 => format!("T16 {:04x}", (*k & 0x3ff) << 6),
                2 => format!("T32 {:03x}x b15={}", (*k >> 1) & 0xfff, *k & 1),
                _ => format!("A   {:02x}/{:x}", (*k >> 4) & 0xff, *k & 0xf),
            };
            s += &format!("  {:20} {:6.2}%\n", d, **n as f64 * 100.0 / total.max(1) as f64);
        }
        s
    }

    pub fn reg_summary(&self) -> String {
        let mut s = String::new();
        for i in 0..15 {
            s += &format!("r{}={:x} ", i, self.r[i]);
        }
        s + &format!("cpsr={:08x}", self.cpsr)
    }

    // ---- IT blocks ----

    fn itstate(&self) -> u32 {
        (self.cpsr >> 10 & 0x3f) << 2 | (self.cpsr >> 25 & 3)
    }

    fn set_itstate(&mut self, it: u32) {
        self.cpsr = (self.cpsr & !IT_MASK) | (it >> 2 & 0x3f) << 10 | (it & 3) << 25;
    }

    fn in_it_block(&self) -> bool {
        self.itstate() & 0xf != 0
    }


    fn it_condition_passed(&self) -> bool {
        let it = self.itstate();
        it & 0xf == 0 || self.cond_passed(it >> 4)
    }

    fn advance_it(&mut self) {
        let it = self.itstate();
        if it & 0xf == 0 {
            return;
        }
        let next = if it & 7 == 0 { 0 } else { (it & 0xe0) | ((it << 1) & 0x1f) };
        self.set_itstate(next);
    }

    // ---- flags and ALU ----

    #[inline]
    fn flag(&self, f: u32) -> bool {
        self.cpsr & f != 0
    }

    pub fn cond_passed(&self, cond: u32) -> bool {
        let (n, z, c, v) = (self.flag(FLAG_N), self.flag(FLAG_Z), self.flag(FLAG_C), self.flag(FLAG_V));
        match cond {
            0x0 => z,
            0x1 => !z,
            0x2 => c,
            0x3 => !c,
            0x4 => n,
            0x5 => !n,
            0x6 => v,
            0x7 => !v,
            0x8 => c && !z,
            0x9 => !c || z,
            0xa => n == v,
            0xb => n != v,
            0xc => !z && n == v,
            0xd => z || n != v,
            _ => true,
        }
    }

    fn set_nz(&mut self, v: u32) {
        self.cpsr = (self.cpsr & !(FLAG_N | FLAG_Z)) | (v & FLAG_N) | if v == 0 { FLAG_Z } else { 0 };
    }

    fn set_c(&mut self, c: bool) {
        self.cpsr = if c { self.cpsr | FLAG_C } else { self.cpsr & !FLAG_C };
    }

    fn set_v(&mut self, v: bool) {
        self.cpsr = if v { self.cpsr | FLAG_V } else { self.cpsr & !FLAG_V };
    }

    fn add_with_carry(&mut self, a: u32, b: u32, carry: bool, set: bool) -> u32 {
        let r64 = a as u64 + b as u64 + carry as u64;
        let r = r64 as u32;
        if set {
            self.set_nz(r);
            self.set_c(r64 >> 32 != 0);
            self.set_v(((a ^ r) & (b ^ r)) >> 31 != 0);
        }
        r
    }

    /// Shift with carry out. `imm` selects the immediate-shift encodings
    /// (LSR/ASR #0 mean #32, ROR #0 means RRX).
    fn shift_c(&self, val: u32, typ: u32, amount: u32, imm: bool) -> (u32, bool) {
        let c = self.flag(FLAG_C);
        match typ {
            0 => match amount {
                0 => (val, c),
                1..=31 => (val << amount, val >> (32 - amount) & 1 != 0),
                32 => (0, val & 1 != 0),
                _ => (0, false),
            },
            1 => {
                let amount = if imm && amount == 0 { 32 } else { amount };
                match amount {
                    0 => (val, c),
                    1..=31 => (val >> amount, val >> (amount - 1) & 1 != 0),
                    32 => (0, val >> 31 != 0),
                    _ => (0, false),
                }
            }
            2 => {
                let amount = if imm && amount == 0 { 32 } else { amount };
                match amount {
                    0 => (val, c),
                    1..=31 => (((val as i32) >> amount) as u32, val >> (amount - 1) & 1 != 0),
                    _ => {
                        let s = ((val as i32) >> 31) as u32;
                        (s, s & 1 != 0)
                    }
                }
            }
            _ => {
                if imm && amount == 0 {
                    ((c as u32) << 31 | val >> 1, val & 1 != 0)
                } else if amount == 0 {
                    (val, c)
                } else {
                    let r = val.rotate_right(amount & 31);
                    (r, r >> 31 != 0)
                }
            }
        }
    }

    /// The 16 data processing operations. `carry` is the shifter carry
    /// for logical operations. Returns None for the compare-only forms.
    fn alu(&mut self, opc: u32, a: u32, b: u32, set: bool, carry: bool) -> Option<u32> {
        let c = self.flag(FLAG_C);
        let r = match opc {
            0x0 | 0x8 => a & b,
            0x1 | 0x9 => a ^ b,
            0x2 | 0xa => self.add_with_carry(a, !b, true, set),
            0x3 => self.add_with_carry(!a, b, true, set),
            0x4 | 0xb => self.add_with_carry(a, b, false, set),
            0x5 => self.add_with_carry(a, b, c, set),
            0x6 => self.add_with_carry(a, !b, c, set),
            0x7 => self.add_with_carry(!a, b, c, set),
            0xc => a | b,
            0xd => b,
            0xe => a & !b,
            _ => !b,
        };
        if set && matches!(opc, 0x0 | 0x1 | 0x8 | 0x9 | 0xc | 0xd | 0xe | 0xf) {
            self.set_nz(r);
            self.set_c(carry);
        }
        if (0x8..=0xb).contains(&opc) {
            None
        } else {
            Some(r)
        }
    }

    // ---- branches ----

    /// BXWritePC: interworking branch.
    fn bx_write_pc(&mut self, v: u32) {
        if v & 1 != 0 {
            self.cpsr |= FLAG_T;
            self.r[15] = v & !1;
        } else {
            self.cpsr &= !FLAG_T;
            self.r[15] = v & !3;
        }
    }


    /// LoadWritePC and, in ARM state, ALUWritePC: interworking.
    fn load_write_pc(&mut self, v: u32) {
        self.bx_write_pc(v);
    }

    // ---- memory ----

    /// Translate a virtual address (MMU off: flat).
    fn translate(&mut self, mem: &mut impl A9Mem, va: u32) -> Result<u32, Fault> {
        if self.sctlr & SCTLR_M == 0 {
            return Ok(va);
        }
        if let Some(pa) = self.tlb.get(va >> 12) {
            return Ok(pa | (va & 0xfff));
        }
        self.walk(mem, va)
    }

    /// Short-descriptor table walk (access permissions are not checked).
    fn walk(&mut self, mem: &mut impl A9Mem, va: u32) -> Result<u32, Fault> {
        let n = self.ttbcr & 7;
        let use_ttbr1 = n != 0 && va >> (32 - n) != 0;
        let base = if use_ttbr1 { self.ttbr1 & !0x3fff } else { self.ttbr0 & !(0x3fff >> n) };
        let index = if use_ttbr1 { va >> 20 } else { (va << n) >> (20 + n) };
        let l1 = mem.read(base | index << 2, 4);
        let fault = |a9: &mut Self, mem: &mut dyn A9Mem, fsr: u32| {
            a9.faults += 1;
            if a9.faults <= 16 {
                let l2 = if l1 & 3 == 1 { mem.read((l1 & 0xffff_fc00) | (va >> 10 & 0x3fc), 4) } else { 0 };
                crate::debug!(
                    "ADSP: translation fault at {:#x} (pc {:#x}, fsr {:#x}, ttbr0 {:#x}, ttbcr {:#x}, l1 {:#x}, l2 {:#x})",
                    va, a9.cur_pc, fsr, a9.ttbr0, a9.ttbcr, l1, l2
                );
                if a9.faults == 1 && l1 & 3 == 1 {
                    let t = l1 & 0xffff_fc00;
                    let e: Vec<String> = (0..256)
                        .map(|i| (i, mem.read(t + i * 4, 4)))
                        .filter(|&(_, v)| v != 0)
                        .map(|(i, v)| format!("{:x}:{:x}", i, v))
                        .collect();
                    crate::debug!("ADSP: L2 table {:#x}: {}", t, e.join(" "));
                }
            }
            Err(Fault { fsr, addr: va })
        };
        let pa = match l1 & 3 {
            // Supersection (16 MiB) or section (1 MiB).
            2 if l1 & (1 << 18) != 0 => (l1 & 0xff00_0000) | (va & 0x00ff_ffff),
            2 => (l1 & 0xfff0_0000) | (va & 0x000f_ffff),
            1 => {
                let l2 = mem.read((l1 & 0xffff_fc00) | (va >> 10 & 0x3fc), 4);
                match l2 & 3 {
                    0 => return fault(self, mem, 0x7),
                    1 => (l2 & 0xffff_0000) | (va & 0xffff),
                    _ => (l2 & 0xffff_f000) | (va & 0xfff),
                }
            }
            _ => return fault(self, mem, 0x5),
        };
        self.tlb.insert(va >> 12, pa & !0xfff);
        Ok(pa)
    }

    /// Read from plain RAM through the host-page cache; None when the
    /// access needs the full path (MMIO, faults, page crossing).
    #[inline]
    fn fast_read(&mut self, mem: &mut impl A9Mem, va: u32, size: u32) -> Option<u32> {
        if (va & 0xfff) + size > 0x1000 {
            return None;
        }
        let gen = mem.host_gen();
        if gen != self.hgen {
            self.hcache.fill([0, 0]);
            self.hgen = gen;
        }
        let vpn = va >> 12;
        let slot = vpn as usize % HCACHE;
        let [tag, mut host] = self.hcache[slot];
        if tag != vpn as usize + 1 {
            let pa = self.translate(mem, va).ok()?;
            host = mem.host_page(pa & !0xfff)? as usize;
            self.hcache[slot] = [vpn as usize + 1, host];
        }
        // SAFETY: host_page returned a live 4 KiB RAM page and the access
        // stays inside it.
        let p = (host + (va & 0xfff) as usize) as *const u8;
        Some(unsafe {
            match size {
                1 => *p as u32,
                2 => u16::from_le_bytes(*(p as *const [u8; 2])) as u32,
                _ => u32::from_le_bytes(*(p as *const [u8; 4])),
            }
        })
    }

    fn read_mem(&mut self, mem: &mut impl A9Mem, va: u32, size: u32) -> Result<u32, ()> {
        if let Some(v) = self.fast_read(mem, va, size) {
            return Ok(v);
        }
        if self.sctlr & SCTLR_M != 0 && (va & 0xfff) + size > 0x1000 {
            // Crosses a page: byte by byte.
            let mut v = 0;
            for i in 0..size {
                v |= self.read_mem(mem, va.wrapping_add(i), 1)? << (8 * i);
            }
            return Ok(v);
        }
        match self.translate(mem, va) {
            Ok(pa) => Ok(if pa & (size - 1) != 0 && size > 1 {
                (0..size).fold(0, |v, i| v | mem.read(pa.wrapping_add(i), 1) << (8 * i))
            } else {
                mem.read(pa, size)
            }),
            Err(f) => {
                self.data_abort(f);
                Err(())
            }
        }
    }

    /// Write to plain RAM through the host-page cache; false when the
    /// access needs the full path.
    #[inline]
    fn fast_write(&mut self, mem: &mut impl A9Mem, va: u32, size: u32, val: u32) -> bool {
        // On by default (a HOME-menu run gives the same instructions, time
        // and frames as without it); SL_ADSP_WCACHE=0 turns it off.
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if !*ON.get_or_init(|| std::env::var("SL_ADSP_WCACHE").map_or(true, |v| v != "0")) {
            return false;
        }
        if (va & 0xfff) + size > 0x1000 || mem.exclusive_armed() {
            return false;
        }
        let gen = mem.host_gen_w();
        if gen != self.wgen {
            self.wcache.fill([0, 0]);
            self.wgen = gen;
        }
        let vpn = va >> 12;
        let slot = vpn as usize % HCACHE;
        let [tag, mut host] = self.wcache[slot];
        if tag != vpn as usize + 1 {
            let Ok(pa) = self.translate(mem, va) else { return false };
            let Some(h) = mem.host_page_w(pa & !0xfff) else { return false };
            host = h as usize;
            self.wcache[slot] = [vpn as usize + 1, host];
        }
        if self.exclusive.is_some_and(|e| e & !7 == va & !7) {
            self.set_exclusive(None);
        }
        // SAFETY: host_page_w returned a live 4 KiB RAM page and the access
        // stays inside it.
        let p = (host + (va & 0xfff) as usize) as *mut u8;
        unsafe {
            match size {
                1 => *p = val as u8,
                2 => *(p as *mut [u8; 2]) = (val as u16).to_le_bytes(),
                _ => *(p as *mut [u8; 4]) = val.to_le_bytes(),
            }
        }
        true
    }

    fn write_mem(&mut self, mem: &mut impl A9Mem, va: u32, size: u32, val: u32) -> Result<(), ()> {
        if self.fast_write(mem, va, size, val) {
            return Ok(());
        }
        if self.sctlr & SCTLR_M != 0 && (va & 0xfff) + size > 0x1000 {
            for i in 0..size {
                self.write_mem(mem, va.wrapping_add(i), 1, val >> (8 * i) & 0xff)?;
            }
            return Ok(());
        }
        match self.translate(mem, va) {
            Ok(pa) => {
                if self.exclusive.is_some_and(|e| e & !7 == va & !7) {
                    self.set_exclusive(None);
                }
                if pa & (size - 1) != 0 && size > 1 {
                    for i in 0..size {
                        mem.write(pa.wrapping_add(i), 1, val >> (8 * i) & 0xff);
                    }
                } else {
                    mem.write(pa, size, val);
                }
                Ok(())
            }
            Err(f) => {
                self.data_abort(f);
                Err(())
            }
        }
    }

    // ---- coprocessor 15 ----

    /// MRC/MCR p15. Returns false for unknown registers.
    fn cp15(&mut self, read: bool, opc1: u32, crn: u32, crm: u32, opc2: u32, val: &mut u32) -> bool {
        if !read && matches!(crn, 1 | 2 | 3 | 8) {
            self.hcache.fill([0, 0]);
            self.wcache.fill([0, 0]);
            self.xlat_gen += 1;
        }
        let reg: Option<&mut u32> = match (crn, opc1, crm, opc2) {
            (0, 0, 0, 0) => {
                *val = MIDR;
                return read;
            }
            (0, 0, 0, 1) => {
                // CTR: 32-byte lines, VIPT I-cache.
                *val = 0x8303_8003;
                return read;
            }
            (0, 0, 0, 3) => {
                *val = 0;
                return read;
            }
            (0, 0, 0, 5) => {
                // MPIDR: uniprocessor, CPU 0.
                *val = 0xc000_0000;
                return read;
            }
            (0, 0, 1, 0) => return ro(read, val, 0x1031),
            (0, 0, 1, 1) => return ro(read, val, 0x11),
            (0, 0, 1, 2) => return ro(read, val, 0x400),
            (0, 0, 1, 3) => return ro(read, val, 0),
            (0, 0, 1, 4) => return ro(read, val, 0x0010_0103),
            (0, 0, 1, 5) => return ro(read, val, 0x2000_0000),
            (0, 0, 1, 6) => return ro(read, val, 0x0123_0000),
            (0, 0, 1, 7) => return ro(read, val, 0x0010_2111),
            (0, 0, 2, 0) => return ro(read, val, 0x0010_1111),
            (0, 0, 2, 1) => return ro(read, val, 0x1311_2111),
            (0, 0, 2, 2) => return ro(read, val, 0x2123_2041),
            (0, 0, 2, 3) => return ro(read, val, 0x1111_2131),
            (0, 0, 2, 4) => return ro(read, val, 0x0001_1142),
            (0, 1, 0, 0) => return ro(read, val, 0xe00f_e019), // CCSIDR: 32 KiB, 4-way
            (0, 1, 0, 1) => return ro(read, val, 0x0900_0003), // CLIDR
            (0, 2, 0, 0) => Some(&mut self.c15_diag),          // CSSELR
            (1, 0, 0, 0) => Some(&mut self.sctlr),
            (1, 0, 0, 1) => Some(&mut self.actlr),
            (1, 0, 0, 2) => Some(&mut self.cpacr),
            (1, 0, 1, _) => {
                // Secure configuration: accepted, ignored.
                if read {
                    *val = 0;
                }
                return true;
            }
            (2, 0, 0, 0) => Some(&mut self.ttbr0),
            (2, 0, 0, 1) => Some(&mut self.ttbr1),
            (2, 0, 0, 2) => Some(&mut self.ttbcr),
            (3, 0, 0, 0) => Some(&mut self.dacr),
            (5, 0, 0, 0) => Some(&mut self.dfsr),
            (5, 0, 0, 1) => Some(&mut self.ifsr),
            (5, 0, 1, _) => {
                if read {
                    *val = 0;
                }
                return true;
            }
            (6, 0, 0, 0) => Some(&mut self.dfar),
            (6, 0, 0, 2) => Some(&mut self.ifar),
            (7, 0, 4, 0) => {
                // PAR: VA to PA translation results.
                if read {
                    *val = 0;
                }
                return true;
            }
            (7, 0, _, _) => {
                // Cache maintenance, barriers, WFI (c7, c0, 4).
                if !read && crm == 0 && opc2 == 4 {
                    self.waiting = true;
                }
                if !read && crm == 8 {
                    // VA to PA translation: report the flat/walked address.
                }
                return true;
            }
            (8, 0, _, _) => {
                // TLB maintenance: by MVA (opc2 1, 3) drops that page only;
                // software may rely on other cached entries surviving.
                if matches!(opc2, 1 | 3) {
                    self.tlb.remove(*val >> 12);
                } else {
                    self.tlb.clear();
                }
                return !read;
            }
            (9, _, _, _) => {
                // Performance monitors and L2 lockdown: accepted.
                if read {
                    *val = 0;
                }
                return true;
            }
            (10, 0, 0, _) | (10, 0, 4, _) => {
                if read {
                    *val = 0;
                }
                return true;
            }
            (10, 0, 2, 0) => Some(&mut self.prrr),
            (10, 0, 2, 1) => Some(&mut self.nmrr),
            (12, 0, 0, 0) => Some(&mut self.vbar),
            (12, 0, 0, 1) => {
                // MVBAR
                if read {
                    *val = 0;
                }
                return true;
            }
            (12, 0, 1, 0) => {
                // ISR
                *val = (self.irq_line as u32) << 7 | (self.fiq_line as u32) << 6;
                return read;
            }
            (13, 0, 0, 0) => {
                if read {
                    *val = 0;
                }
                return true;
            }
            (13, 0, 0, 1) => Some(&mut self.contextidr),
            (13, 0, 0, 2..=4) => Some(&mut self.tpidr[(opc2 - 2) as usize]),
            (15, 0, 0, 0) => Some(&mut self.c15_power),
            (15, 0, 0, 1) => Some(&mut self.c15_diag),
            (15, 4, 0, 0) => {
                *val = self.periphbase;
                return read;
            }
            (15, _, _, _) => {
                // Other implementation defined registers (TLB lockdown, ...).
                if read {
                    *val = 0;
                }
                return true;
            }
            _ => None,
        };
        let Some(reg) = reg else { return false };
        if read {
            *val = *reg;
        } else {
            *reg = *val;
        }
        true
    }
}

fn ro(read: bool, val: &mut u32, v: u32) -> bool {
    *val = v;
    read
}

#[cfg(test)]
mod tests;

/// Direct-mapped translation cache: virtual page -> physical page base.
pub(super) struct Tlb {
    /// (virtual page + 1, physical page base); tag 0 = empty.
    e: Box<[(u32, u32); TLB_SIZE]>,
}

const TLB_SIZE: usize = 1024;

impl Default for Tlb {
    fn default() -> Self {
        Tlb { e: Box::new([(0, 0); TLB_SIZE]) }
    }
}

impl Tlb {
    #[inline]
    fn get(&self, vpn: u32) -> Option<u32> {
        let (tag, pa) = self.e[vpn as usize % TLB_SIZE];
        (tag == vpn.wrapping_add(1)).then_some(pa)
    }

    #[inline]
    fn insert(&mut self, vpn: u32, pa: u32) {
        self.e[vpn as usize % TLB_SIZE] = (vpn.wrapping_add(1), pa);
    }

    fn remove(&mut self, vpn: u32) {
        let slot = &mut self.e[vpn as usize % TLB_SIZE];
        if slot.0 == vpn.wrapping_add(1) {
            *slot = (0, 0);
        }
    }

    fn clear(&mut self) {
        self.e.fill((0, 0));
    }
}
