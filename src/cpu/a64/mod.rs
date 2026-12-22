//! ARMv8-A AArch64 interpreter modelling one Cortex-A57 core of the CCPLEX.
//!
//! Implemented architecture:
//! * EL0..EL3, AArch64 only (AArch32 lower ELs are reported, not run),
//! * synchronous exceptions, IRQ/FIQ routing via SCR_EL3 / HCR_EL2,
//! * the VMSAv8-64 stage 1 MMU (4 KiB granule) with a software TLB,
//! * the generic timer (EL1 physical / virtual, EL2, secure physical),
//! * the base A64 integer ISA, the load/store ISA incl. exclusives, the
//!   system instruction space, and the commonly used parts of AdvSIMD/FP
//!   plus the AES/SHA/PMULL crypto extension.

pub mod ipcnames;
pub mod svcstate;
mod exec_branch;
mod exec_dp;
mod exec_ldst;
mod exec_simd;
pub use exec_simd::movi_value;
mod exec_system;
pub mod mmu;
pub mod sysregs;

use crate::bus::Bus;
use std::collections::HashMap;

pub use exec_dp::decode_bit_masks;
pub use mmu::Tlb;

/// Exception has been raised; abort the current instruction.
#[derive(Debug, Clone, Copy)]
pub struct Abort;
pub type Exec = Result<(), Abort>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExcKind {
    Sync,
    Irq,
    Fiq,
    SError,
}

/// Exception classes (ESR_ELx.EC).
pub mod ec {
    pub const UNKNOWN: u32 = 0x00;
    pub const WFX: u32 = 0x01;
    pub const FP_ACCESS: u32 = 0x07;
    pub const ILLEGAL_STATE: u32 = 0x0e;
    pub const SVC64: u32 = 0x15;
    pub const HVC64: u32 = 0x16;
    pub const SMC64: u32 = 0x17;
    pub const SYSREG: u32 = 0x18;
    pub const IABT_LOWER: u32 = 0x20;
    pub const IABT_SAME: u32 = 0x21;
    pub const PC_ALIGN: u32 = 0x22;
    pub const DABT_LOWER: u32 = 0x24;
    pub const DABT_SAME: u32 = 0x25;
    pub const SP_ALIGN: u32 = 0x26;
    pub const BRK64: u32 = 0x3c;
}

/// Generic timer channel state (CTL + CVAL).
#[derive(Clone, Copy, Default, Debug)]
pub struct TimerChan {
    pub ctl: u64,
    pub cval: u64,
}

impl TimerChan {
    /// Condition met (ISTATUS) for the given counter value.
    pub fn istatus(&self, count: u64) -> bool {
        self.ctl & 1 != 0 && count >= self.cval
    }
    /// Interrupt output asserted.
    pub fn asserted(&self, count: u64) -> bool {
        self.istatus(count) && self.ctl & 2 == 0
    }
}

pub struct Core {
    pub id: usize,
    pub x: [u64; 31],
    pub sp_el: [u64; 4],
    pub pc: u64,
    // PSTATE
    pub n: bool,
    pub z: bool,
    pub c: bool,
    pub v: bool,
    pub daif: u32, // bits 9:6 like the DAIF register
    pub el: u8,
    pub spsel: bool,
    pub ss: bool,
    pub il: bool,
    // SIMD & FP
    pub vreg: [u128; 32],
    pub fpcr: u32,
    pub fpsr: u32,
    // Banked exception registers indexed by EL (index 0 unused for most).
    pub elr: [u64; 4],
    pub spsr: [u64; 4],
    pub esr: [u64; 4],
    pub far: [u64; 4],
    pub vbar: [u64; 4],
    pub sctlr: [u64; 4],
    pub tcr: [u64; 4],
    pub ttbr0: [u64; 4],
    pub ttbr1_el1: u64,
    pub mair: [u64; 4],
    pub tpidr: [u64; 4],
    pub tpidrro_el0: u64,
    pub scr_el3: u64,
    pub hcr_el2: u64,
    pub cpacr_el1: u64,
    pub cptr_el2: u64,
    pub cptr_el3: u64,
    pub par_el1: u64,
    pub cntfrq: u64,
    pub cntkctl_el1: u64,
    pub cnthctl_el2: u64,
    pub cntvoff_el2: u64,
    pub cntp: TimerChan,
    pub cntv: TimerChan,
    pub cnthp: TimerChan,
    pub cntps: TimerChan,
    /// Remaining system registers that are only stored.
    pub sysreg_store: HashMap<u32, u64>,
    pub tlb: Tlb,
    // Execution state
    /// Core is powered/held in reset and does not execute.
    pub halted: bool,
    /// Waiting in WFI/WFE.
    pub waiting: bool,
    /// EL0 fault PC whose code and backtrace `--trace-svc` still has to log.
    pub fault_dump: Option<u64>,
    pub event_register: bool,
    /// Instructions executed per exception level (diagnostics).
    pub el_instructions: [u64; 4],
    pub irq_line: bool,
    /// `Gic::changes()` when the lines were last sampled.
    pub gic_seen: u64,
    pub fiq_line: bool,
    pub instructions: u64,
    pub trace: bool,
    /// Instructions left to trace after an SL_TRACE_SVC trigger (then the
    /// trace stops by itself).
    pub trace_left: u64,
    /// SL_TRACE_SVC with `:calls`: log only calls, returns, exception
    /// entries and returns, WFI/WFE (and count only those).
    pub trace_calls: bool,
    /// Log supervisor calls made from EL0 (Horizon system calls).
    pub trace_svc: bool,
    /// Only trace the system calls of this address space.
    pub trace_svc_asid: Option<u64>,
    /// Log EL0 instructions of (ASID, [lo, hi)).
    pub trace_el0: Option<(u64, u64, u64)>,
    /// `--trace-el0-at`: (pc, trace) — start that EL0 trace once any core
    /// reaches pc.
    pub trace_el0_at: Option<(u64, (u64, u64, u64))>,
    /// Stop the machine when a process asks sm for "fatal:u".
    pub stop_on_fatal: bool,
    /// SVC awaiting its return to EL0 (for the trace): (number, pc).
    /// SVCs awaiting their return, for `--trace-svc`: (ASID, number, PC).
    pub pending_svc: Vec<(u64, u32, u64)>,
    /// SMC from EL1 awaiting its return (for the trace): (function id, pc).
    pub pending_smc: Option<(u64, u64)>,
    pub cur_pc: u64,
    pub cur_instr: u32,
    pub breakpoints: Vec<u64>,
    /// `--watch-a64`: log every write into these virtual address ranges
    /// (start, end exclusive).
    pub watch: Vec<(u64, u64)>,
    /// `--log-a64`: log the registers whenever execution reaches these
    /// addresses, without stopping.
    pub tracepoints: Vec<u64>,
    /// The SL_LOG_MOD generation `tracepoints` includes.
    pub tp_gen: u64,
    /// How often a tracepoint fired.
    pub tracepoint_hits: u64,
    /// `--dump-a64`: (pc, va, len): hex-dump EL0 memory when reaching pc.
    pub dumps: Vec<(u64, u64, usize)>,
    pub hit_breakpoint: bool,
    pub undef_count: u64,
    /// Stop the machine on the first undefined instruction (debugging).
    pub stop_on_undef: bool,
    pub stopped: bool,
    /// SEV / broadcast TLBI executed; the machine propagates these.
    pub sev_request: bool,
    /// TLB invalidations to broadcast to the other cores (TLBI ...IS).
    pub tlbi_request: Vec<Tlbi>,
    /// VA pages invalidated by TLBI; the JIT drops its cached state for them.
    pub tlbi_pages: Vec<u64>,
    /// ASIDs invalidated by TLBI ASIDE1; the JIT drops their cached state.
    pub tlbi_asids: Vec<u16>,
    reported_sysregs: std::collections::HashSet<u32>,
}

impl Core {
    pub fn new(id: usize) -> Core {
        Core {
            id,
            x: [0; 31],
            sp_el: [0; 4],
            pc: 0,
            n: false,
            z: false,
            c: false,
            v: false,
            daif: 0xf << 6,
            el: 3,
            spsel: true,
            ss: false,
            il: false,
            vreg: [0; 32],
            fpcr: 0,
            fpsr: 0,
            elr: [0; 4],
            spsr: [0; 4],
            esr: [0; 4],
            far: [0; 4],
            vbar: [0; 4],
            sctlr: [0x30d0_0800, 0x30d0_0800, 0x30c5_0830, 0x30c5_0830],
            tcr: [0; 4],
            ttbr0: [0; 4],
            ttbr1_el1: 0,
            mair: [0; 4],
            tpidr: [0; 4],
            tpidrro_el0: 0,
            scr_el3: 0,
            hcr_el2: 0,
            cpacr_el1: 0,
            cptr_el2: 0,
            cptr_el3: 0,
            par_el1: 0,
            cntfrq: 19_200_000,
            cntkctl_el1: 0,
            cnthctl_el2: 3,
            cntvoff_el2: 0,
            cntp: TimerChan::default(),
            cntv: TimerChan::default(),
            cnthp: TimerChan::default(),
            cntps: TimerChan::default(),
            sysreg_store: HashMap::new(),
            tlb: Tlb::new(),
            halted: true,
            waiting: false,
            fault_dump: None,
            event_register: false,
            el_instructions: [0; 4],
            irq_line: false,
            gic_seen: 0,
            fiq_line: false,
            instructions: 0,
            trace: false,
            trace_left: 0,
            trace_calls: false,
            trace_svc: false,
            trace_svc_asid: None,
            trace_el0: None,
            trace_el0_at: None,
            stop_on_fatal: false,
            pending_svc: Vec::new(),
            pending_smc: None,
            cur_pc: 0,
            cur_instr: 0,
            breakpoints: Vec::new(),
            watch: Vec::new(),
            tracepoints: Vec::new(),
            tp_gen: 0,
            tracepoint_hits: 0,
            dumps: Vec::new(),
            hit_breakpoint: false,
            undef_count: 0,
            stop_on_undef: false,
            stopped: false,
            sev_request: false,
            tlbi_request: Vec::new(),
            tlbi_pages: Vec::new(),
            tlbi_asids: Vec::new(),
            reported_sysregs: Default::default(),
        }
    }

    /// Cold reset into EL3 at `pc` (AArch64 reset vector).
    pub fn reset(&mut self, pc: u64) {
        let id = self.id;
        let bp = std::mem::take(&mut self.breakpoints);
        let watch = std::mem::take(&mut self.watch);
        let tracepoints = std::mem::take(&mut self.tracepoints);
        let dumps = std::mem::take(&mut self.dumps);
        let trace = self.trace;
        let sou = self.stop_on_undef;
        let trace_svc = self.trace_svc;
        let trace_svc_asid = self.trace_svc_asid;
        let trace_el0 = self.trace_el0;
        let trace_el0_at = self.trace_el0_at;
        let stop_on_fatal = self.stop_on_fatal;
        *self = Core::new(id);
        self.stop_on_fatal = stop_on_fatal;
        self.breakpoints = bp;
        self.watch = watch;
        self.tracepoints = tracepoints;
        self.dumps = dumps;
        self.trace = trace;
        self.trace_svc = trace_svc;
        self.trace_svc_asid = trace_svc_asid;
        self.trace_el0 = trace_el0;
        self.trace_el0_at = trace_el0_at;
        self.stop_on_undef = sou;
        self.pc = pc;
        self.halted = false;
    }

    // --- register access ------------------------------------------------

    /// Xn where 31 = XZR.
    #[inline]
    pub fn xr(&self, n: u32) -> u64 {
        if n == 31 {
            0
        } else {
            self.x[n as usize]
        }
    }

    #[inline]
    pub fn set_xr(&mut self, n: u32, v: u64) {
        if n != 31 {
            self.x[n as usize] = v;
        }
    }

    /// Wn/Xn write according to `sf`.
    #[inline]
    pub fn set_reg(&mut self, sf: bool, n: u32, v: u64) {
        self.set_xr(n, if sf { v } else { v & 0xffff_ffff });
    }

    #[inline]
    fn sp_index(&self) -> usize {
        if self.spsel {
            self.el as usize
        } else {
            0
        }
    }

    #[inline]
    pub fn sp(&self) -> u64 {
        self.sp_el[self.sp_index()]
    }

    #[inline]
    pub fn set_sp(&mut self, v: u64) {
        let i = self.sp_index();
        self.sp_el[i] = v;
    }

    /// Xn where 31 = SP.
    #[inline]
    pub fn xr_sp(&self, n: u32) -> u64 {
        if n == 31 {
            self.sp()
        } else {
            self.x[n as usize]
        }
    }

    #[inline]
    pub fn set_xr_sp(&mut self, n: u32, v: u64) {
        if n == 31 {
            self.set_sp(v)
        } else {
            self.x[n as usize] = v
        }
    }

    pub fn nzcv(&self) -> u64 {
        ((self.n as u64) << 31) | ((self.z as u64) << 30) | ((self.c as u64) << 29) | ((self.v as u64) << 28)
    }

    pub fn set_nzcv(&mut self, v: u64) {
        self.n = v & (1 << 31) != 0;
        self.z = v & (1 << 30) != 0;
        self.c = v & (1 << 29) != 0;
        self.v = v & (1 << 28) != 0;
    }

    /// PSTATE packed in SPSR format.
    pub fn pstate_bits(&self) -> u64 {
        self.nzcv()
            | ((self.ss as u64) << 21)
            | ((self.il as u64) << 20)
            | self.daif as u64
            | ((self.el as u64) << 2)
            | self.spsel as u64
    }

    pub fn condition(&self, cond: u32) -> bool {
        let r = match cond >> 1 {
            0 => self.z,
            1 => self.c,
            2 => self.n,
            3 => self.v,
            4 => self.c && !self.z,
            5 => self.n == self.v,
            6 => self.n == self.v && !self.z,
            _ => true,
        };
        if cond & 1 != 0 && cond != 0xf {
            !r
        } else {
            r
        }
    }

    // --- exceptions -------------------------------------------------------

    /// Whether the core is in the non-secure state (EL3 is always secure).
    #[inline]
    pub fn is_ns(&self) -> bool {
        self.el != 3 && self.scr_el3 & 1 != 0
    }

    /// Is EL2 implemented and enabled for the current security state?
    pub fn el2_enabled(&self) -> bool {
        self.scr_el3 & 1 != 0 // NS: Cortex-A57 has no secure EL2
    }

    /// Take an exception to `target` EL.
    pub fn take_exception(&mut self, target: u8, kind: ExcKind, esr: u64, far: Option<u64>, ret: u64) {
        let target = target.max(self.el).max(1);
        let base = self.vbar[target as usize] & !0x7ff;
        let mut off = if target == self.el {
            if self.spsel {
                0x200
            } else {
                0x000
            }
        } else {
            0x400
        };
        off += match kind {
            ExcKind::Sync => 0x000,
            ExcKind::Irq => 0x080,
            ExcKind::Fiq => 0x100,
            ExcKind::SError => 0x180,
        };
        let t = target as usize;
        self.spsr[t] = self.pstate_bits();
        self.elr[t] = ret;
        if kind == ExcKind::Sync {
            self.esr[t] = esr;
            if let Some(f) = far {
                self.far[t] = f;
            }
        }
        if self.trace || crate::log::enabled(crate::log::Level::Debug) {
            crate::debug!(
                "core{}: exception {:?} EL{} -> EL{} esr {:#x} elr {:#x} vector {:#x}",
                self.id,
                kind,
                self.el,
                target,
                esr,
                ret,
                base + off
            );
        }
        self.el = target;
        self.spsel = true;
        self.daif = 0xf << 6;
        self.ss = false;
        self.il = false;
        self.pc = base + off;
        self.waiting = false;
    }

    /// Synchronous exception to the default target for the current EL.
    pub fn sync_exception(&mut self, ec: u32, iss: u32, far: Option<u64>, ret: u64) {
        let target = self.default_sync_target();
        if self.trace_svc && self.el == 1 && (ec == 0x25 || ec == 0x21) {
            crate::info!(
                "EL1 abort core{} pc {:#x} ec {:#x} iss {:#x} far {:#x}",
                self.id,
                ret,
                ec,
                iss,
                far.unwrap_or(0)
            );
        }
        if self.trace_svc && self.el == 0 && ec != 0x15 {
            crate::info!(
                "EL0 exception core{} asid {:#x} pc {:#x} ec {:#x} iss {:#x} far {:#x}",
                self.id,
                self.ttbr0[1] >> 48,
                ret,
                ec,
                iss,
                far.unwrap_or(0)
            );
            let regs: Vec<String> = (0..31).map(|i| format!("x{}={:#x}", i, self.x[i])).collect();
            crate::info!("  {}", regs.join(" "));
            self.fault_dump = Some(ret);
        } else if self.el == 0 && ec != 0x15 && ec != 0x07 && crate::log::flag("SL_EL0_FAULTS", true) {
            // A program crashing (abort, undefined instruction, BRK): what
            // creport would report, also when it cannot write its file.
            // The first ones only (SL_EL0_FAULTS=0: none).
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 20 {
                let asid = self.ttbr0[1] >> 48;
                crate::warn!(
                    "EL0 exception in {} (asid {:#x}) on core {}: pc {:#x} ec {:#x} iss {:#x} far {:#x} sp {:#x} lr {:#x}",
                    svcstate::name_of(asid),
                    asid,
                    self.id,
                    ret,
                    ec,
                    iss,
                    far.unwrap_or(0),
                    self.sp_el[0],
                    self.x[30]
                );
                let regs: Vec<String> = (0..31).map(|i| format!("x{}={:#x}", i, self.x[i])).collect();
                crate::warn!("  {}", regs.join(" "));
                self.fault_dump = Some(ret);
            }
        }
        let esr = ((ec as u64) << 26) | (1 << 25) | iss as u64;
        self.take_exception(target, ExcKind::Sync, esr, far, ret);
    }

    pub fn default_sync_target(&self) -> u8 {
        if self.el == 0 {
            if self.el2_enabled() && self.hcr_el2 & (1 << 27) != 0 {
                2 // HCR_EL2.TGE
            } else {
                1
            }
        } else {
            self.el
        }
    }

    pub fn undefined(&mut self) -> Abort {
        self.undef_count += 1;
        if self.undef_count <= 32 {
            crate::warn!(
                "core{}: undefined/unimplemented instruction {:#010x} at {:#x} (EL{})",
                self.id,
                self.cur_instr,
                self.cur_pc,
                self.el
            );
        }
        if self.stop_on_undef {
            self.stopped = true;
        }
        self.sync_exception(ec::UNKNOWN, 0, None, self.cur_pc);
        Abort
    }

    /// Where an IRQ / FIQ would be routed, or None if masked.
    fn interrupt_target(&self, fiq: bool) -> Option<u8> {
        let scr_bit = if fiq { 1 << 2 } else { 1 << 1 };
        let hcr_bit = if fiq { 1 << 3 } else { 1 << 4 };
        let mask_bit = if fiq { 1 << 6 } else { 1 << 7 };
        let target = if self.scr_el3 & scr_bit != 0 {
            3
        } else if self.el < 2 && self.el2_enabled() && self.hcr_el2 & hcr_bit != 0 {
            2
        } else {
            1
        };
        if target < self.el {
            return None;
        }
        // Exceptions to a higher EL are not masked by PSTATE (except at EL3
        // routing to itself).
        if target == self.el && self.daif & mask_bit != 0 {
            return None;
        }
        Some(target)
    }

    pub(crate) fn check_interrupts(&mut self) -> bool {
        if self.fiq_line {
            if let Some(t) = self.interrupt_target(true) {
                self.take_exception(t, ExcKind::Fiq, 0, None, self.pc);
                return true;
            }
        }
        if self.irq_line {
            if let Some(t) = self.interrupt_target(false) {
                self.take_exception(t, ExcKind::Irq, 0, None, self.pc);
                return true;
            }
        }
        false
    }

    /// Whether a pending interrupt would wake this core from WFI.
    pub fn wakeup_pending(&self) -> bool {
        // WFI wakes on any pending interrupt even if masked by PSTATE.
        self.irq_line || self.fiq_line
    }

    pub fn eret(&mut self, bus: &mut Bus) -> Exec {
        if self.el == 0 {
            return Err(self.undefined());
        }
        let t = self.el as usize;
        let spsr = self.spsr[t];
        let ret = self.elr[t];
        if spsr & (1 << 4) != 0 {
            crate::error!("core{}: ERET to AArch32 (SPSR {:#x}, ELR {:#x}) is not supported", self.id, spsr, ret);
            self.stopped = true;
            return Err(Abort);
        }
        // An exception return clears the local exclusive monitor
        // (ClearExclusiveLocal in AArch64.ExceptionReturn): a reservation
        // left by an interrupted or abandoned LDXR does not outlive it.
        if bus.exclusive[self.id] != crate::bus::NO_EXCLUSIVE {
            bus.set_exclusive(self.id, crate::bus::NO_EXCLUSIVE);
        }
        let new_el = ((spsr >> 2) & 3) as u8;
        if new_el == 1 && self.el == 3 {
            if let Some((fid, pc)) = self.pending_smc.take() {
                crate::info!(
                    "SMC ret core{} pc {:#x} fid {:#x} -> x0={:#x} x1={:#x}",
                    self.id,
                    pc,
                    fid,
                    self.x[0],
                    self.x[1]
                );
            }
        }
        if new_el == 0 && ipcnames::err_watch() && ipcnames::err_watch_pending(self.ttbr0[1] >> 48, self.tpidrro_el0) {
            let asid = self.ttbr0[1] >> 48;
            let msg = ipcnames::err_watch_message(asid, self.tpidrro_el0);
            let mut b = self.read_el0_bytes(bus, msg, 0x40);
            // SL_SETTING: answer GetSettingsItemValue with the given value.
            if let Some((out, size, v, what)) = ipcnames::take_setting_request(asid, self.tpidrro_el0) {
                let n = v.len().min(size as usize);
                let mut ok = self.x[0] == 0;
                for (i, &byte) in v[..n].iter().enumerate() {
                    match self.translate_raw(bus, out + i as u64, mmu::Access::Write, 0) {
                        Ok(pa) => ok &= bus.mem.write_bytes(pa, &[byte]),
                        Err(_) => ok = false,
                    }
                }
                if let (true, Some((o, bytes))) = (ok, ipcnames::success_reply(&b, &(n as u64).to_le_bytes())) {
                    if let Ok(pa) = self.translate_raw(bus, msg + o as u64, mmu::Access::Write, 0) {
                        bus.mem.write_bytes(pa, &bytes);
                        let end = (o + bytes.len()).min(b.len());
                        b[o..end].copy_from_slice(&bytes[..end - o]);
                        crate::info!("SL_SETTING: {}'s {} answered {:02x?}", svcstate::name_of(asid).trim(), what, &v[..n]);
                    }
                }
            }
            if let Some(v) = ipcnames::quest_override() {
                let quest = ipcnames::pending_label(asid, self.tpidrro_el0).is_some_and(|l| l.starts_with("set:sys") && l.ends_with("#47"));
                if let (true, 0, Some(o)) = (quest, self.x[0], ipcnames::reply_data_offset(&b)) {
                    if let Ok(pa) = self.translate_raw(bus, msg + o as u64, mmu::Access::Write, 0) {
                        bus.mem.write_bytes(pa, &[v as u8]);
                        b[o] = v as u8;
                        crate::info!("SL_QUEST_FLAG: {}'s GetQuestFlag answered {}", svcstate::name_of(asid).trim(), v);
                    }
                }
            }
            let name = svcstate::name_of(asid);
            let line = ipcnames::err_watch_reply(asid, self.tpidrro_el0, self.x[0], &b, ipcnames::show_all_of(name.trim(), asid));
            if let Some(line) = line.filter(|_| ipcnames::err_log()) {
                let kind = if line.ends_with("-> ok") { "IPC" } else { "IPC error" };
                crate::warn!("{}: {} (asid {:#x}): {}", kind, name, asid, line);
            }
            if self.x[0] == 0 && self.pending_svc.is_empty() {
                // Learn the names of handles replies carry (as the trace does).
                ipcnames::reply(asid, self.id, &b);
            }
        }
        if new_el == 0 && !self.pending_svc.is_empty() {
            // Match the return to the SVC by address space and return address.
            let asid = self.ttbr0[1] >> 48;
            if let Some(k) = self.pending_svc.iter().position(|&(a, _, pc)| a == asid && pc.wrapping_add(4) == ret) {
                let (_, svc, pc) = self.pending_svc.remove(k);
                let mut extra = String::new();
                if svc == 0x21 || svc == 0x43 {
                    // The IPC reply in TLS (CMIF magic and result).
                    let b = self.read_el0_bytes(bus, self.tpidrro_el0, 0x40);
                    if svc == 0x21 && self.x[0] == 0 {
                        ipcnames::reply(asid, self.id, &b);
                    }
                    extra = String::from(" tls");
                    for w in b.chunks_exact(4) {
                        extra += &format!(" {:08x}", u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
                    }
                    if svc == 0x21 {
                        for (a, n) in ipcnames::nvdrv_reply(asid, self.id) {
                            let d = self.read_el0_bytes(bus, a, n.min(0x200) as usize);
                            extra += &format!(" out[{}] {}", n, ipcnames::hex_words(&d));
                            if n > 0x200 {
                                // Large structs keep results (fences) at the end.
                                let t = self.read_el0_bytes(bus, a + n - 0x40, 0x40);
                                extra += &format!(" .. {}", ipcnames::hex_words(&t));
                            }
                        }
                    }
                }
                crate::info!(
                    "SVC ret core{} asid {:#x} t{:x} pc {:#x} svc {:#04x} -> x0={:#x} x1={:#x} x2={:#x}{}",
                    self.id,
                    asid,
                    self.tpidrro_el0 & 0xffff_ffff,
                    pc,
                    svc,
                    self.x[0],
                    self.x[1],
                    self.x[2],
                    extra
                );
            }
        }
        if new_el > self.el {
            // Illegal return: stay, set IL
            self.il = true;
            self.pc = ret;
            return Ok(());
        }
        self.set_nzcv(spsr);
        self.daif = (spsr as u32) & (0xf << 6);
        self.ss = spsr & (1 << 21) != 0;
        self.il = spsr & (1 << 20) != 0;
        self.el = new_el;
        self.spsel = spsr & 1 != 0;
        self.pc = ret;
        Ok(())
    }

    /// Read guest memory through the EL0 translation (best effort, for logs).
    /// Log the code around an EL0 fault and the frame-pointer chain
    /// (`--trace-svc`), while the faulting process is still mapped.
    pub fn log_fault_dump(&mut self, bus: &mut Bus) {
        let Some(pc) = self.fault_dump.take() else { return };
        let base = pc.wrapping_sub(0x80);
        let code = self.read_el0_bytes(bus, base, 0x90);
        let words: Vec<String> =
            code.chunks_exact(4).map(|w| format!("{:08x}", u32::from_le_bytes([w[0], w[1], w[2], w[3]]))).collect();
        crate::info!("  code @{:#x}: {}", base, words.join(" "));
        crate::info!("  backtrace{}", self.el0_backtrace(bus));
    }

    /// Return addresses along the EL0 frame-pointer chain (x29).
    pub fn el0_backtrace(&mut self, bus: &mut Bus) -> String {
        let mut bt = format!(" lr={:#x}", self.x[30]);
        let mut fp = self.x[29];
        for _ in 0..16 {
            let f = self.read_el0_bytes(bus, fp, 16);
            if f.len() < 16 || fp == 0 {
                break;
            }
            bt += &format!(" {:#x}", u64::from_le_bytes(f[8..16].try_into().unwrap()));
            fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
        }
        bt
    }

    pub fn read_el0_bytes(&mut self, bus: &mut Bus, va: u64, len: usize) -> Vec<u8> {
        let mut out = Vec::with_capacity(len);
        while out.len() < len {
            let a = va.wrapping_add(out.len() as u64);
            let n = (len - out.len()).min(0x1000 - (a & 0xfff) as usize);
            let Ok(pa) = self.translate_raw(bus, a, mmu::Access::Read, 0) else { break };
            let start = out.len();
            out.resize(start + n, 0);
            if bus.is_ram(pa) && bus.is_ram(pa + n as u64 - 1) {
                bus.mem.read_bytes(pa, &mut out[start..]);
            } else {
                for i in 0..n {
                    out[start + i] = bus.read(pa + i as u64, 1, self.id) as u8;
                }
            }
        }
        out
    }

    /// The start of the program module (NSO) holding `va`: the nearest page
    /// at or below it whose second word is the offset of a "MOD0" header.
    pub fn module_base(&mut self, bus: &mut Bus, va: u64) -> Option<u64> {
        let mut page = va & !0xfff;
        for _ in 0..0x4000 {
            let w = self.read_el0_bytes(bus, page, 8);
            if w.len() < 8 {
                return None;
            }
            let off = u32::from_le_bytes(w[4..8].try_into().unwrap()) as u64;
            if off != 0 && off < 0x400_0000 && off & 3 == 0 && self.read_el0_bytes(bus, page + off, 4) == b"MOD0" {
                return Some(page);
            }
            page = page.checked_sub(0x1000)?;
        }
        None
    }

    // --- execution ----------------------------------------------------------

    /// Execute up to `n` instructions; returns how many ran.
    /// Take in SL_LOG_MOD tracepoints placed since the last look. True when
    /// new ones came: translated code (chained past them) must be dropped.
    pub fn sync_mod_tracepoints(&mut self) -> bool {
        let g = svcstate::MOD_TP_GEN.load(std::sync::atomic::Ordering::Relaxed);
        if g == self.tp_gen {
            return false;
        }
        self.tp_gen = g;
        let mut added = false;
        for a in svcstate::mod_tracepoint_list() {
            if !self.tracepoints.contains(&a) {
                self.tracepoints.push(a);
                added = true;
            }
        }
        added
    }

    pub fn run(&mut self, bus: &mut Bus, n: u64) -> u64 {
        let _ = self.sync_mod_tracepoints();
        let mut done = 0;
        while done < n && !self.stopped {
            if self.halted {
                break;
            }
            // A core that just sent an inter-core SGI yields so the targets
            // can take it; the scheduler clears the flag before running them.
            if bus.sig.yield_master {
                break;
            }
            if self.fault_dump.is_some() {
                self.log_fault_dump(bus);
            }
            if self.waiting {
                if self.wakeup_pending() || self.event_register {
                    self.waiting = false;
                    self.event_register = false;
                } else {
                    break;
                }
            }
            if self.irq_line || self.fiq_line || bus.dev.gic.changes() != self.gic_seen {
                // The lines were sampled at the start of the slice; resample
                // before acting on them (the handler may have acked/EOId, or
                // a device may have raised one since).
                self.refresh_irq_lines(bus);
                if self.check_interrupts() {
                    continue;
                }
            }
            if let Some((pc, t)) = self.trace_el0_at {
                // --trace-el0-at 0: start once the Wi-Fi firmware stand-in
                // sees the ioctl named by SL_TRACE_AFTER_IOCTL.
                let hit = if pc == 0 {
                    crate::soc::brcm_fw::TRACE_REQUESTED.swap(false, std::sync::atomic::Ordering::Relaxed)
                } else {
                    pc == self.pc
                };
                if hit {
                    crate::info!("core{}: EL0 trace starts at {:#x}", self.id, pc);
                    bus.trace_el0_on = Some(t);
                }
            }
            if bus.trace_el0_on.is_some() && self.trace_el0.is_none() {
                self.trace_el0 = bus.trace_el0_on;
            }
            if self.el == 0 && alloc_hack::pcs().contains(&self.pc) && alloc_hack::step(self) {
                continue;
            }
            if self.el == 0 && alloc_hack::skip_pcs().contains(&self.pc) && self.x[2] as u32 == u32::MAX {
                // SL_SKIP_CALL: skip a call whose x2 (an index) is -1.
                self.pc += 4;
                continue;
            }
            if self.el == 0 {
                if let Some(&(_, to)) = alloc_hack::jumps().iter().find(|j| j.0 == self.pc) {
                    // SL_JUMP=<from>:<to>,...: continue at `to` instead.
                    self.pc = to;
                    continue;
                }
            }
            if self.el == 0 && alloc_hack::ret_pcs().contains(&self.pc) && self.x[2] as u32 == u32::MAX {
                // SL_RET_IF_NEG: return at once from a function called
                // with x2 (an index) = -1.
                self.pc = self.x[30];
                continue;
            }
            if !self.tracepoints.is_empty() && self.tracepoints.contains(&self.pc) {
                self.tracepoint_hits += 1;
                let regs: Vec<String> = (0..31).map(|i| format!("x{}={:#x}", i, self.x[i])).collect();
                crate::info!(
                    "tracepoint core{} (instr {}, {} us) EL{} asid {:#x} pc {:#x} sp {:#x} {}",
                    self.id,
                    self.instructions,
                    bus.clock.us(),
                    self.el,
                    self.ttbr0[1] >> 48,
                    self.pc,
                    self.sp(),
                    regs.join(" ")
                );
                let v: Vec<String> = (0..8).map(|i| format!("v{}={:#x}", i, self.vreg[i])).collect();
                crate::info!("  {}", v.join(" "));
                if self.el == 0 {
                    crate::info!("  backtrace{}", self.el0_backtrace(bus));
                    // SL_TP_DEREF=1: also dump what x0..x4 point to.
                    if std::env::var_os("SL_TP_DEREF").is_some() {
                        for r in 0..5 {
                            let b = self.read_el0_bytes(bus, self.x[r], 0x60);
                            if b.len() == 0x60 {
                                let w: Vec<String> = b.chunks(8).map(|c| format!("{:x}", u64::from_le_bytes(c.try_into().unwrap()))).collect();
                                crate::info!("  [x{}] {}", r, w.join(" "));
                            }
                        }
                    }
                }
            }
            if !self.dumps.is_empty() {
                let pc = self.pc;
                for (va, len) in self.dumps.iter().filter(|d| d.0 == pc).map(|d| (d.1, d.2)).collect::<Vec<_>>() {
                    let b = self.read_el0_bytes(bus, va, len);
                    if len > 4096 {
                        // Large dumps (code): once, to dump_<va>.bin.
                        let path = format!("dump_{:x}.bin", va);
                        let _ = std::fs::write(&path, &b);
                        crate::info!("dump pc {:#x}: {:#x} bytes at {:#x} -> {}", pc, b.len(), va, path);
                        self.dumps.retain(|d| !(d.0 == pc && d.1 == va));
                        continue;
                    }
                    for (i, row) in b.chunks(32).enumerate() {
                        let hex: Vec<String> = row.iter().map(|x| format!("{:02x}", x)).collect();
                        crate::info!("dump pc {:#x} {:#x}: {}", pc, va + 32 * i as u64, hex.join(" "));
                    }
                }
            }
            if !self.breakpoints.is_empty() && self.breakpoints.contains(&self.pc) {
                if !self.hit_breakpoint {
                    self.hit_breakpoint = true;
                    break;
                }
                self.hit_breakpoint = false;
            }
            self.el_instructions[self.el as usize & 3] += 1;
            self.step(bus);
            done += 1;
        }
        self.instructions += done;
        done
    }

    pub fn step(&mut self, bus: &mut Bus) {
        let pc = self.pc;
        self.cur_pc = pc;
        if pc & 3 != 0 {
            self.sync_exception(ec::PC_ALIGN, 0, Some(pc), pc);
            return;
        }
        let Ok(instr) = self.fetch(bus, pc) else { return };
        if let Some((asid, lo, hi)) = self.trace_el0 {
            if self.el == 0 && self.ttbr0[1] >> 48 == asid && (lo..hi).contains(&pc) {
                crate::info!(
                    "EL0 {:#x}: {:08x} x0={:#x} x1={:#x} x2={:#x} x3={:#x} x30={:#x}",
                    pc,
                    instr,
                    self.x[0],
                    self.x[1],
                    self.x[2],
                    self.x[3],
                    self.x[30]
                );
            }
        }
        self.cur_instr = instr;
        if self.trace {
            // Calls-only: BL, BLR, BR, RET, ERET, WFI/WFE, SVC/HVC/SMC, and
            // the first instruction at an exception vector.
            let flow = instr >> 26 == 0x25
                || instr & 0xff9f_fc1f == 0xd61f_0000
                || instr & 0xffff_fc1f == 0xd65f_0000
                || instr == 0xd69f_03e0
                || instr & 0xffff_ffdf == 0xd503_205f
                || instr & 0xffe0_001c == 0xd400_0000
                || (pc.wrapping_sub(self.vbar[self.el as usize & 3]) < 0x800 && pc & 0x7f == 0);
            if self.trace_calls && !flow {
                // not logged
            } else if self.trace_left > 0 {
                crate::info!(
                    "core{} EL{} {:016x}: {:08x} x0={:#x} x1={:#x} x2={:#x} x3={:#x} x8={:#x} x30={:#x} sp={:#x}",
                    self.id,
                    self.el,
                    pc,
                    instr,
                    self.x[0],
                    self.x[1],
                    self.x[2],
                    self.x[3],
                    self.x[8],
                    self.x[30],
                    if self.el == 0 { self.sp_el[0] } else { self.sp_el[self.el as usize] }
                );
                self.trace_left -= 1;
                if self.trace_left == 0 {
                    self.trace = false;
                    self.trace_calls = false;
                    crate::info!("core{}: SL_TRACE_SVC trace ends", self.id);
                }
            } else {
                crate::info!("core{} EL{} {:016x}: {:08x}", self.id, self.el, pc, instr);
            }
        }
        self.pc = pc.wrapping_add(4);
        let _ = self.execute(bus, instr);
    }

    /// Run one instruction for the JIT: `instr` at `pc`. Returns true when
    /// the translated block must end here (control flow, mode or run state
    /// changed, or a code page was written).
    pub fn jit_exec(&mut self, bus: &mut Bus, instr: u32, pc: u64) -> bool {
        self.cur_pc = pc;
        crate::bus::note_pc(pc, self.cur_asid());
        self.cur_instr = instr;
        self.pc = pc.wrapping_add(4);
        let (el, spsel, daif) = (self.el, self.spsel, self.daif);
        let _ = self.execute(bus, instr);
        self.pc != pc.wrapping_add(4)
            || self.el != el
            || self.spsel != spsel
            || self.daif != daif
            || self.waiting
            || self.halted
            || self.stopped
            || self.sev_request
            || !self.tlbi_request.is_empty()
            || bus.mem.code_pages_a64.has_dirty()
    }

    fn execute(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let op0 = (i >> 25) & 0xf;
        match op0 {
            0b1000 | 0b1001 => self.exec_dp_imm(i),
            0b1010 | 0b1011 => self.exec_branch_sys(bus, i),
            0b0100 | 0b0110 | 0b1100 | 0b1110 => self.exec_ldst(bus, i),
            0b0101 | 0b1101 => self.exec_dp_reg(i),
            0b0111 | 0b1111 => self.exec_simd_fp(i),
            _ => Err(self.undefined()),
        }
    }

    /// Read a system counter value as seen by this core.
    pub fn cntpct(bus: &Bus) -> u64 {
        bus.clock.cntpct()
    }

    /// Push this core's timer outputs into the GIC and resample its IRQ/FIQ
    /// outputs for this core.
    pub fn refresh_irq_lines(&mut self, bus: &mut Bus) {
        use crate::soc::gic;
        let t = self.timer_outputs(bus.clock.cntpct());
        let g = &mut bus.dev.gic;
        g.set_ppi(self.id, gic::PPI_NS_PHYS_TIMER, t[0]);
        g.set_ppi(self.id, gic::PPI_VIRT_TIMER, t[1]);
        g.set_ppi(self.id, gic::PPI_HYP_TIMER, t[2]);
        g.set_ppi(self.id, gic::PPI_SEC_PHYS_TIMER, t[3]);
        let (irq, fiq) = g.outputs(self.id);
        self.gic_seen = g.changes();
        self.irq_line = irq;
        self.fiq_line = fiq;
    }

    /// Recompute timer interrupt outputs: (phys NS, virt, hyp, secure phys).
    pub fn timer_outputs(&self, count: u64) -> [bool; 4] {
        let vcount = count.wrapping_sub(self.cntvoff_el2);
        [self.cntp.asserted(count), self.cntv.asserted(vcount), self.cnthp.asserted(count), self.cntps.asserted(count)]
    }

    /// Earliest counter value at which an enabled, unmasked timer fires.
    pub fn next_timer_deadline(&self) -> Option<u64> {
        let mut best: Option<u64> = None;
        let mut consider = |c: &TimerChan, off: u64| {
            if c.ctl & 1 != 0 && c.ctl & 2 == 0 {
                let t = c.cval.wrapping_add(off);
                best = Some(best.map_or(t, |b| b.min(t)));
            }
        };
        consider(&self.cntp, 0);
        consider(&self.cntv, self.cntvoff_el2);
        consider(&self.cnthp, 0);
        consider(&self.cntps, 0);
        best
    }
}

// --- bit helpers used by the executors -----------------------------------

#[inline]
pub(crate) fn bits(i: u32, hi: u32, lo: u32) -> u32 {
    (i >> lo) & ((1u32 << (hi - lo + 1)) - 1)
}

#[inline]
pub(crate) fn bit(i: u32, n: u32) -> bool {
    (i >> n) & 1 != 0
}

#[inline]
pub(crate) fn sext(v: u64, width: u32) -> u64 {
    let s = 64 - width;
    (((v << s) as i64) >> s) as u64
}

#[cfg(test)]
mod tests;

/// Workaround (SL_ALLOC_HACK=<entry>,<check>): a process whose allocator
/// runs dry gets the memory from a heap the emulator asks the kernel for.
/// At `entry` (an allocation wrapper taking x0 = alignment, x1 = size) the
/// request is noted; at `check` (where x0 is the wrapper's result, tested
/// for NULL) a NULL result makes the core issue svcSetHeapSize on the
/// process's behalf and, on return to `check`, x0 becomes an aligned block
/// of the grown heap. Used for overlayDisp, whose graphics allocator is too
/// small for its window textures under emulation.
pub mod alloc_hack {
    use super::{ec, Core, ExcKind};
    use std::collections::HashMap;
    use std::sync::{Mutex, OnceLock};

    #[derive(Default)]
    struct Proc {
        request: (u64, u64),
        heap: Option<u64>,
        used: u64,
        pending: Option<u64>,
    }

    static PROCS: Mutex<Option<HashMap<u64, Proc>>> = Mutex::new(None);
    const HEAP_UNIT: u64 = 0x20_0000;

    /// (entry, check) program counters, if enabled.
    pub fn pcs() -> &'static [u64] {
        static PCS: OnceLock<Vec<u64>> = OnceLock::new();
        PCS.get_or_init(|| {
            std::env::var("SL_ALLOC_HACK")
                .map(|v| {
                    v.split(',')
                        .filter_map(|a| u64::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok())
                        .collect::<Vec<_>>()
                })
                .ok()
                .filter(|v| v.len() == 2)
                .unwrap_or_default()
        })
    }

    /// SL_SKIP_CALL=<pc>,...: calls skipped while x2 holds -1 (overlayDisp
    /// presents window texture -1 after a failed acquire).
    pub fn skip_pcs() -> &'static [u64] {
        static PCS: OnceLock<Vec<u64>> = OnceLock::new();
        PCS.get_or_init(|| {
            std::env::var("SL_SKIP_CALL")
                .map(|v| v.split(',').filter_map(|a| u64::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok()).collect())
                .unwrap_or_default()
        })
    }

    /// SL_JUMP=<from>:<to>,...: EL0 control transfers forced by the user.
    pub fn jumps() -> &'static [(u64, u64)] {
        static J: OnceLock<Vec<(u64, u64)>> = OnceLock::new();
        J.get_or_init(|| {
            let hex = |a: &str| u64::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok();
            std::env::var("SL_JUMP")
                .map(|v| v.split(',').filter_map(|p| p.split_once(':')).filter_map(|(f, t)| Some((hex(f)?, hex(t)?))).collect())
                .unwrap_or_default()
        })
    }

    /// SL_RET_IF_NEG=<pc>,...: functions that return at once when called
    /// with x2 = -1 (NVN's present of window texture -1).
    pub fn ret_pcs() -> &'static [u64] {
        static PCS: OnceLock<Vec<u64>> = OnceLock::new();
        PCS.get_or_init(|| {
            std::env::var("SL_RET_IF_NEG")
                .map(|v| v.split(',').filter_map(|a| u64::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok()).collect())
                .unwrap_or_default()
        })
    }

    /// Runs at one of the hooked pcs; true when it redirected the core.
    pub fn step(core: &mut Core) -> bool {
        let (entry, check) = (pcs()[0], pcs()[1]);
        let asid = core.ttbr0[1] >> 48;
        let mut procs = PROCS.lock().unwrap_or_else(|e| e.into_inner());
        let p = procs.get_or_insert_with(HashMap::new).entry(asid).or_default();
        if core.pc == entry {
            p.request = (core.x[1], core.x[0].max(1));
            return false;
        }
        if core.pc != check {
            return false;
        }
        if let Some(offset) = p.pending.take() {
            // Back from svcSetHeapSize: x0 result, x1 heap base.
            if core.x[0] != 0 {
                crate::warn!("alloc hack: SetHeapSize failed ({:#x})", core.x[0]);
                core.x[0] = 0;
                return false;
            }
            let base = *p.heap.get_or_insert(core.x[1]);
            p.used = offset + p.request.0;
            core.x[0] = base + offset;
            crate::warn!("alloc hack: asid {:#x} gets {:#x} bytes at {:#x}", asid, p.request.0, core.x[0]);
            return false;
        }
        if core.x[0] != 0 || p.request.0 == 0 {
            return false;
        }
        let (size, align) = p.request;
        let offset = (p.used + align - 1) & !(align - 1);
        let total = (offset + size + HEAP_UNIT - 1) & !(HEAP_UNIT - 1);
        p.pending = Some(offset);
        // svcSetHeapSize(size = x1), returning to `check`.
        core.x[1] = total;
        let target = core.default_sync_target();
        let esr = ((ec::SVC64 as u64) << 26) | (1 << 25) | 1;
        core.take_exception(target, ExcKind::Sync, esr, None, check);
        true
    }
}

/// A TLB invalidation (TLBI) operation.
#[derive(Clone, Copy, Debug)]
pub enum Tlbi {
    All,
    /// VA page (VA[55:12]).
    Page(u64),
    Asid(u16),
}

impl Core {
    /// Apply a TLBI on this core.
    pub fn tlb_invalidate(&mut self, op: Tlbi) {
        match op {
            Tlbi::All => self.tlb.flush(),
            Tlbi::Page(p) => {
                self.tlb.invalidate_page(p);
                self.tlbi_pages.push(p);
            }
            Tlbi::Asid(a) => {
                self.tlb.invalidate_asid(a);
                self.tlbi_asids.push(a);
            }
        }
    }
}
