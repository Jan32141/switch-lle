//! ARM7TDMI (ARMv4T) interpreter for the BPMP / "AVP" / COP.
//!
//! The BPMP is the first processor to run on the Tegra X1: it executes the
//! BootROM, the RCM payload (fusée, hekate, ...) or package1ldr, brings up
//! DRAM and then releases the Cortex-A57 cluster from reset.
//!
//! Exceptions do not use an in-memory vector table: the handler addresses
//! come from the EVP_COP_* registers (see `soc::evp`).

mod thumb;

use crate::bus::Bus;
use crate::soc::REQ_BPMP;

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
pub const FLAG_I: u32 = 1 << 7;
pub const FLAG_F: u32 = 1 << 6;
pub const FLAG_T: u32 = 1 << 5;

/// ARM exception vector offsets.
pub const VEC_RESET: u32 = 0x00;
pub const VEC_UNDEF: u32 = 0x04;
pub const VEC_SWI: u32 = 0x08;
pub const VEC_PABT: u32 = 0x0c;
pub const VEC_DABT: u32 = 0x10;
pub const VEC_IRQ: u32 = 0x18;
pub const VEC_FIQ: u32 = 0x1c;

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

pub struct Arm7 {
    /// Current register view. r[15] holds the address of the *next*
    /// instruction to fetch; reads of PC as an operand add the pipeline
    /// offset explicitly.
    pub r: [u32; 16],
    pub cpsr: u32,
    spsr: [u32; 6],
    r13_bank: [u32; 6],
    r14_bank: [u32; 6],
    fiq_r8_12: [u32; 5],
    usr_r8_12: [u32; 5],
    pub halted: bool,
    pub instructions: u64,
    /// Address of the instruction currently executing.
    pub cur_pc: u32,
    pub trace: bool,
    /// Breakpoints: stop when PC reaches one of these.
    pub breakpoints: Vec<u32>,
    pub hit_breakpoint: bool,
    undef_reported: u32,
}

impl Default for Arm7 {
    fn default() -> Self {
        Self::new()
    }
}

impl Arm7 {
    pub fn new() -> Arm7 {
        Arm7 {
            r: [0; 16],
            cpsr: MODE_SVC | FLAG_I | FLAG_F,
            spsr: [0; 6],
            r13_bank: [0; 6],
            r14_bank: [0; 6],
            fiq_r8_12: [0; 5],
            usr_r8_12: [0; 5],
            halted: false,
            instructions: 0,
            cur_pc: 0,
            trace: false,
            breakpoints: Vec::new(),
            hit_breakpoint: false,
            undef_reported: 0,
        }
    }

    /// Reset into ARM state, SVC mode, interrupts masked, at `pc`.
    pub fn reset(&mut self, pc: u32) {
        let bp = std::mem::take(&mut self.breakpoints);
        let trace = self.trace;
        *self = Arm7::new();
        self.breakpoints = bp;
        self.trace = trace;
        self.set_pc(pc);
    }

    #[inline]
    pub fn mode(&self) -> u32 {
        self.cpsr & 0x1f
    }

    #[inline]
    pub fn thumb(&self) -> bool {
        self.cpsr & FLAG_T != 0
    }

    pub fn set_pc(&mut self, pc: u32) {
        self.r[15] = if self.thumb() { pc & !1 } else { pc & !3 };
    }

    pub fn pc(&self) -> u32 {
        self.r[15]
    }

    /// Switch processor mode, swapping banked registers.
    pub fn switch_mode(&mut self, new: u32) {
        let old = self.mode();
        let ob = bank_of(old);
        let nb = bank_of(new);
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

    pub fn spsr(&self) -> u32 {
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

    /// Write CPSR (mode switches handled).
    pub fn write_cpsr(&mut self, v: u32) {
        let new_mode = v & 0x1f;
        if new_mode != self.mode() {
            self.switch_mode(new_mode);
        }
        self.cpsr = v;
    }

    /// Enter an exception. `return_addr` is what LR of the new mode gets.
    pub fn exception(&mut self, bus: &Bus, vector: u32, return_addr: u32) {
        let (mode, mask_f) = match vector {
            VEC_RESET => (MODE_SVC, true),
            VEC_UNDEF => (MODE_UND, false),
            VEC_SWI => (MODE_SVC, false),
            VEC_PABT | VEC_DABT => (MODE_ABT, false),
            VEC_IRQ => (MODE_IRQ, false),
            _ => (MODE_FIQ, true),
        };
        let old_cpsr = self.cpsr;
        self.switch_mode(mode);
        self.set_spsr(old_cpsr);
        self.r[14] = return_addr;
        self.cpsr &= !FLAG_T;
        self.cpsr |= FLAG_I;
        if mask_f {
            self.cpsr |= FLAG_F;
        }
        let handler = bus.dev.evp.cop_vector(vector);
        self.r[15] = if handler != 0 { handler & !3 } else { vector };
        crate::trace!("BPMP: exception vector {:#x} -> {:#x}", vector, self.r[15]);
    }

    /// Check interrupt lines from the ICTLR.
    pub(crate) fn check_interrupts(&mut self, bus: &Bus) -> bool {
        if bus.sig.bpmp_fiq && self.cpsr & FLAG_F == 0 {
            let ret = self.r[15] + 4;
            self.exception(bus, VEC_FIQ, ret);
            return true;
        }
        if bus.sig.bpmp_irq && self.cpsr & FLAG_I == 0 {
            let ret = self.r[15] + 4;
            self.exception(bus, VEC_IRQ, ret);
            return true;
        }
        false
    }

    /// Execute up to `n` instructions. Returns the number executed.
    pub fn run(&mut self, bus: &mut Bus, n: u64) -> u64 {
        self.run_ticking(bus, n, false)
    }

    /// Like `run`, optionally advancing the global clock by one tick per
    /// instruction (when the BPMP is the scheduler's time master). Stops
    /// early when the flow controller halts or resets the BPMP.
    pub fn run_ticking(&mut self, bus: &mut Bus, n: u64, tick: bool) -> u64 {
        let mut done = 0;
        while done < n {
            if self.halted || (tick && (bus.sig.bpmp_halted || bus.sig.bpmp_in_reset)) {
                break;
            }
            if (bus.sig.bpmp_irq || bus.sig.bpmp_fiq) && self.check_interrupts(bus) {
                continue;
            }
            if !self.breakpoints.is_empty() && self.breakpoints.contains(&self.r[15]) {
                if !self.hit_breakpoint {
                    self.hit_breakpoint = true;
                    break;
                }
                self.hit_breakpoint = false;
            }
            self.step(bus);
            done += 1;
            if tick {
                bus.clock.ticks += 1;
            }
        }
        self.instructions += done;
        done
    }

    pub fn step(&mut self, bus: &mut Bus) {
        let pc = self.r[15];
        self.cur_pc = pc;
        {
            // SL_PC_RING=1: record recent BPMP PCs so a halt can print the path
            // that led into it (see bus::pc_ring_dump / flow controller halt).
            static RING_INIT: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            RING_INIT.get_or_init(|| {
                if std::env::var("SL_PC_RING").is_ok_and(|v| v != "0") {
                    crate::bus::PC_RING_ON.store(true, std::sync::atomic::Ordering::Relaxed);
                }
            });
        }
        crate::bus::note_pc(pc as u64, 0);
        // SL_BPMP_REGDUMP_PC=<hex>[,<hex>...]: dump r0-r3/ip/sp/lr whenever the
        // BPMP PC reaches any of those addresses (first 64 hits total), to see
        // a routine's arguments/caller or trace which checkpoints are hit.
        {
            use std::sync::atomic::{AtomicU64, Ordering};
            static DUMP_PCS: std::sync::OnceLock<Vec<u64>> = std::sync::OnceLock::new();
            static DUMP_N: AtomicU64 = AtomicU64::new(0);
            let pcs = DUMP_PCS.get_or_init(|| {
                std::env::var("SL_BPMP_REGDUMP_PC")
                    .ok()
                    .map(|v| {
                        v.split(',')
                            .filter_map(|p| u64::from_str_radix(p.trim().trim_start_matches("0x"), 16).ok())
                            .collect()
                    })
                    .unwrap_or_default()
            });
            if !pcs.is_empty() && pcs.contains(&(pc as u64)) && DUMP_N.fetch_add(1, Ordering::Relaxed) < 64 {
                crate::info!(
                    "BPMPREG pc={:#x} r0={:#x} r1={:#x} r2={:#x} r3={:#x} ip={:#x} sp={:#x} lr={:#x}",
                    pc, self.r[0], self.r[1], self.r[2], self.r[3], self.r[12], self.r[13], self.r[14]
                );
            }
        }
        if self.thumb() {
            let op = bus.read(pc as u64, 2, REQ_BPMP) as u16;
            if self.trace {
                crate::info!("BPMP T {:08x}: {:04x}  {}", pc, op, self.reg_summary());
            }
            self.r[15] = pc.wrapping_add(2);
            self.exec_thumb(bus, op);
        } else {
            let op = bus.read(pc as u64, 4, REQ_BPMP) as u32;
            if self.trace {
                crate::info!("BPMP A {:08x}: {:08x}  {}", pc, op, self.reg_summary());
            }
            self.r[15] = pc.wrapping_add(4);
            if self.cond_passed(op >> 28) {
                self.exec_arm(bus, op);
            }
        }
    }

    pub fn reg_summary(&self) -> String {
        let mut s = String::new();
        for i in 0..15 {
            s += &format!("r{}={:x} ", i, self.r[i]);
        }
        s += &format!("cpsr={:08x}", self.cpsr);
        s
    }

    #[inline]
    fn flag(&self, f: u32) -> bool {
        self.cpsr & f != 0
    }

    #[inline]
    pub fn cond_passed(&self, cond: u32) -> bool {
        let n = self.flag(FLAG_N);
        let z = self.flag(FLAG_Z);
        let c = self.flag(FLAG_C);
        let v = self.flag(FLAG_V);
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
            0xe => true,
            _ => false, // 0xF: unconditional space is undefined on v4
        }
    }

    #[inline]
    fn set_nz(&mut self, v: u32) {
        self.cpsr = (self.cpsr & !(FLAG_N | FLAG_Z)) | (v & FLAG_N) | if v == 0 { FLAG_Z } else { 0 };
    }

    #[inline]
    fn set_c(&mut self, c: bool) {
        if c {
            self.cpsr |= FLAG_C
        } else {
            self.cpsr &= !FLAG_C
        }
    }

    #[inline]
    fn set_v(&mut self, v: bool) {
        if v {
            self.cpsr |= FLAG_V
        } else {
            self.cpsr &= !FLAG_V
        }
    }

    /// Register read as an operand in ARM state (PC reads as current + 8).
    #[inline]
    fn reg_arm(&self, n: usize) -> u32 {
        if n == 15 {
            self.cur_pc.wrapping_add(8)
        } else {
            self.r[n]
        }
    }

    pub fn add_with_flags(&mut self, a: u32, b: u32, carry_in: bool, set: bool) -> u32 {
        let r64 = a as u64 + b as u64 + carry_in as u64;
        let r = r64 as u32;
        if set {
            self.set_nz(r);
            self.set_c(r64 > 0xffff_ffff);
            self.set_v(((a ^ r) & (b ^ r)) >> 31 != 0);
        }
        r
    }

    pub fn sub_with_flags(&mut self, a: u32, b: u32, carry_in: bool, set: bool) -> u32 {
        // a - b - !carry  ==  a + !b + carry
        self.add_with_flags(a, !b, carry_in, set)
    }

    /// Barrel shifter. Returns (value, carry out).
    pub fn shift(&self, val: u32, typ: u32, amount: u32, imm_form: bool) -> (u32, bool) {
        let c = self.flag(FLAG_C);
        match typ {
            0 => {
                // LSL
                if amount == 0 {
                    (val, c)
                } else if amount < 32 {
                    (val << amount, (val >> (32 - amount)) & 1 != 0)
                } else if amount == 32 {
                    (0, val & 1 != 0)
                } else {
                    (0, false)
                }
            }
            1 => {
                // LSR (#0 in immediate form means #32)
                let amount = if imm_form && amount == 0 { 32 } else { amount };
                if amount == 0 {
                    (val, c)
                } else if amount < 32 {
                    (val >> amount, (val >> (amount - 1)) & 1 != 0)
                } else if amount == 32 {
                    (0, val >> 31 != 0)
                } else {
                    (0, false)
                }
            }
            2 => {
                // ASR
                let amount = if imm_form && amount == 0 { 32 } else { amount };
                if amount == 0 {
                    (val, c)
                } else if amount < 32 {
                    (((val as i32) >> amount) as u32, (val >> (amount - 1)) & 1 != 0)
                } else {
                    let s = ((val as i32) >> 31) as u32;
                    (s, s & 1 != 0)
                }
            }
            _ => {
                // ROR / RRX
                if imm_form && amount == 0 {
                    (((c as u32) << 31) | (val >> 1), val & 1 != 0)
                } else if amount == 0 {
                    (val, c)
                } else {
                    let a = amount & 31;
                    if a == 0 {
                        (val, val >> 31 != 0)
                    } else {
                        (val.rotate_right(a), (val >> (a - 1)) & 1 != 0)
                    }
                }
            }
        }
    }

    fn undefined(&mut self, bus: &Bus, op: u32) {
        if self.undef_reported < 16 {
            self.undef_reported += 1;
            crate::warn!(
                "BPMP: undefined instruction {:#010x} at {:#010x} ({})",
                op,
                self.cur_pc,
                if self.thumb() { "Thumb" } else { "ARM" }
            );
        }
        let ret = self.cur_pc.wrapping_add(if self.thumb() { 2 } else { 4 });
        self.exception(bus, VEC_UNDEF, ret);
    }

    pub(crate) fn exec_arm(&mut self, bus: &mut Bus, op: u32) {
        match (op >> 25) & 7 {
            0b000 => {
                if op & 0x0fff_fff0 == 0x012f_ff10 {
                    // BX
                    let t = self.reg_arm((op & 0xf) as usize);
                    if t & 1 != 0 {
                        self.cpsr |= FLAG_T;
                        self.r[15] = t & !1;
                    } else {
                        self.r[15] = t & !3;
                    }
                } else if op & 0x0fc0_00f0 == 0x0000_0090 {
                    self.arm_mul(op);
                } else if op & 0x0f80_00f0 == 0x0080_0090 {
                    self.arm_mull(op);
                } else if op & 0x0fb0_0ff0 == 0x0100_0090 {
                    self.arm_swp(bus, op);
                } else if op & 0x0e00_0090 == 0x0000_0090 && op & 0x60 != 0 {
                    self.arm_halfword(bus, op);
                } else if op & 0x0fbf_0fff == 0x010f_0000 {
                    // MRS
                    let rd = ((op >> 12) & 0xf) as usize;
                    self.r[rd] = if op & (1 << 22) != 0 { self.spsr() } else { self.cpsr };
                } else if op & 0x0db0_f000 == 0x0120_f000 {
                    let v = self.reg_arm((op & 0xf) as usize);
                    self.arm_msr(op, v);
                } else if op & 0x0190_0000 == 0x0100_0000 {
                    // TST/TEQ/CMP/CMN without S: not data processing on v4
                    self.undefined(bus, op);
                } else {
                    self.arm_data_processing(op);
                }
            }
            0b001 => {
                if op & 0x0db0_f000 == 0x0120_f000 {
                    let imm = op & 0xff;
                    let rot = ((op >> 8) & 0xf) * 2;
                    self.arm_msr(op, imm.rotate_right(rot));
                } else if op & 0x0190_0000 == 0x0100_0000 {
                    self.undefined(bus, op);
                } else {
                    self.arm_data_processing(op);
                }
            }
            0b010 => self.arm_single_transfer(bus, op),
            0b011 => {
                if op & 0x10 != 0 {
                    self.undefined(bus, op);
                } else {
                    self.arm_single_transfer(bus, op);
                }
            }
            0b100 => self.arm_block_transfer(bus, op),
            0b101 => {
                let off = (((op & 0x00ff_ffff) << 8) as i32 >> 6) as u32;
                if op & (1 << 24) != 0 {
                    self.r[14] = self.cur_pc.wrapping_add(4);
                }
                self.r[15] = self.cur_pc.wrapping_add(8).wrapping_add(off);
            }
            0b110 => self.undefined(bus, op),
            _ => {
                if op & (1 << 24) != 0 {
                    let ret = self.cur_pc.wrapping_add(4);
                    self.exception(bus, VEC_SWI, ret);
                } else {
                    self.undefined(bus, op);
                }
            }
        }
    }

    fn arm_msr(&mut self, op: u32, val: u32) {
        let spsr = op & (1 << 22) != 0;
        let mut mask = 0u32;
        if op & (1 << 19) != 0 {
            mask |= 0xff00_0000;
        }
        if op & (1 << 16) != 0 && self.mode() != MODE_USR {
            mask |= 0xff;
        }
        if op & (1 << 17) != 0 && self.mode() != MODE_USR {
            mask |= 0xff00;
        }
        if op & (1 << 18) != 0 && self.mode() != MODE_USR {
            mask |= 0xff_0000;
        }
        if spsr {
            let cur = self.spsr();
            self.set_spsr((cur & !mask) | (val & mask));
        } else {
            let new = (self.cpsr & !mask) | (val & mask);
            self.write_cpsr(new);
        }
    }

    fn arm_data_processing(&mut self, op: u32) {
        let opcode = (op >> 21) & 0xf;
        let s = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 0xf) as usize;
        let rd = ((op >> 12) & 0xf) as usize;
        let (op2, shifter_carry) = if op & (1 << 25) != 0 {
            let imm = op & 0xff;
            let rot = ((op >> 8) & 0xf) * 2;
            let v = imm.rotate_right(rot);
            (v, if rot == 0 { self.flag(FLAG_C) } else { v >> 31 != 0 })
        } else {
            let rm = (op & 0xf) as usize;
            let typ = (op >> 5) & 3;
            if op & 0x10 != 0 {
                // register-specified shift: PC reads as +12
                let rs = ((op >> 8) & 0xf) as usize;
                let amount = self.r[rs] & 0xff;
                let val = if rm == 15 { self.cur_pc.wrapping_add(12) } else { self.r[rm] };
                self.shift(val, typ, amount, false)
            } else {
                let amount = (op >> 7) & 0x1f;
                self.shift(self.reg_arm(rm), typ, amount, true)
            }
        };
        let a = if rn == 15 && op & (1 << 25) == 0 && op & 0x10 != 0 {
            self.cur_pc.wrapping_add(12)
        } else {
            self.reg_arm(rn)
        };
        let c = self.flag(FLAG_C);
        let is_cmp = (0x8..=0xb).contains(&opcode);
        // Rd == PC with S restores CPSR from SPSR instead of setting flags.
        let set_flags = s && (rd != 15 || is_cmp);
        let result = match opcode {
            0x0 | 0x8 => a & op2,
            0x1 | 0x9 => a ^ op2,
            0x2 | 0xa => self.sub_with_flags(a, op2, true, set_flags),
            0x3 => self.sub_with_flags(op2, a, true, set_flags),
            0x4 | 0xb => self.add_with_flags(a, op2, false, set_flags),
            0x5 => self.add_with_flags(a, op2, c, set_flags),
            0x6 => self.sub_with_flags(a, op2, c, set_flags),
            0x7 => self.sub_with_flags(op2, a, c, set_flags),
            0xc => a | op2,
            0xd => op2,
            0xe => a & !op2,
            _ => !op2,
        };
        let logical = matches!(opcode, 0x0 | 0x1 | 0x8 | 0x9 | 0xc | 0xd | 0xe | 0xf);
        if logical && set_flags {
            self.set_nz(result);
            self.set_c(shifter_carry);
        }
        if is_cmp {
            return;
        }
        if rd == 15 {
            if s {
                let sp = self.spsr();
                self.write_cpsr(sp);
            }
            self.r[15] = if self.thumb() { result & !1 } else { result & !3 };
        } else {
            self.r[rd] = result;
        }
    }

    fn arm_mul(&mut self, op: u32) {
        let rd = ((op >> 16) & 0xf) as usize;
        let rn = ((op >> 12) & 0xf) as usize;
        let rs = ((op >> 8) & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let mut r = self.r[rm].wrapping_mul(self.r[rs]);
        if op & (1 << 21) != 0 {
            r = r.wrapping_add(self.r[rn]);
        }
        self.r[rd] = r;
        if op & (1 << 20) != 0 {
            self.set_nz(r);
        }
    }

    fn arm_mull(&mut self, op: u32) {
        let rdhi = ((op >> 16) & 0xf) as usize;
        let rdlo = ((op >> 12) & 0xf) as usize;
        let rs = ((op >> 8) & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let signed = op & (1 << 22) != 0;
        let acc = op & (1 << 21) != 0;
        let mut r: u64 = if signed {
            (self.r[rm] as i32 as i64).wrapping_mul(self.r[rs] as i32 as i64) as u64
        } else {
            (self.r[rm] as u64).wrapping_mul(self.r[rs] as u64)
        };
        if acc {
            r = r.wrapping_add(((self.r[rdhi] as u64) << 32) | self.r[rdlo] as u64);
        }
        self.r[rdlo] = r as u32;
        self.r[rdhi] = (r >> 32) as u32;
        if op & (1 << 20) != 0 {
            self.cpsr = (self.cpsr & !(FLAG_N | FLAG_Z))
                | if r >> 63 != 0 { FLAG_N } else { 0 }
                | if r == 0 { FLAG_Z } else { 0 };
        }
    }

    fn arm_swp(&mut self, bus: &mut Bus, op: u32) {
        let rn = ((op >> 16) & 0xf) as usize;
        let rd = ((op >> 12) & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let addr = self.r[rn];
        let src = self.r[rm];
        if op & (1 << 22) != 0 {
            let old = bus.read(addr as u64, 1, REQ_BPMP) as u32;
            bus.write(addr as u64, 1, (src & 0xff) as u64, REQ_BPMP);
            self.r[rd] = old;
        } else {
            let old = self.read_word_rotated(bus, addr);
            bus.write((addr & !3) as u64, 4, src as u64, REQ_BPMP);
            self.r[rd] = old;
        }
    }

    fn read_word_rotated(&self, bus: &mut Bus, addr: u32) -> u32 {
        let v = bus.read((addr & !3) as u64, 4, REQ_BPMP) as u32;
        v.rotate_right((addr & 3) * 8)
    }

    fn arm_halfword(&mut self, bus: &mut Bus, op: u32) {
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let imm = op & (1 << 22) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 0xf) as usize;
        let rd = ((op >> 12) & 0xf) as usize;
        let sh = (op >> 5) & 3;
        let offset = if imm { ((op >> 4) & 0xf0) | (op & 0xf) } else { self.r[(op & 0xf) as usize] };
        let base = self.reg_arm(rn);
        let offset_addr = if u { base.wrapping_add(offset) } else { base.wrapping_sub(offset) };
        let addr = if p { offset_addr } else { base };
        if l {
            let v = match sh {
                1 => {
                    let h = bus.read((addr & !1) as u64, 2, REQ_BPMP) as u32;
                    if addr & 1 != 0 {
                        h.rotate_right(8)
                    } else {
                        h
                    }
                }
                2 => bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32,
                _ => {
                    if addr & 1 != 0 {
                        bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32
                    } else {
                        bus.read(addr as u64, 2, REQ_BPMP) as u16 as i16 as i32 as u32
                    }
                }
            };
            if !p || w {
                self.r[rn] = offset_addr;
            }
            self.write_reg_load(rd, v);
        } else {
            let v = if rd == 15 { self.cur_pc.wrapping_add(12) } else { self.r[rd] };
            bus.write((addr & !1) as u64, 2, (v & 0xffff) as u64, REQ_BPMP);
            if !p || w {
                self.r[rn] = offset_addr;
            }
        }
    }

    fn write_reg_load(&mut self, rd: usize, v: u32) {
        if rd == 15 {
            self.r[15] = v & !3;
        } else {
            self.r[rd] = v;
        }
    }

    fn arm_single_transfer(&mut self, bus: &mut Bus, op: u32) {
        let reg_offset = op & (1 << 25) != 0;
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let b = op & (1 << 22) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 0xf) as usize;
        let rd = ((op >> 12) & 0xf) as usize;
        let offset = if reg_offset {
            let rm = (op & 0xf) as usize;
            let typ = (op >> 5) & 3;
            let amount = (op >> 7) & 0x1f;
            self.shift(self.reg_arm(rm), typ, amount, true).0
        } else {
            op & 0xfff
        };
        let base = self.reg_arm(rn);
        let offset_addr = if u { base.wrapping_add(offset) } else { base.wrapping_sub(offset) };
        let addr = if p { offset_addr } else { base };
        let writeback = !p || w;
        if l {
            let v = if b { bus.read(addr as u64, 1, REQ_BPMP) as u32 } else { self.read_word_rotated(bus, addr) };
            if writeback && rn != rd {
                self.r[rn] = offset_addr;
            }
            self.write_reg_load(rd, v);
        } else {
            let v = if rd == 15 { self.cur_pc.wrapping_add(12) } else { self.r[rd] };
            if b {
                bus.write(addr as u64, 1, (v & 0xff) as u64, REQ_BPMP);
            } else {
                bus.write((addr & !3) as u64, 4, v as u64, REQ_BPMP);
            }
            if writeback {
                self.r[rn] = offset_addr;
            }
        }
    }

    fn arm_block_transfer(&mut self, bus: &mut Bus, op: u32) {
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let s = op & (1 << 22) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 0xf) as usize;
        let list = op & 0xffff;
        let count = list.count_ones();
        let base = self.r[rn];
        // Empty list: ARMv4 transfers PC and adjusts base by 0x40.
        let (list, count) = if list == 0 { (1 << 15, 16) } else { (list, count) };
        let start = match (p, u) {
            (false, true) => base,
            (true, true) => base.wrapping_add(4),
            (false, false) => base.wrapping_sub(4 * count).wrapping_add(4),
            (true, false) => base.wrapping_sub(4 * count),
        };
        let new_base = if u { base.wrapping_add(4 * count) } else { base.wrapping_sub(4 * count) };
        let pc_in_list = list & (1 << 15) != 0;
        // S bit without PC (or STM): user bank transfer.
        let user_bank = s && (!l || !pc_in_list);
        let saved_mode = self.mode();
        if user_bank && saved_mode != MODE_USR && saved_mode != MODE_SYS {
            self.switch_mode(MODE_USR);
        }
        let mut addr = start;
        if l {
            if w {
                self.r[rn] = new_base;
            }
            for i in 0..16 {
                if list & (1 << i) != 0 {
                    let v = bus.read(addr as u64, 4, REQ_BPMP) as u32;
                    if i == 15 {
                        if s {
                            let sp = self.spsr();
                            self.write_cpsr(sp);
                            self.r[15] = if self.thumb() { v & !1 } else { v & !3 };
                        } else {
                            self.r[15] = v & !3;
                        }
                    } else {
                        self.r[i] = v;
                    }
                    addr = addr.wrapping_add(4);
                }
            }
        } else {
            let first = list.trailing_zeros() as usize;
            for i in 0..16 {
                if list & (1 << i) != 0 {
                    let v = if i == 15 {
                        self.cur_pc.wrapping_add(12)
                    } else if i == rn && i != first && w {
                        new_base
                    } else {
                        self.r[i]
                    };
                    bus.write(addr as u64, 4, v as u64, REQ_BPMP);
                    addr = addr.wrapping_add(4);
                }
            }
            if w {
                self.r[rn] = new_base;
            }
        }
        if user_bank && saved_mode != MODE_USR && saved_mode != MODE_SYS {
            self.switch_mode(saved_mode);
        }
    }
}

#[cfg(test)]
mod tests;
