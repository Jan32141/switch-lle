//! ARMv4T (ARM + Thumb) to x86-64 block translator for the BPMP.
//!
//! A block is a straight run of guest instructions ending at an
//! unconditional branch, a PC write, or a length limit. Inside a block:
//! * guest registers and CPSR stay in the `Arm7` struct (rbx points at it),
//! * data processing, multiplies, address arithmetic, branches and BX are
//!   translated to native code with exact ARM flag semantics,
//! * memory accesses call helpers (MMIO side effects stay identical),
//! * every other instruction calls the interpreter for that one opcode.
//!
//! Before every helper call the emulated clock is advanced to exactly the
//! value the interpreter would have, so device timing is unchanged. Helpers
//! report when the block must stop (BPMP halted, interrupt pending, code
//! page written) and the block exits right after that instruction.

use super::x86::{
    cc, Alu, Emitter, Label, Shift, R10, R11, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI,
};
use crate::bus::Bus;
use crate::cpu::arm7::{Arm7, FLAG_C, FLAG_F, FLAG_I, FLAG_T};
use crate::memory::{CHUNK_SHIFT, CHUNK_SIZE};
use crate::soc::map::{DRAM_BASE, IRAM_BASE, IRAM_SIZE};
use crate::soc::{Clock, REQ_BPMP};

pub const MAX_BLOCK: usize = 64;

#[repr(C)]
pub struct JitCtx {
    pub cpu: *mut Arm7,
    pub bus: *mut Bus,
    /// Non-zero when stores may bypass the bus (no exclusive monitor armed).
    pub fast_stores: u32,
}

/// Generated block: (ctx, instruction budget) -> instructions executed.
pub type BlockFn = unsafe extern "sysv64" fn(*mut JitCtx, u32) -> u32;

// --- runtime helpers (called from generated code) -------------------------

/// Should the running block stop after the current instruction?
#[inline]
fn must_exit(cpu: &Arm7, bus: &Bus) -> u32 {
    let s = &bus.sig;
    (s.bpmp_halted
        || s.bpmp_in_reset
        || (s.bpmp_irq && cpu.cpsr & FLAG_I == 0)
        || (s.bpmp_fiq && cpu.cpsr & FLAG_F == 0)
        || bus.mem.code_pages.has_dirty()) as u32
}

pub const LD_WORD: u32 = 0;
pub const LD_BYTE: u32 = 1;
pub const LD_HALF: u32 = 2;
pub const LD_SBYTE: u32 = 3;
pub const LD_SHALF: u32 = 4;
pub const ST_WORD: u32 = 0;
pub const ST_BYTE: u32 = 1;
pub const ST_HALF: u32 = 2;

extern "sysv64" fn h_load(ctx: *mut JitCtx, addr: u32, kind: u32) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let bus = unsafe { &mut *(*ctx).bus };
    match kind {
        LD_WORD => (bus.read((addr & !3) as u64, 4, REQ_BPMP) as u32).rotate_right((addr & 3) * 8),
        LD_BYTE => bus.read(addr as u64, 1, REQ_BPMP) as u32,
        LD_HALF => {
            let h = bus.read((addr & !1) as u64, 2, REQ_BPMP) as u32;
            if addr & 1 != 0 {
                h.rotate_right(8)
            } else {
                h
            }
        }
        LD_SBYTE => bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32,
        _ => {
            if addr & 1 != 0 {
                bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32
            } else {
                bus.read(addr as u64, 2, REQ_BPMP) as u16 as i16 as i32 as u32
            }
        }
    }
}

extern "sysv64" fn h_store(ctx: *mut JitCtx, addr: u32, val: u32, kind: u32) -> u32 {
    // SAFETY: see h_load.
    let (cpu, bus) = unsafe { (&*(*ctx).cpu, &mut *(*ctx).bus) };
    match kind {
        ST_WORD => bus.write((addr & !3) as u64, 4, val as u64, REQ_BPMP),
        ST_BYTE => bus.write(addr as u64, 1, (val & 0xff) as u64, REQ_BPMP),
        _ => bus.write((addr & !1) as u64, 2, (val & 0xffff) as u64, REQ_BPMP),
    }
    must_exit(cpu, bus)
}

/// Run one instruction in the interpreter. `pc` has bit 0 set for Thumb.
extern "sysv64" fn h_interp(ctx: *mut JitCtx, op: u32, pc: u32) -> u32 {
    // SAFETY: see h_load.
    let (cpu, bus) = unsafe { (&mut *(*ctx).cpu, &mut *(*ctx).bus) };
    let thumb = pc & 1 != 0;
    let pc = pc & !1;
    let ctrl_before = cpu.cpsr & 0xff;
    cpu.cur_pc = pc;
    if thumb {
        cpu.r[15] = pc.wrapping_add(2);
        cpu.exec_thumb(bus, op as u16);
    } else {
        cpu.r[15] = pc.wrapping_add(4);
        if cpu.cond_passed(op >> 28) {
            cpu.exec_arm(bus, op);
        }
    }
    let next = pc.wrapping_add(if thumb { 2 } else { 4 });
    if must_exit(cpu, bus) != 0 {
        EXIT_FORCED
    } else if cpu.r[15] != next || cpu.cpsr & 0xff != ctrl_before {
        EXIT_BRANCH
    } else {
        0
    }
}

/// Helper results: return to the dispatcher / control flow changed.
const EXIT_FORCED: u32 = 1;
const EXIT_BRANCH: u32 = 2;

/// One entry of the direct-mapped block cache shared by the dispatcher and
/// generated code (which jumps straight to the next block on a hit).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CacheEntry {
    /// Guest PC | Thumb bit, or `CACHE_EMPTY`.
    pub key: u32,
    pub _pad: u32,
    /// Block body (after the prologue).
    pub body: u64,
}

pub const CACHE_BITS: u32 = 14;
pub const CACHE_EMPTY: u32 = u32::MAX;

pub fn cache_index(key: u32) -> usize {
    ((key >> 1) & ((1 << CACHE_BITS) - 1)) as usize
}

// --- translator ------------------------------------------------------------

const OFF_R: i32 = std::mem::offset_of!(Arm7, r) as i32;
const OFF_CPSR: i32 = std::mem::offset_of!(Arm7, cpsr) as i32;
const OFF_TICKS: i32 = (std::mem::offset_of!(Bus, clock) + std::mem::offset_of!(Clock, ticks)) as i32;

fn reg_off(n: u32) -> i32 {
    OFF_R + 4 * n as i32
}

/// Host addresses of guest RAM, baked into generated code.
struct RamInfo {
    iram: u64,
    dram_chunks: u64,
    /// Highest valid DRAM offset + 1 reachable by the BPMP.
    dram_limit: u32,
    code_bits: u64,
}

/// ARM condition -> x86 condition (with x86 CF = NOT ARM C).
fn x86_cond(arm: u32) -> u8 {
    match arm {
        0x0 => cc::E,
        0x1 => cc::NE,
        0x2 => cc::AE,
        0x3 => cc::B,
        0x4 => cc::S,
        0x5 => cc::NS,
        0x6 => cc::O,
        0x7 => cc::NO,
        0x8 => cc::A,
        0x9 => cc::BE,
        0xa => cc::GE,
        0xb => cc::L,
        0xc => cc::G,
        _ => cc::LE,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Carry {
    Unchanged,
    Const(bool),
    /// Shifter carry saved in r10b.
    InR10,
}

#[derive(PartialEq, Eq)]
enum Flow {
    Continue,
    /// The block ends after this instruction (exit code already emitted).
    End,
}

pub struct Compiled {
    pub code: Vec<u8>,
    /// Offset of the block body (the chaining entry point).
    pub body: usize,
    /// Maximum number of guest instructions one run of the block executes.
    pub len: u32,
    /// Guest byte range covered.
    pub start: u32,
    pub end: u32,
}

pub struct Translator {
    e: Emitter,
    /// Exits that may continue directly with the next block.
    chain_exits: Vec<Label>,
    /// Exits that must return to the dispatcher.
    ret_exits: Vec<Label>,
    /// Instructions already accounted in the emulated clock.
    ticks_done: u32,
    thumb: bool,
    ram: RamInfo,
    cache: u64,
}

impl Translator {
    fn new(thumb: bool, ram: RamInfo, cache: u64) -> Translator {
        Translator {
            e: Emitter::new(),
            chain_exits: Vec::new(),
            ret_exits: Vec::new(),
            ticks_done: 0,
            thumb,
            ram,
            cache,
        }
    }

    fn prologue(&mut self) {
        let e = &mut self.e;
        for r in [RBX, RBP, R12, R13, R14, R15] {
            e.push(r);
        }
        e.sub_rsp(8);
        e.mov_rr64(R12, RDI);
        // rbx = ctx->cpu, r13 = ctx->bus
        e.code.extend_from_slice(&[0x48, 0x8b, 0x1f]); // mov rbx, [rdi]
        e.code.extend_from_slice(&[0x4c, 0x8b, 0x6f, 0x08]); // mov r13, [rdi+8]
        e.load32(RBP, RDI, 16); // ebp = ctx->fast_stores
        e.mov_rr(R15, RSI); // r15d = instruction budget left
        e.code.extend_from_slice(&[0x89, 0x34, 0x24]); // mov [rsp], esi (initial budget)
    }

    /// Shared tail: continue with the cached block for the current guest PC
    /// if budget is left, else return the instruction count.
    fn chain_and_return(&mut self) {
        let chain_pos = self.e.pos();
        for l in std::mem::take(&mut self.chain_exits) {
            self.e.bind_to(l, chain_pos);
        }
        let e = &mut self.e;
        e.test_rr(R15, R15);
        let out1 = e.jcc_fwd(cc::E);
        // key = pc | T
        e.load32(RAX, RBX, reg_off(15));
        e.load32(RCX, RBX, OFF_CPSR);
        e.shift_ri(Shift::Shr, RCX, 5);
        e.alu_ri(Alu::And, RCX, 1);
        e.alu_rr(Alu::Or, RAX, RCX);
        e.mov_rr(RDX, RAX);
        e.shift_ri(Shift::Shr, RDX, 1);
        e.alu_ri(Alu::And, RDX, (1 << CACHE_BITS) - 1);
        e.shift_ri64(Shift::Shl, RDX, 4);
        e.mov_ri64(RCX, self.cache);
        e.alu_rr64(Alu::Add, RCX, RDX);
        e.load32(RDX, RCX, 0);
        e.alu_rr(Alu::Cmp, RDX, RAX);
        let out2 = e.jcc_fwd(cc::NE);
        e.load64(RCX, RCX, 8);
        e.jmp_reg(RCX);
        let ret_pos = e.pos();
        for l in [out1, out2].into_iter().chain(std::mem::take(&mut self.ret_exits)) {
            self.e.bind_to(l, ret_pos);
        }
        // eax = initial budget - budget left
        self.e.code.extend_from_slice(&[0x8b, 0x04, 0x24]); // mov eax, [rsp]
        self.e.alu_rr(Alu::Sub, RAX, R15);
    }

    fn epilogue(&mut self) {
        let e = &mut self.e;
        e.add_rsp(8);
        for r in [R15, R14, R13, R12, RBP, RBX] {
            e.pop(r);
        }
        e.ret();
    }

    /// Advance the clock so it reflects `n` completed instructions.
    fn sync_ticks(&mut self, n: u32) {
        if n > self.ticks_done {
            self.e.add64_mem_imm(R13, OFF_TICKS, (n - self.ticks_done) as i32);
            self.ticks_done = n;
        }
    }

    /// Emit an exit after `n` instructions. With `pc` given, store it as the
    /// new guest PC first. Tick accounting is done on the exit path only, so
    /// the compile-time counter is restored afterwards.
    fn exit(&mut self, pc: Option<u32>, n: u32) {
        self.exit_to(pc, n, true);
    }

    fn exit_to(&mut self, pc: Option<u32>, n: u32, chain: bool) {
        if let Some(pc) = pc {
            self.e.store32_imm(RBX, reg_off(15), pc);
        }
        let saved = self.ticks_done;
        self.sync_ticks(n);
        self.ticks_done = saved;
        self.e.alu_ri(Alu::Sub, R15, n);
        let l = self.e.jmp_fwd();
        if chain {
            self.chain_exits.push(l);
        } else {
            self.ret_exits.push(l);
        }
    }

    fn call(&mut self, func: u64, args: &[ArgSrc]) {
        let regs = [RSI, RDX, RCX];
        for (i, a) in args.iter().enumerate() {
            match *a {
                ArgSrc::Imm(v) => self.e.mov_ri(regs[i], v),
            }
        }
        self.e.mov_rr64(RDI, R12);
        self.e.call_abs(func);
    }

    /// If the helper returned non-zero, exit after instruction `idx`:
    /// EXIT_FORCED returns to the dispatcher, EXIT_BRANCH may chain.
    fn exit_if_eax(&mut self, next_pc: Option<u32>, idx: u32) {
        self.e.test_rr(RAX, RAX);
        let cont = self.e.jcc_fwd(cc::E);
        self.e.alu_ri(Alu::Cmp, RAX, EXIT_FORCED);
        let forced = self.e.jcc_fwd(cc::E);
        self.exit_to(next_pc, idx + 1, true);
        self.e.bind(forced);
        self.exit_to(next_pc, idx + 1, false);
        self.e.bind(cont);
    }

    fn load_reg(&mut self, dst: u8, r: u32, pc_val: u32) {
        if r == 15 {
            self.e.mov_ri(dst, pc_val);
        } else {
            self.e.load32(dst, RBX, reg_off(r));
        }
    }

    fn store_reg(&mut self, r: u32, src: u8) {
        self.e.store32(RBX, reg_off(r), src);
    }

    /// Jump to the returned label when the ARM condition fails.
    fn cond_skip(&mut self, cond: u32) -> Label {
        let e = &mut self.e;
        e.load32(RAX, RBX, OFF_CPSR);
        // ecx = x86 EFLAGS image: CF = !C, ZF = Z, SF = N, OF = V
        e.mov_rr(RCX, RAX);
        e.shift_ri(Shift::Shr, RCX, 29);
        e.alu_ri(Alu::And, RCX, 1);
        e.alu_ri(Alu::Xor, RCX, 1);
        e.mov_rr(RDX, RAX);
        e.shift_ri(Shift::Shr, RDX, 30);
        e.alu_ri(Alu::And, RDX, 1);
        e.shift_ri(Shift::Shl, RDX, 6);
        e.alu_rr(Alu::Or, RCX, RDX);
        e.mov_rr(RDX, RAX);
        e.shift_ri(Shift::Shr, RDX, 31);
        e.shift_ri(Shift::Shl, RDX, 7);
        e.alu_rr(Alu::Or, RCX, RDX);
        e.mov_rr(RDX, RAX);
        e.shift_ri(Shift::Shr, RDX, 28);
        e.alu_ri(Alu::And, RDX, 1);
        e.shift_ri(Shift::Shl, RDX, 11);
        e.alu_rr(Alu::Or, RCX, RDX);
        e.push(RCX);
        e.popfq();
        e.jcc_fwd(x86_cond(cond) ^ 1)
    }

    /// Capture x86 flags of the last arithmetic op into r8b..r11b.
    fn capture_arith_flags(&mut self) {
        self.e.setcc(cc::S, R8);
        self.e.setcc(cc::E, R9);
        self.e.setcc(cc::B, R10);
        self.e.setcc(cc::O, R11);
    }

    /// Write N,Z,C,V from r8b..r11b into CPSR (C inverted for subtraction).
    fn commit_arith_flags(&mut self, carry_inverted: bool) {
        let e = &mut self.e;
        e.load32(RAX, RBX, OFF_CPSR);
        e.alu_ri(Alu::And, RAX, 0x0fff_ffff);
        for (reg, bit, inv) in [(R8, 31, false), (R9, 30, false), (R10, 29, carry_inverted), (R11, 28, false)] {
            e.movzx_r8(RCX, reg);
            if inv {
                e.alu_ri(Alu::Xor, RCX, 1);
            }
            e.shift_ri(Shift::Shl, RCX, bit);
            e.alu_rr(Alu::Or, RAX, RCX);
        }
        e.store32(RBX, OFF_CPSR, RAX);
    }

    /// Set N,Z from `result` and C from the shifter; V unchanged.
    fn commit_logic_flags(&mut self, result: u8, carry: Carry) {
        let e = &mut self.e;
        e.test_rr(result, result);
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.load32(RAX, RBX, OFF_CPSR);
        let mut mask = 0xc000_0000u32;
        if carry != Carry::Unchanged {
            mask |= FLAG_C;
        }
        e.alu_ri(Alu::And, RAX, !mask);
        e.movzx_r8(RCX, R8);
        e.shift_ri(Shift::Shl, RCX, 31);
        e.alu_rr(Alu::Or, RAX, RCX);
        e.movzx_r8(RCX, R9);
        e.shift_ri(Shift::Shl, RCX, 30);
        e.alu_rr(Alu::Or, RAX, RCX);
        match carry {
            Carry::Const(true) => e.alu_ri(Alu::Or, RAX, FLAG_C),
            Carry::InR10 => {
                e.movzx_r8(RCX, R10);
                e.shift_ri(Shift::Shl, RCX, 29);
                e.alu_rr(Alu::Or, RAX, RCX);
            }
            _ => {}
        }
        e.store32(RBX, OFF_CPSR, RAX);
    }

    /// Barrel shifter by immediate into `dst` (value already loaded there).
    /// Returns the shifter carry. `want_carry` avoids work when unused.
    fn shift_imm(&mut self, dst: u8, typ: u32, amount: u32, want_carry: bool) -> Carry {
        let e = &mut self.e;
        match (typ, amount) {
            (0, 0) => Carry::Unchanged,
            (0, n) => {
                e.shift_ri(Shift::Shl, dst, n as u8);
                if want_carry {
                    e.setcc(cc::B, R10);
                }
                Carry::InR10
            }
            (1, 0) => {
                e.bt_ri(dst, 31);
                e.setcc(cc::B, R10);
                e.alu_rr(Alu::Xor, dst, dst);
                Carry::InR10
            }
            (1, n) => {
                e.shift_ri(Shift::Shr, dst, n as u8);
                if want_carry {
                    e.setcc(cc::B, R10);
                }
                Carry::InR10
            }
            (2, 0) => {
                e.bt_ri(dst, 31);
                e.setcc(cc::B, R10);
                e.shift_ri(Shift::Sar, dst, 31);
                Carry::InR10
            }
            (2, n) => {
                e.shift_ri(Shift::Sar, dst, n as u8);
                if want_carry {
                    e.setcc(cc::B, R10);
                }
                Carry::InR10
            }
            (_, 0) => {
                // RRX
                e.load32(RAX, RBX, OFF_CPSR);
                e.bt_ri(RAX, 29);
                e.shift_ri(Shift::Rcr, dst, 1);
                e.setcc(cc::B, R10);
                Carry::InR10
            }
            (_, n) => {
                e.shift_ri(Shift::Ror, dst, n as u8);
                if want_carry {
                    e.setcc(cc::B, R10);
                }
                Carry::InR10
            }
        }
    }

    /// Load the ARM C flag into the x86 carry flag (optionally inverted).
    fn carry_to_cf(&mut self, invert: bool) {
        self.e.load32(RAX, RBX, OFF_CPSR);
        self.e.bt_ri(RAX, 29);
        if invert {
            self.e.cmc();
        }
    }

    /// Data processing on esi (op1) and edi (op2); result in esi.
    /// Returns false for opcodes it cannot handle.
    fn alu(&mut self, opcode: u32, s: bool, carry: Carry) -> bool {
        let logical = matches!(opcode, 0x0 | 0x1 | 0x8 | 0x9 | 0xc | 0xd | 0xe | 0xf);
        match opcode {
            0x0 | 0x8 => self.e.alu_rr(Alu::And, RSI, RDI),
            0x1 | 0x9 => self.e.alu_rr(Alu::Xor, RSI, RDI),
            0xc => self.e.alu_rr(Alu::Or, RSI, RDI),
            0xd => self.e.mov_rr(RSI, RDI),
            0xe => {
                self.e.not(RDI);
                self.e.alu_rr(Alu::And, RSI, RDI);
            }
            0xf => {
                self.e.not(RDI);
                self.e.mov_rr(RSI, RDI);
            }
            0x4 | 0xb => {
                self.e.alu_rr(Alu::Add, RSI, RDI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(false);
                }
            }
            0x2 | 0xa => {
                self.e.alu_rr(Alu::Sub, RSI, RDI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(true);
                }
            }
            0x3 => {
                self.e.alu_rr(Alu::Sub, RDI, RSI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(true);
                }
                self.e.mov_rr(RSI, RDI);
            }
            0x5 => {
                self.carry_to_cf(false);
                self.e.alu_rr(Alu::Adc, RSI, RDI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(false);
                }
            }
            0x6 => {
                self.carry_to_cf(true);
                self.e.alu_rr(Alu::Sbb, RSI, RDI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(true);
                }
            }
            0x7 => {
                self.carry_to_cf(true);
                self.e.alu_rr(Alu::Sbb, RDI, RSI);
                if s {
                    self.capture_arith_flags();
                    self.commit_arith_flags(true);
                }
                self.e.mov_rr(RSI, RDI);
            }
            _ => return false,
        }
        if logical && s {
            self.commit_logic_flags(RSI, carry);
        }
        true
    }

    // --- ARM -----------------------------------------------------------------

    fn arm(&mut self, op: u32, pc: u32, idx: u32) -> Option<Flow> {
        let cond = op >> 28;
        if cond == 0xf {
            return Some(Flow::Continue); // never executes on ARMv4
        }
        // Instructions whose translation ends the block when taken.
        let class = (op >> 25) & 7;
        let is_branch = class == 0b101;
        let is_bx = op & 0x0fff_fff0 == 0x012f_ff10;
        let skip = if cond != 0xe {
            // Tick updates inside the conditional body may be skipped at run
            // time, so bring the clock up to date unconditionally first.
            self.sync_ticks(idx);
            Some(self.cond_skip(cond))
        } else {
            None
        };
        let flow = if is_branch {
            let off = (((op & 0x00ff_ffff) << 8) as i32 >> 6) as u32;
            if op & (1 << 24) != 0 {
                self.e.store32_imm(RBX, reg_off(14), pc.wrapping_add(4));
            }
            self.exit(Some(pc.wrapping_add(8).wrapping_add(off)), idx + 1);
            Flow::End
        } else if is_bx {
            self.bx(op & 0xf, pc.wrapping_add(8), idx, false);
            Flow::End
        } else if !self.arm_native(op, pc, idx) {
            self.interp(op, pc, idx);
            Flow::Continue
        } else {
            Flow::Continue
        };
        match skip {
            Some(l) => {
                self.e.bind(l);
                // A conditional branch continues with the next instruction.
                Some(Flow::Continue)
            }
            None => Some(flow),
        }
    }

    /// BX to the address in register `rm` (PC reads as `pc_val`).
    fn bx(&mut self, rm: u32, pc_val: u32, idx: u32, from_thumb: bool) {
        self.load_reg(RAX, rm, pc_val);
        self.e.test_ri(RAX, 1);
        let to_arm = self.e.jcc_fwd(cc::E);
        // Thumb target
        self.e.load32(RCX, RBX, OFF_CPSR);
        self.e.alu_ri(Alu::Or, RCX, FLAG_T);
        self.e.store32(RBX, OFF_CPSR, RCX);
        self.e.alu_ri(Alu::And, RAX, !1);
        self.e.store32(RBX, reg_off(15), RAX);
        self.exit(None, idx + 1);
        self.e.bind(to_arm);
        if from_thumb {
            self.e.load32(RCX, RBX, OFF_CPSR);
            self.e.alu_ri(Alu::And, RCX, !FLAG_T);
            self.e.store32(RBX, OFF_CPSR, RCX);
        }
        self.e.alu_ri(Alu::And, RAX, !3);
        self.e.store32(RBX, reg_off(15), RAX);
        self.exit(None, idx + 1);
    }

    fn interp(&mut self, op: u32, pc: u32, idx: u32) {
        self.sync_ticks(idx);
        let tag = pc | self.thumb as u32;
        self.call(h_interp as *const () as u64, &[ArgSrc::Imm(op), ArgSrc::Imm(tag)]);
        // The helper has set r15 itself.
        self.exit_if_eax(None, idx);
    }

    /// Translate natively if supported; false = use the interpreter.
    fn arm_native(&mut self, op: u32, pc: u32, idx: u32) -> bool {
        let pc8 = pc.wrapping_add(8);
        let class = (op >> 25) & 7;
        // Data processing (immediate, or register shifted by immediate)
        let dp_imm = class == 0b001 && op & 0x0db0_f000 != 0x0120_f000 && op & 0x0190_0000 != 0x0100_0000;
        let dp_reg = class == 0b000
            && op & 0x10 == 0
            && op & 0x0fff_fff0 != 0x012f_ff10
            && op & 0x0f80_00f0 != 0x0000_0090
            && !(op & 0x0190_0000 == 0x0100_0000);
        if dp_imm || dp_reg {
            let opcode = (op >> 21) & 0xf;
            let s = op & (1 << 20) != 0;
            let rn = (op >> 16) & 0xf;
            let rd = (op >> 12) & 0xf;
            if rd == 15 {
                return false;
            }
            let logical = matches!(opcode, 0x0 | 0x1 | 0x8 | 0x9 | 0xc | 0xd | 0xe | 0xf);
            let carry = if dp_imm {
                let rot = ((op >> 8) & 0xf) * 2;
                let v = (op & 0xff).rotate_right(rot);
                self.e.mov_ri(RDI, v);
                if rot == 0 {
                    Carry::Unchanged
                } else {
                    Carry::Const(v >> 31 != 0)
                }
            } else {
                let rm = op & 0xf;
                self.load_reg(RDI, rm, pc8);
                self.shift_imm(RDI, (op >> 5) & 3, (op >> 7) & 0x1f, s && logical)
            };
            if !matches!(opcode, 0xd | 0xf) {
                self.load_reg(RSI, rn, pc8);
            }
            if !self.alu(opcode, s, carry) {
                return false;
            }
            if !(0x8..=0xb).contains(&opcode) {
                self.store_reg(rd, RSI);
            }
            return true;
        }
        // MUL / MLA
        if op & 0x0fc0_00f0 == 0x0000_0090 {
            let rd = (op >> 16) & 0xf;
            let rn = (op >> 12) & 0xf;
            let rs = (op >> 8) & 0xf;
            let rm = op & 0xf;
            if [rd, rn, rs, rm].contains(&15) {
                return false;
            }
            self.e.load32(RSI, RBX, reg_off(rm));
            self.e.load32(RDI, RBX, reg_off(rs));
            self.e.imul_rr(RSI, RDI);
            if op & (1 << 21) != 0 {
                self.e.load32(RDI, RBX, reg_off(rn));
                self.e.alu_rr(Alu::Add, RSI, RDI);
            }
            self.store_reg(rd, RSI);
            if op & (1 << 20) != 0 {
                self.commit_logic_flags(RSI, Carry::Unchanged);
            }
            return true;
        }
        // LDR / STR (word / byte)
        if class == 0b010 || (class == 0b011 && op & 0x10 == 0) {
            let p = op & (1 << 24) != 0;
            let u = op & (1 << 23) != 0;
            let byte = op & (1 << 22) != 0;
            let w = op & (1 << 21) != 0;
            let load = op & (1 << 20) != 0;
            let rn = (op >> 16) & 0xf;
            let rd = (op >> 12) & 0xf;
            let writeback = !p || w;
            if rd == 15 || (writeback && rn == 15) {
                return false;
            }
            if class == 0b011 {
                self.load_reg(RDI, op & 0xf, pc8);
                self.shift_imm(RDI, (op >> 5) & 3, (op >> 7) & 0x1f, false);
            } else {
                self.e.mov_ri(RDI, op & 0xfff);
            }
            let kind = if byte { LD_BYTE } else { LD_WORD };
            return self.transfer(rn, rd, pc8, p, u, writeback, load, kind, pc.wrapping_add(4), idx);
        }
        // LDRH / STRH / LDRSB / LDRSH
        if class == 0b000 && op & 0x90 == 0x90 && op & 0x60 != 0 && op & 0x0e00_0000 == 0 {
            let p = op & (1 << 24) != 0;
            let u = op & (1 << 23) != 0;
            let imm = op & (1 << 22) != 0;
            let w = op & (1 << 21) != 0;
            let load = op & (1 << 20) != 0;
            let rn = (op >> 16) & 0xf;
            let rd = (op >> 12) & 0xf;
            let sh = (op >> 5) & 3;
            let writeback = !p || w;
            if rd == 15 || (writeback && rn == 15) || (!load && sh != 1) {
                return false;
            }
            if imm {
                self.e.mov_ri(RDI, ((op >> 4) & 0xf0) | (op & 0xf));
            } else {
                if op & 0xf == 15 {
                    return false;
                }
                self.e.load32(RDI, RBX, reg_off(op & 0xf));
            }
            let kind = match sh {
                1 => LD_HALF,
                2 => LD_SBYTE,
                _ => LD_SHALF,
            };
            return self.transfer(rn, rd, pc8, p, u, writeback, load, kind, pc.wrapping_add(4), idx);
        }
        false
    }

    /// Load/store with the offset in edi. Store kinds reuse the load kind
    /// numbering (word / byte / half).
    #[allow(clippy::too_many_arguments)]
    fn transfer(
        &mut self,
        rn: u32,
        rd: u32,
        pc_val: u32,
        pre: bool,
        up: bool,
        writeback: bool,
        load: bool,
        kind: u32,
        next_pc: u32,
        idx: u32,
    ) -> bool {
        // r14d = offset address, esi = access address
        self.load_reg(RSI, rn, pc_val);
        self.e.mov_rr(R14, RSI);
        self.e.alu_rr(if up { Alu::Add } else { Alu::Sub }, R14, RDI);
        if pre {
            self.e.mov_rr(RSI, R14);
        }
        if load {
            self.mem_access(true, kind, next_pc, idx);
            if writeback && rn != rd {
                self.store_reg(rn, R14);
            }
            self.store_reg(rd, RAX);
        } else {
            let st_kind = match kind {
                LD_BYTE => ST_BYTE,
                LD_HALF => ST_HALF,
                _ => ST_WORD,
            };
            self.e.load32(RDX, RBX, reg_off(rd));
            // The base is written back before a possible exit.
            if writeback {
                self.store_reg(rn, R14);
            }
            self.mem_access(false, st_kind, next_pc, idx);
        }
        true
    }

    /// Memory access with the address in esi (and the value in edx for
    /// stores; loads leave the result in eax). RAM is accessed inline;
    /// anything else (MMIO, unaligned loads, code pages, unallocated DRAM)
    /// goes through the helpers.
    fn mem_access(&mut self, load: bool, kind: u32, next_pc: u32, idx: u32) {
        self.sync_ticks(idx);
        let (size, signed) = match (load, kind) {
            (true, LD_WORD) | (false, ST_WORD) => (4u8, false),
            (true, LD_BYTE) | (false, ST_BYTE) => (1, false),
            (true, LD_HALF) | (false, _) => (2, false),
            (true, LD_SBYTE) => (1, true),
            _ => (2, true),
        };
        let mut slow = Vec::new();
        let mut done = Vec::new();
        let e = &mut self.e;
        if !load {
            e.test_rr(RBP, RBP);
            slow.push(e.jcc_fwd(cc::E));
        }
        e.mov_rr(RAX, RSI);
        if size > 1 {
            if load {
                e.test_ri(RSI, size as u32 - 1);
                slow.push(e.jcc_fwd(cc::NE));
            } else {
                e.alu_ri(Alu::And, RAX, !(size as u32 - 1));
            }
        }
        // IRAM
        e.alu_ri(Alu::Sub, RAX, IRAM_BASE as u32);
        e.alu_ri(Alu::Cmp, RAX, IRAM_SIZE as u32 - size as u32);
        let not_iram = e.jcc_fwd(cc::A);
        e.mov_ri64(RCX, self.ram.iram);
        self.fast_access(load, size, signed, &mut slow);
        done.push(self.e.jmp_fwd());
        // DRAM (64 KiB chunks, possibly not allocated yet)
        let e = &mut self.e;
        e.bind(not_iram);
        e.alu_ri(Alu::Sub, RAX, (DRAM_BASE - IRAM_BASE) as u32);
        e.alu_ri(Alu::Cmp, RAX, self.ram.dram_limit - size as u32);
        slow.push(e.jcc_fwd(cc::A));
        e.mov_rr(RCX, RAX);
        e.shift_ri(Shift::Shr, RCX, CHUNK_SHIFT as u8);
        e.mov_ri64(RDI, self.ram.dram_chunks);
        e.load64_idx8(RCX, RDI, RCX);
        e.test_rr64(RCX, RCX);
        slow.push(e.jcc_fwd(cc::E));
        e.alu_ri(Alu::And, RAX, CHUNK_SIZE as u32 - 1);
        self.fast_access(load, size, signed, &mut slow);
        done.push(self.e.jmp_fwd());
        // Slow path through the bus.
        for l in slow {
            self.e.bind(l);
        }
        if load {
            self.e.mov_ri(RDX, kind);
            self.e.mov_rr64(RDI, R12);
            self.e.call_abs(h_load as *const () as u64);
        } else {
            self.e.mov_ri(RCX, kind);
            self.e.mov_rr64(RDI, R12);
            self.e.call_abs(h_store as *const () as u64);
            self.exit_if_eax(Some(next_pc), idx);
        }
        for l in done {
            self.e.bind(l);
        }
    }

    /// Access [rcx + rax]. Stores first check that the page holds no
    /// translated code (else take the slow path, which invalidates it).
    fn fast_access(&mut self, load: bool, size: u8, signed: bool, slow: &mut Vec<Label>) {
        let e = &mut self.e;
        if load {
            e.load_idx(RAX, RCX, RAX, size, signed);
        } else {
            e.mov_rr(RDI, RSI);
            e.shift_ri(Shift::Shr, RDI, 18);
            e.mov_ri64(R8, self.ram.code_bits);
            e.load64_idx8(RDI, R8, RDI);
            e.mov_rr(R8, RSI);
            e.shift_ri(Shift::Shr, R8, 12);
            e.bt_rr64(RDI, R8);
            slow.push(e.jcc_fwd(cc::B));
            e.store_idx(RCX, RAX, RDX, size);
        }
    }

    // --- Thumb ---------------------------------------------------------------

    fn thumb_op(&mut self, op: u16, pc: u32, idx: u32) -> Flow {
        let op32 = op as u32;
        let pc4 = pc.wrapping_add(4);
        let next = pc.wrapping_add(2);
        match op >> 11 {
            // Format 1: shift by immediate
            0b00000..=0b00010 => {
                let typ = (op32 >> 11) & 3;
                let amount = (op32 >> 6) & 0x1f;
                let rs = (op32 >> 3) & 7;
                let rd = op32 & 7;
                self.e.load32(RDI, RBX, reg_off(rs));
                let carry = self.shift_imm(RDI, typ, amount, true);
                self.store_reg(rd, RDI);
                self.commit_logic_flags(RDI, carry);
            }
            // Format 2: add / subtract
            0b00011 => {
                let imm = op & (1 << 10) != 0;
                let sub = op & (1 << 9) != 0;
                let rn = (op32 >> 6) & 7;
                let rs = (op32 >> 3) & 7;
                let rd = op32 & 7;
                self.e.load32(RSI, RBX, reg_off(rs));
                if imm {
                    self.e.mov_ri(RDI, rn);
                } else {
                    self.e.load32(RDI, RBX, reg_off(rn));
                }
                self.alu(if sub { 0x2 } else { 0x4 }, true, Carry::Unchanged);
                self.store_reg(rd, RSI);
            }
            // Format 3: mov / cmp / add / sub immediate
            0b00100..=0b00111 => {
                let rd = (op32 >> 8) & 7;
                let imm = op32 & 0xff;
                let sub_op = (op32 >> 11) & 3;
                self.e.mov_ri(RDI, imm);
                if sub_op != 0 {
                    self.e.load32(RSI, RBX, reg_off(rd));
                }
                let opcode = [0xd, 0xa, 0x4, 0x2][sub_op as usize];
                self.alu(opcode, true, Carry::Unchanged);
                if sub_op != 1 {
                    self.store_reg(rd, RSI);
                }
            }
            0b01000 => {
                if op & (1 << 10) == 0 {
                    if !self.thumb_alu(op) {
                        self.interp(op32, pc, idx);
                    }
                } else {
                    return self.thumb_hireg(op, pc, idx);
                }
            }
            // Format 6: PC-relative load
            0b01001 => {
                let rd = (op32 >> 8) & 7;
                let addr = (pc4 & !3).wrapping_add((op32 & 0xff) << 2);
                self.e.mov_ri(RSI, addr);
                self.mem_access(true, LD_WORD, next, idx);
                self.store_reg(rd, RAX);
            }
            // Formats 7/8: register offset
            0b01010 | 0b01011 => {
                let ro = (op32 >> 6) & 7;
                let rb = (op32 >> 3) & 7;
                let rd = op32 & 7;
                self.e.load32(RSI, RBX, reg_off(rb));
                self.e.load32(RDI, RBX, reg_off(ro));
                self.e.alu_rr(Alu::Add, RSI, RDI);
                let (load, kind) = if op & (1 << 9) == 0 {
                    match (op >> 10) & 3 {
                        0 => (false, ST_WORD),
                        1 => (false, ST_BYTE),
                        2 => (true, LD_WORD),
                        _ => (true, LD_BYTE),
                    }
                } else {
                    match (op >> 10) & 3 {
                        0 => (false, ST_HALF),
                        1 => (true, LD_SBYTE),
                        2 => (true, LD_HALF),
                        _ => (true, LD_SHALF),
                    }
                };
                self.thumb_mem(load, kind, rd, next, idx);
            }
            // Format 9: immediate offset word / byte
            0b01100..=0b01111 => {
                let byte = op & (1 << 12) != 0;
                let load = op & (1 << 11) != 0;
                let off = (op32 >> 6) & 0x1f;
                let rb = (op32 >> 3) & 7;
                let rd = op32 & 7;
                self.e.load32(RSI, RBX, reg_off(rb));
                self.e.alu_ri(Alu::Add, RSI, if byte { off } else { off << 2 });
                let kind = match (load, byte) {
                    (true, true) => LD_BYTE,
                    (true, false) => LD_WORD,
                    (false, true) => ST_BYTE,
                    (false, false) => ST_WORD,
                };
                self.thumb_mem(load, kind, rd, next, idx);
            }
            // Format 10: halfword immediate
            0b10000 | 0b10001 => {
                let load = op & (1 << 11) != 0;
                let off = ((op32 >> 6) & 0x1f) << 1;
                let rb = (op32 >> 3) & 7;
                let rd = op32 & 7;
                self.e.load32(RSI, RBX, reg_off(rb));
                self.e.alu_ri(Alu::Add, RSI, off);
                self.thumb_mem(load, if load { LD_HALF } else { ST_HALF }, rd, next, idx);
            }
            // Format 11: SP-relative
            0b10010 | 0b10011 => {
                let load = op & (1 << 11) != 0;
                let rd = (op32 >> 8) & 7;
                self.e.load32(RSI, RBX, reg_off(13));
                self.e.alu_ri(Alu::Add, RSI, (op32 & 0xff) << 2);
                self.thumb_mem(load, if load { LD_WORD } else { ST_WORD }, rd, next, idx);
            }
            // Format 12: load address
            0b10100 | 0b10101 => {
                let rd = (op32 >> 8) & 7;
                let imm = (op32 & 0xff) << 2;
                if op & (1 << 11) != 0 {
                    self.e.load32(RSI, RBX, reg_off(13));
                    self.e.alu_ri(Alu::Add, RSI, imm);
                } else {
                    self.e.mov_ri(RSI, (pc4 & !3).wrapping_add(imm));
                }
                self.store_reg(rd, RSI);
            }
            0b10110 | 0b10111 if op & 0x0f00 == 0 => {
                // Format 13: SP += / -= imm
                let imm = (op32 & 0x7f) << 2;
                self.e.load32(RSI, RBX, reg_off(13));
                if op & 0x80 != 0 {
                    self.e.alu_ri(Alu::Sub, RSI, imm);
                } else {
                    self.e.alu_ri(Alu::Add, RSI, imm);
                }
                self.store_reg(13, RSI);
            }
            // Format 16: conditional branch
            0b11010 | 0b11011 if (op32 >> 8) & 0xf < 0xe => {
                let cond = (op32 >> 8) & 0xf;
                let off = ((op32 & 0xff) as u8 as i8 as i32) << 1;
                let skip = self.cond_skip(cond);
                self.exit(Some(pc4.wrapping_add(off as u32)), idx + 1);
                self.e.bind(skip);
            }
            // Format 18: unconditional branch
            0b11100 => {
                let off = (((op32 & 0x7ff) << 21) as i32) >> 20;
                self.exit(Some(pc4.wrapping_add(off as u32)), idx + 1);
                return Flow::End;
            }
            // Format 19: BL prefix / suffix
            0b11110 => {
                let off = (((op32 & 0x7ff) << 21) as i32) >> 9;
                self.e.store32_imm(RBX, reg_off(14), pc4.wrapping_add(off as u32));
            }
            0b11111 => {
                self.e.load32(RAX, RBX, reg_off(14));
                self.e.alu_ri(Alu::Add, RAX, (op32 & 0x7ff) << 1);
                self.e.alu_ri(Alu::And, RAX, !1);
                self.e.store32(RBX, reg_off(15), RAX);
                self.e.store32_imm(RBX, reg_off(14), next | 1);
                self.exit(None, idx + 1);
                return Flow::End;
            }
            _ => self.interp(op32, pc, idx),
        }
        Flow::Continue
    }

    /// Thumb load/store with the address in esi.
    fn thumb_mem(&mut self, load: bool, kind: u32, rd: u32, next: u32, idx: u32) {
        if load {
            self.mem_access(true, kind, next, idx);
            self.store_reg(rd, RAX);
        } else {
            self.e.load32(RDX, RBX, reg_off(rd));
            self.mem_access(false, kind, next, idx);
        }
    }

    /// Format 4 ALU operations; false = not translated.
    fn thumb_alu(&mut self, op: u16) -> bool {
        let rs = ((op >> 3) & 7) as u32;
        let rd = (op & 7) as u32;
        let sub = (op >> 6) & 0xf;
        // Map to ARM data-processing opcodes where the semantics match.
        let (opcode, a_is_rd, store) = match sub {
            0x0 => (0x0, true, true),  // AND
            0x1 => (0x1, true, true),  // EOR
            0x5 => (0x5, true, true),  // ADC
            0x6 => (0x6, true, true),  // SBC
            0x8 => (0x8, true, false), // TST
            0x9 => (0x3, false, true), // NEG = RSB rd, rs, #0
            0xa => (0xa, true, false), // CMP
            0xb => (0xb, true, false), // CMN
            0xc => (0xc, true, true),  // ORR
            0xe => (0xe, true, true),  // BIC
            0xf => (0xf, true, true),  // MVN
            0xd => {
                // MUL: N,Z only
                self.e.load32(RSI, RBX, reg_off(rd));
                self.e.load32(RDI, RBX, reg_off(rs));
                self.e.imul_rr(RSI, RDI);
                self.store_reg(rd, RSI);
                self.commit_logic_flags(RSI, Carry::Unchanged);
                return true;
            }
            _ => return false, // shifts by register
        };
        if a_is_rd {
            self.e.load32(RSI, RBX, reg_off(rd));
            self.e.load32(RDI, RBX, reg_off(rs));
        } else {
            // NEG: 0 - rs, computed as RSB with op1 = rs, op2 = 0
            self.e.load32(RSI, RBX, reg_off(rs));
            self.e.mov_ri(RDI, 0);
        }
        self.alu(opcode, true, Carry::Unchanged);
        if store {
            self.store_reg(rd, RSI);
        }
        true
    }

    /// Format 5: high register operations and BX.
    fn thumb_hireg(&mut self, op: u16, pc: u32, idx: u32) -> Flow {
        let h1 = ((op >> 7) & 1) as u32;
        let h2 = ((op >> 6) & 1) as u32;
        let rd = (op & 7) as u32 | (h1 << 3);
        let rs = ((op >> 3) & 7) as u32 | (h2 << 3);
        let pc4 = pc.wrapping_add(4);
        match (op >> 8) & 3 {
            0 if rd != 15 => {
                self.load_reg(RSI, rd, pc4);
                self.load_reg(RDI, rs, pc4);
                self.e.alu_rr(Alu::Add, RSI, RDI);
                self.store_reg(rd, RSI);
            }
            1 => {
                self.load_reg(RSI, rd, pc4);
                self.load_reg(RDI, rs, pc4);
                self.alu(0xa, true, Carry::Unchanged);
            }
            2 if rd != 15 => {
                self.load_reg(RSI, rs, pc4);
                self.store_reg(rd, RSI);
            }
            3 => {
                self.bx(rs, pc4, idx, true);
                return Flow::End;
            }
            _ => {
                // ADD/MOV with PC as destination: a branch.
                self.interp(op as u32, pc, idx);
                self.exit(None, idx + 1);
                return Flow::End;
            }
        }
        Flow::Continue
    }
}

#[derive(Clone, Copy)]
enum ArgSrc {
    Imm(u32),
}

/// Translate the block starting at `pc` (Thumb when `thumb`).
pub fn compile(bus: &mut Bus, pc: u32, thumb: bool, cache: *const CacheEntry) -> Compiled {
    let ram = RamInfo {
        iram: bus.mem.iram.data.as_ptr() as u64,
        dram_chunks: bus.mem.dram.chunk_table() as u64,
        dram_limit: bus.mem.dram.size().min(1 << 31) as u32,
        code_bits: bus.mem.code_pages.bits_ptr() as u64,
    };
    let mut t = Translator::new(thumb, ram, cache as u64);
    t.prologue();
    let body = t.e.pos();
    let size = if thumb { 2 } else { 4 };
    let mut cur = pc;
    let mut n = 0u32;
    loop {
        if n > 0 {
            // Stop when the caller's instruction budget is used up.
            t.e.alu_ri(Alu::Cmp, R15, n);
            let more = t.e.jcc_fwd(cc::A);
            t.exit(Some(cur), n);
            t.e.bind(more);
        }
        let op = bus.read(cur as u64, size, REQ_BPMP) as u32;
        let flow = if thumb { t.thumb_op(op as u16, cur, n) } else { t.arm(op, cur, n).unwrap_or(Flow::Continue) };
        n += 1;
        cur = cur.wrapping_add(size as u32);
        if flow == Flow::End {
            break;
        }
        if n as usize >= MAX_BLOCK || (cur & 0xfff) == 0 {
            t.exit(Some(cur), n);
            break;
        }
    }
    t.chain_and_return();
    t.epilogue();
    Compiled { code: t.e.code, body, len: n, start: pc, end: cur }
}
