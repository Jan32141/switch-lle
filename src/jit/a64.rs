//! AArch64 to x86-64 block translator for the Cortex-A57 cores.
//!
//! A block is a straight run of guest instructions inside one 4 KiB page,
//! ending at a branch, a system instruction or a length limit. Inside a
//! block:
//! * guest registers and NZCV stay in the `Core` struct (rbx points at it),
//! * integer data processing (add/sub, logical, moves, bitfield extracts,
//!   conditional selects), ADR/ADRP and all branches are native, with exact
//!   flag semantics,
//! * every other instruction calls the interpreter for that one opcode
//!   (loads/stores, system registers, SIMD/FP, exceptions...).
//!
//! The translation depends on the exception level and SPSel (they select
//! the stack pointer), so blocks are keyed by (VA, PA, EL, SPSel). An
//! interpreted instruction that changes the PC, the exception level, SPSel,
//! DAIF or the core's run state ends the block, as does every system
//! instruction, so interrupts and mode changes are seen at block bounds.

use super::x86::{
    cc, Alu, Emitter, Label, Shift, R10, R11, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI,
};
use crate::bus::Bus;
use crate::cpu::a64::{decode_bit_masks, Core};

pub const MAX_BLOCK: usize = 64;

#[repr(C)]
pub struct A64Ctx {
    pub core: *mut Core,
    pub bus: *mut Bus,
}

/// Generated block: ctx -> guest instructions executed. The block leaves
/// `core.pc` pointing at the next instruction to run.
pub type A64BlockFn = unsafe extern "C" fn(*mut A64Ctx) -> u32;

/// Run one instruction in the interpreter; non-zero ends the block.
extern "C" fn h_interp(ctx: *mut A64Ctx, instr: u32, pc: u64) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus) = unsafe { (&mut *(*ctx).core, &mut *(*ctx).bus) };
    core.jit_exec(bus, instr, pc) as u32
}

const OFF_X: i32 = std::mem::offset_of!(Core, x) as i32;
const OFF_SP: i32 = std::mem::offset_of!(Core, sp_el) as i32;
const OFF_PC: i32 = std::mem::offset_of!(Core, pc) as i32;
const OFF_N: i32 = std::mem::offset_of!(Core, n) as i32;
const OFF_Z: i32 = std::mem::offset_of!(Core, z) as i32;
const OFF_C: i32 = std::mem::offset_of!(Core, c) as i32;
const OFF_V: i32 = std::mem::offset_of!(Core, v) as i32;

fn bits(i: u32, hi: u32, lo: u32) -> u32 {
    (i >> lo) & ((1u32 << (hi - lo + 1)) - 1)
}

fn bit(i: u32, n: u32) -> bool {
    (i >> n) & 1 != 0
}

fn sext(v: u64, width: u32) -> u64 {
    let s = 64 - width;
    (((v << s) as i64) >> s) as u64
}

fn ones(n: u32) -> u64 {
    if n >= 64 {
        u64::MAX
    } else {
        (1u64 << n) - 1
    }
}

pub struct Compiled {
    pub code: Vec<u8>,
    /// Guest instructions covered.
    pub len: u32,
}

struct Translator {
    e: Emitter,
    /// Exits: (jump to patch, instruction count to return).
    exits: Vec<(Label, u32)>,
    /// Offset of the current stack pointer (sp_el[EL or 0]).
    sp_off: i32,
}

#[derive(PartialEq, Eq)]
enum Flow {
    Continue,
    End,
}

impl Translator {
    fn prologue(&mut self) {
        let e = &mut self.e;
        for r in [RBX, RBP, R12, R13, R14, R15] {
            e.push(r);
        }
        e.sub_rsp(8);
        e.mov_rr64(R12, RDI);
        e.code.extend_from_slice(&[0x48, 0x8b, 0x1f]); // mov rbx, [rdi]
    }

    fn epilogue(&mut self) {
        let e = &mut self.e;
        e.add_rsp(8);
        for r in [R15, R14, R13, R12, RBP, RBX] {
            e.pop(r);
        }
        e.ret();
    }

    /// Return `n` executed instructions (core.pc already set).
    fn exit(&mut self, n: u32) {
        let l = self.e.jmp_fwd();
        self.exits.push((l, n));
    }

    fn set_pc_imm(&mut self, pc: u64) {
        self.e.mov_ri64(RAX, pc);
        self.e.store64(RBX, OFF_PC, RAX);
    }

    /// Load Xn (31 = SP if `sp`, else XZR).
    fn ld(&mut self, dst: u8, n: u32, sp: bool) {
        if n == 31 {
            if sp {
                self.e.load64(dst, RBX, self.sp_off);
            } else {
                self.e.alu_rr(Alu::Xor, dst, dst);
            }
        } else {
            self.e.load64(dst, RBX, OFF_X + 8 * n as i32);
        }
    }

    /// Store Xn/Wn (31 = SP if `sp`, else discarded). A 32-bit result is
    /// zero-extended first.
    fn st(&mut self, n: u32, src: u8, sp: bool, w64: bool) {
        if n == 31 && !sp {
            return;
        }
        if !w64 {
            self.e.mov_rr(src, src);
        }
        if n == 31 {
            self.e.store64(RBX, self.sp_off, src);
        } else {
            self.e.store64(RBX, OFF_X + 8 * n as i32, src);
        }
    }

    /// NZCV from the x86 flags of the last add/sub (C inverted for sub).
    fn arith_flags(&mut self, sub: bool) {
        let e = &mut self.e;
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.setcc(if sub { cc::AE } else { cc::B }, R10);
        e.setcc(cc::O, R11);
        e.store8(RBX, OFF_N, R8);
        e.store8(RBX, OFF_Z, R9);
        e.store8(RBX, OFF_C, R10);
        e.store8(RBX, OFF_V, R11);
    }

    /// NZCV for a logical result in `r`: N, Z from it, C = V = 0.
    fn logic_flags(&mut self, r: u8, w64: bool) {
        let e = &mut self.e;
        if w64 {
            e.test_rr64(r, r);
        } else {
            e.test_rr(r, r);
        }
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.store8(RBX, OFF_N, R8);
        e.store8(RBX, OFF_Z, R9);
        e.alu_rr(Alu::Xor, R10, R10);
        e.store8(RBX, OFF_C, R10);
        e.store8(RBX, OFF_V, R10);
    }

    /// eax = ConditionHolds(cond) (0/1); clobbers rcx.
    fn cond(&mut self, cond: u32) {
        let e = &mut self.e;
        match cond >> 1 {
            0 => e.load8(RAX, RBX, OFF_Z),
            1 => e.load8(RAX, RBX, OFF_C),
            2 => e.load8(RAX, RBX, OFF_N),
            3 => e.load8(RAX, RBX, OFF_V),
            4 => {
                e.load8(RAX, RBX, OFF_C);
                e.load8(RCX, RBX, OFF_Z);
                e.alu_ri(Alu::Xor, RCX, 1);
                e.alu_rr(Alu::And, RAX, RCX);
            }
            5 | 6 => {
                e.load8(RAX, RBX, OFF_N);
                e.load8(RCX, RBX, OFF_V);
                e.alu_rr(Alu::Xor, RAX, RCX);
                e.alu_ri(Alu::Xor, RAX, 1);
                if cond >> 1 == 6 {
                    e.load8(RCX, RBX, OFF_Z);
                    e.alu_ri(Alu::Xor, RCX, 1);
                    e.alu_rr(Alu::And, RAX, RCX);
                }
            }
            _ => e.mov_ri(RAX, 1),
        }
        if cond & 1 != 0 && cond != 0xf {
            e.alu_ri(Alu::Xor, RAX, 1);
        }
    }

    /// Interpret one instruction; `ends` forces the block to end after it.
    fn interp(&mut self, op: u32, pc: u64, idx: u32, ends: bool) -> Flow {
        let e = &mut self.e;
        e.mov_rr64(RDI, R12);
        e.mov_ri(RSI, op);
        e.mov_ri64(RDX, pc);
        e.call_abs(h_interp as *const () as u64);
        if ends {
            self.exit(idx + 1);
            return Flow::End;
        }
        self.e.test_rr(RAX, RAX);
        let cont = self.e.jcc_fwd(cc::E);
        self.exit(idx + 1);
        self.e.bind(cont);
        Flow::Continue
    }

    /// Branch to `target` when the x86 condition `c` holds, else fall
    /// through to pc + 4; ends the block.
    fn cond_branch(&mut self, c: u8, target: u64, pc: u64, idx: u32) -> Flow {
        let taken = self.e.jcc_fwd(c);
        self.set_pc_imm(pc.wrapping_add(4));
        self.exit(idx + 1);
        self.e.bind(taken);
        self.set_pc_imm(target);
        self.exit(idx + 1);
        Flow::End
    }

    fn insn(&mut self, i: u32, pc: u64, idx: u32) -> Flow {
        match self.native(i, pc, idx) {
            Some(f) => f,
            None => {
                // System instructions (MSR/MRS, barriers, TLBI, hints...)
                // and exception generation end the block.
                let ends = i & 0xffc0_0000 == 0xd500_0000 || i & 0xff00_0000 == 0xd400_0000;
                self.interp(i, pc, idx, ends)
            }
        }
    }

    /// Native translation if supported.
    fn native(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        let sf = bit(i, 31);
        // ADD/SUB (immediate)
        if i & 0x1f80_0000 == 0x1100_0000 {
            let sub = bit(i, 30);
            let s = bit(i, 29);
            let imm = (bits(i, 21, 10) << if bit(i, 22) { 12 } else { 0 }) as i32;
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, true);
            let op = if sub { Alu::Sub } else { Alu::Add };
            if sf {
                self.e.alu_ri64(op, RAX, imm);
            } else {
                self.e.alu_ri(op, RAX, imm as u32);
            }
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, !s, sf);
            return Some(Flow::Continue);
        }
        // ADD/SUB (shifted register)
        if i & 0x1f20_0000 == 0x0b00_0000 {
            let shift = bits(i, 23, 22);
            let amount = bits(i, 15, 10);
            if shift == 3 || (!sf && amount >= 32) {
                return None;
            }
            let sub = bit(i, 30);
            let s = bit(i, 29);
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if amount != 0 {
                let op = [Shift::Shl, Shift::Shr, Shift::Sar][shift as usize];
                self.e.shift_ri_w(op, RCX, amount as u8, sf);
            }
            self.e.alu_rr_w(if sub { Alu::Sub } else { Alu::Add }, RAX, RCX, sf);
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // Logical (shifted register)
        if i & 0x1f00_0000 == 0x0a00_0000 {
            let amount = bits(i, 15, 10);
            if !sf && amount >= 32 {
                return None;
            }
            let opc = bits(i, 30, 29);
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if amount != 0 {
                let op = [Shift::Shl, Shift::Shr, Shift::Sar, Shift::Ror][bits(i, 23, 22) as usize];
                self.e.shift_ri_w(op, RCX, amount as u8, sf);
            }
            if bit(i, 21) {
                if sf {
                    self.e.not64(RCX);
                } else {
                    self.e.not(RCX);
                }
            }
            let op = [Alu::And, Alu::Or, Alu::Xor, Alu::And][opc as usize];
            self.e.alu_rr_w(op, RAX, RCX, sf);
            if opc == 3 {
                self.logic_flags(RAX, sf);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // Logical (immediate)
        if i & 0x1f80_0000 == 0x1200_0000 {
            let n = bits(i, 22, 22);
            if !sf && n != 0 {
                return None;
            }
            let ds = if sf { 64 } else { 32 };
            let (imm, _) = decode_bit_masks(n, bits(i, 15, 10), bits(i, 21, 16), true, ds)?;
            let opc = bits(i, 30, 29);
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.e.mov_ri64(RCX, imm);
            let op = [Alu::And, Alu::Or, Alu::Xor, Alu::And][opc as usize];
            self.e.alu_rr_w(op, RAX, RCX, sf);
            if opc == 3 {
                self.logic_flags(RAX, sf);
            }
            self.st(rd, RAX, opc != 3, sf);
            return Some(Flow::Continue);
        }
        // Move wide (immediate)
        if i & 0x1f80_0000 == 0x1280_0000 {
            let opc = bits(i, 30, 29);
            let hw = bits(i, 22, 21);
            if opc == 1 || (!sf && hw >= 2) {
                return None;
            }
            let sh = hw * 16;
            let imm = (bits(i, 20, 5) as u64) << sh;
            let rd = bits(i, 4, 0);
            match opc {
                0 => self.e.mov_ri64(RAX, if sf { !imm } else { !imm & 0xffff_ffff }),
                2 => self.e.mov_ri64(RAX, imm),
                _ => {
                    self.ld(RAX, rd, false);
                    self.e.mov_ri64(RCX, !(0xffffu64 << sh));
                    self.e.alu_rr64(Alu::And, RAX, RCX);
                    self.e.mov_ri64(RCX, imm);
                    self.e.alu_rr64(Alu::Or, RAX, RCX);
                }
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // ADR / ADRP
        if i & 0x1f00_0000 == 0x1000_0000 {
            let imm = sext(((bits(i, 23, 5) << 2) | bits(i, 30, 29)) as u64, 21);
            let v = if sf { (pc & !0xfff).wrapping_add(imm << 12) } else { pc.wrapping_add(imm) };
            self.e.mov_ri64(RAX, v);
            self.st(bits(i, 4, 0), RAX, false, true);
            return Some(Flow::Continue);
        }
        // SBFM / UBFM
        if i & 0x1f80_0000 == 0x1300_0000 {
            let opc = bits(i, 30, 29);
            let n = bit(i, 22);
            let (immr, imms) = (bits(i, 21, 16), bits(i, 15, 10));
            if opc == 1 || opc == 3 || n != sf || (!sf && (immr >= 32 || imms >= 32)) {
                return None;
            }
            let ds = if sf { 64 } else { 32 };
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            if !sf {
                self.e.mov_rr(RAX, RAX);
            }
            let e = &mut self.e;
            if opc == 2 {
                // UBFM
                if imms >= immr {
                    if immr != 0 {
                        e.shift_ri64(Shift::Shr, RAX, immr as u8);
                    }
                    let w = imms - immr + 1;
                    if w < 64 {
                        e.mov_ri64(RCX, ones(w));
                        e.alu_rr64(Alu::And, RAX, RCX);
                    }
                } else {
                    e.mov_ri64(RCX, ones(imms + 1));
                    e.alu_rr64(Alu::And, RAX, RCX);
                    e.shift_ri64(Shift::Shl, RAX, (ds - immr) as u8);
                }
            } else {
                // SBFM: sign-extend the field [imms:0] or [imms:immr]
                let up = 63 - imms;
                if up != 0 {
                    e.shift_ri64(Shift::Shl, RAX, up as u8);
                }
                if imms >= immr {
                    if up + immr != 0 {
                        e.shift_ri64(Shift::Sar, RAX, (up + immr) as u8);
                    }
                } else {
                    if up != 0 {
                        e.shift_ri64(Shift::Sar, RAX, up as u8);
                    }
                    e.shift_ri64(Shift::Shl, RAX, (ds - immr) as u8);
                }
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // CSEL / CSINC / CSINV / CSNEG
        if i & 0x1fe0_0800 == 0x1a80_0000 && !bit(i, 29) {
            let op = bit(i, 30);
            let o2 = bit(i, 10);
            let (rm, cond, rn, rd) = (bits(i, 20, 16), bits(i, 15, 12), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RSI, rn, false);
            self.ld(RDI, rm, false);
            match (op, o2) {
                (false, true) => self.e.alu_ri64(Alu::Add, RDI, 1),
                (true, false) => self.e.not64(RDI),
                (true, true) => self.e.neg(RDI, true),
                _ => {}
            }
            self.cond(cond);
            self.e.test_rr(RAX, RAX);
            self.e.cmov64(cc::E, RSI, RDI);
            self.st(rd, RSI, false, sf);
            return Some(Flow::Continue);
        }
        // B / BL
        if i & 0x7c00_0000 == 0x1400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 25, 0) as u64) << 2, 28));
            if bit(i, 31) {
                self.e.mov_ri64(RAX, pc.wrapping_add(4));
                self.e.store64(RBX, OFF_X + 8 * 30, RAX);
            }
            self.set_pc_imm(target);
            self.exit(idx + 1);
            return Some(Flow::End);
        }
        // B.cond
        if i & 0xff00_0010 == 0x5400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            self.cond(bits(i, 3, 0));
            self.e.test_rr(RAX, RAX);
            return Some(self.cond_branch(cc::NE, target, pc, idx));
        }
        // CBZ / CBNZ
        if i & 0x7e00_0000 == 0x3400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            self.ld(RAX, bits(i, 4, 0), false);
            if sf {
                self.e.test_rr64(RAX, RAX);
            } else {
                self.e.test_rr(RAX, RAX);
            }
            let c = if bit(i, 24) { cc::NE } else { cc::E };
            return Some(self.cond_branch(c, target, pc, idx));
        }
        // TBZ / TBNZ
        if i & 0x7e00_0000 == 0x3600_0000 {
            let b = (bits(i, 31, 31) << 5) | bits(i, 23, 19);
            let target = pc.wrapping_add(sext((bits(i, 18, 5) as u64) << 2, 16));
            self.ld(RAX, bits(i, 4, 0), false);
            self.e.bt_ri64(RAX, b as u8);
            let c = if bit(i, 24) { cc::B } else { cc::AE };
            return Some(self.cond_branch(c, target, pc, idx));
        }
        // BR / BLR / RET
        if i & 0xff9f_fc1f == 0xd61f_0000 && bits(i, 22, 21) != 3 {
            let opc = bits(i, 22, 21);
            self.ld(RAX, bits(i, 9, 5), false);
            if opc == 1 {
                self.e.mov_ri64(RCX, pc.wrapping_add(4));
                self.e.store64(RBX, OFF_X + 8 * 30, RCX);
            }
            self.e.store64(RBX, OFF_PC, RAX);
            self.exit(idx + 1);
            return Some(Flow::End);
        }
        None
    }

    fn finish(mut self) -> Vec<u8> {
        let mut ret_points = Vec::new();
        for (l, n) in std::mem::take(&mut self.exits) {
            self.e.bind(l);
            self.e.mov_ri(RAX, n);
            ret_points.push(self.e.jmp_fwd());
        }
        for l in ret_points {
            self.e.bind(l);
        }
        self.epilogue();
        self.e.code
    }
}

/// Translate the block at guest `pc` (physical `pa`, in RAM) for the core's
/// current EL/SPSel.
pub fn compile(core: &Core, bus: &mut Bus, pc: u64, pa: u64) -> Compiled {
    let sp_index = if core.spsel { core.el as i32 } else { 0 };
    let mut t = Translator { e: Emitter::new(), exits: Vec::new(), sp_off: OFF_SP + 8 * sp_index };
    t.prologue();
    let page_left = ((0x1000 - (pc & 0xfff)) / 4) as usize;
    let max = MAX_BLOCK.min(page_left);
    let mut n = 0u32;
    loop {
        let ipc = pc.wrapping_add(4 * n as u64);
        let op = bus.read(pa + 4 * n as u64, 4, core.id) as u32;
        let flow = t.insn(op, ipc, n);
        n += 1;
        if flow == Flow::End {
            break;
        }
        if n as usize >= max {
            t.set_pc_imm(pc.wrapping_add(4 * n as u64));
            t.exit(n);
            break;
        }
    }
    Compiled { code: t.finish(), len: n }
}
