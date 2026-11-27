//! AArch64 guest to AArch64 host block translator for the Cortex-A57
//! cores.
//!
//! A block is a straight run of guest instructions inside one 4 KiB page,
//! ending at a branch, a system instruction, an instruction that changes
//! the core's state (see `Core::jit_exec`) or a length limit.
//!
//! The guest and the host speak the same instruction set, so integer data
//! processing is **copied**: the guest's registers are loaded from the
//! `Core` into host scratch registers, the instruction runs with its
//! register fields renamed, and the result is stored back. The guest's
//! NZCV flags live in the host's NZCV for the whole block, so flag-setting
//! and flag-reading instructions (ADDS, CCMP, CSEL, ADC, B.cond...) need no
//! translation at all. Branches are native. Everything else (loads and
//! stores, system registers, SIMD/FP, exceptions) calls the interpreter for
//! that one instruction, which keeps the JIT exactly as correct as it.
//!
//! Register 31 means the zero register in the copied classes; encodings
//! where it means the stack pointer go to the interpreter.

use super::emit::*;
use crate::bus::Bus;
use crate::cpu::a64::{decode_bit_masks, Core};

pub const MAX_BLOCK: usize = 64;

/// A translated block: runs from the core's pc, returns the number of
/// guest instructions it ran (the core's pc, registers and flags are up to
/// date).
pub type BlockFn = unsafe extern "C" fn(*mut Core, *mut Bus) -> u64;

const OFF_X: u32 = std::mem::offset_of!(Core, x) as u32;
const OFF_PC: u32 = std::mem::offset_of!(Core, pc) as u32;
const OFF_N: u32 = std::mem::offset_of!(Core, n) as u32;
const OFF_Z: u32 = std::mem::offset_of!(Core, z) as u32;
const OFF_C: u32 = std::mem::offset_of!(Core, c) as u32;
const OFF_V: u32 = std::mem::offset_of!(Core, v) as u32;

/// Scratch registers guest registers are renamed to (caller-saved).
const TEMPS: [u32; 4] = [9, 10, 11, 12];

/// Run one instruction in the interpreter; non-zero ends the block.
extern "C" fn h_interp(core: *mut Core, bus: *mut Bus, instr: u32, pc: u64) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus) = unsafe { (&mut *core, &mut *bus) };
    core.jit_exec(bus, instr, pc) as u32
}

pub struct Compiled {
    pub code: Vec<u8>,
    /// Guest instructions in the block.
    pub len: usize,
}

fn bits(i: u32, hi: u32, lo: u32) -> u32 {
    (i >> lo) & ((1 << (hi - lo + 1)) - 1)
}

fn sext(v: u64, width: u32) -> u64 {
    let s = 64 - width;
    (((v << s) as i64) >> s) as u64
}

/// Register fields of a copyable instruction: bit positions of the fields
/// that name guest registers, and whether bits 4:0 are a destination.
struct Copy {
    fields: &'static [u32],
    writes_rd: bool,
}

const RD_RN_RM: Copy = Copy { fields: &[0, 5, 16], writes_rd: true };
const RD_RN: Copy = Copy { fields: &[0, 5], writes_rd: true };
const RD: Copy = Copy { fields: &[0], writes_rd: true };
const RD_RN_RM_RA: Copy = Copy { fields: &[0, 5, 16, 10], writes_rd: true };
const RN_RM: Copy = Copy { fields: &[5, 16], writes_rd: false };
const RN: Copy = Copy { fields: &[5], writes_rd: false };

/// Whether `i` is integer data processing the host can run as is (with
/// registers renamed), and which fields hold registers. Reserved and
/// unallocated encodings, and those using SP, are left to the interpreter
/// (the host would fault on the former).
fn copyable(i: u32) -> Option<Copy> {
    let sf = i >> 31;
    let rd = i & 31;
    let rn = (i >> 5) & 31;
    let s = (i >> 29) & 1;
    // Add/subtract (shifted register).
    if i & 0x1f20_0000 == 0x0b00_0000 {
        let ok = bits(i, 23, 22) != 3 && (sf == 1 || bits(i, 15, 15) == 0);
        return ok.then_some(RD_RN_RM);
    }
    // Add/subtract (extended register): register 31 is SP for Rn (and Rd
    // without S).
    if i & 0x1f20_0000 == 0x0b20_0000 {
        let ok = bits(i, 23, 22) == 0 && bits(i, 12, 10) <= 4 && rn != 31 && (s == 1 || rd != 31);
        return ok.then_some(RD_RN_RM);
    }
    // Add/subtract with carry.
    if i & 0x1fe0_fc00 == 0x1a00_0000 {
        return Some(RD_RN_RM);
    }
    // Logical (shifted register).
    if i & 0x1f00_0000 == 0x0a00_0000 {
        return (sf == 1 || bits(i, 15, 15) == 0).then_some(RD_RN_RM);
    }
    // Add/subtract (immediate): SP for Rn (and Rd without S).
    if i & 0x1f80_0000 == 0x1100_0000 {
        return (rn != 31 && (s == 1 || rd != 31)).then_some(RD_RN);
    }
    // Logical (immediate): Rd is SP except for ANDS.
    if i & 0x1f80_0000 == 0x1200_0000 {
        let n = bits(i, 22, 22);
        let valid = (sf == 1 || n == 0)
            && decode_bit_masks(n, bits(i, 15, 10), bits(i, 21, 16), true, if sf == 1 { 64 } else { 32 }).is_some();
        return (valid && (bits(i, 30, 29) == 3 || rd != 31)).then_some(RD_RN);
    }
    // Move wide (MOVK reads Rd too: all fields are loaded).
    if i & 0x1f80_0000 == 0x1280_0000 {
        return (bits(i, 30, 29) != 1 && (sf == 1 || bits(i, 22, 21) < 2)).then_some(RD);
    }
    // Bitfield (BFM reads Rd).
    if i & 0x1f80_0000 == 0x1300_0000 {
        let ok = bits(i, 30, 29) != 3 && bits(i, 22, 22) == sf && (sf == 1 || (bits(i, 21, 16) < 32 && bits(i, 15, 10) < 32));
        return ok.then_some(RD_RN);
    }
    // Extract.
    if i & 0x1f80_0000 == 0x1380_0000 {
        let ok = bits(i, 30, 29) == 0 && bits(i, 21, 21) == 0 && bits(i, 22, 22) == sf && (sf == 1 || bits(i, 15, 15) == 0);
        return ok.then_some(RD_RN_RM);
    }
    // Conditional select.
    if i & 0x1fe0_0000 == 0x1a80_0000 {
        return (s == 0 && bits(i, 11, 11) == 0).then_some(RD_RN_RM);
    }
    // Conditional compare (register / immediate): no destination.
    if i & 0x1fe0_0000 == 0x1a40_0000 {
        if s == 0 || bits(i, 10, 10) != 0 || bits(i, 4, 4) != 0 {
            return None;
        }
        return Some(if bits(i, 11, 11) == 0 { RN_RM } else { RN });
    }
    // Data processing (2 source): divisions and variable shifts.
    if i & 0x5fe0_0000 == 0x1ac0_0000 {
        return matches!(bits(i, 15, 10), 2 | 3 | 8..=11).then_some(RD_RN_RM);
    }
    // Data processing (1 source): RBIT, REV16, REV32/REV, REV, CLZ, CLS.
    if i & 0x5fe0_0000 == 0x5ac0_0000 {
        let op = bits(i, 15, 10);
        let ok = bits(i, 20, 16) == 0 && op <= 5 && (sf == 1 || op != 3);
        return ok.then_some(RD_RN);
    }
    // Data processing (3 source): multiply(-add/sub), long, high.
    if i & 0x1f00_0000 == 0x1b00_0000 {
        let op = bits(i, 23, 21) << 1 | bits(i, 15, 15);
        // SMULH / UMULH: Ra must be 11111 (anything else is unallocated).
        let ok = bits(i, 30, 29) == 0
            && if sf == 1 { matches!(op, 0 | 1 | 2 | 3 | 4 | 10 | 11 | 12) } else { matches!(op, 0 | 1) }
            && (!matches!(op, 4 | 12) || bits(i, 14, 10) == 31);
        return ok.then_some(RD_RN_RM_RA);
    }
    None
}

struct Translator {
    a: Asm,
    /// Branches to patch to the block's common "interpreter ended the
    /// block" exits, with the instruction count to report.
    interp_exits: Vec<(usize, usize)>,
}

impl Translator {
    /// Host NZCV = the guest's flags.
    fn load_flags(&mut self) {
        let a = &mut self.a;
        a.ldrb(X9, X_CORE, OFF_N);
        a.ldrb(X10, X_CORE, OFF_Z);
        a.lsl_w(X9, X9, 31);
        a.orr_lsl_w(X9, X9, X10, 30);
        a.ldrb(X10, X_CORE, OFF_C);
        a.orr_lsl_w(X9, X9, X10, 29);
        a.ldrb(X10, X_CORE, OFF_V);
        a.orr_lsl_w(X9, X9, X10, 28);
        a.msr_nzcv(X9);
    }

    /// The guest's flags = host NZCV.
    fn store_flags(&mut self) {
        let a = &mut self.a;
        a.mrs_nzcv(X9);
        for (bit, off) in [(31, OFF_N), (30, OFF_Z), (29, OFF_C), (28, OFF_V)] {
            a.ubfx1(X10, X9, bit);
            a.strb(X10, X_CORE, off);
        }
    }

    fn prologue(&mut self) {
        let a = &mut self.a;
        a.stp_pre(29, 30, SP, -48);
        a.stp(X_CORE, X_BUS, SP, 16);
        a.stp(21, 22, SP, 32);
        a.mov(X_CORE, X0);
        a.mov(X_BUS, X1);
        self.load_flags();
    }

    /// Return `count` (flags already stored).
    fn ret_count(&mut self, count: usize) {
        let a = &mut self.a;
        a.mov_imm(X0, count as u64);
        a.ldp(21, 22, SP, 32);
        a.ldp(X_CORE, X_BUS, SP, 16);
        a.ldp_post(29, 30, SP, 48);
        a.ret();
    }

    /// Leave with the guest pc in `reg`.
    fn exit_reg(&mut self, reg: u32, count: usize) {
        self.a.str_x(reg, X_CORE, OFF_PC);
        self.store_flags();
        self.ret_count(count);
    }

    fn exit_const(&mut self, pc: u64, count: usize) {
        self.a.mov_imm(X9, pc);
        self.exit_reg(X9, count);
    }

    fn load_reg(&mut self, host: u32, guest: u32) {
        if guest == 31 {
            self.a.mov_imm(host, 0);
        } else {
            self.a.ldr_x(host, X_CORE, OFF_X + 8 * guest);
        }
    }

    /// Run a copyable instruction with its registers renamed.
    fn copy(&mut self, i: u32, c: &Copy) {
        let mut map: Vec<(u32, u32)> = Vec::new(); // guest -> host
        let mut host_i = i;
        for &pos in c.fields {
            let g = (i >> pos) & 31;
            if g == 31 {
                continue; // the zero register on both sides
            }
            let h = match map.iter().find(|m| m.0 == g) {
                Some(m) => m.1,
                None => {
                    let h = TEMPS[map.len()];
                    map.push((g, h));
                    h
                }
            };
            host_i = (host_i & !(31 << pos)) | h << pos;
        }
        for &(g, h) in &map {
            self.a.ldr_x(h, X_CORE, OFF_X + 8 * g);
        }
        self.a.emit(host_i);
        let rd = i & 31;
        if c.writes_rd && rd != 31 {
            let h = map.iter().find(|m| m.0 == rd).unwrap().1;
            self.a.str_x(h, X_CORE, OFF_X + 8 * rd);
        }
    }

    /// A branch at `pc` (instruction `count` of the block): translate it
    /// and end the block. False if `i` is not one handled here.
    fn branch(&mut self, i: u32, pc: u64, count: usize) -> bool {
        let next = pc.wrapping_add(4);
        // B / BL.
        if i & 0x7c00_0000 == 0x1400_0000 {
            let target = pc.wrapping_add(sext(((i & 0x03ff_ffff) as u64) << 2, 28));
            if i >> 31 == 1 {
                self.a.mov_imm(X9, next);
                self.a.str_x(X9, X_CORE, OFF_X + 8 * 30);
            }
            self.exit_const(target, count);
            return true;
        }
        // B.cond (the guest's condition on the guest's flags, in NZCV).
        if i & 0xff00_0010 == 0x5400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            let taken = self.a.b_cond(i & 15);
            self.exit_const(next, count);
            let here = self.a.here();
            self.a.patch(taken, here);
            self.exit_const(target, count);
            return true;
        }
        // CBZ / CBNZ.
        if i & 0x7e00_0000 == 0x3400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            self.load_reg(X10, i & 31);
            let taken = self.a.cbz(X10, i >> 31 == 1, bits(i, 24, 24) == 1);
            self.exit_const(next, count);
            let here = self.a.here();
            self.a.patch(taken, here);
            self.exit_const(target, count);
            return true;
        }
        // TBZ / TBNZ.
        if i & 0x7e00_0000 == 0x3600_0000 {
            let target = pc.wrapping_add(sext((bits(i, 18, 5) as u64) << 2, 16));
            let bit = (i >> 31) << 5 | bits(i, 23, 19);
            self.load_reg(X10, i & 31);
            let taken = self.a.tbz(X10, bit, bits(i, 24, 24) == 1);
            self.exit_const(next, count);
            let here = self.a.here();
            self.a.patch(taken, here);
            self.exit_const(target, count);
            return true;
        }
        // BR / BLR / RET (no pointer authentication).
        if i & 0xff9f_fc1f == 0xd61f_0000 && bits(i, 22, 21) != 3 {
            let rn = bits(i, 9, 5);
            if rn == 31 {
                return false;
            }
            self.a.ldr_x(X10, X_CORE, OFF_X + 8 * rn);
            if bits(i, 22, 21) == 1 {
                // BLR: the link after reading the target (BLR x30).
                self.a.mov_imm(X9, next);
                self.a.str_x(X9, X_CORE, OFF_X + 8 * 30);
            }
            self.exit_reg(X10, count);
            return true;
        }
        false
    }

    /// Hand `i` to the interpreter. Returns true when the block must end
    /// after it (a system instruction).
    fn interp(&mut self, i: u32, pc: u64, count: usize) -> bool {
        self.store_flags();
        let a = &mut self.a;
        a.mov(X0, X_CORE);
        a.mov(X1, X_BUS);
        a.mov_imm(X2, i as u64);
        a.mov_imm(X3, pc);
        a.mov_imm(X16, h_interp as *const () as usize as u64);
        a.blr(X16);
        // Non-zero: the interpreter changed the flow or the core's state;
        // pc and flags are in the core already.
        let at = a.cbz(X0, false, true);
        self.interp_exits.push((at, count));
        self.load_flags();
        // System instructions end the block (interrupts and mode changes
        // are seen between blocks).
        i & 0xffc0_0000 == 0xd500_0000
    }
}

/// Translate the block at `pc` (physical address `pa`).
pub fn compile(core: &Core, bus: &mut Bus, pc: u64, pa: u64) -> Compiled {
    let mut t = Translator { a: Asm::default(), interp_exits: Vec::new() };
    t.prologue();
    let room = ((0x1000 - (pc & 0xfff)) / 4) as usize;
    let max = MAX_BLOCK.min(room);
    let mut len = 0;
    let mut ended = false;
    for k in 0..max {
        let ipc = pc.wrapping_add(4 * k as u64);
        let i = bus.read(pa + 4 * k as u64, 4, core.id) as u32;
        len = k + 1;
        if let Some(c) = copyable(i) {
            t.copy(i, &c);
            continue;
        }
        // ADR / ADRP: the address is known now.
        if i & 0x1f00_0000 == 0x1000_0000 && i & 31 != 31 {
            let imm = sext(((bits(i, 23, 5) << 2) | bits(i, 30, 29)) as u64, 21);
            let v = if i >> 31 == 1 { (ipc & !0xfff).wrapping_add(imm << 12) } else { ipc.wrapping_add(imm) };
            t.a.mov_imm(X9, v);
            t.a.str_x(X9, X_CORE, OFF_X + 8 * (i & 31));
            continue;
        }
        if t.branch(i, ipc, len) {
            ended = true;
            break;
        }
        if t.interp(i, ipc, len) {
            t.exit_const(ipc.wrapping_add(4), len);
            ended = true;
            break;
        }
    }
    if !ended {
        t.exit_const(pc.wrapping_add(4 * len as u64), len);
    }
    // The interpreter's block ends.
    for (at, count) in std::mem::take(&mut t.interp_exits) {
        let here = t.a.here();
        t.a.patch(at, here);
        t.ret_count(count);
    }
    Compiled { code: t.a.bytes(), len }
}
