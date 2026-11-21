//! ARMv7-A (ARM + Thumb-2) to x86-64 block translator for the ADSP's
//! Cortex-A9.
//!
//! A block is a straight run of guest instructions inside one 4 KiB page,
//! ending at an unconditional branch, an IT instruction (IT blocks are
//! left to the interpreter) or a length limit. Each instruction calls the
//! interpreter's execute step for its opcode (no fetch, translation or
//! decode dispatch per instruction); an instruction that changes the PC,
//! the mode, the interrupt masks or the run state ends the block, so
//! interrupts and mode changes are seen at block bounds.

use super::x86::{cc, Alu, Emitter, Label, Shift, R10, R11, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI};
use crate::cpu::a9::{A9Mem, A9};
use crate::jit::code_pages::CodePages;
use std::ffi::c_void;

pub const MAX_BLOCK: usize = 64;

/// What translated ADSP code needs of the system besides the memory
/// interface: the tracker of pages holding its translated code, the SMMU
/// generation (translations depend on it), and the flag telling whether
/// any other processor has an exclusive monitor armed.
pub trait AdspSys: A9Mem {
    fn code_pages(&self) -> &CodePages;
    fn smmu_gen(&self) -> u64;
    fn exclusive_free(&self) -> *const bool;
}

#[repr(C)]
pub struct A9Ctx {
    pub cpu: *mut A9,
    /// The `AdspSys` the helpers below were instantiated for.
    pub mem: *mut c_void,
    /// The core's read cache (`A9::jit_hcache`).
    pub hcache: *const [usize; 2],
    /// The core's write cache (`A9::jit_wcache`).
    pub wcache: *const [usize; 2],
    /// `AdspSys::exclusive_free`.
    pub excl_free: *const bool,
    interp: unsafe extern "sysv64" fn(*mut A9Ctx, u32, u32, u32) -> u32,
    load: unsafe extern "sysv64" fn(*mut A9Ctx, u32, u32, u32) -> u64,
    store: unsafe extern "sysv64" fn(*mut A9Ctx, u32, u32, u32, u32) -> u32,
}

impl A9Ctx {
    pub fn new<M: AdspSys>(cpu: &mut A9, mem: &mut M) -> A9Ctx {
        let hcache = cpu.jit_hcache(mem);
        let wcache = cpu.jit_wcache(mem);
        let excl_free = mem.exclusive_free();
        A9Ctx {
            cpu,
            mem: mem as *mut M as *mut c_void,
            hcache,
            wcache,
            excl_free,
            interp: h_interp::<M>,
            load: h_load::<M>,
            store: h_store::<M>,
        }
    }
}

/// Generated block: ctx -> guest instructions executed. The block leaves
/// `r[15]` at the next instruction to run.
pub type A9BlockFn = unsafe extern "sysv64" fn(*mut A9Ctx) -> u32;

/// Run one instruction in the interpreter; non-zero ends the block.
unsafe extern "sysv64" fn h_interp<M: AdspSys>(ctx: *mut A9Ctx, op: u32, pc: u32, kind: u32) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (cpu, mem) = unsafe { (&mut *(*ctx).cpu, &mut *((*ctx).mem as *mut M)) };
    cpu.jit_exec(mem, op, pc, kind) as u32
}

/// Load slow path: value, or bit 32 set if the access aborted.
unsafe extern "sysv64" fn h_load<M: AdspSys>(ctx: *mut A9Ctx, addr: u32, kind: u32, pc: u32) -> u64 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (cpu, mem) = unsafe { (&mut *(*ctx).cpu, &mut *((*ctx).mem as *mut M)) };
    match cpu.jit_load(mem, addr, kind & 0xff, kind & 0x100 != 0, pc, 2) {
        Some(v) => v as u64,
        None => 1 << 32,
    }
}

/// Store: 0 = done, non-zero = leave the block (aborted, or code was
/// written).
unsafe extern "sysv64" fn h_store<M: AdspSys>(ctx: *mut A9Ctx, addr: u32, size: u32, val: u32, pc: u32) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (cpu, mem) = unsafe { (&mut *(*ctx).cpu, &mut *((*ctx).mem as *mut M)) };
    let ok = cpu.jit_store(mem, addr, size, val, pc, 2);
    (!ok || mem.code_pages().has_dirty()) as u32
}

const OFF_CTX_HCACHE: i32 = std::mem::offset_of!(A9Ctx, hcache) as i32;
const OFF_CTX_WCACHE: i32 = std::mem::offset_of!(A9Ctx, wcache) as i32;
const OFF_CTX_EXCL_FREE: i32 = std::mem::offset_of!(A9Ctx, excl_free) as i32;
const OFF_CTX_INTERP: i32 = std::mem::offset_of!(A9Ctx, interp) as i32;
const OFF_CTX_LOAD: i32 = std::mem::offset_of!(A9Ctx, load) as i32;
const OFF_CTX_STORE: i32 = std::mem::offset_of!(A9Ctx, store) as i32;
const OFF_EXCL_TAG: i32 = std::mem::offset_of!(A9, excl_tag) as i32;
const OFF_R: i32 = std::mem::offset_of!(A9, r) as i32;
const OFF_PC: i32 = OFF_R + 15 * 4;
const OFF_CPSR: i32 = std::mem::offset_of!(A9, cpsr) as i32;

#[derive(PartialEq, Eq)]
enum Flow {
    Continue,
    End,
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
        e.load64(R14, RDI, OFF_CTX_HCACHE);
    }

    fn epilogue(&mut self) {
        let e = &mut self.e;
        e.add_rsp(8);
        for r in [R15, R14, R13, R12, RBP, RBX] {
            e.pop(r);
        }
        e.ret();
    }

    fn exit(&mut self, n: u32) {
        let l = self.e.jmp_fwd();
        self.exits.push((l, n));
    }

    /// Execute `op` through the interpreter; leave the block if it says so.
    fn interp(&mut self, op: u32, pc: u32, kind: u32, idx: u32) {
        let e = &mut self.e;
        e.mov_rr64(RDI, R12);
        e.mov_ri(RSI, op);
        e.mov_ri(RDX, pc);
        e.mov_ri(RCX, kind);
        e.load64(RAX, R12, OFF_CTX_INTERP);
        e.code.extend_from_slice(&[0xff, 0xd0]); // call rax
        e.test_rr(RAX, RAX);
        let cont = e.jcc_fwd(super::x86::cc::E);
        self.exit(idx + 1);
        self.e.bind(cont);
    }

    fn ld(&mut self, dst: u8, r: u32) {
        self.e.load32(dst, RBX, OFF_R + 4 * r as i32);
    }

    fn st(&mut self, r: u32, src: u8) {
        self.e.store32(RBX, OFF_R + 4 * r as i32, src);
    }

    fn set_pc(&mut self, pc: u32) {
        self.e.mov_ri(RAX, pc);
        self.e.store32(RBX, OFF_PC, RAX);
    }

    /// Merge flag bits (r8 = N, r9 = Z, r10 = C, r11 = V, each 0/1 after
    /// SETcc) into CPSR; `keep` is the mask of CPSR bits left alone.
    fn merge_flags(&mut self, regs: &[(u8, u8)], keep: u32) {
        let e = &mut self.e;
        e.load32(RCX, RBX, OFF_CPSR);
        e.alu_ri(Alu::And, RCX, keep);
        for &(r, bit) in regs {
            e.movzx_r8(r, r);
            e.shift_ri(Shift::Shl, r, bit);
            e.alu_rr(Alu::Or, RCX, r);
        }
        e.store32(RBX, OFF_CPSR, RCX);
    }

    /// NZCV from the x86 flags of the last 32-bit add/sub (C inverted for
    /// subtraction, as ARM's carry is NOT borrow).
    fn arith_flags(&mut self, sub: bool) {
        let e = &mut self.e;
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.setcc(if sub { cc::AE } else { cc::B }, R10);
        e.setcc(cc::O, R11);
        self.merge_flags(&[(R8, 31), (R9, 30), (R10, 29), (R11, 28)], 0x0fff_ffff);
    }

    /// NZ from `r` (C and V unchanged).
    fn nz_flags(&mut self, r: u8) {
        self.e.test_rr(r, r);
        self.e.setcc(cc::S, R8);
        self.e.setcc(cc::E, R9);
        self.merge_flags(&[(R8, 31), (R9, 30)], 0x3fff_ffff);
    }

    /// NZ from `r`, C from the x86 carry flag (captured first).
    fn nzc_flags(&mut self, r: u8) {
        self.e.setcc(cc::B, R10);
        self.e.test_rr(r, r);
        self.e.setcc(cc::S, R8);
        self.e.setcc(cc::E, R9);
        self.merge_flags(&[(R8, 31), (R9, 30), (R10, 29)], 0x1fff_ffff);
    }

    /// Load the ARM carry into the x86 carry flag (inverted for SBC).
    fn carry_in(&mut self, invert: bool) {
        self.e.load32(RCX, RBX, OFF_CPSR);
        self.e.bt_ri(RCX, 29);
        if invert {
            self.e.cmc();
        }
    }

    /// Jump to the returned label when ARM condition `cond` fails.
    fn cond_false(&mut self, cond: u32) -> Label {
        let e = &mut self.e;
        e.load32(RAX, RBX, OFF_CPSR);
        let (jump_if_ok_cf, invert) = (cond & 1 == 0, cond & 1 != 0);
        match cond >> 1 {
            0..=3 => {
                let bit = [30, 29, 31, 28][(cond >> 1) as usize];
                e.bt_ri(RAX, bit);
                // CF = flag; the condition holds when CF == !(cond & 1).
                e.jcc_fwd(if jump_if_ok_cf { cc::AE } else { cc::B })
            }
            4 => {
                // HI: C && !Z
                e.mov_rr(RCX, RAX);
                e.shift_ri(Shift::Shr, RCX, 29);
                e.mov_rr(RDX, RAX);
                e.shift_ri(Shift::Shr, RDX, 30);
                e.not(RDX);
                e.alu_rr(Alu::And, RCX, RDX);
                e.alu_ri(Alu::And, RCX, 1);
                e.jcc_fwd(if invert { cc::NE } else { cc::E })
            }
            5 | 6 => {
                // GE: N == V; GT: also !Z
                e.mov_rr(RCX, RAX);
                e.shift_ri(Shift::Shr, RCX, 31);
                e.mov_rr(RDX, RAX);
                e.shift_ri(Shift::Shr, RDX, 28);
                e.alu_rr(Alu::Xor, RCX, RDX);
                e.alu_ri(Alu::And, RCX, 1);
                if cond >> 1 == 6 {
                    e.mov_rr(RDX, RAX);
                    e.shift_ri(Shift::Shr, RDX, 30);
                    e.alu_ri(Alu::And, RDX, 1);
                    e.alu_rr(Alu::Or, RCX, RDX);
                }
                // ecx == 0 means GE/GT holds.
                e.test_rr(RCX, RCX);
                e.jcc_fwd(if invert { cc::E } else { cc::NE })
            }
            _ => {
                // AL: never jumps (a never-taken jump keeps the shape).
                e.alu_rr(Alu::Xor, RCX, RCX);
                e.test_rr(RCX, RCX);
                e.jcc_fwd(cc::NE)
            }
        }
    }

    /// Two-way exit: to `taken` unless `skip` jumps, then to `next`.
    fn branch_exits(&mut self, skip: Label, taken: u32, next: u32, idx: u32) {
        self.set_pc(taken);
        self.exit(idx + 1);
        self.e.bind(skip);
        self.set_pc(next);
        self.exit(idx + 1);
    }

    /// Load `size` bytes (sign-extended if `signed`) from the address in
    /// esi into Rt; aborts leave the block.
    fn load(&mut self, rt: u32, size: u32, signed: bool, pc: u32, idx: u32) {
        let e = &mut self.e;
        // Read cache entry for the page: [page + 1, host].
        e.mov_rr(RCX, RSI);
        e.shift_ri(Shift::Shr, RCX, 12);
        e.mov_rr(RDX, RCX);
        e.alu_ri(Alu::And, RDX, 255);
        e.shift_ri(Shift::Shl, RDX, 4);
        e.alu_rr64(Alu::Add, RDX, R14);
        e.alu_ri(Alu::Add, RCX, 1);
        e.cmp_rm64(RCX, RDX, 0);
        let miss = e.jcc_fwd(cc::NE);
        e.mov_rr(RAX, RSI);
        e.alu_ri(Alu::And, RAX, 0xfff);
        e.alu_ri(Alu::Cmp, RAX, 0x1000 - size);
        let cross = e.jcc_fwd(cc::A);
        e.load64(RCX, RDX, 8);
        e.alu_rr64(Alu::Add, RAX, RCX);
        e.load_sized(RAX, RAX, 0, size as u8, if signed { 32 } else { 0 });
        let done = e.jmp_fwd();
        e.bind(miss);
        e.bind(cross);
        e.mov_rr64(RDI, R12);
        e.mov_ri(RDX, size | (signed as u32) << 8);
        e.mov_ri(RCX, pc);
        e.load64(RAX, R12, OFF_CTX_LOAD);
        e.code.extend_from_slice(&[0xff, 0xd0]); // call rax
        e.mov_rr64(RCX, RAX);
        e.shift_ri64(Shift::Shr, RCX, 32);
        e.test_rr(RCX, RCX);
        let ok = e.jcc_fwd(cc::E);
        self.exit(idx + 1);
        self.e.bind(ok);
        self.e.bind(done);
        self.st(rt, RAX);
    }

    /// Store the low `size` bytes of Rt at the address in esi: straight to
    /// host memory through the write cache when no exclusive monitor is in
    /// the way, else through the helper.
    fn store(&mut self, rt: u32, size: u32, pc: u32, idx: u32) {
        let e = &mut self.e;
        let mut slow = Vec::new();
        // Another processor's monitor armed: the bus must see the store.
        e.load64(RAX, R12, OFF_CTX_EXCL_FREE);
        e.load_sized(RAX, RAX, 0, 1, 0);
        e.test_rr(RAX, RAX);
        slow.push(e.jcc_fwd(cc::E));
        // This core's own monitor on the address.
        e.mov_rr(RAX, RSI);
        e.alu_ri(Alu::And, RAX, !7);
        e.load32(RCX, RBX, OFF_EXCL_TAG);
        e.alu_rr(Alu::Cmp, RAX, RCX);
        slow.push(e.jcc_fwd(cc::E));
        // Crossing the page.
        e.mov_rr(RAX, RSI);
        e.alu_ri(Alu::And, RAX, 0xfff);
        e.alu_ri(Alu::Cmp, RAX, 0x1000 - size);
        slow.push(e.jcc_fwd(cc::A));
        // Write cache entry for the page: [page + 1, host].
        e.mov_rr(RCX, RSI);
        e.shift_ri(Shift::Shr, RCX, 12);
        e.mov_rr(RDX, RCX);
        e.alu_ri(Alu::And, RDX, 255);
        e.shift_ri(Shift::Shl, RDX, 4);
        e.load64(R8, R12, OFF_CTX_WCACHE);
        e.alu_rr64(Alu::Add, RDX, R8);
        e.alu_ri(Alu::Add, RCX, 1);
        e.cmp_rm64(RCX, RDX, 0);
        slow.push(e.jcc_fwd(cc::NE));
        e.load64(RCX, RDX, 8);
        e.alu_rr64(Alu::Add, RAX, RCX);
        e.load32(RCX, RBX, OFF_R + 4 * rt as i32);
        e.store_sized(RAX, 0, RCX, size as u8);
        let done = e.jmp_fwd();
        for l in slow {
            e.bind(l);
        }
        e.mov_rr64(RDI, R12);
        e.mov_ri(RDX, size);
        e.load32(RCX, RBX, OFF_R + 4 * rt as i32);
        e.mov_ri(R8, pc);
        e.load64(RAX, R12, OFF_CTX_STORE);
        e.code.extend_from_slice(&[0xff, 0xd0]); // call rax
        e.test_rr(RAX, RAX);
        let ok = e.jcc_fwd(cc::E);
        self.exit(idx + 1);
        self.e.bind(ok);
        self.e.bind(done);
    }

    /// Native Thumb 16-bit loads and stores.
    fn t16_mem(&mut self, op: u32, pc: u32, idx: u32) -> Option<Flow> {
        let lo = |n: u32| n & 7;
        match op >> 11 {
            0x09 => {
                // LDR (literal)
                let addr = (pc.wrapping_add(4) & !3).wrapping_add((op & 0xff) << 2);
                self.e.mov_ri(RSI, addr);
                self.load(lo(op >> 8), 4, false, pc, idx);
            }
            0x0a | 0x0b => {
                // Register offset
                let (rt, rn, rm) = (lo(op), lo(op >> 3), lo(op >> 6));
                self.ld(RSI, rn);
                self.ld(RAX, rm);
                self.e.alu_rr(Alu::Add, RSI, RAX);
                match op >> 9 & 7 {
                    0 => self.store(rt, 4, pc, idx),
                    1 => self.store(rt, 2, pc, idx),
                    2 => self.store(rt, 1, pc, idx),
                    3 => self.load(rt, 1, true, pc, idx),
                    4 => self.load(rt, 4, false, pc, idx),
                    5 => self.load(rt, 2, false, pc, idx),
                    6 => self.load(rt, 1, false, pc, idx),
                    _ => self.load(rt, 2, true, pc, idx),
                }
            }
            0x0c..=0x11 => {
                // Immediate offset: STR/LDR (word, x4), STRB/LDRB, STRH/LDRH (x2)
                let (rt, rn) = (lo(op), lo(op >> 3));
                let imm5 = op >> 6 & 0x1f;
                let (size, load) = match op >> 11 {
                    0x0c => (4, false),
                    0x0d => (4, true),
                    0x0e => (1, false),
                    0x0f => (1, true),
                    0x10 => (2, false),
                    _ => (2, true),
                };
                self.ld(RSI, rn);
                self.e.alu_ri(Alu::Add, RSI, imm5 * size);
                if load {
                    self.load(rt, size, false, pc, idx);
                } else {
                    self.store(rt, size, pc, idx);
                }
            }
            0x12 | 0x13 => {
                // SP relative
                let rt = lo(op >> 8);
                self.ld(RSI, 13);
                self.e.alu_ri(Alu::Add, RSI, (op & 0xff) << 2);
                if op & (1 << 11) != 0 {
                    self.load(rt, 4, false, pc, idx);
                } else {
                    self.store(rt, 4, pc, idx);
                }
            }
            _ => return None,
        }
        Some(Flow::Continue)
    }

    /// Native Thumb 16-bit instructions (outside IT blocks, so flag-setting
    /// encodings always set flags). None: use the interpreter.
    fn t16(&mut self, op: u32, pc: u32, idx: u32) -> Option<Flow> {
        if matches!(op >> 11, 0x09..=0x13) {
            return self.t16_mem(op, pc, idx);
        }
        let lo = |n: u32| n & 7;
        match op >> 10 {
            0x00..=0x07 => {
                let (rd, rm) = (lo(op), lo(op >> 3));
                let typ = op >> 11 & 3;
                if typ == 3 {
                    // ADD/SUB register or 3-bit immediate
                    let sub = op & (1 << 9) != 0;
                    self.ld(RAX, rm);
                    if op & (1 << 10) != 0 {
                        self.e.alu_ri(if sub { Alu::Sub } else { Alu::Add }, RAX, op >> 6 & 7);
                    } else {
                        self.ld(RDX, op >> 6 & 7);
                        self.e.alu_rr(if sub { Alu::Sub } else { Alu::Add }, RAX, RDX);
                    }
                    self.st(rd, RAX);
                    self.arith_flags(sub);
                    return Some(Flow::Continue);
                }
                let n = op >> 6 & 0x1f;
                self.ld(RAX, rm);
                match (typ, n) {
                    (0, 0) => {
                        self.st(rd, RAX);
                        self.nz_flags(RAX);
                    }
                    (_, 1..=31) => {
                        let sh = [Shift::Shl, Shift::Shr, Shift::Sar][typ as usize];
                        self.e.shift_ri(sh, RAX, n as u8);
                        self.st(rd, RAX);
                        self.nzc_flags(RAX);
                    }
                    _ => return None,
                }
                Some(Flow::Continue)
            }
            0x08..=0x0f => {
                // MOV/CMP/ADD/SUB (8-bit immediate)
                let rd = lo(op >> 8);
                let imm = op & 0xff;
                match op >> 11 & 3 {
                    0 => {
                        self.e.mov_ri(RAX, imm);
                        self.st(rd, RAX);
                        self.nz_flags(RAX);
                    }
                    1 => {
                        self.ld(RAX, rd);
                        self.e.alu_ri(Alu::Cmp, RAX, imm);
                        self.arith_flags(true);
                    }
                    k => {
                        self.ld(RAX, rd);
                        self.e.alu_ri(if k == 2 { Alu::Add } else { Alu::Sub }, RAX, imm);
                        self.st(rd, RAX);
                        self.arith_flags(k == 3);
                    }
                }
                Some(Flow::Continue)
            }
            0x10 => {
                // Data processing on low registers
                let (rd, rm) = (lo(op), lo(op >> 3));
                self.ld(RAX, rd);
                self.ld(RDX, rm);
                match op >> 6 & 0xf {
                    0x0 | 0x1 | 0xc | 0xe | 0xf | 0xd => {
                        match op >> 6 & 0xf {
                            0x0 => self.e.alu_rr(Alu::And, RAX, RDX),
                            0x1 => self.e.alu_rr(Alu::Xor, RAX, RDX),
                            0xc => self.e.alu_rr(Alu::Or, RAX, RDX),
                            0xe => {
                                self.e.not(RDX);
                                self.e.alu_rr(Alu::And, RAX, RDX);
                            }
                            0xd => self.e.imul_rr(RAX, RDX),
                            _ => {
                                self.e.mov_rr(RAX, RDX);
                                self.e.not(RAX);
                            }
                        }
                        self.st(rd, RAX);
                        self.nz_flags(RAX);
                    }
                    0x8 => {
                        self.e.alu_rr(Alu::And, RAX, RDX);
                        self.nz_flags(RAX);
                    }
                    0x5 | 0x6 => {
                        let sbc = op >> 6 & 0xf == 6;
                        self.carry_in(sbc);
                        self.e.alu_rr(if sbc { Alu::Sbb } else { Alu::Adc }, RAX, RDX);
                        self.st(rd, RAX);
                        self.arith_flags(sbc);
                    }
                    0x9 => {
                        // RSB #0
                        self.e.alu_rr(Alu::Xor, RAX, RAX);
                        self.e.alu_rr(Alu::Sub, RAX, RDX);
                        self.st(rd, RAX);
                        self.arith_flags(true);
                    }
                    0xa => {
                        self.e.alu_rr(Alu::Cmp, RAX, RDX);
                        self.arith_flags(true);
                    }
                    0xb => {
                        self.e.alu_rr(Alu::Add, RAX, RDX);
                        self.arith_flags(false);
                    }
                    _ => return None,
                }
                Some(Flow::Continue)
            }
            0x11 => {
                // ADD / CMP / MOV with high registers (BX/BLX: interpreter)
                let rd = (op & 7) | (op >> 4 & 8);
                let rm = op >> 3 & 0xf;
                let kind = op >> 8 & 3;
                if kind == 3 || rd == 15 || (rm == 15 && kind == 1) || (rd == 13 && kind != 1 && rm == 13 && kind == 0) {
                    return None;
                }
                let val = |t: &mut Self, dst: u8, r: u32| {
                    if r == 15 {
                        t.e.mov_ri(dst, pc.wrapping_add(4));
                    } else {
                        t.ld(dst, r);
                    }
                };
                val(self, RDX, rm);
                match kind {
                    0 => {
                        self.ld(RAX, rd);
                        self.e.alu_rr(Alu::Add, RAX, RDX);
                        self.st(rd, RAX);
                    }
                    1 => {
                        self.ld(RAX, rd);
                        self.e.alu_rr(Alu::Cmp, RAX, RDX);
                        self.arith_flags(true);
                    }
                    _ => self.st(rd, RDX),
                }
                Some(Flow::Continue)
            }
            0x28..=0x2b => {
                // ADR / ADD (SP plus immediate)
                let rd = lo(op >> 8);
                let imm = (op & 0xff) << 2;
                if op & (1 << 11) != 0 {
                    self.ld(RAX, 13);
                    self.e.alu_ri(Alu::Add, RAX, imm);
                } else {
                    self.e.mov_ri(RAX, (pc.wrapping_add(4) & !3).wrapping_add(imm));
                }
                self.st(rd, RAX);
                Some(Flow::Continue)
            }
            0x2c..=0x2f => match op >> 8 & 0xf {
                0x0 => {
                    // ADD/SUB SP, #imm7
                    self.ld(RAX, 13);
                    let imm = (op & 0x7f) << 2;
                    self.e.alu_ri(if op & 0x80 != 0 { Alu::Sub } else { Alu::Add }, RAX, imm);
                    self.st(13, RAX);
                    Some(Flow::Continue)
                }
                0x1 | 0x3 | 0x9 | 0xb => {
                    // CBZ / CBNZ
                    let rn = lo(op);
                    let imm = (op >> 2 & 0x3e) | (op >> 3 & 0x40);
                    let target = pc.wrapping_add(4).wrapping_add(imm);
                    self.ld(RAX, rn);
                    self.e.test_rr(RAX, RAX);
                    let skip = self.e.jcc_fwd(if op & 0x800 != 0 { cc::E } else { cc::NE });
                    self.branch_exits(skip, target, pc.wrapping_add(2), idx);
                    Some(Flow::End)
                }
                0x2 => {
                    // SXTH, SXTB, UXTH, UXTB
                    let (rd, rm) = (lo(op), lo(op >> 3));
                    self.ld(RAX, rm);
                    match op >> 6 & 3 {
                        0 => {
                            self.e.shift_ri(Shift::Shl, RAX, 16);
                            self.e.shift_ri(Shift::Sar, RAX, 16);
                        }
                        1 => {
                            self.e.shift_ri(Shift::Shl, RAX, 24);
                            self.e.shift_ri(Shift::Sar, RAX, 24);
                        }
                        2 => self.e.alu_ri(Alu::And, RAX, 0xffff),
                        _ => self.e.alu_ri(Alu::And, RAX, 0xff),
                    }
                    self.st(rd, RAX);
                    Some(Flow::Continue)
                }
                _ => None,
            },
            0x34..=0x37 => {
                let cond = op >> 8 & 0xf;
                if cond >= 0xe {
                    return None;
                }
                let off = ((op & 0xff) << 24) as i32 >> 23;
                let target = pc.wrapping_add(4).wrapping_add(off as u32);
                let skip = self.cond_false(cond);
                self.branch_exits(skip, target, pc.wrapping_add(2), idx);
                Some(Flow::End)
            }
            0x38 | 0x39 => {
                let off = ((op & 0x7ff) << 21) as i32 >> 20;
                self.set_pc(pc.wrapping_add(4).wrapping_add(off as u32));
                self.exit(idx + 1);
                Some(Flow::End)
            }
            _ => None,
        }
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

/// SL_ADSP_JIT_NATIVE=0 disables native code (every instruction calls
/// the interpreter), for bisecting translation bugs.
fn native_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_ADSP_JIT_NATIVE").map_or(true, |v| v != "0"))
}

/// Does this instruction always transfer control (so translation stops)?
fn ends_block(op: u32, kind: u32) -> bool {
    match kind {
        // B, BX/BLX, POP {..pc}, SVC, UDF
        1 => op & 0xf800 == 0xe000 || op & 0xff00 == 0x4700 || op & 0xff00 == 0xbd00 || op & 0xff00 == 0xdf00,
        // B.W / BL / BLX (imm), POP.W / LDM with pc
        2 => (op & 0xf800_8000 == 0xf000_8000 && op & 0x1000 != 0) || (op & 0xffd0_8000 == 0xe890_8000),
        // B / BL with condition AL, BX
        _ => (op & 0xfe00_0000 == 0xea00_0000) || (op & 0x0fff_fff0 == 0x012f_ff10 && op >> 28 == 0xe),
    }
}

/// Translate the block at guest `pc`; `page` is the host address of its 4
/// KiB page. None if the first instruction cannot start a block (IT).
pub fn compile(pc: u32, thumb: bool, page: *const u8) -> Option<Compiled> {
    let rd16 = |a: u32| -> u16 {
        // SAFETY: `page` is a live 4 KiB page and a & 0xfff < 0xfff.
        unsafe { u16::from_le_bytes(*(page.add((a & 0xfff) as usize) as *const [u8; 2])) }
    };
    let mut t = Translator { e: Emitter::new(), exits: Vec::new() };
    t.prologue();
    let mut a = pc;
    let mut n = 0u32;
    loop {
        if n as usize >= MAX_BLOCK || (a & 0xfff) == 0 && n > 0 {
            break;
        }
        let (op, kind, len) = if thumb {
            let hw = rd16(a) as u32;
            if hw >> 11 >= 0x1d {
                if a & 0xfff == 0xffe {
                    break; // crosses the page
                }
                (hw << 16 | rd16(a + 2) as u32, 2, 4)
            } else {
                (hw, 1, 2)
            }
        } else {
            if a & 3 != 0 {
                return None;
            }
            (rd16(a) as u32 | (rd16(a + 2) as u32) << 16, 0, 4)
        };
        // IT blocks run in the interpreter.
        if kind == 1 && op & 0xff00 == 0xbf00 && op & 0xf != 0 {
            break;
        }
        let native = if kind == 1 && native_enabled() { t.t16(op, a, n) } else { None };
        n += 1;
        a = a.wrapping_add(len);
        match native {
            Some(Flow::End) => return Some(Compiled { code: t.finish(), len: n }),
            Some(Flow::Continue) => {}
            None => {
                t.interp(op, a.wrapping_sub(len), kind, n - 1);
                if ends_block(op, kind) {
                    break;
                }
            }
        }
    }
    if n == 0 {
        return None;
    }
    // Fell off the end: continue at the next instruction.
    t.e.mov_ri(RAX, a);
    t.e.store32(RBX, OFF_PC, RAX);
    t.exit(n);
    Some(Compiled { code: t.finish(), len: n })
}
