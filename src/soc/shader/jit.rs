//! Shader programs compiled to x86-64 machine code.
//!
//! Control flow (branches, SSY/SYNC, PBK/BRK, EXIT, KIL), guard predicates
//! and the common float instructions run natively; every other instruction
//! calls back into the interpreter (`exec`) for that one instruction, so the
//! results are the interpreter's, bit for bit. Thread registers stay in the
//! `Thread` in memory (rbx); the call context is in r12.

use super::{bits, bop, fcmp, icmp, fimm20, imm20, imm32, Io, Op, Program, Thread, ALWAYS, RZ};
use crate::jit::exec_mem::ExecMem;
use crate::jit::x86::{cc, Alu, Emitter, Shift, RAX, RBX, RCX, RDI, RDX, RSI, R12, R13};
use std::ffi::c_void;
use std::mem::offset_of;

/// The interpreter's step limit, here counted in backward branches.
const BUDGET: u32 = 100_000;

/// What generated code reaches through r12.
#[repr(C)]
struct Ctx {
    io: *mut c_void,
    prog: *const Program,
    exec: unsafe extern "sysv64" fn(*mut Thread, *mut Ctx, u32),
    ipa: unsafe extern "sysv64" fn(*mut Ctx, u32) -> f32,
    cbuf: unsafe extern "sysv64" fn(*mut Ctx, u32, u32) -> u32,
    /// SSY targets in 0..16, PBK targets in 16..32.
    stack: [u32; 32],
    ssy_n: u32,
    pbk_n: u32,
    budget: u32,
}

unsafe extern "sysv64" fn exec_helper<I: Io>(t: *mut Thread, c: *mut Ctx, here: u32) {
    // SAFETY: `run` set these from live references for this call.
    let (t, c) = unsafe { (&mut *t, &mut *c) };
    let prog = unsafe { &*c.prog };
    let io = unsafe { &mut *(c.io as *mut I) };
    let here = here as usize;
    if super::hist_enabled() {
        super::hist_count(prog.ops[here].unwrap_or("?"));
    }
    super::exec(t, prog, io, here, prog.code[here], prog.kinds[here]);
}

unsafe extern "sysv64" fn ipa_helper<I: Io>(c: *mut Ctx, attr: u32) -> f32 {
    // SAFETY: as in `exec_helper`.
    unsafe { (*((*c).io as *mut I)).ipa(attr) }
}

unsafe extern "sysv64" fn cbuf_helper<I: Io>(c: *mut Ctx, slot: u32, offset: u32) -> u32 {
    // SAFETY: as in `exec_helper`.
    unsafe { (*((*c).io as *mut I)).cbuf(slot, offset) }
}

extern "sysv64" fn fma_helper(a: f32, b: f32, c: f32) -> f32 {
    a.mul_add(b, c)
}

extern "sysv64" fn mufu_helper(func: u32, a: f32) -> f32 {
    match func {
        0 => a.cos(),
        1 => a.sin(),
        2 => a.exp2(),
        3 => a.log2(),
        4 => 1.0 / a,
        5 => 1.0 / a.sqrt(),
        8 => a.sqrt(),
        _ => a,
    }
}

/// FSETP / ISETP's predicate update: `packed` = compare op (bits 0-3),
/// source predicate (4-6) and its negation (7), combining op (8-9),
/// destinations (10-12, 13-15), signed integer compare (16).
fn setp(t: &mut Thread, r: bool, packed: u32) {
    let p = t.pred(packed as u64 >> 4 & 7, packed >> 7 & 1 != 0);
    let op = packed as u64 >> 8 & 3;
    t.set_pred(packed as u64 >> 10 & 7, bop(op, r, p));
    t.set_pred(packed as u64 >> 13 & 7, bop(op, !r, p));
}

unsafe extern "sysv64" fn fsetp_helper(t: *mut Thread, packed: u32, a: f32, b: f32) {
    // SAFETY: the thread generated code runs on.
    setp(unsafe { &mut *t }, fcmp(packed as u64 & 15, a, b), packed);
}

unsafe extern "sysv64" fn isetp_helper(t: *mut Thread, a: u32, b: u32, packed: u32) {
    // SAFETY: as above.
    setp(unsafe { &mut *t }, icmp(packed as u64 & 7, a, b, packed >> 16 & 1 != 0), packed);
}

extern "sysv64" fn minmax_helper(a: f32, b: f32, min: u32) -> f32 {
    if min != 0 { a.min(b) } else { a.max(b) }
}

/// A compiled program: its own executable mapping and entry point.
pub struct Code {
    _mem: ExecMem,
    entry: unsafe extern "sysv64" fn(*mut Thread, *mut Ctx) -> u32,
}

// SAFETY: the mapping is written once before `entry` is published and only
// executed afterwards; generated code keeps no state of its own.
unsafe impl Send for Code {}
unsafe impl Sync for Code {}

/// Run `prog` compiled, if it can be. None: use the interpreter.
pub fn run<I: Io>(t: &mut Thread, prog: &Program, io: &mut I) -> Option<bool> {
    let code = prog.jit.get_or_init(|| compile(prog)).as_ref()?;
    let mut c = Ctx {
        io: io as *mut I as *mut c_void,
        prog,
        exec: exec_helper::<I>,
        ipa: ipa_helper::<I>,
        cbuf: cbuf_helper::<I>,
        stack: [0; 32],
        ssy_n: 0,
        pbk_n: 0,
        budget: BUDGET,
    };
    // SAFETY: the code follows the C ABI and only touches `t`, `c` and
    // what the helpers reach through them, all live for this call.
    Some(unsafe { (code.entry)(t, &mut c) } != 0)
}

/// Thread field offsets.
const R: i32 = offset_of!(Thread, r) as i32;
const P: i32 = offset_of!(Thread, p) as i32;
const KILLED: i32 = offset_of!(Thread, killed) as i32;

/// An operand: a register, a constant (immediate or RZ), or the
/// instruction's constant-buffer word (fetched into r13d first).
#[derive(Clone, Copy)]
enum Src {
    R(u8),
    K(u32),
    C,
}

fn src(n: u64) -> Src {
    if n as usize == RZ { Src::K(0) } else { Src::R(n as u8) }
}

struct Asm {
    e: Emitter,
    /// Code position of each instruction word.
    at: Vec<usize>,
    /// rel32 fields to point at an instruction (by word index).
    fixups: Vec<(usize, usize)>,
    /// rel32 fields to point at the epilogue returning eax.
    to_exit: Vec<usize>,
    /// rip-relative disp32 fields: to the code start (false) or to the
    /// instruction offset table (true).
    rip: Vec<(usize, bool)>,
    fma: bool,
}

impl Asm {
    fn raw(&mut self, b: &[u8]) {
        self.e.code.extend_from_slice(b);
    }

    fn d32(&mut self, v: u32) {
        self.raw(&v.to_le_bytes());
    }

    /// [rbx + disp] / [r12 + disp] ModRM (mod 10) with SIB for r12.
    fn mem(&mut self, reg: u8, base: u8, disp: i32) {
        self.raw(&[0x80 | (reg & 7) << 3 | (base & 7)]);
        if base & 7 == 4 {
            self.raw(&[0x24]);
        }
        self.d32(disp as u32);
    }

    /// eax = the operand's bits, with abs / neg applied.
    fn load(&mut self, s: Src, abs: bool, neg: bool) {
        match s {
            Src::R(n) => self.e.load32(RAX, RBX, R + 4 * n as i32),
            Src::K(v) => self.e.mov_ri(RAX, v),
            Src::C => self.e.mov_rr(RAX, R13),
        }
        if abs {
            self.e.alu_ri(Alu::And, RAX, 0x7fff_ffff);
        }
        if neg {
            self.e.alu_ri(Alu::Xor, RAX, 0x8000_0000);
        }
    }

    /// xmm`x` = the operand as a float.
    fn loadf(&mut self, x: u8, s: Src, abs: bool, neg: bool) {
        self.load(s, abs, neg);
        self.raw(&[0x66, 0x0f, 0x6e, 0xc0 | x << 3]); // movd xmmX, eax
    }

    /// Store eax to register `d` (RZ discards it).
    fn store(&mut self, d: u8) {
        if d as usize != RZ {
            self.e.store32(RBX, R + 4 * d as i32, RAX);
        }
    }

    /// Store xmm0 to register `d` (RZ discards it).
    fn storef(&mut self, d: u8) {
        if d as usize != RZ {
            self.e.sse_rm(0xf3, 0x11, 0, RBX, R + 4 * d as i32); // movss [rbx+..], xmm0
        }
    }

    /// Saturate xmm0 to [0, 1] as `sat` does: NaN and anything below 0
    /// become +0.0 (-0.0 stays), above 1 becomes 1.
    fn sat(&mut self) {
        self.raw(&[0x0f, 0x57, 0xc9]); // xorps xmm1, xmm1
        self.raw(&[0x0f, 0x2e, 0xc1]); // ucomiss xmm0, xmm1
        let keep = self.e.jcc_fwd(cc::AE); // >= 0 and ordered
        self.raw(&[0x0f, 0x57, 0xc0]); // xorps xmm0, xmm0
        self.e.bind(keep);
        self.e.mov_ri(RAX, 1.0f32.to_bits());
        self.raw(&[0x66, 0x0f, 0x6e, 0xc8]); // movd xmm1, eax
        self.raw(&[0x0f, 0x2e, 0xc1]); // ucomiss xmm0, xmm1
        let small = self.e.jcc_fwd(cc::BE);
        self.raw(&[0x0f, 0x28, 0xc1]); // movaps xmm0, xmm1
        self.e.bind(small);
    }

    fn opt_sat(&mut self, s: bool) {
        if s {
            self.sat();
        }
    }

    /// call [r12 + off]
    fn call_ctx(&mut self, off: usize) {
        self.raw(&[0x41, 0xff]);
        self.mem(2, R12, off as i32);
    }

    /// Return `v` from the generated function.
    fn ret_with(&mut self, v: u32) {
        self.e.mov_ri(RAX, v);
        self.raw(&[0xe9]);
        let p = self.e.pos();
        self.d32(0);
        self.to_exit.push(p);
    }

    /// jmp / jcc to instruction word `target`.
    fn jump(&mut self, cond: Option<u8>, target: usize) {
        match cond {
            None => self.raw(&[0xe9]),
            Some(c) => self.raw(&[0x0f, 0x80 | c]),
        }
        let p = self.e.pos();
        self.d32(0);
        self.fixups.push((p, target));
    }

    /// Push `target` on the SSY (0) or PBK (16) stack, as `Stack::push`.
    fn push(&mut self, base: usize, n_off: usize, target: usize) {
        self.e.load32(RAX, R12, n_off as i32);
        self.e.alu_ri(Alu::Cmp, RAX, 16);
        let full = self.e.jcc_fwd(cc::AE);
        // mov dword [r12 + stack + base*4 + rax*4], target
        self.raw(&[0x41, 0xc7, 0x84, 0x84]);
        self.d32((offset_of!(Ctx, stack) + base * 4) as u32);
        self.d32(target as u32);
        self.e.alu_ri(Alu::Add, RAX, 1);
        self.e.store32(R12, n_off as i32, RAX);
        self.e.bind(full);
    }

    /// Pop the SSY / PBK stack and jump there (one of `targets`); an empty
    /// stack ends the program, as in the interpreter.
    fn pop_jump(&mut self, base: usize, n_off: usize, targets: &[usize]) {
        self.e.load32(RAX, R12, n_off as i32);
        self.e.test_rr(RAX, RAX);
        let some = self.e.jcc_fwd(cc::NE);
        self.ret_with(1);
        self.e.bind(some);
        self.e.alu_ri(Alu::Sub, RAX, 1);
        self.e.store32(R12, n_off as i32, RAX);
        // mov eax, [r12 + stack + base*4 + rax*4]
        self.raw(&[0x41, 0x8b, 0x84, 0x84]);
        self.d32((offset_of!(Ctx, stack) + base * 4) as u32);
        for &t in targets {
            self.e.alu_ri(Alu::Cmp, RAX, t as u32);
            self.jump(Some(cc::E), t);
        }
        self.ret_with(1);
    }
}

/// Compile `prog` (SL_SHADER_JIT=0: never, use the interpreter).
pub fn compile(prog: &Program) -> Option<Code> {
    if std::env::var("SL_SHADER_JIT").is_ok_and(|v| v == "0") {
        return None;
    }
    let code = &prog.code;
    let target = |here: usize, i: u64| {
        let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
        ((here as i64 + 1) * 8 + off as i64) as usize / 8
    };
    let pushed = |op: Op| -> Vec<usize> {
        let mut v: Vec<usize> =
            (0..code.len()).filter(|&k| k % 4 != 0 && prog.kinds[k] == op).map(|k| target(k, code[k])).collect();
        v.sort();
        v.dedup();
        v
    };
    let (ssy_targets, pbk_targets) = (pushed(Op::SSY), pushed(Op::PBK));
    let mut a = Asm {
        e: Emitter::new(),
        at: vec![0; code.len() + 1],
        fixups: Vec::new(),
        to_exit: Vec::new(),
        rip: Vec::new(),
        fma: is_x86_feature_detected!("fma"),
    };
    // Prologue: keep the thread in rbx and the context in r12 (rsp is 16
    // byte aligned after the three pushes).
    a.e.push(RBX);
    a.e.push(R12);
    a.e.push(R13);
    a.e.mov_rr64(RBX, RDI);
    a.e.mov_rr64(R12, RSI);
    for here in 0..code.len() {
        a.at[here] = a.e.pos();
        if here % 4 == 0 {
            continue; // scheduling word
        }
        let (i, op) = (code[here], prog.kinds[here]);
        if op == Op::Other {
            // The interpreter reports it (once) and goes on.
            emit_exec(&mut a, here);
            continue;
        }
        let g = prog.guards[here];
        let skip = (g != ALWAYS).then(|| {
            // movzx eax, byte [rbx + P + idx]
            a.raw(&[0x0f, 0xb6]);
            a.mem(0, RBX, P + (g & 7) as i32);
            a.e.test_rr(RAX, RAX);
            a.e.jcc_fwd(if g & 8 != 0 { cc::NE } else { cc::E })
        });
        emit(&mut a, prog, here, i, op, &target, &ssy_targets, &pbk_targets);
        if let Some(l) = skip {
            a.e.bind(l);
        }
    }
    // Falling off the end: done.
    a.at[code.len()] = a.e.pos();
    a.ret_with(1);
    let exit = a.e.pos();
    a.e.pop(R13);
    a.e.pop(R12);
    a.e.pop(RBX);
    a.e.ret();
    for &p in &a.to_exit {
        a.e.code[p..p + 4].copy_from_slice(&((exit as i64 - (p as i64 + 4)) as i32).to_le_bytes());
    }
    // BRX's table: each instruction word's code offset (u32).
    while a.e.pos() % 4 != 0 {
        a.raw(&[0xcc]);
    }
    let table = a.e.pos();
    for k in 0..code.len() {
        let t = if k % 4 == 0 { k + 1 } else { k };
        let off = a.at[t.min(code.len())] as u32;
        a.d32(off);
    }
    for &(p, to_table) in &a.rip {
        let dest = if to_table { table } else { 0 };
        a.e.code[p..p + 4].copy_from_slice(&((dest as i64 - (p as i64 + 4)) as i32).to_le_bytes());
    }
    for &(p, t) in &a.fixups {
        // A target on a scheduling word runs from the next word; past the
        // end, the program is done.
        let t = if t < code.len() && t % 4 == 0 { t + 1 } else { t };
        let dest = a.at[t.min(code.len())];
        a.e.code[p..p + 4].copy_from_slice(&((dest as i64 - (p as i64 + 4)) as i32).to_le_bytes());
    }
    let mut mem = ExecMem::named(a.e.code.len().next_multiple_of(4096), "shader JIT")?;
    let ptr = mem.push(&a.e.code)?;
    // SAFETY: freshly generated code with this signature.
    let entry = unsafe { std::mem::transmute::<*const u8, unsafe extern "sysv64" fn(*mut Thread, *mut Ctx) -> u32>(ptr) };
    Some(Code { _mem: mem, entry })
}

/// Call the interpreter for instruction `here`.
fn emit_exec(a: &mut Asm, here: usize) {
    a.e.mov_rr64(RDI, RBX);
    a.e.mov_rr64(RSI, R12);
    a.e.mov_ri(RDX, here as u32);
    a.call_ctx(offset_of!(Ctx, exec));
}

#[allow(clippy::too_many_arguments)]
fn emit(a: &mut Asm, prog: &Program, here: usize, i: u64, op: Op, target: &dyn Fn(usize, u64) -> usize, ssy: &[usize], pbk: &[usize]) {
    let d = bits(i, 0, 8) as u8;
    let (ra, rb, rc) = (src(bits(i, 8, 8)), src(bits(i, 20, 8)), src(bits(i, 39, 8)));
    let bit = |n: u32| (i >> n) & 1 != 0;
    // A constant-buffer operand is fetched through the Io first (the
    // helper call would clobber the other operands) and kept in r13d.
    if matches!(
        op,
        Op::MOV_cbuf
            | Op::FADD_cbuf
            | Op::FMUL_cbuf
            | Op::FFMA_rc
            | Op::FFMA_cr
            | Op::FMNMX_cbuf
            | Op::FSETP_cbuf
            | Op::ISETP_cbuf
            | Op::IADD_cbuf
    ) {
        a.e.mov_rr64(RDI, R12);
        a.e.mov_ri(RSI, bits(i, 34, 5) as u32);
        a.e.mov_ri(RDX, bits(i, 20, 14) as u32 * 4);
        a.call_ctx(offset_of!(Ctx, cbuf));
        a.e.mov_rr(R13, RAX);
    }
    match op {
        Op::EXIT => a.ret_with(1),
        Op::KIL => {
            // mov byte [rbx + KILLED], 1
            a.raw(&[0xc6]);
            a.mem(0, RBX, KILLED);
            a.raw(&[1]);
            a.ret_with(1);
        }
        Op::NOP | Op::DEPBAR | Op::BAR | Op::MEMBAR => {}
        Op::BRA => {
            let t = target(here, i);
            if t <= here {
                // Backward: count against the step budget.
                a.raw(&[0x41, 0xff]); // dec dword [r12 + budget]
                a.mem(1, R12, offset_of!(Ctx, budget) as i32);
                let left = a.e.jcc_fwd(cc::NE);
                a.ret_with(0);
                a.e.bind(left);
            }
            a.jump(None, t);
        }
        Op::BRX => {
            // Indirect: next instruction + Ra + offset (bytes), as the
            // interpreter computes it; outside the program ends it.
            let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
            a.load(ra, false, false);
            a.e.movsxd_rr(RAX, RAX);
            a.e.alu_ri64(Alu::Add, RAX, ((here as i64 + 1) * 8 + off as i64) as i32);
            a.e.test_rr64(RAX, RAX);
            let neg = a.e.jcc_fwd(cc::S);
            a.e.shift_ri64(Shift::Shr, RAX, 3);
            a.e.alu_ri64(Alu::Cmp, RAX, prog.code.len() as i32);
            let inside = a.e.jcc_fwd(cc::B);
            a.e.bind(neg);
            a.ret_with(1);
            a.e.bind(inside);
            // Count it against the step budget (it may loop).
            a.raw(&[0x41, 0xff]);
            a.mem(1, R12, offset_of!(Ctx, budget) as i32);
            let left = a.e.jcc_fwd(cc::NE);
            a.ret_with(0);
            a.e.bind(left);
            a.raw(&[0x48, 0x8d, 0x0d]); // lea rcx, [rip + code start]
            let p = a.e.pos();
            a.d32(0);
            a.rip.push((p, false));
            a.raw(&[0x48, 0x8d, 0x15]); // lea rdx, [rip + table]
            let p = a.e.pos();
            a.d32(0);
            a.rip.push((p, true));
            a.raw(&[0x8b, 0x04, 0x82]); // mov eax, [rdx + rax*4]
            a.raw(&[0x48, 0x01, 0xc1]); // add rcx, rax
            a.raw(&[0xff, 0xe1]); // jmp rcx
        }
        Op::SSY => a.push(0, offset_of!(Ctx, ssy_n), target(here, i)),
        Op::PBK => a.push(16, offset_of!(Ctx, pbk_n), target(here, i)),
        Op::SYNC => a.pop_jump(0, offset_of!(Ctx, ssy_n), ssy),
        Op::BRK => a.pop_jump(16, offset_of!(Ctx, pbk_n), pbk),
        Op::MOV_reg | Op::MOV_imm | Op::MOV32I | Op::MOV_cbuf => {
            let s = match op {
                Op::MOV_reg => rb,
                Op::MOV_cbuf => Src::C,
                Op::MOV_imm => Src::K(imm20(i)),
                _ => Src::K(imm32(i)),
            };
            if d as usize != RZ {
                a.load(s, false, false);
                a.e.store32(RBX, R + 4 * d as i32, RAX);
            }
        }
        Op::FADD_reg | Op::FADD_cbuf | Op::FADD_imm | Op::FADD32I => {
            let (b, abs_a, neg_a, abs_b, neg_b, sat) = match op {
                Op::FADD32I => (Src::K(imm32(i)), bit(54), bit(56), bit(57), bit(53), false),
                Op::FADD_reg => (rb, bit(46), bit(48), bit(49), bit(45), bit(50)),
                Op::FADD_cbuf => (Src::C, bit(46), bit(48), bit(49), bit(45), bit(50)),
                _ => (Src::K(fimm20(i)), bit(46), bit(48), bit(49), bit(45), bit(50)),
            };
            a.loadf(0, ra, abs_a, neg_a);
            a.loadf(1, b, abs_b, neg_b);
            a.raw(&[0xf3, 0x0f, 0x58, 0xc1]); // addss xmm0, xmm1
            a.opt_sat(sat);
            a.storef(d);
        }
        Op::FMUL_reg | Op::FMUL_cbuf | Op::FMUL_imm | Op::FMUL32I => {
            let (b, neg_b, sat, scale) = match op {
                Op::FMUL32I => (Src::K(imm32(i)), false, bit(55), 0),
                Op::FMUL_reg => (rb, bit(48), bit(50), bits(i, 41, 3)),
                Op::FMUL_cbuf => (Src::C, bit(48), bit(50), bits(i, 41, 3)),
                _ => (Src::K(fimm20(i)), bit(48), bit(50), bits(i, 41, 3)),
            };
            a.loadf(0, ra, false, false);
            a.loadf(1, b, false, neg_b);
            a.raw(&[0xf3, 0x0f, 0x59, 0xc1]); // mulss xmm0, xmm1
            let k: f32 = match scale {
                1 => 0.5,
                2 => 0.25,
                3 => 0.125,
                4 => 8.0,
                5 => 4.0,
                6 => 2.0,
                _ => 1.0,
            };
            if k != 1.0 {
                a.loadf(1, Src::K(k.to_bits()), false, false);
                a.raw(&[0xf3, 0x0f, 0x59, 0xc1]);
            }
            a.opt_sat(sat);
            a.storef(d);
        }
        Op::FFMA_reg | Op::FFMA_rc | Op::FFMA_cr | Op::FFMA_imm | Op::FFMA32I => {
            let (b, c, neg_a, neg_b, neg_c, sat) = match op {
                Op::FFMA32I => (Src::K(imm32(i)), src(d as u64), bit(56), false, bit(57), bit(55)),
                Op::FFMA_reg => (rb, rc, false, bit(48), bit(49), bit(50)),
                Op::FFMA_rc => (rc, Src::C, false, bit(48), bit(49), bit(50)),
                Op::FFMA_cr => (Src::C, rc, false, bit(48), bit(49), bit(50)),
                _ => (Src::K(fimm20(i)), rc, false, bit(48), bit(49), bit(50)),
            };
            a.loadf(0, ra, false, neg_a);
            a.loadf(1, b, false, neg_b);
            a.loadf(2, c, false, neg_c);
            if a.fma {
                a.raw(&[0xc4, 0xe2, 0x71, 0xa9, 0xc2]); // vfmadd213ss xmm0, xmm1, xmm2
            } else {
                a.e.call_abs(fma_helper as *const () as usize as u64);
            }
            a.opt_sat(sat);
            a.storef(d);
        }
        Op::MUFU => {
            let func = bits(i, 20, 4) as u32;
            a.loadf(0, ra, bit(46), bit(48));
            match func {
                4 | 5 => {
                    if func == 5 {
                        a.raw(&[0xf3, 0x0f, 0x51, 0xc0]); // sqrtss xmm0, xmm0
                    }
                    a.loadf(1, Src::K(1.0f32.to_bits()), false, false);
                    a.raw(&[0xf3, 0x0f, 0x5e, 0xc8]); // divss xmm1, xmm0
                    a.raw(&[0x0f, 0x28, 0xc1]); // movaps xmm0, xmm1
                }
                8 => a.raw(&[0xf3, 0x0f, 0x51, 0xc0]),
                _ => {
                    a.e.mov_ri(RDI, func);
                    a.e.call_abs(mufu_helper as *const () as usize as u64);
                }
            }
            a.opt_sat(bit(50));
            a.storef(d);
        }
        Op::IPA => {
            a.e.mov_rr64(RDI, R12);
            a.e.mov_ri(RSI, bits(i, 30, 8) as u32 * 4);
            a.call_ctx(offset_of!(Ctx, ipa));
            if bits(i, 54, 2) == 1 {
                a.loadf(1, rb, false, false);
                a.raw(&[0xf3, 0x0f, 0x59, 0xc1]); // mulss xmm0, xmm1
            }
            a.opt_sat(bit(51));
            a.storef(d);
        }
        Op::FMNMX_reg | Op::FMNMX_cbuf | Op::FMNMX_imm => {
            let b = match op {
                Op::FMNMX_reg => rb,
                Op::FMNMX_cbuf => Src::C,
                _ => Src::K(fimm20(i)),
            };
            a.loadf(0, ra, bit(46), bit(48));
            a.loadf(1, b, bit(49), bit(45));
            // edi = the min/max predicate
            a.raw(&[0x0f, 0xb6]);
            a.mem(RDI, RBX, P + bits(i, 39, 3) as i32);
            if bit(42) {
                a.e.alu_ri(Alu::Xor, RDI, 1);
            }
            a.e.call_abs(minmax_helper as *const () as usize as u64);
            a.storef(d);
        }
        Op::FSETP_reg | Op::FSETP_cbuf | Op::FSETP_imm => {
            let b = match op {
                Op::FSETP_reg => rb,
                Op::FSETP_cbuf => Src::C,
                _ => Src::K(fimm20(i)),
            };
            a.loadf(0, ra, bit(7), bit(43));
            a.loadf(1, b, bit(44), bit(6));
            let packed = bits(i, 48, 4) as u32
                | (bits(i, 39, 4) as u32) << 4
                | (bits(i, 45, 2) as u32) << 8
                | (bits(i, 3, 3) as u32) << 10
                | (bits(i, 0, 3) as u32) << 13;
            a.e.mov_rr64(RDI, RBX);
            a.e.mov_ri(RSI, packed);
            a.e.call_abs(fsetp_helper as *const () as usize as u64);
        }
        Op::ISETP_reg | Op::ISETP_cbuf | Op::ISETP_imm => {
            let b = match op {
                Op::ISETP_reg => rb,
                Op::ISETP_cbuf => Src::C,
                _ => Src::K(imm20(i)),
            };
            let packed = bits(i, 49, 3) as u32
                | (bits(i, 39, 4) as u32) << 4
                | (bits(i, 45, 2) as u32) << 8
                | (bits(i, 3, 3) as u32) << 10
                | (bits(i, 0, 3) as u32) << 13
                | (bit(48) as u32) << 16;
            a.load(b, false, false);
            a.e.mov_rr(RDX, RAX);
            a.load(ra, false, false);
            a.e.mov_rr(RSI, RAX);
            a.e.mov_ri(RCX, packed);
            a.e.mov_rr64(RDI, RBX);
            a.e.call_abs(isetp_helper as *const () as usize as u64);
        }
        Op::IADD32I => {
            a.load(ra, false, false);
            if bit(56) {
                a.e.neg(RAX, false);
            }
            a.e.alu_ri(Alu::Add, RAX, imm32(i));
            a.store(d);
        }
        Op::IADD_reg | Op::IADD_cbuf | Op::IADD_imm => {
            let b = match op {
                Op::IADD_reg => rb,
                Op::IADD_cbuf => Src::C,
                _ => Src::K(imm20(i)),
            };
            a.load(b, false, false);
            if bit(48) {
                a.e.neg(RAX, false);
            }
            a.e.mov_rr(RCX, RAX);
            a.load(ra, false, false);
            if bit(49) {
                a.e.neg(RAX, false);
            }
            a.e.alu_rr(Alu::Add, RAX, RCX);
            a.store(d);
        }
        Op::LOP32I => {
            a.load(ra, false, false);
            if bit(55) {
                a.e.not(RAX);
            }
            let b = if bit(56) { !imm32(i) } else { imm32(i) };
            match bits(i, 53, 2) {
                0 => a.e.alu_ri(Alu::And, RAX, b),
                1 => a.e.alu_ri(Alu::Or, RAX, b),
                2 => a.e.alu_ri(Alu::Xor, RAX, b),
                _ => a.e.mov_ri(RAX, b),
            }
            a.store(d);
        }
        Op::SHR_imm => {
            let b = imm20(i).min(31) as u8;
            a.load(ra, false, false);
            a.e.shift_ri(if bit(48) { Shift::Sar } else { Shift::Shr }, RAX, b);
            a.store(d);
        }
        Op::SHL_imm => {
            // Shifts of 32 and more give 0.
            match imm20(i) {
                b @ 0..=31 => {
                    a.load(ra, false, false);
                    a.e.shift_ri(Shift::Shl, RAX, b as u8);
                }
                _ => a.e.mov_ri(RAX, 0),
            }
            a.store(d);
        }
        // Min or max by the predicate: compiled when that is PT (fixed).
        Op::IMNMX_imm if bits(i, 39, 3) == 7 => {
            let min = !bit(42);
            a.e.mov_ri(RCX, imm20(i));
            a.load(ra, false, false);
            a.e.alu_rr(Alu::Cmp, RAX, RCX);
            // Take b when a is past it in the chosen direction.
            let c = match (min, bit(48)) {
                (true, true) => cc::G,
                (true, false) => cc::A,
                (false, true) => cc::L,
                (false, false) => cc::B,
            };
            a.e.cmov64(c, RAX, RCX);
            a.store(d);
        }
        // 32-bit loads, unsegmented: the address goes to the cbuf helper.
        Op::LDC if bits(i, 44, 2) != 2 && !matches!(bits(i, 48, 3), 0..=3 | 5) => {
            a.load(ra, false, false);
            a.e.alu_ri(Alu::Add, RAX, (bits(i, 20, 16) as u16 as i16) as i32 as u32);
            a.e.alu_ri(Alu::And, RAX, !3);
            a.e.mov_rr(RDX, RAX);
            a.e.mov_rr64(RDI, R12);
            a.e.mov_ri(RSI, bits(i, 36, 5) as u32);
            a.call_ctx(offset_of!(Ctx, cbuf));
            a.store(d);
        }
        _ => emit_exec(a, here),
    }
}
