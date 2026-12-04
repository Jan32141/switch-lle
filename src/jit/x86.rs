//! A minimal x86-64 machine code emitter: just the instruction forms the
//! ARM translator needs. Registers are numbered like the hardware encoding
//! (0 = rax/eax ... 15 = r15).

pub const RAX: u8 = 0;
pub const RCX: u8 = 1;
pub const RDX: u8 = 2;
pub const RBX: u8 = 3;
pub const RSP: u8 = 4;
pub const RBP: u8 = 5;
pub const RSI: u8 = 6;
pub const RDI: u8 = 7;
pub const R8: u8 = 8;
pub const R9: u8 = 9;
pub const R10: u8 = 10;
pub const R11: u8 = 11;
pub const R12: u8 = 12;
pub const R13: u8 = 13;
pub const R14: u8 = 14;
pub const R15: u8 = 15;

/// x86 condition codes (low nibble of Jcc / SETcc opcodes).
pub mod cc {
    pub const O: u8 = 0x0;
    pub const NO: u8 = 0x1;
    pub const B: u8 = 0x2; // CF = 1
    pub const AE: u8 = 0x3; // CF = 0
    pub const E: u8 = 0x4;
    pub const NE: u8 = 0x5;
    pub const BE: u8 = 0x6;
    pub const A: u8 = 0x7;
    pub const S: u8 = 0x8;
    pub const P: u8 = 0xa; // PF = 1 (unordered after ucomis*)
    pub const NP: u8 = 0xb;
    pub const NS: u8 = 0x9;
    pub const L: u8 = 0xc;
    pub const GE: u8 = 0xd;
    pub const LE: u8 = 0xe;
    pub const G: u8 = 0xf;
}

/// Two-operand ALU operations (the /digit of opcode 0x81 and the base of
/// the register forms).
#[derive(Clone, Copy)]
pub enum Alu {
    Add = 0,
    Or = 1,
    Adc = 2,
    Sbb = 3,
    And = 4,
    Sub = 5,
    Xor = 6,
    Cmp = 7,
}

#[derive(Clone, Copy)]
pub enum Shift {
    Rol = 0,
    Ror = 1,
    Rcl = 2,
    Rcr = 3,
    Shl = 4,
    Shr = 5,
    Sar = 7,
}

/// A forward jump whose 32-bit displacement is patched later.
#[derive(Clone, Copy)]
pub struct Label(usize);

impl Label {
    /// A label no jump refers to (binding it does nothing).
    pub const NONE: Label = Label(usize::MAX);

    pub fn is_none(&self) -> bool {
        self.0 == usize::MAX
    }
}

pub struct Emitter {
    pub code: Vec<u8>,
}

impl Emitter {
    pub fn new() -> Emitter {
        Emitter { code: Vec::with_capacity(4096) }
    }

    #[inline]
    fn b(&mut self, v: u8) {
        self.code.push(v);
    }

    fn d32(&mut self, v: u32) {
        self.code.extend_from_slice(&v.to_le_bytes());
    }

    /// REX prefix if needed. `force` emits it even when all bits are zero
    /// (needed to address sil/dil/r8b.. as byte registers).
    fn rex(&mut self, w: bool, r: u8, x: u8, b: u8, force: bool) {
        let v = 0x40 | ((w as u8) << 3) | (((r >> 3) & 1) << 2) | (((x >> 3) & 1) << 1) | ((b >> 3) & 1);
        if v != 0x40 || force {
            self.b(v);
        }
    }

    fn modrm(&mut self, md: u8, reg: u8, rm: u8) {
        self.b((md << 6) | ((reg & 7) << 3) | (rm & 7));
    }

    /// ModRM for [base + disp32] (base must not be rsp/r12).
    fn mem(&mut self, reg: u8, base: u8, disp: i32) {
        self.modrm(2, reg, base);
        if base & 7 == 4 {
            // rsp/r12 as base needs a SIB byte (no index).
            self.b(0x24);
        }
        self.d32(disp as u32);
    }

    // --- moves ---------------------------------------------------------------

    /// mov r32, [base + disp]
    pub fn load32(&mut self, dst: u8, base: u8, disp: i32) {
        self.rex(false, dst, 0, base, false);
        self.b(0x8b);
        self.mem(dst, base, disp);
    }

    /// mov [base + disp], r32
    pub fn store32(&mut self, base: u8, disp: i32, src: u8) {
        self.rex(false, src, 0, base, false);
        self.b(0x89);
        self.mem(src, base, disp);
    }

    /// mov dword [base + disp], imm32
    pub fn store32_imm(&mut self, base: u8, disp: i32, imm: u32) {
        self.rex(false, 0, 0, base, false);
        self.b(0xc7);
        self.mem(0, base, disp);
        self.d32(imm);
    }

    /// add qword [base + disp], imm32 (sign-extended)
    pub fn add64_mem_imm(&mut self, base: u8, disp: i32, imm: i32) {
        self.rex(true, 0, 0, base, false);
        self.b(0x81);
        self.mem(0, base, disp);
        self.d32(imm as u32);
    }

    /// mov r64, [base + disp]
    pub fn load64(&mut self, dst: u8, base: u8, disp: i32) {
        self.rex(true, dst, 0, base, false);
        self.b(0x8b);
        self.mem(dst, base, disp);
    }

    /// mov r32, imm32
    pub fn mov_ri(&mut self, dst: u8, imm: u32) {
        self.rex(false, 0, 0, dst, false);
        self.b(0xb8 + (dst & 7));
        self.d32(imm);
    }

    /// mov r64, imm64
    pub fn mov_ri64(&mut self, dst: u8, imm: u64) {
        self.rex(true, 0, 0, dst, false);
        self.b(0xb8 + (dst & 7));
        self.code.extend_from_slice(&imm.to_le_bytes());
    }

    /// mov r32, r32
    pub fn mov_rr(&mut self, dst: u8, src: u8) {
        self.rex(false, src, 0, dst, false);
        self.b(0x89);
        self.modrm(3, src, dst);
    }

    /// mov r64, r64
    pub fn mov_rr64(&mut self, dst: u8, src: u8) {
        self.rex(true, src, 0, dst, false);
        self.b(0x89);
        self.modrm(3, src, dst);
    }

    /// movzx r32, r8
    pub fn movzx_r8(&mut self, dst: u8, src: u8) {
        self.rex(false, dst, 0, src, src >= 4);
        self.b(0x0f);
        self.b(0xb6);
        self.modrm(3, dst, src);
    }

    /// ModRM + SIB for [base + index * 2^scale] (base must not be rbp/r13).
    fn sib(&mut self, reg: u8, base: u8, index: u8, scale: u8) {
        debug_assert!(base & 7 != 5, "rbp/r13 base needs a displacement");
        self.modrm(0, reg, 4);
        self.b((scale << 6) | ((index & 7) << 3) | (base & 7));
    }

    /// Load from [base + index] into a 32-bit register: `size` bytes,
    /// zero- or sign-extended.
    pub fn load_idx(&mut self, dst: u8, base: u8, index: u8, size: u8, signed: bool) {
        self.rex(false, dst, index, base, false);
        match (size, signed) {
            (4, _) => self.b(0x8b),
            (2, false) => self.code.extend_from_slice(&[0x0f, 0xb7]),
            (2, true) => self.code.extend_from_slice(&[0x0f, 0xbf]),
            (_, false) => self.code.extend_from_slice(&[0x0f, 0xb6]),
            (_, true) => self.code.extend_from_slice(&[0x0f, 0xbe]),
        }
        self.sib(dst, base, index, 0);
    }

    /// Store the low `size` bytes of `src` to [base + index].
    pub fn store_idx(&mut self, base: u8, index: u8, src: u8, size: u8) {
        if size == 2 {
            self.b(0x66);
        }
        self.rex(false, src, index, base, size == 1 && src >= 4);
        self.b(if size == 1 { 0x88 } else { 0x89 });
        self.sib(src, base, index, 0);
    }

    /// mov r64, [base + index * 8]
    pub fn load64_idx8(&mut self, dst: u8, base: u8, index: u8) {
        self.rex(true, dst, index, base, false);
        self.b(0x8b);
        self.sib(dst, base, index, 3);
    }

    // --- arithmetic ------------------------------------------------------------

    /// op r32, r32
    pub fn alu_rr(&mut self, op: Alu, dst: u8, src: u8) {
        self.rex(false, src, 0, dst, false);
        self.b(((op as u8) << 3) | 1);
        self.modrm(3, src, dst);
    }

    /// op r64, r64
    pub fn alu_rr64(&mut self, op: Alu, dst: u8, src: u8) {
        self.rex(true, src, 0, dst, false);
        self.b(((op as u8) << 3) | 1);
        self.modrm(3, src, dst);
    }

    /// op r32, imm32
    pub fn alu_ri(&mut self, op: Alu, dst: u8, imm: u32) {
        self.rex(false, 0, 0, dst, false);
        self.b(0x81);
        self.modrm(3, op as u8, dst);
        self.d32(imm);
    }

    /// shift r32 by an immediate count (1..31)
    pub fn shift_ri(&mut self, op: Shift, dst: u8, n: u8) {
        self.rex(false, 0, 0, dst, false);
        if n == 1 {
            self.b(0xd1);
            self.modrm(3, op as u8, dst);
        } else {
            self.b(0xc1);
            self.modrm(3, op as u8, dst);
            self.b(n);
        }
    }

    /// shift r64 by an immediate count
    pub fn shift_ri64(&mut self, op: Shift, dst: u8, n: u8) {
        self.rex(true, 0, 0, dst, false);
        self.b(0xc1);
        self.modrm(3, op as u8, dst);
        self.b(n);
    }

    /// shift r32 by cl
    pub fn shift_rcl(&mut self, op: Shift, dst: u8) {
        self.rex(false, 0, 0, dst, false);
        self.b(0xd3);
        self.modrm(3, op as u8, dst);
    }

    pub fn not(&mut self, dst: u8) {
        self.rex(false, 0, 0, dst, false);
        self.b(0xf7);
        self.modrm(3, 2, dst);
    }

    /// imul r32, r32
    pub fn imul_rr(&mut self, dst: u8, src: u8) {
        self.rex(false, dst, 0, src, false);
        self.b(0x0f);
        self.b(0xaf);
        self.modrm(3, dst, src);
    }

    /// test r32, r32
    pub fn test_rr(&mut self, a: u8, b: u8) {
        self.rex(false, b, 0, a, false);
        self.b(0x85);
        self.modrm(3, b, a);
    }

    /// test r32, imm32
    pub fn test_ri(&mut self, a: u8, imm: u32) {
        self.rex(false, 0, 0, a, false);
        self.b(0xf7);
        self.modrm(3, 0, a);
        self.d32(imm);
    }

    /// bt r32, imm8 (CF = bit)
    pub fn bt_ri(&mut self, a: u8, bit: u8) {
        self.rex(false, 0, 0, a, false);
        self.b(0x0f);
        self.b(0xba);
        self.modrm(3, 4, a);
        self.b(bit);
    }

    /// bt r64, r64 (CF = bit `bit & 63` of `a`)
    pub fn bt_rr64(&mut self, a: u8, bit: u8) {
        self.rex(true, bit, 0, a, false);
        self.code.extend_from_slice(&[0x0f, 0xa3]);
        self.modrm(3, bit, a);
    }

    /// test r64, r64
    pub fn test_rr64(&mut self, a: u8, b: u8) {
        self.rex(true, b, 0, a, false);
        self.b(0x85);
        self.modrm(3, b, a);
    }

    pub fn cmc(&mut self) {
        self.b(0xf5);
    }

    /// setcc r8
    pub fn setcc(&mut self, c: u8, dst: u8) {
        self.rex(false, 0, 0, dst, dst >= 4);
        self.b(0x0f);
        self.b(0x90 | c);
        self.modrm(3, 0, dst);
    }

    pub fn pushfq(&mut self) {
        self.b(0x9c);
    }

    pub fn popfq(&mut self) {
        self.b(0x9d);
    }

    pub fn push(&mut self, r: u8) {
        self.rex(false, 0, 0, r, false);
        self.b(0x50 + (r & 7));
    }

    pub fn pop(&mut self, r: u8) {
        self.rex(false, 0, 0, r, false);
        self.b(0x58 + (r & 7));
    }

    /// sub rsp, imm8 / add rsp, imm8
    pub fn sub_rsp(&mut self, n: u8) {
        self.code.extend_from_slice(&[0x48, 0x83, 0xec, n]);
    }

    pub fn add_rsp(&mut self, n: u8) {
        self.code.extend_from_slice(&[0x48, 0x83, 0xc4, n]);
    }

    pub fn ret(&mut self) {
        self.b(0xc3);
    }

    /// call an absolute address (clobbers rax)
    pub fn call_abs(&mut self, addr: u64) {
        self.mov_ri64(RAX, addr);
        self.code.extend_from_slice(&[0xff, 0xd0]);
    }

    /// jmp r64
    pub fn jmp_reg(&mut self, r: u8) {
        self.rex(false, 0, 0, r, false);
        self.b(0xff);
        self.modrm(3, 4, r);
    }

    // --- SSE (128-bit vector registers xmm0..xmm7) --------------------------

    /// prefix [REX] 0F op /r with a memory operand [base + disp].
    pub fn sse_rm(&mut self, prefix: u8, op: u8, xmm: u8, base: u8, disp: i32) {
        self.b(prefix);
        self.rex(false, xmm, 0, base, false);
        self.b(0x0f);
        self.b(op);
        self.mem(xmm, base, disp);
    }

    /// prefix 0F op /r between two xmm registers.
    pub fn sse_rr(&mut self, prefix: u8, op: u8, dst: u8, src: u8) {
        self.b(prefix);
        self.rex(false, dst, 0, src, false);
        self.b(0x0f);
        self.b(op);
        self.modrm(3, dst, src);
    }

    /// 66 [REX] 0F 38 op /r between two xmm registers (AES-NI: aesenc DC,
    /// aesenclast DD, aesdec DE, aesdeclast DF, aesimc DB).
    pub fn sse38_rr(&mut self, op: u8, dst: u8, src: u8) {
        self.b(0x66);
        self.rex(false, dst, 0, src, false);
        self.b(0x0f);
        self.b(0x38);
        self.b(op);
        self.modrm(3, dst, src);
    }

    /// VEX.LIG.66.0F38 op /r with three xmm registers (0..=7): the FMA3
    /// "231" forms, dst = ±(a * b) ± dst (vfmadd231 B9, vfmsub231 BB,
    /// vfnmadd231 BD, vfnmsub231 BF; `w64` = sd, else ss).
    pub fn vfma231(&mut self, op: u8, w64: bool, dst: u8, a: u8, b: u8) {
        debug_assert!(dst < 8 && a < 8 && b < 8);
        self.b(0xc4);
        self.b(0xe2); // R X B inverted (all low registers), map 0F38
        self.b(((w64 as u8) << 7) | ((!a & 0xf) << 3) | 0x01); // W, vvvv = a, L0, pp = 66
        self.b(op);
        self.modrm(3, dst, b);
    }

    /// shrd dst, src, n: dst = (src:dst) >> n.
    pub fn shrd_ri(&mut self, dst: u8, src: u8, n: u8, w64: bool) {
        self.rex(w64, src, 0, dst, false);
        self.b(0x0f);
        self.b(0xac);
        self.modrm(3, src, dst);
        self.b(n);
    }

    /// imul r64, r64
    pub fn imul_rr64(&mut self, dst: u8, src: u8) {
        self.rex(true, dst, 0, src, false);
        self.b(0x0f);
        self.b(0xaf);
        self.modrm(3, dst, src);
    }

    /// NP 0F 38 op /r between xmm registers (SHA: sha256rnds2 CB with
    /// xmm0 implicit, sha256msg1 CC, sha256msg2 CD).
    pub fn sha_rr(&mut self, op: u8, dst: u8, src: u8) {
        self.rex(false, dst, 0, src, false);
        self.b(0x0f);
        self.b(0x38);
        self.b(op);
        self.modrm(3, dst, src);
    }

    /// pshufd xmm, xmm, imm8
    pub fn pshufd(&mut self, dst: u8, src: u8, imm: u8) {
        self.sse_rr(0x66, 0x70, dst, src);
        self.b(imm);
    }

    /// palignr xmm, xmm, imm8 (dst:src >> imm bytes)
    pub fn palignr(&mut self, dst: u8, src: u8, imm: u8) {
        self.b(0x66);
        self.rex(false, dst, 0, src, false);
        self.b(0x0f);
        self.b(0x3a);
        self.b(0x0f);
        self.modrm(3, dst, src);
        self.b(imm);
    }

    /// bswap r32 / r64
    pub fn bswap(&mut self, r: u8, w64: bool) {
        self.rex(w64, 0, 0, r, false);
        self.b(0x0f);
        self.b(0xc8 + (r & 7));
    }

    /// lzcnt r, r (32 or 64 bit)
    pub fn lzcnt(&mut self, dst: u8, src: u8, w64: bool) {
        self.b(0xf3);
        self.rex(w64, dst, 0, src, false);
        self.b(0x0f);
        self.b(0xbd);
        self.modrm(3, dst, src);
    }

    /// One-operand 64-bit multiply of rax by `src` into rdx:rax (signed
    /// for imul).
    pub fn mul_wide(&mut self, src: u8, signed: bool) {
        self.rex(true, 0, 0, src, false);
        self.b(0xf7);
        self.modrm(3, if signed { 5 } else { 4 }, src);
    }

    /// psrlw / psrld / psrlq xmm, imm8 (`op` 71 / 72 / 73)
    pub fn psrl_ri(&mut self, op: u8, xmm: u8, imm: u8) {
        self.sse_rr(0x66, op, 2, xmm);
        self.b(imm);
    }

    /// movq xmm, r64 (upper half zeroed)
    pub fn movq_xr(&mut self, xmm: u8, src: u8) {
        self.b(0x66);
        self.rex(true, xmm, 0, src, false);
        self.b(0x0f);
        self.b(0x6e);
        self.modrm(3, xmm, src);
    }

    /// movq xmm, xmm (upper half zeroed)
    pub fn movq_rr(&mut self, dst: u8, src: u8) {
        self.sse_rr(0xf3, 0x7e, dst, src);
    }

    /// movdqu xmm, [base + disp]
    pub fn movdqu_load(&mut self, xmm: u8, base: u8, disp: i32) {
        self.sse_rm(0xf3, 0x6f, xmm, base, disp);
    }

    /// movdqu [base + disp], xmm
    pub fn movdqu_store(&mut self, base: u8, disp: i32, xmm: u8) {
        self.sse_rm(0xf3, 0x7f, xmm, base, disp);
    }

    /// movd xmm, [base + disp] (the other 96 bits zeroed)
    pub fn movd_load(&mut self, xmm: u8, base: u8, disp: i32) {
        self.sse_rm(0x66, 0x6e, xmm, base, disp);
    }

    /// movq xmm, [base + disp] (upper half zeroed)
    pub fn movq_load(&mut self, xmm: u8, base: u8, disp: i32) {
        self.sse_rm(0xf3, 0x7e, xmm, base, disp);
    }

    /// movq [base + disp], xmm
    pub fn movq_store(&mut self, base: u8, disp: i32, xmm: u8) {
        self.sse_rm(0x66, 0xd6, xmm, base, disp);
    }

    /// Packed integer op (66 0F op): pand DB, pandn DF, por EB, pxor EF,
    /// padd b/w/d/q FC/FD/FE/D4, psub b/w/d/q F8/F9/FA/FB, pcmpeq b/w/d 74-76.
    pub fn pop_rr(&mut self, op: u8, dst: u8, src: u8) {
        self.sse_rr(0x66, op, dst, src);
    }

    // --- 64-bit forms (A64 translator) ----------------------------------------

    /// mov [base + disp], r64
    pub fn store64(&mut self, base: u8, disp: i32, src: u8) {
        self.rex(true, src, 0, base, false);
        self.b(0x89);
        self.mem(src, base, disp);
    }

    /// mov byte [base + disp], r8
    pub fn store8(&mut self, base: u8, disp: i32, src: u8) {
        self.rex(false, src, 0, base, src >= 4);
        self.b(0x88);
        self.mem(src, base, disp);
    }

    /// movzx r32, byte [base + disp]
    pub fn load8(&mut self, dst: u8, base: u8, disp: i32) {
        self.rex(false, dst, 0, base, false);
        self.code.extend_from_slice(&[0x0f, 0xb6]);
        self.mem(dst, base, disp);
    }

    /// op r64, imm32 (sign-extended)
    pub fn alu_ri64(&mut self, op: Alu, dst: u8, imm: i32) {
        self.rex(true, 0, 0, dst, false);
        self.b(0x81);
        self.modrm(3, op as u8, dst);
        self.d32(imm as u32);
    }

    /// shift r64 by cl
    pub fn shift_rcl64(&mut self, op: Shift, dst: u8) {
        self.rex(true, 0, 0, dst, false);
        self.b(0xd3);
        self.modrm(3, op as u8, dst);
    }

    /// not r64
    pub fn not64(&mut self, dst: u8) {
        self.rex(true, 0, 0, dst, false);
        self.b(0xf7);
        self.modrm(3, 2, dst);
    }

    /// neg r64 / r32
    pub fn neg(&mut self, dst: u8, w64: bool) {
        self.rex(w64, 0, 0, dst, false);
        self.b(0xf7);
        self.modrm(3, 3, dst);
    }

    /// cmovcc r64, r64
    pub fn cmov64(&mut self, c: u8, dst: u8, src: u8) {
        self.rex(true, dst, 0, src, false);
        self.b(0x0f);
        self.b(0x40 | c);
        self.modrm(3, dst, src);
    }

    /// bt r64, imm8 (CF = bit)
    pub fn bt_ri64(&mut self, a: u8, bit: u8) {
        self.rex(true, 0, 0, a, false);
        self.b(0x0f);
        self.b(0xba);
        self.modrm(3, 4, a);
        self.b(bit);
    }

    /// Load `size` bytes from [base + disp] into `dst`: zero-extended, or
    /// sign-extended to 32 (`sx == 32`) or 64 bits (`sx == 64`).
    pub fn load_sized(&mut self, dst: u8, base: u8, disp: i32, size: u8, sx: u8) {
        let w = sx == 64 || (size == 8);
        self.rex(w, dst, 0, base, false);
        match (size, sx) {
            (1, 0) => self.code.extend_from_slice(&[0x0f, 0xb6]),
            (1, _) => self.code.extend_from_slice(&[0x0f, 0xbe]),
            (2, 0) => self.code.extend_from_slice(&[0x0f, 0xb7]),
            (2, _) => self.code.extend_from_slice(&[0x0f, 0xbf]),
            (4, 64) => self.b(0x63),
            _ => self.b(0x8b),
        }
        self.mem(dst, base, disp);
    }

    /// Store the low `size` bytes of `src` to [base + disp].
    pub fn store_sized(&mut self, base: u8, disp: i32, src: u8, size: u8) {
        if size == 2 {
            self.b(0x66);
        }
        self.rex(size == 8, src, 0, base, size == 1 && src >= 4);
        self.b(if size == 1 { 0x88 } else { 0x89 });
        self.mem(src, base, disp);
    }

    /// movsxd r64, r32
    pub fn movsxd_rr(&mut self, dst: u8, src: u8) {
        self.rex(true, dst, 0, src, false);
        self.b(0x63);
        self.modrm(3, dst, src);
    }

    /// cmp r64, [base + disp]
    /// lea r64, [base + index] (base not rbp / r13)
    pub fn lea_rr64(&mut self, dst: u8, base: u8, index: u8) {
        self.rex(true, dst, index, base, false);
        self.b(0x8d);
        self.sib(dst, base, index, 0);
    }

    pub fn cmp_rm64(&mut self, r: u8, base: u8, disp: i32) {
        self.rex(true, r, 0, base, false);
        self.b(0x3b);
        self.mem(r, base, disp);
    }

    /// cmp qword [base + disp], imm32 (sign-extended)
    pub fn cmp_m64_imm(&mut self, base: u8, disp: i32, imm: i32) {
        self.rex(true, 0, 0, base, false);
        self.b(0x81);
        self.mem(7, base, disp);
        self.d32(imm as u32);
    }

    /// Width-selected helpers: 64-bit when `w64`, else 32-bit.
    pub fn alu_rr_w(&mut self, op: Alu, dst: u8, src: u8, w64: bool) {
        if w64 {
            self.alu_rr64(op, dst, src)
        } else {
            self.alu_rr(op, dst, src)
        }
    }

    pub fn shift_ri_w(&mut self, op: Shift, dst: u8, n: u8, w64: bool) {
        if w64 {
            self.shift_ri64(op, dst, n)
        } else {
            self.shift_ri(op, dst, n)
        }
    }

    pub fn mov_rr_w(&mut self, dst: u8, src: u8, w64: bool) {
        if w64 {
            self.mov_rr64(dst, src)
        } else {
            self.mov_rr(dst, src)
        }
    }

    // --- control flow ---------------------------------------------------------

    pub fn jmp_fwd(&mut self) -> Label {
        self.b(0xe9);
        let l = Label(self.code.len());
        self.d32(0);
        l
    }

    pub fn jcc_fwd(&mut self, c: u8) -> Label {
        self.b(0x0f);
        self.b(0x80 | c);
        let l = Label(self.code.len());
        self.d32(0);
        l
    }

    /// Point a forward jump at the current position.
    pub fn bind(&mut self, l: Label) {
        if l.is_none() {
            return;
        }
        let rel = (self.code.len() - (l.0 + 4)) as u32;
        self.code[l.0..l.0 + 4].copy_from_slice(&rel.to_le_bytes());
    }

    /// Point a forward jump at a known earlier/later position.
    pub fn bind_to(&mut self, l: Label, target: usize) {
        if l.is_none() {
            return;
        }
        let rel = (target as i64 - (l.0 as i64 + 4)) as i32;
        self.code[l.0..l.0 + 4].copy_from_slice(&rel.to_le_bytes());
    }

    pub fn pos(&self) -> usize {
        self.code.len()
    }
}

impl Default for Emitter {
    fn default() -> Self {
        Self::new()
    }
}
