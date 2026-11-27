//! A small AArch64 assembler: just the instructions the A64 translator
//! emits around the guest's own (copied) instructions.

pub const X0: u32 = 0;
pub const X1: u32 = 1;
pub const X2: u32 = 2;
pub const X3: u32 = 3;
pub const X9: u32 = 9;
pub const X10: u32 = 10;
pub const X16: u32 = 16;
/// The guest core (`*mut Core`) and the bus, kept for the whole block.
pub const X_CORE: u32 = 19;
pub const X_BUS: u32 = 20;
pub const XZR: u32 = 31;
pub const SP: u32 = 31;

#[derive(Default)]
pub struct Asm {
    pub code: Vec<u32>,
}

impl Asm {
    pub fn emit(&mut self, w: u32) {
        self.code.push(w);
    }

    /// Index of the next instruction (a branch target).
    pub fn here(&self) -> usize {
        self.code.len()
    }

    /// rd = v (MOVZ, then MOVK for each further non-zero halfword).
    pub fn mov_imm(&mut self, rd: u32, v: u64) {
        let mut first = true;
        for hw in 0..4u32 {
            let part = ((v >> (16 * hw)) & 0xffff) as u32;
            if part == 0 && !(first && hw == 3) {
                continue;
            }
            let base = if first { 0xd280_0000 } else { 0xf280_0000 };
            self.emit(base | hw << 21 | part << 5 | rd);
            first = false;
        }
        if first {
            self.emit(0xd280_0000 | rd);
        }
    }

    /// rd = rm (ORR rd, xzr, rm).
    pub fn mov(&mut self, rd: u32, rm: u32) {
        self.emit(0xaa00_03e0 | rm << 16 | rd);
    }

    /// LDR/STR Xt, [Xn, #off] (any offset: large ones through X16).
    fn ldst_x(&mut self, base: u32, rt: u32, rn: u32, off: u32) {
        if off.is_multiple_of(8) && off / 8 < 4096 {
            self.emit(base | (off / 8) << 10 | rn << 5 | rt);
        } else {
            self.mov_imm(X16, off as u64);
            // Register offset form: LDR 0xf8606800 / STR 0xf8206800.
            let reg = if base == 0xf940_0000 { 0xf860_6800 } else { 0xf820_6800 };
            self.emit(reg | X16 << 16 | rn << 5 | rt);
        }
    }

    pub fn ldr_x(&mut self, rt: u32, rn: u32, off: u32) {
        self.ldst_x(0xf940_0000, rt, rn, off);
    }

    pub fn str_x(&mut self, rt: u32, rn: u32, off: u32) {
        self.ldst_x(0xf900_0000, rt, rn, off);
    }

    pub fn ldrb(&mut self, rt: u32, rn: u32, off: u32) {
        assert!(off < 4096);
        self.emit(0x3940_0000 | off << 10 | rn << 5 | rt);
    }

    pub fn strb(&mut self, rt: u32, rn: u32, off: u32) {
        assert!(off < 4096);
        self.emit(0x3900_0000 | off << 10 | rn << 5 | rt);
    }

    /// UBFX Wd, Wn, #lsb, #1.
    pub fn ubfx1(&mut self, rd: u32, rn: u32, lsb: u32) {
        self.emit(0x5300_0000 | lsb << 16 | lsb << 10 | rn << 5 | rd);
    }

    /// ORR Wd, Wn, Wm, LSL #sh.
    pub fn orr_lsl_w(&mut self, rd: u32, rn: u32, rm: u32, sh: u32) {
        self.emit(0x2a00_0000 | rm << 16 | sh << 10 | rn << 5 | rd);
    }

    /// LSL Wd, Wn, #sh (UBFM).
    pub fn lsl_w(&mut self, rd: u32, rn: u32, sh: u32) {
        self.emit(0x5300_0000 | ((32 - sh) % 32) << 16 | (31 - sh) << 10 | rn << 5 | rd);
    }

    pub fn mrs_nzcv(&mut self, rt: u32) {
        self.emit(0xd53b_4200 | rt);
    }

    pub fn msr_nzcv(&mut self, rt: u32) {
        self.emit(0xd51b_4200 | rt);
    }

    pub fn blr(&mut self, rn: u32) {
        self.emit(0xd63f_0000 | rn << 5);
    }

    pub fn ret(&mut self) {
        self.emit(0xd65f_03c0);
    }

    /// STP / LDP of 64-bit registers: pre-index (writeback) or offset.
    pub fn stp_pre(&mut self, a: u32, b: u32, rn: u32, off: i32) {
        self.emit(0xa980_0000 | (((off / 8) as u32) & 0x7f) << 15 | b << 10 | rn << 5 | a);
    }

    pub fn stp(&mut self, a: u32, b: u32, rn: u32, off: i32) {
        self.emit(0xa900_0000 | (((off / 8) as u32) & 0x7f) << 15 | b << 10 | rn << 5 | a);
    }

    pub fn ldp_post(&mut self, a: u32, b: u32, rn: u32, off: i32) {
        self.emit(0xa8c0_0000 | (((off / 8) as u32) & 0x7f) << 15 | b << 10 | rn << 5 | a);
    }

    pub fn ldp(&mut self, a: u32, b: u32, rn: u32, off: i32) {
        self.emit(0xa940_0000 | (((off / 8) as u32) & 0x7f) << 15 | b << 10 | rn << 5 | a);
    }

    /// B.cond to a later label; returns the instruction to patch.
    pub fn b_cond(&mut self, cond: u32) -> usize {
        self.emit(0x5400_0000 | cond);
        self.here() - 1
    }

    /// CBZ / CBNZ (sf: 64-bit).
    pub fn cbz(&mut self, rt: u32, sf: bool, nonzero: bool) -> usize {
        self.emit(0x3400_0000 | (sf as u32) << 31 | (nonzero as u32) << 24 | rt);
        self.here() - 1
    }

    /// TBZ / TBNZ.
    pub fn tbz(&mut self, rt: u32, bit: u32, nonzero: bool) -> usize {
        self.emit(0x3600_0000 | (bit >> 5) << 31 | (nonzero as u32) << 24 | (bit & 31) << 19 | rt);
        self.here() - 1
    }

    /// Point the branch at `at` (B.cond, CBZ/CBNZ: imm19; TBZ/TBNZ: imm14)
    /// to the instruction at `to`.
    pub fn patch(&mut self, at: usize, to: usize) {
        let d = to as i64 - at as i64;
        let w = self.code[at];
        self.code[at] = if w & 0x7e00_0000 == 0x3600_0000 {
            (w & !(0x3fff << 5)) | ((d as u32) & 0x3fff) << 5
        } else {
            (w & !(0x7ffff << 5)) | ((d as u32) & 0x7ffff) << 5
        };
    }

    pub fn bytes(&self) -> Vec<u8> {
        self.code.iter().flat_map(|w| w.to_le_bytes()).collect()
    }
}

/// Make freshly written code visible to instruction fetch.
pub fn flush_icache(start: *const u8, len: usize) {
    use std::arch::asm;
    let ctr: u64;
    // SAFETY: CTR_EL0 is readable at EL0 on Linux and Android.
    unsafe { asm!("mrs {}, ctr_el0", out(reg) ctr) };
    let dline = 4usize << ((ctr >> 16) & 15);
    let iline = 4usize << (ctr & 15);
    let (s, e) = (start as usize, start as usize + len);
    // SAFETY: cache maintenance by VA on our own mapping.
    unsafe {
        let mut a = s & !(dline - 1);
        while a < e {
            asm!("dc cvau, {}", in(reg) a);
            a += dline;
        }
        asm!("dsb ish");
        let mut a = s & !(iline - 1);
        while a < e {
            asm!("ic ivau, {}", in(reg) a);
            a += iline;
        }
        asm!("dsb ish", "isb");
    }
}
