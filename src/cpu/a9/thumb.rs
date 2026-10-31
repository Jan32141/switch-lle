//! Thumb (T16) and Thumb-2 (T32) instructions, decoded as in the ARMv7-A
//! encoding tables (A6.2 / A6.3). A 32-bit instruction is `hw1 << 16 | hw2`.
//! Loads, stores, multiplies and the media operations reuse `arm.rs`.

use super::arm::{bitfield_extract, bitfield_insert, extend, sdiv};
use super::*;

impl A9 {
    // ---- 16-bit ----

    pub(super) fn exec_thumb16(&mut self, mem: &mut impl A9Mem, op: u16) {
        let op = op as u32;
        match op >> 10 {
            0x00..=0x07 => self.t16_shift_add_sub(op),
            0x08..=0x0f => self.t16_imm8(op),
            0x10 => self.t16_alu(op),
            0x11 => self.t16_special(op),
            0x12 | 0x13 => {
                // LDR (literal)
                let rt = (op >> 8 & 7) as usize;
                let addr = (self.cur_pc.wrapping_add(4) & !3).wrapping_add((op & 0xff) << 2);
                self.load(mem, addr, 4, false, rt);
            }
            0x14..=0x17 => self.t16_ldst_reg(mem, op),
            0x18..=0x23 => self.t16_ldst_imm(mem, op),
            0x24..=0x27 => {
                // LDR/STR (SP relative)
                let rt = (op >> 8 & 7) as usize;
                let addr = self.r[13].wrapping_add((op & 0xff) << 2);
                if op & (1 << 11) != 0 {
                    self.load(mem, addr, 4, false, rt);
                } else {
                    self.store(mem, addr, 4, rt);
                }
            }
            0x28..=0x2b => {
                // ADR / ADD (SP plus immediate)
                let rd = (op >> 8 & 7) as usize;
                let imm = (op & 0xff) << 2;
                self.r[rd] = if op & (1 << 11) != 0 {
                    self.r[13].wrapping_add(imm)
                } else {
                    (self.cur_pc.wrapping_add(4) & !3).wrapping_add(imm)
                };
            }
            0x2c..=0x2f => self.t16_misc(mem, op),
            0x30..=0x33 => {
                // STM / LDM (increment after)
                let rn = (op >> 8 & 7) as usize;
                let list = op & 0xff;
                let load = op & (1 << 11) != 0;
                let wb = !(load && list & (1 << rn) != 0);
                self.block_transfer(mem, rn, list, false, true, wb, load, false);
            }
            0x34..=0x37 => match op >> 8 & 0xf {
                0xf => {
                    let ret = self.next_pc();
                    self.exception(VEC_SVC, ret);
                }
                0xe => self.undefined(op),
                cond => {
                    if self.cond_passed(cond) {
                        let off = ((op & 0xff) << 24) as i32 >> 23;
                        self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
                    }
                }
            },
            0x38 | 0x39 => {
                let off = ((op & 0x7ff) << 21) as i32 >> 20;
                self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
            }
            _ => self.undefined(op),
        }
    }

    /// LSL/LSR/ASR (immediate), ADD/SUB (register or 3-bit immediate).
    fn t16_shift_add_sub(&mut self, op: u32) {
        let rd = (op & 7) as usize;
        let rm = (op >> 3 & 7) as usize;
        let set = !self.in_it_block();
        let typ = op >> 11 & 3;
        if typ == 3 {
            let b = if op & (1 << 10) != 0 { op >> 6 & 7 } else { self.r[(op >> 6 & 7) as usize] };
            let sub = op & (1 << 9) != 0;
            let r = self.add_with_carry(self.r[rm], if sub { !b } else { b }, sub, set);
            self.r[rd] = r;
        } else {
            let (v, c) = self.shift_c(self.r[rm], typ, op >> 6 & 0x1f, true);
            self.r[rd] = v;
            if set {
                self.set_nz(v);
                self.set_c(c);
            }
        }
    }

    /// MOV/CMP/ADD/SUB (8-bit immediate).
    fn t16_imm8(&mut self, op: u32) {
        let rd = (op >> 8 & 7) as usize;
        let imm = op & 0xff;
        let set = !self.in_it_block();
        match op >> 11 & 3 {
            0 => {
                self.r[rd] = imm;
                if set {
                    self.set_nz(imm);
                }
            }
            1 => {
                self.add_with_carry(self.r[rd], !imm, true, true);
            }
            2 => self.r[rd] = self.add_with_carry(self.r[rd], imm, false, set),
            _ => self.r[rd] = self.add_with_carry(self.r[rd], !imm, true, set),
        }
    }

    /// Data processing on two low registers.
    fn t16_alu(&mut self, op: u32) {
        let rd = (op & 7) as usize;
        let rm = (op >> 3 & 7) as usize;
        let set = !self.in_it_block();
        let (a, b) = (self.r[rd], self.r[rm]);
        let c = self.flag(FLAG_C);
        match op >> 6 & 0xf {
            0x2..=0x4 | 0x7 => {
                let typ = match op >> 6 & 0xf {
                    0x2 => 0,
                    0x3 => 1,
                    0x4 => 2,
                    _ => 3,
                };
                let (v, sc) = self.shift_c(a, typ, b & 0xff, false);
                self.r[rd] = v;
                if set {
                    self.set_nz(v);
                    self.set_c(sc);
                }
            }
            0x5 => self.r[rd] = self.add_with_carry(a, b, c, set),
            0x6 => self.r[rd] = self.add_with_carry(a, !b, c, set),
            0x8 => {
                let r = a & b;
                self.set_nz(r);
            }
            0x9 => self.r[rd] = self.add_with_carry(!b, 0, true, set), // RSB #0
            0xa => {
                self.add_with_carry(a, !b, true, true);
            }
            0xb => {
                self.add_with_carry(a, b, false, true);
            }
            opc => {
                let r = match opc {
                    0x0 => a & b,
                    0x1 => a ^ b,
                    0xc => a | b,
                    0xd => a.wrapping_mul(b),
                    0xe => a & !b,
                    _ => !b,
                };
                self.r[rd] = r;
                if set {
                    self.set_nz(r);
                }
            }
        }
    }

    /// ADD/CMP/MOV on any registers, BX and BLX (register).
    fn t16_special(&mut self, op: u32) {
        let rd = ((op & 7) | (op >> 4 & 8)) as usize;
        let rm = (op >> 3 & 0xf) as usize;
        match op >> 8 & 3 {
            0 => {
                let r = self.reg(rd).wrapping_add(self.reg(rm));
                self.write_reg_branch(rd, r);
            }
            1 => {
                self.add_with_carry(self.reg(rd), !self.reg(rm), true, true);
            }
            2 => {
                let r = self.reg(rm);
                self.write_reg_branch(rd, r);
            }
            _ => {
                let t = self.reg(rm);
                if op & 0x80 != 0 {
                    self.r[14] = self.cur_pc.wrapping_add(2) | 1;
                }
                self.bx_write_pc(t);
            }
        }
    }

    /// Writes to PC from Thumb data processing branch without interworking.
    fn write_reg_branch(&mut self, rd: usize, v: u32) {
        if rd == 15 {
            self.r[15] = v & !1;
        } else {
            self.r[rd] = v;
        }
    }

    fn t16_ldst_reg(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rt = (op & 7) as usize;
        let addr = self.r[(op >> 3 & 7) as usize].wrapping_add(self.r[(op >> 6 & 7) as usize]);
        match op >> 9 & 7 {
            0 => self.store(mem, addr, 4, rt),
            1 => self.store(mem, addr, 2, rt),
            2 => self.store(mem, addr, 1, rt),
            3 => self.load(mem, addr, 1, true, rt),
            4 => self.load(mem, addr, 4, false, rt),
            5 => self.load(mem, addr, 2, false, rt),
            6 => self.load(mem, addr, 1, false, rt),
            _ => self.load(mem, addr, 2, true, rt),
        };
    }

    fn t16_ldst_imm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rt = (op & 7) as usize;
        let base = self.r[(op >> 3 & 7) as usize];
        let imm5 = op >> 6 & 0x1f;
        let load = op & (1 << 11) != 0;
        let (size, off) = match op >> 12 {
            6 => (4, imm5 << 2),
            7 => (1, imm5),
            _ => (2, imm5 << 1),
        };
        let addr = base.wrapping_add(off);
        if load {
            self.load(mem, addr, size, false, rt);
        } else {
            self.store(mem, addr, size, rt);
        }
    }

    /// 1011 xxxx: SP adjust, CBZ/CBNZ, extends, PUSH/POP, CPS, REV, BKPT, hints.
    fn t16_misc(&mut self, mem: &mut impl A9Mem, op: u32) {
        match op >> 8 & 0xf {
            0x0 => {
                let imm = (op & 0x7f) << 2;
                self.r[13] = if op & 0x80 != 0 { self.r[13].wrapping_sub(imm) } else { self.r[13].wrapping_add(imm) };
            }
            0x1 | 0x3 | 0x9 | 0xb => {
                // CBZ / CBNZ
                let nonzero = op & (1 << 11) != 0;
                if (self.r[(op & 7) as usize] != 0) == nonzero {
                    let imm = (op >> 3 & 0x1f) << 1 | (op >> 9 & 1) << 6;
                    self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(imm);
                }
            }
            0x2 => {
                // SXTH, SXTB, UXTH, UXTB
                let kind = [3, 2, 7, 6][(op >> 6 & 3) as usize];
                self.r[(op & 7) as usize] = extend(kind, self.r[(op >> 3 & 7) as usize], 0);
            }
            0x4 | 0x5 => {
                // PUSH
                let list = (op & 0xff) | (op >> 8 & 1) << 14;
                self.block_transfer(mem, 13, list, true, false, true, false, false);
            }
            0xc | 0xd => {
                // POP
                let list = (op & 0xff) | (op >> 8 & 1) << 15;
                self.block_transfer(mem, 13, list, false, true, true, true, false);
            }
            0x6 => {
                if op & 0xffe8 == 0xb660 {
                    // CPSIE / CPSID
                    self.cps(if op & 0x10 != 0 { 3 } else { 2 }, op & 7, false, 0);
                }
                // SETEND (little-endian only) is ignored.
            }
            0xa => {
                let rd = (op & 7) as usize;
                let v = self.r[(op >> 3 & 7) as usize];
                self.r[rd] = match op >> 6 & 3 {
                    0 => v.swap_bytes(),
                    1 => (v & 0x00ff_00ff) << 8 | (v >> 8 & 0x00ff_00ff),
                    3 => (v as u16).swap_bytes() as i16 as i32 as u32,
                    _ => return self.undefined(op),
                };
            }
            0xe => {
                // BKPT
                let ret = self.cur_pc.wrapping_add(4);
                self.ifsr = 0x2;
                self.exception(VEC_PABT, ret);
            }
            0xf => {
                // Hints (IT is handled before decoding).
                if op & 0xf == 0 {
                    self.hint(op >> 4 & 0xf);
                }
            }
            _ => self.undefined(op),
        }
    }

    // ---- 32-bit ----

    pub(super) fn exec_thumb32(&mut self, mem: &mut impl A9Mem, op: u32) {
        let op1 = op >> 27 & 3;
        let op2 = op >> 20 & 0x7f;
        match op1 {
            1 => {
                if op2 & 0x64 == 0x00 {
                    self.t32_ldm_stm(mem, op);
                } else if op2 & 0x64 == 0x04 {
                    self.t32_dual_exclusive(mem, op);
                } else if op2 & 0x60 == 0x20 {
                    self.t32_data_shifted(op);
                } else {
                    self.t32_coproc(mem, op);
                }
            }
            2 => {
                if op & (1 << 15) != 0 {
                    self.t32_branch_misc(op);
                } else if op2 & 0x20 == 0 {
                    self.t32_data_mod_imm(op);
                } else {
                    self.t32_data_plain_imm(op);
                }
            }
            _ => {
                if op2 & 0x71 == 0x10 {
                    // Advanced SIMD element or structure load/store.
                    self.neon_ldst(mem, (op & 0x00ff_ffff) | 0xf400_0000);
                } else if op2 & 0x60 == 0x00 {
                    self.t32_ldst_single(mem, op);
                } else if op2 & 0x70 == 0x20 {
                    self.t32_data_reg(op);
                } else if op2 & 0x78 == 0x30 {
                    self.t32_multiply(op);
                } else if op2 & 0x78 == 0x38 {
                    self.t32_long_multiply(op);
                } else {
                    self.t32_coproc(mem, op);
                }
            }
        }
    }

    /// Thumb data processing (shared by the immediate and shifted register
    /// forms). `topc` is the Thumb opcode (hw1 bits 8:5).
    fn t32_dp(&mut self, op: u32, topc: u32, b: u32, carry: bool) {
        let s = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let a = self.r[rn];
        let test = rd == 15 && s;
        let result = match topc {
            0x0 if test => self.alu(0x8, a, b, true, carry), // TST
            0x0 => self.alu(0x0, a, b, s, carry),
            0x1 => self.alu(0xe, a, b, s, carry),
            0x2 if rn == 15 => self.alu(0xd, 0, b, s, carry), // MOV
            0x2 => self.alu(0xc, a, b, s, carry),
            0x3 => {
                // ORN / MVN
                let r = if rn == 15 { !b } else { a | !b };
                if s {
                    self.set_nz(r);
                    self.set_c(carry);
                }
                Some(r)
            }
            0x4 if test => self.alu(0x9, a, b, true, carry), // TEQ
            0x4 => self.alu(0x1, a, b, s, carry),
            0x8 if test => self.alu(0xb, a, b, true, carry), // CMN
            0x8 => self.alu(0x4, a, b, s, carry),
            0xa => self.alu(0x5, a, b, s, carry),
            0xb => self.alu(0x6, a, b, s, carry),
            0xd if test => self.alu(0xa, a, b, true, carry), // CMP
            0xd => self.alu(0x2, a, b, s, carry),
            0xe => self.alu(0x3, a, b, s, carry),
            _ => return self.undefined(op),
        };
        if let Some(r) = result {
            if rd == 15 {
                self.r[15] = r & !1;
            } else {
                self.r[rd] = r;
            }
        }
    }

    fn t32_data_mod_imm(&mut self, op: u32) {
        let (imm, carry) = self.thumb_expand_c(op);
        self.t32_dp(op, op >> 21 & 0xf, imm, carry);
    }

    /// i:imm3:imm8 of a T32 data processing immediate.
    fn t32_imm12(op: u32) -> u32 {
        (op >> 26 & 1) << 11 | (op >> 4 & 0x700) | (op & 0xff)
    }

    /// ThumbExpandImm_C.
    fn thumb_expand_c(&self, op: u32) -> (u32, bool) {
        let imm12 = Self::t32_imm12(op);
        if imm12 >> 10 == 0 {
            let b = imm12 & 0xff;
            let v = match imm12 >> 8 & 3 {
                0 => b,
                1 => b << 16 | b,
                2 => b << 24 | b << 8,
                _ => b * 0x0101_0101,
            };
            (v, self.flag(FLAG_C))
        } else {
            let r = (0x80 | (imm12 & 0x7f)).rotate_right(imm12 >> 7);
            (r, r >> 31 != 0)
        }
    }

    fn t32_data_shifted(&mut self, op: u32) {
        let rm = (op & 0xf) as usize;
        let typ = op >> 4 & 3;
        let amount = (op >> 10 & 0x1c) | (op >> 6 & 3);
        let topc = op >> 21 & 0xf;
        if topc == 0x6 {
            // PKHBT / PKHTB
            let (a, b) = (self.r[(op >> 16 & 0xf) as usize], self.r[rm]);
            let rd = (op >> 8 & 0xf) as usize;
            self.r[rd] = if op & 0x20 == 0 {
                (a & 0xffff) | (b << amount) & 0xffff_0000
            } else {
                let sh = if amount == 0 { 31 } else { amount };
                (a & 0xffff_0000) | (((b as i32) >> sh) as u32 & 0xffff)
            };
            return;
        }
        let (b, carry) = self.shift_c(self.r[rm], typ, amount, true);
        self.t32_dp(op, topc, b, carry);
    }

    /// ADDW, SUBW, ADR, MOVW, MOVT, SSAT, USAT, SBFX, UBFX, BFI, BFC.
    fn t32_data_plain_imm(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let imm12 = Self::t32_imm12(op);
        let imm16 = (op >> 4 & 0xf000) | imm12;
        let lsb = (op >> 10 & 0x1c) | (op >> 6 & 3);
        let pc_base = self.cur_pc.wrapping_add(4) & !3;
        match op >> 20 & 0x1f {
            0x00 => self.r[rd] = if rn == 15 { pc_base } else { self.r[rn] }.wrapping_add(imm12),
            0x0a => self.r[rd] = if rn == 15 { pc_base } else { self.r[rn] }.wrapping_sub(imm12),
            0x04 => self.r[rd] = imm16,
            0x0c => self.r[rd] = (self.r[rd] & 0xffff) | imm16 << 16,
            k @ (0x10 | 0x12 | 0x18 | 0x1a) => {
                let unsigned = k >= 0x18;
                let sat = (op & 0x1f) + if unsigned { 0 } else { 1 };
                if k & 2 != 0 && lsb == 0 {
                    // SSAT16 / USAT16
                    let sat = (op & 0xf) + if unsigned { 0 } else { 1 };
                    let v = self.r[rn];
                    let lo = self.saturate(v as i16 as i64, sat, unsigned) & 0xffff;
                    let hi = self.saturate((v >> 16) as i16 as i64, sat, unsigned) & 0xffff;
                    self.r[rd] = hi << 16 | lo;
                } else {
                    let (v, _) = self.shift_c(self.r[rn], (op >> 21 & 1) * 2, lsb, true);
                    self.r[rd] = self.saturate(v as i32 as i64, sat, unsigned);
                }
            }
            0x14 => self.r[rd] = bitfield_extract(self.r[rn], lsb, (op & 0x1f) + 1, true),
            0x1c => self.r[rd] = bitfield_extract(self.r[rn], lsb, (op & 0x1f) + 1, false),
            0x16 => {
                let src = if rn == 15 { 0 } else { self.r[rn] };
                self.r[rd] = bitfield_insert(self.r[rd], src, lsb, op & 0x1f);
            }
            _ => self.undefined(op),
        }
    }

    /// Branches and miscellaneous control (hw2 bit 15 set).
    fn t32_branch_misc(&mut self, op: u32) {
        let bop = op >> 12 & 7;
        if bop & 5 == 0 {
            let hop = op >> 20 & 0x7f;
            if hop & 0x38 != 0x38 {
                // B<c>.W
                let cond = op >> 22 & 0xf;
                if self.cond_passed(cond) {
                    let imm = (op >> 26 & 1) << 20
                        | (op >> 11 & 1) << 19
                        | (op >> 13 & 1) << 18
                        | (op >> 16 & 0x3f) << 12
                        | (op & 0x7ff) << 1;
                    let off = ((imm << 11) as i32 >> 11) as u32;
                    self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off);
                }
                return;
            }
            let rn = (op >> 16 & 0xf) as usize;
            match hop {
                0x38 | 0x39 => self.msr(op & (1 << 20) != 0, op >> 8 & 0xf, self.r[rn]),
                0x3a => {
                    if op & 0x700 == 0 {
                        self.hint(op & 0xff);
                    } else {
                        let mode = op & 0x1f;
                        self.cps(op >> 9 & 3, op >> 5 & 7, op & 0x100 != 0, mode);
                    }
                }
                0x3b => {
                    // CLREX, DSB, DMB, ISB
                    if op >> 4 & 0xf == 2 {
                        self.set_exclusive(None);
                    }
                }
                0x3c => {
                    // BXJ: as BX
                    let t = self.r[rn];
                    self.bx_write_pc(t);
                }
                0x3d => {
                    // SUBS PC, LR, #imm8: exception return
                    let v = self.r[14].wrapping_sub(op & 0xff);
                    self.exception_return(v);
                }
                0x3e | 0x3f => {
                    let rd = (op >> 8 & 0xf) as usize;
                    self.r[rd] = if op & (1 << 20) != 0 { self.spsr() } else { self.cpsr };
                }
                _ => self.undefined(op),
            }
            return;
        }
        // B.W (T4), BL, BLX (immediate)
        let s = op >> 26 & 1;
        let i1 = 1 ^ (op >> 13 & 1) ^ s;
        let i2 = 1 ^ (op >> 11 & 1) ^ s;
        let imm = s << 24 | i1 << 23 | i2 << 22 | (op >> 16 & 0x3ff) << 12 | (op & 0x7ff) << 1;
        let off = ((imm << 7) as i32 >> 7) as u32;
        let next = self.cur_pc.wrapping_add(4);
        if bop & 4 == 0 {
            self.r[15] = next.wrapping_add(off);
            return;
        }
        self.r[14] = next | 1;
        if bop & 1 != 0 {
            self.r[15] = next.wrapping_add(off);
        } else {
            self.cpsr &= !FLAG_T;
            self.r[15] = (next & !3).wrapping_add(off) & !3;
        }
    }

    /// LDM/STM (IA, DB), PUSH.W/POP.W, SRS and RFE.
    fn t32_ldm_stm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let list = op & 0xffff;
        match op >> 23 & 3 {
            1 => self.block_transfer(mem, rn, list, false, true, w, l, false),
            2 => self.block_transfer(mem, rn, list, true, false, w, l, false),
            pu => {
                // 0: DB, 3: IA (in the SRS/RFE pu numbering: 2 DB, 1 IA)
                let pu = if pu == 0 { 2 } else { 1 };
                if l {
                    self.rfe(mem, rn, pu, w);
                } else {
                    self.srs(mem, pu, w, op & 0x1f);
                }
            }
        }
    }

    /// LDREX/STREX (all sizes), TBB/TBH, LDRD/STRD.
    fn t32_dual_exclusive(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let rt2 = (op >> 8 & 0xf) as usize;
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        if !p && !w {
            if !u {
                let addr = self.r[rn].wrapping_add((op & 0xff) << 2);
                if l {
                    self.load_exclusive(mem, addr, 4, rt, rt);
                } else {
                    self.store_exclusive(mem, addr, 4, rt2, rt, rt);
                }
                return;
            }
            let op3 = op >> 4 & 0xf;
            let addr = self.r[rn];
            let size = match op3 {
                4 => 1,
                5 => 2,
                7 => 8,
                0 | 1 if l => {
                    // TBB / TBH
                    let base = self.reg(rn);
                    let rm = self.r[(op & 0xf) as usize];
                    let entry = if op3 == 0 {
                        self.read_mem(mem, base.wrapping_add(rm), 1)
                    } else {
                        self.read_mem(mem, base.wrapping_add(rm << 1), 2)
                    };
                    if let Ok(e) = entry {
                        self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(e << 1);
                    }
                    return;
                }
                _ => return self.undefined(op),
            };
            if l {
                self.load_exclusive(mem, addr, size, rt, rt2);
            } else {
                self.store_exclusive(mem, addr, size, (op & 0xf) as usize, rt, rt2);
            }
            return;
        }
        // LDRD / STRD (immediate or literal)
        let imm = (op & 0xff) << 2;
        let base = if rn == 15 { self.cur_pc.wrapping_add(4) & !3 } else { self.r[rn] };
        let offset_addr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
        let addr = if p { offset_addr } else { base };
        let ok = if l { self.load_dual(mem, addr, rt, rt2) } else { self.store_dual(mem, addr, rt, rt2) };
        if ok && w && rn != 15 {
            self.r[rn] = offset_addr;
        }
    }

    /// LDR/STR (byte, halfword, word; signed loads; preload hints).
    fn t32_ldst_single(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let signed = op & (1 << 24) != 0;
        let size = 1 << (op >> 21 & 3);
        let load = op & (1 << 20) != 0;
        if size == 8 {
            return self.undefined(op);
        }
        if load && rt == 15 && size < 4 {
            return; // PLD / PLI / hints
        }
        let (addr, offset_addr, wb) = if rn == 15 {
            let base = self.cur_pc.wrapping_add(4) & !3;
            let a = if op & (1 << 23) != 0 { base.wrapping_add(op & 0xfff) } else { base.wrapping_sub(op & 0xfff) };
            (a, a, false)
        } else if op & (1 << 23) != 0 {
            let a = self.r[rn].wrapping_add(op & 0xfff);
            (a, a, false)
        } else if op & 0x800 != 0 {
            let imm = op & 0xff;
            let p = op & (1 << 10) != 0;
            let u = op & (1 << 9) != 0;
            let w = op & (1 << 8) != 0;
            let base = self.r[rn];
            let off = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
            (if p { off } else { base }, off, !p || w)
        } else {
            let a = self.r[rn].wrapping_add(self.r[(op & 0xf) as usize] << (op >> 4 & 3));
            (a, a, false)
        };
        let ok = if load { self.load(mem, addr, size, signed, rt) } else { self.store(mem, addr, size, rt) };
        if ok && wb && !(load && rn == rt) {
            self.r[rn] = offset_addr;
        }
    }

    /// Data processing (register): shifts, extends, parallel add/sub, misc.
    fn t32_data_reg(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let op1 = op >> 20 & 0xf;
        let op2 = op >> 4 & 0xf;
        if op1 & 8 == 0 && op2 == 0 {
            // LSL/LSR/ASR/ROR (register)
            let (v, c) = self.shift_c(self.r[rn], op1 >> 1, self.r[rm] & 0xff, false);
            self.r[rd] = v;
            if op1 & 1 != 0 {
                self.set_nz(v);
                self.set_c(c);
            }
        } else if op1 & 8 == 0 && op2 & 8 != 0 {
            // SXTAH, UXTAH, SXTAB16, UXTAB16, SXTAB, UXTAB (and the plain forms)
            let kind = match op1 {
                0 => 3,
                1 => 7,
                2 => 0,
                3 => 4,
                4 => 2,
                5 => 6,
                _ => return self.undefined(op),
            };
            let v = self.r[rm].rotate_right((op >> 4 & 3) * 8);
            let a = if rn == 15 { 0 } else { self.r[rn] };
            self.r[rd] = extend(kind, v, a);
        } else if op1 & 8 != 0 && op2 & 8 == 0 {
            // Parallel addition and subtraction
            let pop = match op1 & 7 {
                1 => 0,
                2 => 1,
                6 => 2,
                5 => 3,
                0 => 4,
                4 => 7,
                _ => return self.undefined(op),
            };
            let kind = if op2 & 4 != 0 { 5 } else { 1 } + (op2 & 3);
            match self.parallel_add_sub(kind, pop, self.r[rn], self.r[rm]) {
                Some(r) => self.r[rd] = r,
                None => self.undefined(op),
            }
        } else if op1 & 0xc == 0x8 && op2 & 0xc == 0x8 {
            let (a, b) = (self.r[rm], self.r[rn]);
            self.r[rd] = match (op1 & 3, op2 & 3) {
                (0, 0) => self.sat_add(a as i32, b as i32) as u32,
                (0, 1) => {
                    let d = self.sat_add(b as i32, b as i32);
                    self.sat_add(a as i32, d) as u32
                }
                (0, 2) => self.sat_sub(a as i32, b as i32) as u32,
                (0, 3) => {
                    let d = self.sat_add(b as i32, b as i32);
                    self.sat_sub(a as i32, d) as u32
                }
                (1, 0) => a.swap_bytes(),
                (1, 1) => (a & 0x00ff_00ff) << 8 | (a >> 8 & 0x00ff_00ff),
                (1, 2) => a.reverse_bits(),
                (1, 3) => (a as u16).swap_bytes() as i16 as i32 as u32,
                (2, 0) => {
                    let ge = self.cpsr >> 16 & 0xf;
                    (0..4).fold(0, |r, i| r | if ge >> i & 1 != 0 { b } else { a } & (0xff << (8 * i)))
                }
                (3, 0) => a.leading_zeros(),
                _ => return self.undefined(op),
            };
        } else {
            self.undefined(op);
        }
    }

    /// Multiply, multiply accumulate and absolute difference.
    fn t32_multiply(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let ra = (op >> 12 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let op2 = op >> 4 & 3;
        let (a, b) = (self.r[rn], self.r[rm]);
        let half = |v: u32, top: bool| if top { (v >> 16) as i16 as i32 } else { v as i16 as i32 };
        let acc = |s: &Self| if ra == 15 { 0 } else { s.r[ra] };
        match op >> 20 & 7 {
            0 => {
                let p = a.wrapping_mul(b);
                self.r[rd] = match op2 {
                    0 => p.wrapping_add(acc(self)),
                    1 => self.r[ra].wrapping_sub(p),
                    _ => return self.undefined(op),
                };
            }
            1 => {
                // SMLA<x><y> / SMUL<x><y>
                let p = half(a, op2 & 2 != 0).wrapping_mul(half(b, op2 & 1 != 0));
                let (r, o) = p.overflowing_add(acc(self) as i32);
                if o {
                    self.cpsr |= FLAG_Q;
                }
                self.r[rd] = r as u32;
            }
            k @ (2 | 4) => {
                // SMLAD/SMUAD, SMLSD/SMUSD
                let b = if op2 & 1 != 0 { b.rotate_right(16) } else { b };
                let p1 = half(a, false) as i64 * half(b, false) as i64;
                let p2 = half(a, true) as i64 * half(b, true) as i64;
                let r = if k == 2 { p1 + p2 } else { p1 - p2 } + acc(self) as i32 as i64;
                if r != r as i32 as i64 {
                    self.cpsr |= FLAG_Q;
                }
                self.r[rd] = r as u32;
            }
            3 => {
                // SMLAW<y> / SMULW<y>
                let p = ((a as i32 as i64 * half(b, op2 & 1 != 0) as i64) >> 16) as i32;
                let (r, o) = p.overflowing_add(acc(self) as i32);
                if o {
                    self.cpsr |= FLAG_Q;
                }
                self.r[rd] = r as u32;
            }
            k @ (5 | 6) => {
                // SMMLA/SMMUL, SMMLS
                let p = a as i32 as i64 * b as i32 as i64;
                let base = (acc(self) as i64) << 32;
                let r = if k == 5 { base.wrapping_add(p) } else { base.wrapping_sub(p) };
                let round = if op2 & 1 != 0 { 0x8000_0000 } else { 0 };
                self.r[rd] = (r.wrapping_add(round) >> 32) as u32;
            }
            _ => {
                // USAD8 / USADA8
                let sum: u32 = (0..4).map(|i| ((a >> (8 * i)) as u8).abs_diff((b >> (8 * i)) as u8) as u32).sum();
                self.r[rd] = sum.wrapping_add(acc(self));
            }
        }
    }

    /// Long multiply, long multiply accumulate, divide.
    fn t32_long_multiply(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rdlo = (op >> 12 & 0xf) as usize;
        let rdhi = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let op2 = op >> 4 & 0xf;
        match (op >> 20 & 7, op2) {
            (0, 0) => self.multiply(6, false, rdhi, rdlo, rn, rm),
            (2, 0) => self.multiply(4, false, rdhi, rdlo, rn, rm),
            (4, 0) => self.multiply(7, false, rdhi, rdlo, rn, rm),
            (6, 0) => self.multiply(5, false, rdhi, rdlo, rn, rm),
            (6, 6) => self.multiply(2, false, rdhi, rdlo, rn, rm),
            (1, 0xf) => self.r[rdhi] = sdiv(self.r[rn], self.r[rm]),
            (3, 0xf) => {
                let (a, b) = (self.r[rn], self.r[rm]);
                self.r[rdhi] = if b == 0 { 0 } else { a / b };
            }
            (k @ (4 | 5), _) if op2 & 0xc == 0xc || op2 & 0xc == 0x8 => {
                let (a, b) = (self.r[rn], self.r[rm]);
                let half = |v: u32, top: bool| if top { (v >> 16) as i16 as i64 } else { v as i16 as i64 };
                let sum = if op2 & 0xc == 0x8 {
                    // SMLAL<x><y>
                    half(a, op2 & 2 != 0) * half(b, op2 & 1 != 0)
                } else {
                    // SMLALD / SMLSLD
                    let b = if op2 & 1 != 0 { b.rotate_right(16) } else { b };
                    let (p1, p2) = (half(a, false) * half(b, false), half(a, true) * half(b, true));
                    if k == 4 {
                        p1 + p2
                    } else {
                        p1 - p2
                    }
                };
                let acc = ((self.r[rdhi] as u64) << 32 | self.r[rdlo] as u64) as i64;
                let r = acc.wrapping_add(sum) as u64;
                self.r[rdlo] = r as u32;
                self.r[rdhi] = (r >> 32) as u32;
            }
            _ => self.undefined(op),
        }
    }

    /// Coprocessor space and Advanced SIMD data processing.
    fn t32_coproc(&mut self, mem: &mut impl A9Mem, op: u32) {
        match op >> 24 {
            0xef | 0xff => {
                // 111U 1111 -> ARM 1111 001U
                let arm = (op & 0x00ff_ffff) | 0xf200_0000 | (op >> 28 & 1) << 24;
                self.neon_dp(arm);
            }
            0xec..=0xee => self.coproc_dispatch(mem, op),
            _ => self.undefined(op),
        }
    }
}
