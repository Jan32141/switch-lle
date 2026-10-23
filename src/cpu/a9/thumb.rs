//! Thumb (T16) and Thumb-2 (T32) instructions. Many data operations reuse
//! the ARM helpers in `arm.rs`.

use super::arm::{bitfield_extract, bitfield_insert, extend, sdiv};
use super::*;

impl A9 {
    pub(super) fn exec_thumb16(&mut self, mem: &mut impl A9Mem, op: u16) {
        let op = op as u32;
        match op >> 10 {
            0x00..=0x07 => self.t16_shift_imm(op),
            0x08..=0x0f => self.t16_data(op),
            0x10 => self.t16_alu(op),
            0x11 => self.t16_special(mem, op),
            0x12 | 0x13 => {
                // LDR (literal)
                let rt = (op >> 8 & 7) as usize;
                let addr = (self.cur_pc.wrapping_add(4) & !3).wrapping_add((op & 0xff) << 2);
                self.load(mem, addr, 4, false, rt);
            }
            0x14..=0x27 => self.t16_ldst_reg(mem, op),
            0x28..=0x37 => self.t16_ldst_imm(mem, op),
            0x38..=0x3f => self.t16_ldst_stack_pc(mem, op),
            0x40..=0x47 => {
                // ADR / ADD (SP plus immediate) / misc
                if op >> 12 == 0xa {
                    let rd = (op >> 8 & 7) as usize;
                    let imm = (op & 0xff) << 2;
                    self.r[rd] = if op & (1 << 11) != 0 {
                        self.r[13].wrapping_add(imm)
                    } else {
                        (self.cur_pc.wrapping_add(4) & !3).wrapping_add(imm)
                    };
                } else {
                    self.t16_misc(mem, op);
                }
            }
            0x48..=0x4b => self.t16_ldm_stm(mem, op),
            0x4c..=0x4f => self.t16_branch(op),
            _ => self.undefined(op),
        }
    }

    fn t16_shift_imm(&mut self, op: u32) {
        let rd = (op & 7) as usize;
        let rm = (op >> 3 & 7) as usize;
        let typ = op >> 11 & 3;
        if typ == 3 {
            // ADD/SUB register or 3-bit immediate
            let imm = op >> 9 & 1 != 0;
            let sub = op >> 9 & 2 != 0;
            let b = if imm { op >> 6 & 7 } else { self.r[(op >> 6 & 7) as usize] };
            let r = self.add_with_carry(self.r[rm], if sub { !b } else { b }, sub, !self.in_it_block());
            self.r[rd] = r;
        } else {
            let (v, c) = self.shift_c(self.r[rm], typ, op >> 6 & 0x1f, true);
            self.r[rd] = v;
            if !self.in_it_block() {
                self.set_nz(v);
                self.set_c(c);
            }
        }
    }

    fn t16_data(&mut self, op: u32) {
        // Move/compare/add/subtract immediate.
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
            2 => {
                let r = self.add_with_carry(self.r[rd], imm, false, set);
                self.r[rd] = r;
            }
            _ => {
                let r = self.add_with_carry(self.r[rd], !imm, true, set);
                self.r[rd] = r;
            }
        }
    }

    fn t16_special(&mut self, mem: &mut impl A9Mem, op: u32) {
        let _ = mem;
        if op & 0x300 == 0x300 {
            // BX / BLX (register): 0100 0111 L Rm
            let rm = (op >> 3 & 0xf) as usize;
            let t = self.reg(rm);
            if op & 0x80 != 0 {
                self.r[14] = self.cur_pc.wrapping_add(2) | 1;
            }
            self.bx_write_pc(t);
            return;
        }
        // ADD/CMP/MOV (any registers).
        let rd = ((op & 7) | (op >> 4 & 8)) as usize;
        let rm = (op >> 3 & 0xf) as usize;
        match op >> 8 & 3 {
            0 => {
                let r = self.reg(rd).wrapping_add(self.reg(rm));
                self.write_pc_or_reg(rd, r);
            }
            1 => {
                self.add_with_carry(self.reg(rd), !self.reg(rm), true, true);
            }
            _ => {
                let r = self.reg(rm);
                self.write_pc_or_reg(rd, r);
            }
        }
    }

    fn write_pc_or_reg(&mut self, rd: usize, v: u32) {
        if rd == 15 {
            self.bx_write_pc(v);
        } else {
            self.r[rd] = v;
        }
    }

    fn t16_alu(&mut self, op: u32) {
        let rd = (op & 7) as usize;
        let rm = (op >> 3 & 7) as usize;
        let set = !self.in_it_block();
        let opc = op >> 6 & 0xf;
        let (a, b) = (self.r[rd], self.r[rm]);
        match opc {
            0x0 | 0x1 | 0xc | 0xe => {
                let r = match opc {
                    0x0 => a & b,
                    0x1 => a ^ b,
                    0xc => a | b,
                    _ => a & !b,
                };
                self.r[rd] = r;
                if set {
                    self.set_nz(r);
                }
            }
            0x2 | 0x3 | 0x4 | 0x7 => {
                // LSL, LSR, ASR, ROR by register
                let typ = match opc {
                    0x2 => 0,
                    0x3 => 1,
                    0x4 => 2,
                    _ => 3,
                };
                let (v, c) = self.shift_c(a, typ, b & 0xff, false);
                self.r[rd] = v;
                if set {
                    self.set_nz(v);
                    self.set_c(c);
                }
            }
            0x5 => {
                let r = self.add_with_carry(a, b, self.flag(FLAG_C), set);
                self.r[rd] = r;
            }
            0x6 => {
                let r = self.add_with_carry(a, !b, self.flag(FLAG_C), set);
                self.r[rd] = r;
            }
            0x8 => {
                self.alu(0x8, a, b, true, self.flag(FLAG_C));
            }
            0x9 => {
                // RSB #0 (NEG)
                let r = self.add_with_carry(!b, 0, true, set);
                self.r[rd] = r;
            }
            0xa => {
                self.add_with_carry(a, !b, true, true);
            }
            0xb => {
                self.add_with_carry(a, b, false, true);
            }
            0xd => {
                let r = a.wrapping_mul(b);
                self.r[rd] = r;
                if set {
                    self.set_nz(r);
                }
            }
            _ => {
                self.r[rd] = !b;
                if set {
                    self.set_nz(!b);
                }
            }
        }
    }

    fn t16_ldst_reg(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rt = (op & 7) as usize;
        let rn = (op >> 3 & 7) as usize;
        let rm = (op >> 6 & 7) as usize;
        let addr = self.r[rn].wrapping_add(self.r[rm]);
        match op >> 9 & 7 {
            0 => {
                self.store(mem, addr, 4, rt);
            }
            1 => {
                self.store(mem, addr, 2, rt);
            }
            2 => {
                self.store(mem, addr, 1, rt);
            }
            3 => {
                self.load(mem, addr, 1, true, rt);
            }
            4 => {
                self.load(mem, addr, 4, false, rt);
            }
            5 => {
                self.load(mem, addr, 2, false, rt);
            }
            6 => {
                self.load(mem, addr, 1, false, rt);
            }
            _ => {
                self.load(mem, addr, 2, true, rt);
            }
        }
    }

    fn t16_ldst_imm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rt = (op & 7) as usize;
        let rn = (op >> 3 & 7) as usize;
        let imm5 = op >> 6 & 0x1f;
        match op >> 11 & 0x1f {
            0x0c => {
                // STR
                self.store(mem, self.r[rn].wrapping_add(imm5 << 2), 4, rt);
            }
            0x0d => {
                self.load(mem, self.r[rn].wrapping_add(imm5 << 2), 4, false, rt);
            }
            0x0e => {
                self.store(mem, self.r[rn].wrapping_add(imm5), 1, rt);
            }
            0x0f => {
                self.load(mem, self.r[rn].wrapping_add(imm5), 1, false, rt);
            }
            0x10 => {
                self.store(mem, self.r[rn].wrapping_add(imm5 << 1), 2, rt);
            }
            _ => {
                self.load(mem, self.r[rn].wrapping_add(imm5 << 1), 2, false, rt);
            }
        }
    }

    fn t16_ldst_stack_pc(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rt = (op >> 8 & 7) as usize;
        let addr = self.r[13].wrapping_add((op & 0xff) << 2);
        if op & (1 << 11) != 0 {
            self.load(mem, addr, 4, false, rt);
        } else {
            self.store(mem, addr, 4, rt);
        }
    }

    fn t16_misc(&mut self, mem: &mut impl A9Mem, op: u32) {
        match op >> 5 & 0x7f {
            0x00..=0x03 => {
                // ADD SP, #imm
                self.r[13] = self.r[13].wrapping_add((op & 0x7f) << 2);
            }
            0x04..=0x07 => {
                self.r[13] = self.r[13].wrapping_sub((op & 0x7f) << 2);
            }
            0x08..=0x0f | 0x18..=0x1f | 0x48..=0x4f | 0x58..=0x5f => {
                // CBZ / CBNZ
                let rn = (op & 7) as usize;
                let nonzero = op & (1 << 11) != 0;
                if (self.r[rn] != 0) == nonzero {
                    let imm = (op >> 3 & 0x1f) << 1 | (op >> 9 & 1) << 6;
                    self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(imm);
                }
            }
            0x10 | 0x11 => {
                // SXTH / SXTB / UXTH / UXTB
                let rd = (op & 7) as usize;
                let rm = self.r[(op >> 3 & 7) as usize];
                let kind = match op >> 6 & 3 {
                    0 => 3,
                    1 => 2,
                    2 => 7,
                    _ => 6,
                };
                self.r[rd] = extend(kind, rm, 0);
            }
            0x12 | 0x13 | 0x52 | 0x53 => {
                self.t16_push_pop(mem, op);
            }
            0x28..=0x2b => {
                // REV / REV16 / REVSH
                let rd = (op & 7) as usize;
                let v = self.r[(op >> 3 & 7) as usize];
                self.r[rd] = match op >> 6 & 3 {
                    0 => v.swap_bytes(),
                    1 => (v & 0x00ff_00ff) << 8 | (v >> 8 & 0x00ff_00ff),
                    3 => (v as u16).swap_bytes() as i16 as i32 as u32,
                    _ => return self.undefined(op),
                };
            }
            0x32 | 0x33 => {
                // SETEND / CPS / hints: handled minimally
                if op & 0xffe8 == 0xb660 {
                    self.cps(if op & 0x10 != 0 { 3 } else { 2 }, op >> 0 & 7, false, 0);
                }
            }
            0x3a | 0x3b => {
                // hints (NOP, WFI, ...) and IT handled by caller
                if op & 0xf == 0 && op & 0xf0 == 0x30 {
                    self.waiting = true;
                }
            }
            _ => self.undefined(op),
        }
    }

    fn t16_push_pop(&mut self, mem: &mut impl A9Mem, op: u32) {
        let pop = op & (1 << 11) != 0;
        if pop {
            let list = (op & 0xff) | (op >> 8 & 1) << 15;
            self.block_transfer(mem, 13, list, false, true, true, true, false);
        } else {
            let list = (op & 0xff) | (op >> 8 & 1) << 14;
            self.block_transfer(mem, 13, list, true, false, true, false, false);
        }
    }

    fn t16_ldm_stm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 8 & 7) as usize;
        let list = op & 0xff;
        let load = op & (1 << 11) != 0;
        // Writeback unless Rn is in a load list.
        let wb = !(load && list & (1 << rn) != 0);
        self.block_transfer(mem, rn, list, false, true, wb, load, false);
    }

    fn t16_branch(&mut self, op: u32) {
        if op >> 8 & 0xf == 0xf {
            // SVC
            let ret = self.next_pc();
            self.exception(VEC_SVC, ret);
            return;
        }
        if op >> 8 & 0xf == 0xe {
            return self.undefined(op);
        }
        if op & 0x0800 == 0 {
            // Conditional branch
            let cond = op >> 8 & 0xf;
            if self.cond_passed(cond) {
                let off = ((op & 0xff) << 24) as i32 >> 23;
                self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
            }
        } else {
            // Unconditional branch
            let off = ((op & 0x7ff) << 21) as i32 >> 20;
            self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
        }
    }

    // ---- Thumb-2 ----

    pub(super) fn exec_thumb32(&mut self, mem: &mut impl A9Mem, op: u32) {
        match op >> 11 & 0x1f {
            0x1d => {
                // 0b11101
                match op >> 9 & 3 {
                    0 => {
                        if op & (1 << 22) != 0 {
                            self.t32_ldst_dual_exclusive(mem, op);
                        } else {
                            self.t32_ldm_stm(mem, op);
                        }
                    }
                    1 => self.t32_data_shifted(op),
                    _ => self.coproc_t32(mem, op),
                }
            }
            0x1e => {
                if op & (1 << 15) != 0 {
                    self.t32_branch(op);
                } else if op & (1 << 25) != 0 {
                    self.t32_data_plain_imm(op);
                } else {
                    self.t32_data_mod_imm(op);
                }
            }
            _ => {
                // 0b11111
                match op >> 9 & 3 {
                    0 => {
                        if op & (1 << 4) != 0 {
                            self.t32_ldst_reg_signed(mem, op);
                        } else {
                            self.t32_ldst_single(mem, op);
                        }
                    }
                    1 => self.t32_data_reg(op),
                    2 => self.t32_multiply(op),
                    _ => self.coproc_t32(mem, op),
                }
            }
        }
    }

    /// Modified immediate (T32 data processing).
    fn t32_data_mod_imm(&mut self, op: u32) {
        let opc = op >> 21 & 0xf;
        let s = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let (imm, carry) = self.thumb_expand_c(op);
        let a = self.r[rn];
        let set = s;
        if let Some(r) = self.alu(opc, a, imm, set, carry) {
            if rd == 15 {
                self.bx_write_pc(r);
            } else {
                self.r[rd] = r;
            }
        }
    }

    /// The ThumbExpandImm_C 12-bit immediate (i:imm3:imm8).
    fn thumb_expand_c(&self, op: u32) -> (u32, bool) {
        let imm12 = (op >> 15 & 1) << 11 | (op >> 4 & 0x700) | (op & 0xff);
        if imm12 >> 10 == 0 {
            let byte = imm12 & 0xff;
            let v = match imm12 >> 8 & 3 {
                0 => byte,
                1 => byte << 16 | byte,
                2 => byte << 24 | byte << 8,
                _ => byte << 24 | byte << 16 | byte << 8 | byte,
            };
            (v, self.flag(FLAG_C))
        } else {
            let r = (0x80 | (imm12 & 0x7f)).rotate_right(imm12 >> 7);
            (r, r >> 31 != 0)
        }
    }

    /// Plain binary immediate (MOVW/MOVT, ADD/SUB wide, bitfields, SAT, ...).
    fn t32_data_plain_imm(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let imm12 = (op >> 15 & 1) << 11 | (op >> 4 & 0x700) | (op & 0xff);
        match op >> 20 & 0x1f {
            0x00 => {
                // ADDW / ADR
                let a = if rn == 15 { self.cur_pc.wrapping_add(4) & !3 } else { self.r[rn] };
                self.r[rd] = a.wrapping_add(imm12);
            }
            0x0a => {
                let a = if rn == 15 { self.cur_pc.wrapping_add(4) & !3 } else { self.r[rn] };
                self.r[rd] = a.wrapping_sub(imm12);
            }
            0x04 => {
                self.r[rd] = (op >> 4 & 0xf000) | imm12;
            }
            0x0c => {
                self.r[rd] = (self.r[rd] & 0xffff) | ((op >> 4 & 0xf000) | imm12) << 16;
            }
            0x10 | 0x12 => {
                // SSAT / SSAT16 / SBFX
                self.t32_bitfield(op, true);
            }
            0x14 | 0x16 => {
                // SBFX / BFI / BFC
                self.t32_bitfield(op, true);
            }
            0x18 | 0x1a => {
                self.t32_bitfield(op, false);
            }
            0x1c | 0x1e => {
                self.t32_bitfield(op, false);
            }
            _ => self.undefined(op),
        }
    }

    fn t32_bitfield(&mut self, op: u32, signed: bool) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let lsb = (op >> 10 & 0x1c) | (op >> 6 & 3);
        let top = op >> 16 & 0xf;
        match op >> 20 & 0x1f {
            0x10 | 0x12 | 0x18 | 0x1a => {
                // SSAT / USAT (with shift) or SSAT16/USAT16 when sh form differs
                let sat_bits = (op & 0x1f) + if signed { 1 } else { 0 };
                let typ = (op >> 20 & 1) * 2;
                let sh = (op >> 10 & 0x1c) | (op >> 6 & 3);
                let (v, _) = self.shift_c(self.r[rn], typ, sh, true);
                self.r[rd] = self.saturate(v as i32 as i64, sat_bits, !signed);
            }
            0x14 | 0x1c => {
                // SBFX / UBFX
                let width = (op & 0x1f) + 1;
                self.r[rd] = bitfield_extract(self.r[rn], lsb, width, signed);
            }
            0x16 => {
                // BFI / BFC
                let msb = op & 0x1f;
                let src = if rn == 15 { 0 } else { self.r[rn] };
                self.r[rd] = bitfield_insert(self.r[rd], src, lsb, msb);
            }
            _ => {
                let _ = top;
                self.undefined(op);
            }
        }
    }

    fn t32_data_shifted(&mut self, op: u32) {
        let opc = op >> 21 & 0xf;
        let s = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let typ = op >> 4 & 3;
        let amount = (op >> 10 & 0x1c) | (op >> 6 & 3);
        let (b, carry) = self.shift_c(self.r[rm], typ, amount, true);
        // TST/TEQ/CMN/CMP with Rd=PC are the flag-only forms.
        if let Some(r) = self.alu(opc, self.r[rn], b, s, carry) {
            if rd == 15 {
                self.bx_write_pc(r);
            } else {
                self.r[rd] = r;
            }
        }
    }

    fn t32_data_reg(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let op1 = op >> 20 & 0xf;
        let op2 = op >> 4 & 0xf;
        if op2 & 0x8 == 0 && op1 & 0x8 == 0 {
            // Register-controlled shift
            let typ = op1 >> 1 & 3;
            let (v, c) = self.shift_c(self.r[rn], typ, self.r[rm] & 0xff, false);
            self.r[rd] = v;
            if op1 & 1 != 0 {
                self.set_nz(v);
                self.set_c(c);
            }
            return;
        }
        if op2 & 0x8 != 0 {
            // SXTAB, UXTB, etc. (bits 7:4 = 1xxx)
            if op1 & 0x8 == 0 {
                let rot = (op >> 4 & 3) * 8;
                let v = self.r[rm].rotate_right(rot);
                let kind = match op1 & 7 {
                    0 => 0,
                    1 => 4,
                    2 => 3,
                    3 => 7,
                    4 => 2,
                    _ => 6,
                };
                let a = if rn == 15 { 0 } else { self.r[rn] };
                self.r[rd] = extend(kind, v, a);
                return;
            }
            // Misc: QADD, REV, CLZ, SEL, ...
            self.t32_misc(op, op1 & 7, op2 & 7);
            return;
        }
        // Parallel add/sub
        let kind = match op1 & 7 {
            1 => 1,
            2 => 3,
            4 => 5,
            5 => 6,
            6 => 7,
            _ => 2,
        };
        let pop = match op2 & 7 {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4 => 4,
            _ => 7,
        };
        if let Some(r) = self.parallel_add_sub(kind, pop, self.r[rn], self.r[rm]) {
            self.r[rd] = r;
        } else {
            self.undefined(op);
        }
    }

    fn t32_misc(&mut self, op: u32, op1: u32, op2: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let (a, b) = (self.r[rn], self.r[rm]);
        match (op1, op2) {
            (0, 0) => self.r[rd] = a.swap_bytes(),
            (0, 1) => self.r[rd] = (a & 0x00ff_00ff) << 8 | (a >> 8 & 0x00ff_00ff),
            (0, 2) => self.r[rd] = a.reverse_bits(),
            (0, 3) => self.r[rd] = (a as u16).swap_bytes() as i16 as i32 as u32,
            (1, 0) => self.r[rd] = self.sel_ge(self.r[rn], self.r[rm]),
            (2, 0) => self.r[rd] = self.r[rm].leading_zeros(),
            (0, _) => {
                // QADD, QSUB, QDADD, QDSUB (op2 = 0..3 already taken; here saturating)
                let r = match op2 {
                    _ => self.sat_add(a as i32, b as i32),
                };
                self.r[rd] = r as u32;
            }
            _ => self.undefined(op),
        }
    }

    fn sel_ge(&self, a: u32, b: u32) -> u32 {
        let ge = self.cpsr >> 16 & 0xf;
        (0..4).fold(0, |r, i| r | if ge >> i & 1 != 0 { a } else { b } & (0xff << (8 * i)))
    }

    fn t32_multiply(&mut self, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let ra = (op >> 12 & 0xf) as usize;
        let rd = (op >> 8 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let op1 = op >> 20 & 7;
        let op2 = op >> 4 & 0xf;
        let (a, b) = (self.r[rn], self.r[rm]);
        match op1 {
            0 if op2 == 0 => {
                // MLA / MUL
                let p = a.wrapping_mul(b);
                self.r[rd] = if ra == 15 { p } else { p.wrapping_add(self.r[ra]) };
            }
            0 if op2 == 1 => {
                let p = a.wrapping_mul(b);
                self.r[rd] = self.r[ra].wrapping_sub(p);
            }
            1 => {
                // SMLABB family and SMULBB
                let x = op2 & 1 != 0;
                let y = op2 & 2 != 0;
                let half = |v: u32, top: bool| if top { (v >> 16) as i16 as i32 } else { v as i16 as i32 };
                let p = half(a, x).wrapping_mul(half(b, y));
                self.r[rd] = if ra == 15 {
                    p as u32
                } else {
                    let (r, o) = p.overflowing_add(self.r[ra] as i32);
                    if o {
                        self.cpsr |= FLAG_Q;
                    }
                    r as u32
                };
            }
            2 | 3 | 4 | 5 | 6 => {
                self.t32_signed_mul(op, op1, op2, rn, ra, rd, rm);
            }
            _ => self.undefined(op),
        }
    }

    fn t32_signed_mul(&mut self, op: u32, op1: u32, op2: u32, rn: usize, ra: usize, rd: usize, rm: usize) {
        let (a, b) = (self.r[rn], self.r[rm]);
        match op1 {
            2 => {
                // SMLAD / SMUAD / SMLSD / SMUSD
                let swap = op2 & 1 != 0;
                let bb = if swap { b.rotate_right(16) } else { b };
                let p1 = (a as i16 as i32) * (bb as i16 as i32);
                let p2 = ((a >> 16) as i16 as i32) * ((bb >> 16) as i16 as i32);
                let sub = op & (1 << 22) != 0;
                let sum = if sub { p1 as i64 - p2 as i64 } else { p1 as i64 + p2 as i64 };
                let acc = if ra == 15 { 0 } else { self.r[ra] as i32 as i64 };
                self.r[rd] = (sum + acc) as u32;
            }
            3 if op2 == 15 => {
                // SDIV
                self.r[rd] = sdiv(a, b);
            }
            5 => {
                // SMMLA / SMMUL / SMMLS
                let p = (a as i32 as i64) * (b as i32 as i64);
                let round = if op2 & 1 != 0 { 0x8000_0000 } else { 0 };
                let acc = if ra == 15 { 0 } else { (self.r[ra] as i64) << 32 };
                let r = if op & (1 << 22) != 0 { acc.wrapping_sub(p) } else { acc.wrapping_add(p) };
                self.r[rd] = (r.wrapping_add(round) >> 32) as u32;
            }
            _ if op1 == 3 => {
                // UDIV (op1=3, but signed above handled SDIV): distinguished by bit 21
                self.r[rd] = if b == 0 { 0 } else { a / b };
            }
            _ => self.undefined(op),
        }
    }

    fn t32_ldm_stm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let up = op & (1 << 23) != 0;
        let before = op & (1 << 24) != 0;
        let list = op & 0xdfff;
        if op >> 20 & 0x7f == 0b0000100 || op >> 20 & 0x7f == 0b0010010 {
            // SRS / RFE encodings fall here too; keep it simple via LDM/STM.
        }
        self.block_transfer(mem, rn, list, before, up, w, l, false);
    }

    fn t32_ldst_dual_exclusive(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let rt2 = (op >> 8 & 0xf) as usize;
        let op3 = op >> 4 & 0xf;
        if op & (1 << 22) == 0 {
            // LDREX / STREX (word) and byte/half/dual exclusives
            let addr = self.r[rn].wrapping_add((op & 0xff) << 2);
            if op & (1 << 20) != 0 {
                self.load_exclusive(mem, addr, 4, rt, rt2);
            } else {
                self.store_exclusive(mem, addr, 4, rt2, rt, rt + 1);
            }
            return;
        }
        if op3 >= 4 && op & (1 << 20) != 0 {
            // LDREXB/H/D, STREXB/H/D (addr = [Rn], no offset)
            let addr = self.r[rn];
            let size = match op3 {
                4 => 1,
                5 => 2,
                _ => 8,
            };
            let rd = (op & 0xf) as usize;
            if op & (1 << 20) != 0 && op3 & 0x8 == 0 {
                // the load/store split is by bit 20 already; handle generically
            }
            self.load_exclusive(mem, addr, size, rt, rt2);
            let _ = rd;
            return;
        }
        // LDRD / STRD (immediate)
        let imm = (op & 0xff) << 2;
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let w = op & (1 << 21) != 0;
        let base = if rn == 15 { self.cur_pc.wrapping_add(4) & !3 } else { self.r[rn] };
        let offset_addr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
        let addr = if p { offset_addr } else { base };
        let ok = if op & (1 << 20) != 0 {
            self.load_dual(mem, addr, rt, rt2)
        } else {
            self.store_dual(mem, addr, rt, rt2)
        };
        if ok && (!p || w) && rn != 15 {
            self.r[rn] = offset_addr;
        }
    }

    fn t32_ldst_single(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let size = 1 << (op >> 21 & 3);
        let load = op & (1 << 20) != 0;
        if rn == 15 {
            // Literal
            let addr = (self.cur_pc.wrapping_add(4) & !3).wrapping_add(op & 0xfff);
            let addr = if op & (1 << 23) != 0 { addr } else { (self.cur_pc.wrapping_add(4) & !3).wrapping_sub(op & 0xfff) };
            self.load(mem, addr, size, false, rt);
            return;
        }
        let (addr, offset_addr, wb) = if op & (1 << 23) != 0 {
            // Positive 12-bit immediate, pre-indexed, no writeback.
            let a = self.r[rn].wrapping_add(op & 0xfff);
            (a, a, false)
        } else if op & 0x800 != 0 {
            // 8-bit immediate with P/U/W.
            let imm = op & 0xff;
            let p = op & (1 << 10) != 0;
            let u = op & (1 << 9) != 0;
            let w = op & (1 << 8) != 0;
            let base = self.r[rn];
            let off = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
            (if p { off } else { base }, off, !p || w)
        } else {
            // Register offset.
            let rm = (op & 0xf) as usize;
            let sh = op >> 4 & 3;
            let a = self.r[rn].wrapping_add(self.r[rm] << sh);
            (a, a, false)
        };
        let ok = if load { self.load(mem, addr, size, false, rt) } else { self.store(mem, addr, size, rt) };
        if ok && wb && !(load && rn == rt) {
            self.r[rn] = offset_addr;
        }
    }

    fn t32_ldst_reg_signed(&mut self, mem: &mut impl A9Mem, op: u32) {
        // LDRSB/LDRSH (and PLI/PLD for Rt=15) — immediate or register.
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let size = 1 << (op >> 21 & 1);
        if rt == 15 {
            return; // preload hint
        }
        let addr = if rn == 15 {
            let base = self.cur_pc.wrapping_add(4) & !3;
            if op & (1 << 23) != 0 { base.wrapping_add(op & 0xfff) } else { base.wrapping_sub(op & 0xfff) }
        } else if op & (1 << 23) != 0 {
            self.r[rn].wrapping_add(op & 0xfff)
        } else if op & 0x800 != 0 {
            let imm = op & 0xff;
            if op & (1 << 9) != 0 { self.r[rn].wrapping_add(imm) } else { self.r[rn].wrapping_sub(imm) }
        } else {
            let rm = (op & 0xf) as usize;
            self.r[rn].wrapping_add(self.r[rm] << (op >> 4 & 3))
        };
        self.load(mem, addr, size, true, rt);
    }

    fn t32_branch(&mut self, op: u32) {
        let op2 = op >> 12 & 7;
        if op2 & 5 == 0 {
            // B<c>.W (conditional) or MSR/MRS/misc (op2 = 0b000)
            if op & 0x3800_0000 == 0x3800_0000 {
                // Not a branch: fall through to system handling below.
            }
            if op >> 23 & 0x3f == 0x3b {
                // Miscellaneous control: DSB/DMB/ISB/CLREX
                if op & 0xf0 == 0x40 {
                    self.exclusive = None;
                }
                return;
            }
            if op >> 20 & 0x7f == 0x3e {
                // MRS
                let rd = (op >> 8 & 0xf) as usize;
                self.r[rd] = if op & (1 << 20) != 0 { self.spsr() } else { self.cpsr };
                return;
            }
            if op >> 20 & 0x7f == 0x38 || op >> 20 & 0x7f == 0x3c {
                // MSR
                let rn = (op >> 16 & 0xf) as usize;
                self.msr(op & (1 << 20) != 0, op >> 8 & 0xf, self.r[rn]);
                return;
            }
            if op & 0xf000 == 0 && op >> 23 & 0x3f == 0x3d {
                // conditional branch below still handled
            }
            // Conditional branch
            let cond = op >> 22 & 0xf;
            if cond < 0xe {
                if self.cond_passed(cond) {
                    let imm = (op >> 16 & 0x3f) << 12
                        | (op & 0x7ff) << 1
                        | (op >> 13 & 1) << 18
                        | (op >> 11 & 1) << 19
                        | (op >> 26 & 1) << 20;
                    let off = (imm << 11) as i32 >> 11;
                    self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
                }
                return;
            }
            return self.undefined(op);
        }
        // B.W / BL / BLX
        let s = op >> 26 & 1;
        let j1 = op >> 13 & 1;
        let j2 = op >> 11 & 1;
        let i1 = 1 ^ (j1 ^ s);
        let i2 = 1 ^ (j2 ^ s);
        let imm = s << 24 | i1 << 23 | i2 << 22 | (op >> 16 & 0x3ff) << 12 | (op & 0x7ff) << 1;
        let off = (imm << 7) as i32 >> 7;
        let target = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
        self.r[14] = self.cur_pc.wrapping_add(4) | 1;
        if op2 & 1 == 0 {
            // BLX: to ARM state
            self.cpsr &= !FLAG_T;
            self.r[15] = target & !3;
        } else {
            self.r[15] = target;
        }
    }

    fn coproc_t32(&mut self, mem: &mut impl A9Mem, op: u32) {
        let cp = op >> 8 & 0xf;
        if cp == 10 || cp == 11 {
            if op >> 25 & 7 == 0b110 {
                self.vfp_ldst(mem, op);
            } else {
                self.vfp_op(op);
            }
            return;
        }
        if cp == 14 {
            // Debug coprocessor: MRC reads zero.
            if op & (1 << 20) != 0 && op & 0x10 != 0 {
                let rt = (op >> 12 & 0xf) as usize;
                if rt != 15 {
                    self.r[rt] = 0;
                }
            }
            return;
        }
        if cp == 15 && op & 0x10 != 0 {
            let read = op & (1 << 20) != 0;
            let rt = (op >> 12 & 0xf) as usize;
            let (opc1, crn, crm, opc2) = (op >> 21 & 7, op >> 16 & 0xf, op & 0xf, op >> 5 & 7);
            let mut v = if read { 0 } else { self.r[rt] };
            if self.cp15(read, opc1, crn, crm, opc2, &mut v) {
                if read && rt != 15 {
                    self.r[rt] = v;
                }
                return;
            }
        }
        self.undefined(op);
    }
}
