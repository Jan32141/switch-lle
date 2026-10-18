//! Thumb (16-bit) instruction set of the ARM7TDMI.

use super::*;

impl Arm7 {
    /// Register read in Thumb state (PC reads as current + 4).
    #[inline]
    fn reg_t(&self, n: usize) -> u32 {
        if n == 15 {
            self.cur_pc.wrapping_add(4)
        } else {
            self.r[n]
        }
    }

    pub(super) fn exec_thumb(&mut self, bus: &mut Bus, op: u16) {
        let op32 = op as u32;
        match op >> 11 {
            // Format 1: move shifted register
            0b00000..=0b00010 => {
                let typ = (op32 >> 11) & 3;
                let amount = (op32 >> 6) & 0x1f;
                let rs = ((op >> 3) & 7) as usize;
                let rd = (op & 7) as usize;
                let (v, c) = self.shift(self.r[rs], typ, amount, true);
                self.r[rd] = v;
                self.set_nz(v);
                self.set_c(c);
            }
            // Format 2: add/subtract
            0b00011 => {
                let imm = op & (1 << 10) != 0;
                let sub = op & (1 << 9) != 0;
                let rn_or_imm = ((op >> 6) & 7) as u32;
                let rs = ((op >> 3) & 7) as usize;
                let rd = (op & 7) as usize;
                let b = if imm { rn_or_imm } else { self.r[rn_or_imm as usize] };
                let a = self.r[rs];
                self.r[rd] =
                    if sub { self.sub_with_flags(a, b, true, true) } else { self.add_with_flags(a, b, false, true) };
            }
            // Format 3: move/compare/add/subtract immediate
            0b00100..=0b00111 => {
                let rd = ((op >> 8) & 7) as usize;
                let imm = op32 & 0xff;
                match (op >> 11) & 3 {
                    0 => {
                        self.r[rd] = imm;
                        self.set_nz(imm);
                    }
                    1 => {
                        self.sub_with_flags(self.r[rd], imm, true, true);
                    }
                    2 => self.r[rd] = self.add_with_flags(self.r[rd], imm, false, true),
                    _ => self.r[rd] = self.sub_with_flags(self.r[rd], imm, true, true),
                }
            }
            0b01000 => {
                if op & (1 << 10) == 0 {
                    self.thumb_alu(op);
                } else {
                    self.thumb_hireg(op);
                }
            }
            // Format 6: PC-relative load
            0b01001 => {
                let rd = ((op >> 8) & 7) as usize;
                let addr = (self.cur_pc.wrapping_add(4) & !3).wrapping_add((op32 & 0xff) << 2);
                self.r[rd] = bus.read(addr as u64, 4, REQ_BPMP) as u32;
            }
            // Formats 7/8: load/store with register offset
            0b01010 | 0b01011 => {
                let ro = ((op >> 6) & 7) as usize;
                let rb = ((op >> 3) & 7) as usize;
                let rd = (op & 7) as usize;
                let addr = self.r[rb].wrapping_add(self.r[ro]);
                if op & (1 << 9) == 0 {
                    // Format 7: L B
                    match (op >> 10) & 3 {
                        0 => bus.write((addr & !3) as u64, 4, self.r[rd] as u64, REQ_BPMP),
                        1 => bus.write(addr as u64, 1, (self.r[rd] & 0xff) as u64, REQ_BPMP),
                        2 => self.r[rd] = self.read_word_rotated(bus, addr),
                        _ => self.r[rd] = bus.read(addr as u64, 1, REQ_BPMP) as u32,
                    }
                } else {
                    // Format 8: H S
                    match (op >> 10) & 3 {
                        0 => bus.write((addr & !1) as u64, 2, (self.r[rd] & 0xffff) as u64, REQ_BPMP),
                        1 => self.r[rd] = bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32,
                        2 => {
                            let h = bus.read((addr & !1) as u64, 2, REQ_BPMP) as u32;
                            self.r[rd] = if addr & 1 != 0 { h.rotate_right(8) } else { h };
                        }
                        _ => {
                            self.r[rd] = if addr & 1 != 0 {
                                bus.read(addr as u64, 1, REQ_BPMP) as u8 as i8 as i32 as u32
                            } else {
                                bus.read(addr as u64, 2, REQ_BPMP) as u16 as i16 as i32 as u32
                            }
                        }
                    }
                }
            }
            // Format 9: load/store with immediate offset
            0b01100..=0b01111 => {
                let byte = op & (1 << 12) != 0;
                let load = op & (1 << 11) != 0;
                let off = (op32 >> 6) & 0x1f;
                let rb = ((op >> 3) & 7) as usize;
                let rd = (op & 7) as usize;
                if byte {
                    let addr = self.r[rb].wrapping_add(off);
                    if load {
                        self.r[rd] = bus.read(addr as u64, 1, REQ_BPMP) as u32;
                    } else {
                        bus.write(addr as u64, 1, (self.r[rd] & 0xff) as u64, REQ_BPMP);
                    }
                } else {
                    let addr = self.r[rb].wrapping_add(off << 2);
                    if load {
                        self.r[rd] = self.read_word_rotated(bus, addr);
                    } else {
                        bus.write((addr & !3) as u64, 4, self.r[rd] as u64, REQ_BPMP);
                    }
                }
            }
            // Format 10: load/store halfword
            0b10000 | 0b10001 => {
                let load = op & (1 << 11) != 0;
                let off = ((op32 >> 6) & 0x1f) << 1;
                let rb = ((op >> 3) & 7) as usize;
                let rd = (op & 7) as usize;
                let addr = self.r[rb].wrapping_add(off);
                if load {
                    let h = bus.read((addr & !1) as u64, 2, REQ_BPMP) as u32;
                    self.r[rd] = if addr & 1 != 0 { h.rotate_right(8) } else { h };
                } else {
                    bus.write((addr & !1) as u64, 2, (self.r[rd] & 0xffff) as u64, REQ_BPMP);
                }
            }
            // Format 11: SP-relative load/store
            0b10010 | 0b10011 => {
                let load = op & (1 << 11) != 0;
                let rd = ((op >> 8) & 7) as usize;
                let addr = self.r[13].wrapping_add((op32 & 0xff) << 2);
                if load {
                    self.r[rd] = self.read_word_rotated(bus, addr);
                } else {
                    bus.write((addr & !3) as u64, 4, self.r[rd] as u64, REQ_BPMP);
                }
            }
            // Format 12: load address
            0b10100 | 0b10101 => {
                let rd = ((op >> 8) & 7) as usize;
                let imm = (op32 & 0xff) << 2;
                self.r[rd] = if op & (1 << 11) != 0 {
                    self.r[13].wrapping_add(imm)
                } else {
                    (self.cur_pc.wrapping_add(4) & !3).wrapping_add(imm)
                };
            }
            0b10110 | 0b10111 => {
                if op & 0x0f00 == 0x0000 {
                    // Format 13: add offset to SP
                    let imm = (op32 & 0x7f) << 2;
                    self.r[13] =
                        if op & 0x80 != 0 { self.r[13].wrapping_sub(imm) } else { self.r[13].wrapping_add(imm) };
                } else if op & 0x0600 == 0x0400 {
                    // Format 14: push/pop
                    self.thumb_push_pop(bus, op);
                } else {
                    self.undefined(bus, op32);
                }
            }
            // Format 15: multiple load/store
            0b11000 | 0b11001 => {
                let load = op & (1 << 11) != 0;
                let rb = ((op >> 8) & 7) as usize;
                let list = op32 & 0xff;
                let mut addr = self.r[rb];
                if list == 0 {
                    // ARMv4: transfers PC, base += 0x40
                    if load {
                        self.r[15] = bus.read(addr as u64, 4, REQ_BPMP) as u32 & !1;
                    } else {
                        bus.write(addr as u64, 4, self.cur_pc.wrapping_add(6) as u64, REQ_BPMP);
                    }
                    self.r[rb] = addr.wrapping_add(0x40);
                    return;
                }
                let final_addr = addr.wrapping_add(4 * list.count_ones());
                let first = list.trailing_zeros() as usize;
                for i in 0..8 {
                    if list & (1 << i) != 0 {
                        if load {
                            self.r[i] = bus.read(addr as u64, 4, REQ_BPMP) as u32;
                        } else {
                            let v = if i == rb && i != first { final_addr } else { self.r[i] };
                            bus.write(addr as u64, 4, v as u64, REQ_BPMP);
                        }
                        addr = addr.wrapping_add(4);
                    }
                }
                if !(load && list & (1 << rb) != 0) {
                    self.r[rb] = final_addr;
                }
            }
            // Formats 16/17: conditional branch / SWI
            0b11010 | 0b11011 => {
                let cond = (op32 >> 8) & 0xf;
                if cond == 0xf {
                    let ret = self.cur_pc.wrapping_add(2);
                    self.exception(bus, VEC_SWI, ret);
                } else if cond == 0xe {
                    self.undefined(bus, op32);
                } else if self.cond_passed(cond) {
                    let off = ((op32 & 0xff) as u8 as i8 as i32) << 1;
                    self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
                }
            }
            // Format 18: unconditional branch
            0b11100 => {
                let off = (((op32 & 0x7ff) << 21) as i32) >> 20;
                self.r[15] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
            }
            // Format 19: long branch with link
            0b11110 => {
                let off = (((op32 & 0x7ff) << 21) as i32) >> 9;
                self.r[14] = self.cur_pc.wrapping_add(4).wrapping_add(off as u32);
            }
            0b11111 => {
                let target = self.r[14].wrapping_add((op32 & 0x7ff) << 1);
                self.r[14] = self.cur_pc.wrapping_add(2) | 1;
                self.r[15] = target & !1;
            }
            _ => self.undefined(bus, op32), // 0b11101: BLX suffix (ARMv5)
        }
    }

    fn thumb_alu(&mut self, op: u16) {
        let rs = ((op >> 3) & 7) as usize;
        let rd = (op & 7) as usize;
        let a = self.r[rd];
        let b = self.r[rs];
        let c = self.cpsr & FLAG_C != 0;
        match (op >> 6) & 0xf {
            0x0 => {
                let v = a & b;
                self.r[rd] = v;
                self.set_nz(v);
            }
            0x1 => {
                let v = a ^ b;
                self.r[rd] = v;
                self.set_nz(v);
            }
            0x2 | 0x3 | 0x4 | 0x7 => {
                let typ = match (op >> 6) & 0xf {
                    0x2 => 0,
                    0x3 => 1,
                    0x4 => 2,
                    _ => 3,
                };
                let (v, carry) = self.shift(a, typ, b & 0xff, false);
                self.r[rd] = v;
                self.set_nz(v);
                self.set_c(carry);
            }
            0x5 => self.r[rd] = self.add_with_flags(a, b, c, true),
            0x6 => self.r[rd] = self.sub_with_flags(a, b, c, true),
            0x8 => {
                self.set_nz(a & b);
            }
            0x9 => self.r[rd] = self.sub_with_flags(0, b, true, true),
            0xa => {
                self.sub_with_flags(a, b, true, true);
            }
            0xb => {
                self.add_with_flags(a, b, false, true);
            }
            0xc => {
                let v = a | b;
                self.r[rd] = v;
                self.set_nz(v);
            }
            0xd => {
                let v = a.wrapping_mul(b);
                self.r[rd] = v;
                self.set_nz(v);
            }
            0xe => {
                let v = a & !b;
                self.r[rd] = v;
                self.set_nz(v);
            }
            _ => {
                let v = !b;
                self.r[rd] = v;
                self.set_nz(v);
            }
        }
    }

    fn thumb_hireg(&mut self, op: u16) {
        let h1 = (op >> 7) & 1;
        let h2 = (op >> 6) & 1;
        let rd = ((op & 7) | (h1 << 3)) as usize;
        let rs = (((op >> 3) & 7) | (h2 << 3)) as usize;
        let b = self.reg_t(rs);
        match (op >> 8) & 3 {
            0 => {
                let v = self.reg_t(rd).wrapping_add(b);
                if rd == 15 {
                    self.r[15] = v & !1;
                } else {
                    self.r[rd] = v;
                }
            }
            1 => {
                self.sub_with_flags(self.reg_t(rd), b, true, true);
            }
            2 => {
                if rd == 15 {
                    self.r[15] = b & !1;
                } else {
                    self.r[rd] = b;
                }
            }
            _ => {
                // BX
                if b & 1 != 0 {
                    self.r[15] = b & !1;
                } else {
                    self.cpsr &= !FLAG_T;
                    self.r[15] = b & !3;
                }
            }
        }
    }

    fn thumb_push_pop(&mut self, bus: &mut Bus, op: u16) {
        let pop = op & (1 << 11) != 0;
        let extra = op & (1 << 8) != 0; // LR on push, PC on pop
        let list = (op & 0xff) as u32;
        if pop {
            let mut sp = self.r[13];
            for i in 0..8 {
                if list & (1 << i) != 0 {
                    self.r[i] = bus.read(sp as u64, 4, REQ_BPMP) as u32;
                    sp = sp.wrapping_add(4);
                }
            }
            if extra {
                // ARMv4T: POP {pc} does not interwork
                self.r[15] = bus.read(sp as u64, 4, REQ_BPMP) as u32 & !1;
                sp = sp.wrapping_add(4);
            }
            self.r[13] = sp;
        } else {
            let n = list.count_ones() + extra as u32;
            let mut sp = self.r[13].wrapping_sub(4 * n);
            self.r[13] = sp;
            for i in 0..8 {
                if list & (1 << i) != 0 {
                    bus.write(sp as u64, 4, self.r[i] as u64, REQ_BPMP);
                    sp = sp.wrapping_add(4);
                }
            }
            if extra {
                bus.write(sp as u64, 4, self.r[14] as u64, REQ_BPMP);
            }
        }
    }
}
