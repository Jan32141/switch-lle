//! ARM (A32) instructions, and the operations Thumb shares with them.

use super::*;

impl A9 {
    /// Register as an operand (PC reads as the instruction address + 8 in
    /// ARM state, + 4 in Thumb state).
    #[inline]
    pub(super) fn reg(&self, n: usize) -> u32 {
        if n == 15 {
            self.cur_pc.wrapping_add(if self.thumb() { 4 } else { 8 })
        } else {
            self.r[n]
        }
    }

    /// Write a register from a data processing result in ARM state.
    fn arm_write_alu(&mut self, rd: usize, v: u32, s: bool) {
        if rd == 15 {
            if s {
                self.exception_return(v);
            } else {
                self.bx_write_pc(v);
            }
        } else {
            self.r[rd] = v;
        }
    }

    pub(super) fn exec_arm(&mut self, mem: &mut impl A9Mem, op: u32) {
        match op >> 25 & 7 {
            0b000 => self.arm_group0(mem, op),
            0b001 => self.arm_group1(op),
            0b010 => self.arm_ldst_word(mem, op, op & 0xfff),
            0b011 => {
                if op & 0x10 != 0 {
                    self.arm_media(op);
                } else {
                    let (off, _) = self.shift_c(self.reg((op & 0xf) as usize), op >> 5 & 3, op >> 7 & 0x1f, true);
                    self.arm_ldst_word(mem, op, off);
                }
            }
            0b100 => self.arm_ldm_stm(mem, op),
            0b101 => {
                if op & (1 << 24) != 0 {
                    self.r[14] = self.cur_pc.wrapping_add(4);
                }
                let off = ((op << 8) as i32 >> 6) as u32;
                self.r[15] = self.cur_pc.wrapping_add(8).wrapping_add(off);
            }
            0b110 => self.coproc_dispatch(mem, op),
            _ => {
                if op & (1 << 24) != 0 {
                    // SVC
                    let ret = self.next_pc();
                    self.exception(VEC_SVC, ret);
                } else {
                    self.coproc(op);
                }
            }
        }
    }

    fn arm_group0(&mut self, mem: &mut impl A9Mem, op: u32) {
        if op & 0x0ff0_0000 == 0x0120_0000 && (1..=3).contains(&(op >> 4 & 0xf)) && op & 0x000f_ff00 == 0x000f_ff00 {
            // BX, BXJ (as BX), BLX (register)
            let t = self.reg((op & 0xf) as usize);
            if op & 0x20 != 0 {
                self.r[14] = self.cur_pc.wrapping_add(4);
            }
            self.bx_write_pc(t);
        } else if op & 0x0fff_0ff0 == 0x016f_0f10 {
            let rd = (op >> 12 & 0xf) as usize;
            self.r[rd] = self.r[(op & 0xf) as usize].leading_zeros();
        } else if op & 0x0f00_00f0 == 0x0000_0090 {
            self.arm_multiply(op);
        } else if op & 0x0fb0_0ff0 == 0x0100_0090 {
            // SWP / SWPB
            let (rn, rt, rt2) = ((op >> 16 & 0xf) as usize, (op >> 12 & 0xf) as usize, (op & 0xf) as usize);
            let size = if op & (1 << 22) != 0 { 1 } else { 4 };
            let addr = self.r[rn];
            let Ok(old) = self.read_mem(mem, addr, size) else { return };
            let v = self.r[rt2];
            if self.write_mem(mem, addr, size, v).is_ok() {
                self.r[rt] = old;
            }
        } else if op & 0x0f80_00f0 == 0x0180_0090 {
            self.arm_exclusive(mem, op);
        } else if op & 0x90 == 0x90 && op & 0x60 != 0 {
            self.arm_extra_ldst(mem, op);
        } else if op & 0x0f90_0000 == 0x0100_0000 {
            self.arm_misc(op);
        } else {
            let rm = (op & 0xf) as usize;
            let typ = op >> 5 & 3;
            let (b, c) = if op & 0x10 != 0 {
                let amount = self.r[(op >> 8 & 0xf) as usize] & 0xff;
                self.shift_c(self.reg(rm), typ, amount, false)
            } else {
                self.shift_c(self.reg(rm), typ, op >> 7 & 0x1f, true)
            };
            self.arm_dp(op, b, c);
        }
    }

    fn arm_dp(&mut self, op: u32, b: u32, carry: bool) {
        let opc = op >> 21 & 0xf;
        let s = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rd = (op >> 12 & 0xf) as usize;
        let a = self.reg(rn);
        let set = s && rd != 15 || (0x8..=0xb).contains(&opc);
        if let Some(r) = self.alu(opc, a, b, set, carry) {
            self.arm_write_alu(rd, r, s);
        }
    }

    fn arm_group1(&mut self, op: u32) {
        let rd = (op >> 12 & 0xf) as usize;
        match op & 0x0ff0_0000 {
            0x0300_0000 => {
                // MOVW
                self.r[rd] = (op >> 4 & 0xf000) | (op & 0xfff);
                return;
            }
            0x0340_0000 => {
                // MOVT
                self.r[rd] = (self.r[rd] & 0xffff) | (op << 12 & 0xf000_0000) | (op << 16 & 0x0fff_0000);
                return;
            }
            _ => {}
        }
        if op & 0x0fb0_0000 == 0x0320_0000 {
            if op & 0x000f_0000 == 0 && op & (1 << 22) == 0 {
                self.hint(op & 0xff);
            } else {
                let v = (op & 0xff).rotate_right((op >> 8 & 0xf) * 2);
                self.msr(op & (1 << 22) != 0, op >> 16 & 0xf, v);
            }
            return;
        }
        let rot = (op >> 8 & 0xf) * 2;
        let imm = (op & 0xff).rotate_right(rot);
        let c = if rot == 0 { self.flag(FLAG_C) } else { imm >> 31 != 0 };
        self.arm_dp(op, imm, c);
    }

    /// NOP, YIELD, WFE, WFI, SEV, DBG.
    pub(super) fn hint(&mut self, h: u32) {
        match h {
            // WFE: sleep unless an event is latched (interrupts also wake).
            2 if self.event => self.event = false,
            2 | 3 => self.waiting = true,
            // SEV: on a single core it only latches our own event.
            4 => self.event = true,
            _ => {}
        }
    }

    /// MSR: `mask` is the field mask (c, x, s, f).
    pub(super) fn msr(&mut self, spsr: bool, mask: u32, v: u32) {
        let mut m = 0u32;
        if mask & 8 != 0 {
            m |= 0xff00_0000;
        }
        if mask & 4 != 0 {
            m |= 0x000f_0000;
        }
        if self.privileged() {
            if mask & 2 != 0 {
                m |= 0x0000_ff00;
            }
            if mask & 1 != 0 {
                m |= 0x0000_00ff;
            }
        }
        if spsr {
            let cur = self.spsr();
            self.set_spsr((cur & !m) | (v & m));
        } else {
            // The execution state bits are not written by MSR.
            let m = m & !(FLAG_T | IT_MASK | 1 << 24);
            let new = (self.cpsr & !m) | (v & m);
            self.write_cpsr(new);
        }
    }

    fn arm_misc(&mut self, op: u32) {
        let rd = (op >> 12 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let rn = (op >> 16 & 0xf) as usize;
        match op >> 4 & 0xf {
            0x0 => {
                if op & (1 << 21) == 0 {
                    // MRS
                    self.r[rd] = if op & (1 << 22) != 0 { self.spsr() } else { self.cpsr };
                } else {
                    let v = self.r[rm];
                    self.msr(op & (1 << 22) != 0, op >> 16 & 0xf, v);
                }
            }
            0x5 => {
                // QADD, QSUB, QDADD, QDSUB
                let (a, b) = (self.r[rm] as i32, self.r[rn] as i32);
                let b = if op & (1 << 22) != 0 { self.sat_add(b, b) } else { b };
                let r = if op & (1 << 21) != 0 { self.sat_sub(a, b) } else { self.sat_add(a, b) };
                self.r[rd] = r as u32;
            }
            0x7 => {
                // BKPT: treat as a prefetch abort (debug event).
                let ret = self.cur_pc.wrapping_add(4);
                self.ifsr = 0x2;
                self.exception(VEC_PABT, ret);
            }
            0x8 | 0xa | 0xc | 0xe => self.arm_halfword_multiply(op),
            _ => self.undefined(op),
        }
    }

    pub(super) fn sat_add(&mut self, a: i32, b: i32) -> i32 {
        let (r, o) = a.overflowing_add(b);
        if o {
            self.cpsr |= FLAG_Q;
            if a < 0 {
                i32::MIN
            } else {
                i32::MAX
            }
        } else {
            r
        }
    }

    pub(super) fn sat_sub(&mut self, a: i32, b: i32) -> i32 {
        let (r, o) = a.overflowing_sub(b);
        if o {
            self.cpsr |= FLAG_Q;
            if a < 0 {
                i32::MIN
            } else {
                i32::MAX
            }
        } else {
            r
        }
    }

    /// SMLA<x><y>, SMLAW<y>, SMULW<y>, SMLAL<x><y>, SMUL<x><y>.
    fn arm_halfword_multiply(&mut self, op: u32) {
        let rd = (op >> 16 & 0xf) as usize;
        let ra = (op >> 12 & 0xf) as usize;
        let rm = (op >> 8 & 0xf) as usize;
        let rn = (op & 0xf) as usize;
        let half = |v: u32, top: bool| if top { (v >> 16) as i16 as i32 } else { v as i16 as i32 };
        let x = op & (1 << 5) != 0;
        let y = op & (1 << 6) != 0;
        let (a, b) = (self.r[rn], self.r[rm]);
        match op >> 21 & 3 {
            0 => {
                let p = half(a, x).wrapping_mul(half(b, y));
                let (r, o) = p.overflowing_add(self.r[ra] as i32);
                if o {
                    self.cpsr |= FLAG_Q;
                }
                self.r[rd] = r as u32;
            }
            1 => {
                let p = ((a as i32 as i64 * half(b, y) as i64) >> 16) as i32;
                if x {
                    self.r[rd] = p as u32;
                } else {
                    let (r, o) = p.overflowing_add(self.r[ra] as i32);
                    if o {
                        self.cpsr |= FLAG_Q;
                    }
                    self.r[rd] = r as u32;
                }
            }
            2 => {
                let p = half(a, x) as i64 * half(b, y) as i64;
                let acc = ((self.r[rd] as u64) << 32 | self.r[ra] as u64) as i64;
                let r = acc.wrapping_add(p) as u64;
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
            }
            _ => self.r[rd] = half(a, x).wrapping_mul(half(b, y)) as u32,
        }
    }

    fn arm_multiply(&mut self, op: u32) {
        let rd = (op >> 16 & 0xf) as usize;
        let ra = (op >> 12 & 0xf) as usize;
        let rm = (op >> 8 & 0xf) as usize;
        let rn = (op & 0xf) as usize;
        let s = op & (1 << 20) != 0;
        self.multiply(op >> 21 & 7, s, rd, ra, rn, rm);
    }

    /// MUL family: `kind` as in the ARM encoding bits 23:21
    /// (0 MUL, 1 MLA, 2 UMAAL, 3 MLS, 4 UMULL, 5 UMLAL, 6 SMULL, 7 SMLAL).
    /// For the long forms `rd` is RdHi and `ra` is RdLo.
    pub(super) fn multiply(&mut self, kind: u32, s: bool, rd: usize, ra: usize, rn: usize, rm: usize) {
        let (a, b) = (self.r[rn], self.r[rm]);
        match kind {
            0 | 1 | 3 => {
                let p = a.wrapping_mul(b);
                let r = match kind {
                    1 => p.wrapping_add(self.r[ra]),
                    3 => self.r[ra].wrapping_sub(p),
                    _ => p,
                };
                self.r[rd] = r;
                if s {
                    self.set_nz(r);
                }
            }
            2 => {
                let r = a as u64 * b as u64 + self.r[ra] as u64 + self.r[rd] as u64;
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
            }
            _ => {
                let mut r = if kind >= 6 {
                    (a as i32 as i64).wrapping_mul(b as i32 as i64) as u64
                } else {
                    a as u64 * b as u64
                };
                if kind & 1 != 0 {
                    r = r.wrapping_add((self.r[rd] as u64) << 32 | self.r[ra] as u64);
                }
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
                if s {
                    self.cpsr = (self.cpsr & !(FLAG_N | FLAG_Z))
                        | if r >> 63 != 0 { FLAG_N } else { 0 }
                        | if r == 0 { FLAG_Z } else { 0 };
                }
            }
        }
    }

    fn arm_exclusive(&mut self, mem: &mut impl A9Mem, op: u32) {
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let addr = self.r[rn];
        let load = op & (1 << 20) != 0;
        let size = match op >> 21 & 3 {
            0 => 4,
            1 => 8,
            2 => 1,
            _ => 2,
        };
        if load {
            self.load_exclusive(mem, addr, size, rt, rt + 1);
        } else {
            let rd = rt;
            let rt = (op & 0xf) as usize;
            self.store_exclusive(mem, addr, size, rd, rt, rt + 1);
        }
    }

    pub(super) fn load_exclusive(&mut self, mem: &mut impl A9Mem, addr: u32, size: u32, rt: usize, rt2: usize) {
        if size == 8 {
            let Ok(lo) = self.read_mem(mem, addr, 4) else { return };
            let Ok(hi) = self.read_mem(mem, addr.wrapping_add(4), 4) else { return };
            self.r[rt] = lo;
            self.r[rt2 & 15] = hi;
        } else {
            let Ok(v) = self.read_mem(mem, addr, size) else { return };
            self.r[rt] = v;
        }
        self.set_exclusive(Some(addr));
    }

    pub(super) fn store_exclusive(
        &mut self,
        mem: &mut impl A9Mem,
        addr: u32,
        size: u32,
        rd: usize,
        rt: usize,
        rt2: usize,
    ) {
        if self.exclusive.is_some_and(|e| e & !7 == addr & !7) {
            let (lo, hi) = (self.r[rt], self.r[rt2 & 15]);
            let ok = if size == 8 {
                self.write_mem(mem, addr, 4, lo).is_ok() && self.write_mem(mem, addr.wrapping_add(4), 4, hi).is_ok()
            } else {
                self.write_mem(mem, addr, size, lo).is_ok()
            };
            if !ok {
                return;
            }
            self.r[rd] = 0;
        } else {
            self.r[rd] = 1;
        }
        self.set_exclusive(None);
    }

    fn arm_extra_ldst(&mut self, mem: &mut impl A9Mem, op: u32) {
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let off = if op & (1 << 22) != 0 { (op >> 4 & 0xf0) | (op & 0xf) } else { self.r[(op & 0xf) as usize] };
        let base = self.reg(rn);
        let offset_addr = if u { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if p { offset_addr } else { base };
        let wb = !p || w;
        let kind = op >> 5 & 3;
        let ok = match (l, kind) {
            (false, 1) => self.store(mem, addr, 2, rt),
            (_, 2) if !l => self.load_dual(mem, addr, rt, rt + 1),
            (_, 3) if !l => self.store_dual(mem, addr, rt, rt + 1),
            (true, 1) => self.load(mem, addr, 2, false, rt),
            (true, 2) => self.load(mem, addr, 1, true, rt),
            _ => self.load(mem, addr, 2, true, rt),
        };
        if ok && wb && !(l && rn == rt) {
            self.r[rn] = offset_addr;
        }
    }

    /// Load into a register (PC: interworking branch). Returns false on abort.
    pub(super) fn load(&mut self, mem: &mut impl A9Mem, addr: u32, size: u32, signed: bool, rt: usize) -> bool {
        let Ok(v) = self.read_mem(mem, addr, size) else { return false };
        let v = match (signed, size) {
            (true, 1) => v as i8 as i32 as u32,
            (true, 2) => v as i16 as i32 as u32,
            _ => v,
        };
        if rt == 15 {
            self.load_write_pc(v);
        } else {
            self.r[rt] = v;
        }
        true
    }

    pub(super) fn store(&mut self, mem: &mut impl A9Mem, addr: u32, size: u32, rt: usize) -> bool {
        let v = self.reg(rt);
        let v = if size == 4 { v } else { v & ((1 << (8 * size)) - 1) };
        self.write_mem(mem, addr, size, v).is_ok()
    }

    pub(super) fn load_dual(&mut self, mem: &mut impl A9Mem, addr: u32, rt: usize, rt2: usize) -> bool {
        let Ok(lo) = self.read_mem(mem, addr, 4) else { return false };
        let Ok(hi) = self.read_mem(mem, addr.wrapping_add(4), 4) else { return false };
        self.r[rt] = lo;
        self.r[rt2 & 15] = hi;
        true
    }

    pub(super) fn store_dual(&mut self, mem: &mut impl A9Mem, addr: u32, rt: usize, rt2: usize) -> bool {
        let (lo, hi) = (self.r[rt], self.r[rt2 & 15]);
        self.write_mem(mem, addr, 4, lo).is_ok() && self.write_mem(mem, addr.wrapping_add(4), 4, hi).is_ok()
    }

    fn arm_ldst_word(&mut self, mem: &mut impl A9Mem, op: u32, off: u32) {
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let b = op & (1 << 22) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        let rt = (op >> 12 & 0xf) as usize;
        let base = self.reg(rn);
        let offset_addr = if u { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if p { offset_addr } else { base };
        let size = if b { 1 } else { 4 };
        let ok = if l { self.load(mem, addr, size, false, rt) } else { self.store(mem, addr, size, rt) };
        if ok && (!p || w) && !(l && rn == rt) {
            self.r[rn] = offset_addr;
        }
    }

    fn arm_ldm_stm(&mut self, mem: &mut impl A9Mem, op: u32) {
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let s = op & (1 << 22) != 0;
        let w = op & (1 << 21) != 0;
        let l = op & (1 << 20) != 0;
        let rn = (op >> 16 & 0xf) as usize;
        self.block_transfer(mem, rn, op & 0xffff, p, u, w, l, s);
    }

    /// LDM/STM (and PUSH/POP). `user` is the ^ form: user registers, or an
    /// exception return when loading PC.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn block_transfer(
        &mut self,
        mem: &mut impl A9Mem,
        rn: usize,
        list: u32,
        before: bool,
        up: bool,
        wb: bool,
        load: bool,
        user: bool,
    ) {
        let count = list.count_ones();
        let base = self.r[rn];
        let lowest = if up { base } else { base.wrapping_sub(4 * count) };
        let start = if before == up { lowest.wrapping_add(4) } else { lowest };
        let new_base = if up { base.wrapping_add(4 * count) } else { base.wrapping_sub(4 * count) };
        let pc_in_list = list & (1 << 15) != 0;
        let user_bank = user && !(load && pc_in_list);
        let saved = self.mode();
        if user_bank && saved != MODE_USR && saved != MODE_SYS {
            self.switch_mode(MODE_USR);
        }
        let mut addr = start;
        let mut vals = [0u32; 16];
        if load {
            for i in 0..16 {
                if list & (1 << i) != 0 {
                    let Ok(v) = self.read_mem(mem, addr, 4) else {
                        if user_bank && saved != MODE_USR && saved != MODE_SYS {
                            self.switch_mode(saved);
                        }
                        return;
                    };
                    vals[i] = v;
                    addr = addr.wrapping_add(4);
                }
            }
            if wb && list & (1 << rn) == 0 {
                self.r[rn] = new_base;
            }
            for i in 0..15 {
                if list & (1 << i) != 0 {
                    self.r[i] = vals[i];
                }
            }
            if user_bank && saved != MODE_USR && saved != MODE_SYS {
                self.switch_mode(saved);
            }
            if pc_in_list {
                if user {
                    self.exception_return(vals[15]);
                } else {
                    self.load_write_pc(vals[15]);
                }
            }
        } else {
            for i in 0..16 {
                if list & (1 << i) != 0 {
                    let v = self.reg(i);
                    if self.write_mem(mem, addr, 4, v).is_err() {
                        if user_bank && saved != MODE_USR && saved != MODE_SYS {
                            self.switch_mode(saved);
                        }
                        return;
                    }
                    addr = addr.wrapping_add(4);
                }
            }
            if user_bank && saved != MODE_USR && saved != MODE_SYS {
                self.switch_mode(saved);
            }
            if wb {
                self.r[rn] = new_base;
            }
        }
    }

    /// Media instructions (ARM bits 27:25 = 011, bit 4 = 1).
    fn arm_media(&mut self, op: u32) {
        let rd = (op >> 12 & 0xf) as usize;
        let rn = (op >> 16 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let rs = (op >> 8 & 0xf) as usize;
        let op1 = op >> 20 & 0x1f;
        let op2 = op >> 5 & 7;
        match op1 {
            0x01..=0x03 | 0x05..=0x07 => {
                let r = self.parallel_add_sub(op1, op2, self.r[rn], self.r[rm]);
                if let Some(r) = r {
                    self.r[rd] = r;
                } else {
                    self.undefined(op);
                }
            }
            0x08..=0x0f => {
                if op1 == 0x08 && op2 & 1 == 0 {
                    // PKHBT / PKHTB
                    let sh = op >> 7 & 0x1f;
                    let (a, b) = (self.r[rn], self.r[rm]);
                    self.r[(op >> 12 & 0xf) as usize] = if op2 & 2 == 0 {
                        (a & 0xffff) | (b << sh) & 0xffff_0000
                    } else {
                        let sh = if sh == 0 { 31 } else { sh };
                        (a & 0xffff_0000) | (((b as i32) >> sh) as u32 & 0xffff)
                    };
                } else if op2 == 3 {
                    // Extend (and add): SXTAB16, SXTB, SXTH, UXTB, ...
                    let rot = (op >> 10 & 3) * 8;
                    let v = self.r[rm].rotate_right(rot);
                    let a = if rn == 15 { 0 } else { self.r[rn] };
                    self.r[rd] = extend(op1 & 7, v, a);
                } else if op1 & 2 != 0 && op2 & 1 == 0 {
                    // SSAT / USAT
                    let sh = op >> 7 & 0x1f;
                    let typ = (op >> 6 & 1) * 2;
                    let (v, _) = self.shift_c(self.r[rm], typ, sh, true);
                    let sat = (op >> 16 & 0x1f) + if op1 & 4 == 0 { 1 } else { 0 };
                    self.r[rd] = self.saturate(v as i32 as i64, sat, op1 & 4 != 0);
                } else if op2 == 1 && (op1 == 0x0a || op1 == 0x0e) {
                    // SSAT16 / USAT16
                    let sat = (op >> 16 & 0xf) + if op1 == 0x0a { 1 } else { 0 };
                    let v = self.r[rm];
                    let lo = self.saturate(v as i16 as i64, sat, op1 == 0x0e) & 0xffff;
                    let hi = self.saturate((v >> 16) as i16 as i64, sat, op1 == 0x0e) & 0xffff;
                    self.r[rd] = hi << 16 | lo;
                } else {
                    let v = self.r[rm];
                    let r = match (op1, op2) {
                        (0x0b, 1) => v.swap_bytes(),                                       // REV
                        (0x0b, 5) => (v & 0x00ff_00ff) << 8 | (v >> 8 & 0x00ff_00ff),      // REV16
                        (0x0f, 1) => v.reverse_bits(),                                     // RBIT
                        (0x0f, 5) => (v as u16).swap_bytes() as i16 as i32 as u32,         // REVSH
                        (0x08, 5) => self.sel(self.r[rn], v),                              // SEL
                        _ => return self.undefined(op),
                    };
                    self.r[rd] = r;
                }
            }
            0x10..=0x17 => self.arm_signed_multiply(op),
            0x18 if op2 == 0 => {
                // USAD8 / USADA8
                let (a, b) = (self.r[(op & 0xf) as usize], self.r[rs]);
                let sum: u32 = (0..4).map(|i| ((a >> (8 * i)) as u8).abs_diff((b >> (8 * i)) as u8) as u32).sum();
                let acc = if rd == 15 { 0 } else { self.r[rd] };
                self.r[rn] = sum.wrapping_add(acc);
            }
            0x1a | 0x1b | 0x1e | 0x1f if op2 & 3 == 2 => {
                // SBFX / UBFX
                let lsb = op >> 7 & 0x1f;
                let width = (op >> 16 & 0x1f) + 1;
                let v = self.r[rm];
                self.r[rd] = bitfield_extract(v, lsb, width, op1 < 0x1e);
            }
            0x1c | 0x1d if op2 & 3 == 0 => {
                // BFC / BFI
                let lsb = op >> 7 & 0x1f;
                let msb = op >> 16 & 0x1f;
                let src = if rm == 15 { 0 } else { self.r[rm] };
                self.r[rd] = bitfield_insert(self.r[rd], src, lsb, msb);
            }
            _ => self.undefined(op),
        }
    }

    /// SMLAD, SMUAD, SMLSD, SMUSD, SMLALD, SMLSLD, SMMLA, SMMUL, SMMLS, SDIV, UDIV.
    fn arm_signed_multiply(&mut self, op: u32) {
        let rd = (op >> 16 & 0xf) as usize;
        let ra = (op >> 12 & 0xf) as usize;
        let rm = (op >> 8 & 0xf) as usize;
        let rn = (op & 0xf) as usize;
        let op1 = op >> 20 & 7;
        let op2 = op >> 5 & 7;
        let (a, b) = (self.r[rn], self.r[rm]);
        match op1 {
            0 => {
                let b = if op2 & 1 != 0 { b.rotate_right(16) } else { b };
                let p1 = (a as i16 as i32) * (b as i16 as i32);
                let p2 = ((a >> 16) as i16 as i32) * ((b >> 16) as i16 as i32);
                let sum = if op2 & 2 == 0 { p1 as i64 + p2 as i64 } else { p1 as i64 - p2 as i64 };
                let acc = if ra == 15 { 0 } else { self.r[ra] as i32 as i64 };
                let r = sum + acc;
                if r != r as i32 as i64 {
                    self.cpsr |= FLAG_Q;
                }
                self.r[rd] = r as u32;
            }
            1 | 3 => {
                // SDIV / UDIV
                self.r[rd] = if op1 == 1 { sdiv(a, b) } else { if b == 0 { 0 } else { a / b } };
            }
            4 => {
                let b = if op2 & 1 != 0 { b.rotate_right(16) } else { b };
                let p1 = (a as i16 as i64) * (b as i16 as i64);
                let p2 = ((a >> 16) as i16 as i64) * ((b >> 16) as i16 as i64);
                let sum = if op2 & 2 == 0 { p1 + p2 } else { p1 - p2 };
                let acc = ((self.r[rd] as u64) << 32 | self.r[ra] as u64) as i64;
                let r = acc.wrapping_add(sum) as u64;
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
            }
            5 => {
                let p = (a as i32 as i64) * (b as i32 as i64);
                let round = if op2 & 1 != 0 { 0x8000_0000 } else { 0 };
                let acc = if ra == 15 { 0 } else { (self.r[ra] as i64) << 32 };
                let r = if op2 & 4 == 0 { acc.wrapping_add(p) } else { acc.wrapping_sub(p) };
                self.r[rd] = (r.wrapping_add(round) >> 32) as u32;
            }
            _ => self.undefined(op),
        }
    }

    /// Signed or unsigned saturation of `v` to `bits` bits.
    pub(super) fn saturate(&mut self, v: i64, bits: u32, unsigned: bool) -> u32 {
        let (lo, hi) = if unsigned { (0, (1i64 << bits) - 1) } else { (-(1i64 << (bits - 1)), (1i64 << (bits - 1)) - 1) };
        if v < lo || v > hi {
            self.cpsr |= FLAG_Q;
        }
        v.clamp(lo, hi) as u32
    }

    fn sel(&self, a: u32, b: u32) -> u32 {
        let ge = self.cpsr >> 16 & 0xf;
        (0..4).fold(0, |r, i| r | if ge >> i & 1 != 0 { a } else { b } & (0xff << (8 * i)))
    }

    /// Parallel addition and subtraction (SADD16, UQSUB8, SHASX, ...).
    /// `kind`: 1 S, 2 Q, 3 SH, 5 U, 6 UQ, 7 UH; `op` selects the operation.
    pub(super) fn parallel_add_sub(&mut self, kind: u32, op: u32, a: u32, b: u32) -> Option<u32> {
        let signed = kind < 4;
        let mode = kind & 3; // 1 modular (sets GE), 2 saturating, 3 halving
        let lanes8 = op >= 4;
        let get = |v: u32, i: u32, w: u32| -> i64 {
            let x = v >> (i * w) & ((1 << w) - 1);
            if signed {
                ((x << (32 - w)) as i32 >> (32 - w)) as i64
            } else {
                x as i64
            }
        };
        let w = if lanes8 { 8 } else { 16 };
        let n = 32 / w;
        let mut r = 0u32;
        let mut ge = 0u32;
        for i in 0..n {
            let (x, y) = (get(a, i, w), get(b, i, w));
            let res = match op {
                0 | 4 => x + y, // ADD16 / ADD8
                1 => {
                    // ASX: low lane a.lo - b.hi, high lane a.hi + b.lo
                    if i == 0 {
                        x - get(b, 1, w)
                    } else {
                        x + get(b, 0, w)
                    }
                }
                2 => {
                    // SAX: low lane a.lo + b.hi, high lane a.hi - b.lo
                    if i == 0 {
                        x + get(b, 1, w)
                    } else {
                        x - get(b, 0, w)
                    }
                }
                3 | 7 => x - y, // SUB16 / SUB8
                _ => return None,
            };
            let lane = match mode {
                2 => {
                    let (lo, hi) = if signed { (-(1i64 << (w - 1)), (1i64 << (w - 1)) - 1) } else { (0, (1i64 << w) - 1) };
                    res.clamp(lo, hi)
                }
                3 => res >> 1,
                _ => {
                    let ok = if signed { res >= 0 } else if matches!(op, 0 | 4) || (op == 1 && i == 1) || (op == 2 && i == 0) {
                        res >= 1 << w
                    } else {
                        res >= 0
                    };
                    if ok {
                        ge |= if lanes8 { 1 << i } else { 3 << (2 * i) };
                    }
                    res
                }
            };
            r |= ((lane as u32) & ((1u64 << w) - 1) as u32) << (i * w);
        }
        if mode == 1 {
            self.cpsr = (self.cpsr & !0x000f_0000) | ge << 16;
        }
        Some(r)
    }

    /// MRC/MCR and CDP: CP15, CP14 (debug, read as zero) and CP10/11 (VFP).
    /// Coprocessor space (ARM bits 27:24 = 110x / 1110; Thumb 0xec..0xee):
    /// VFP loads/stores and transfers on CP10/11, MRC/MCR on CP14/15.
    pub(super) fn coproc_dispatch(&mut self, mem: &mut impl A9Mem, op: u32) {
        let cp = op >> 8 & 0xf;
        let vfp = cp == 10 || cp == 11;
        match op >> 24 & 0xf {
            0xc | 0xd => {
                if op & 0x0fe0_0000 == 0x0c40_0000 {
                    // MCRR / MRRC: VMOV between two core registers and VFP.
                    if vfp {
                        self.vfp_op(op);
                    } else {
                        self.undefined(op);
                    }
                } else if vfp {
                    self.vfp_ldst(mem, op);
                } else {
                    self.undefined(op);
                }
            }
            0xe => self.coproc(op),
            _ => self.undefined(op),
        }
    }

    fn coproc(&mut self, op: u32) {
        let cp = op >> 8 & 0xf;
        if cp == 10 || cp == 11 {
            return self.vfp_op(op);
        }
        if op & 0x10 == 0 {
            return self.undefined(op);
        }
        let read = op & (1 << 20) != 0;
        let rt = (op >> 12 & 0xf) as usize;
        let (opc1, crn, crm, opc2) = (op >> 21 & 7, op >> 16 & 0xf, op & 0xf, op >> 5 & 7);
        if cp == 14 {
            if read && rt != 15 {
                self.r[rt] = 0;
            }
            return;
        }
        if cp != 15 || !self.privileged() && !(crn == 13 && opc2 >= 2 || crn == 7 && crm >= 10) {
            return self.undefined(op);
        }
        let mut v = if read { 0 } else { self.reg(rt) };
        if !self.cp15(read, opc1, crn, crm, opc2, &mut v) {
            crate::warn!("ADSP: unknown CP15 access c{} {} c{} {} at {:#x}", crn, opc1, crm, opc2, self.cur_pc);
            return self.undefined(op);
        }
        if read {
            if rt == 15 {
                self.cpsr = (self.cpsr & 0x0fff_ffff) | (v & 0xf000_0000);
            } else {
                self.r[rt] = v;
            }
        }
    }

    /// Unconditional instructions (cond = 0b1111).
    pub(super) fn exec_arm_uncond(&mut self, mem: &mut impl A9Mem, op: u32) {
        if op & 0xfe00_0000 == 0xfa00_0000 {
            // BLX (immediate)
            self.r[14] = self.cur_pc.wrapping_add(4);
            let off = ((op << 8) as i32 >> 6) as u32 | (op >> 23 & 2);
            self.cpsr |= FLAG_T;
            self.r[15] = self.cur_pc.wrapping_add(8).wrapping_add(off);
        } else if op & 0xfe00_0000 == 0xf200_0000 {
            self.neon_dp(op);
        } else if op & 0xff10_0000 == 0xf400_0000 {
            self.neon_ldst(mem, op);
        } else if op & 0xfff1_0020 == 0xf100_0000 {
            self.cps(op >> 18 & 3, op >> 6 & 7, op & (1 << 17) != 0, op & 0x1f);
        } else if op & 0xffff_fff0 == 0xf57f_f010 || op & 0xffff_ff00 == 0xf57f_f000 {
            // CLREX / barriers
            if op & 0xf0 == 0x10 {
                self.set_exclusive(None);
            }
        } else if op & 0x0c00_0000 == 0x0400_0000 && op & (1 << 20) != 0 {
            // PLD / PLDW / PLI
        } else if op & 0xfe5f_ffe0 == 0xf84d_0500 {
            self.srs(mem, op >> 23 & 3, op & (1 << 21) != 0, op & 0x1f);
        } else if op & 0xfe50_ffff == 0xf810_0a00 {
            self.rfe(mem, (op >> 16 & 0xf) as usize, op >> 23 & 3, op & (1 << 21) != 0);
        } else if op & 0xffff_fdff == 0xf101_0000 {
            // SETEND: big-endian data is not supported.
            if op & (1 << 9) != 0 {
                crate::warn!("ADSP: SETEND BE at {:#x}", self.cur_pc);
            }
        } else {
            self.undefined(op);
        }
    }

    /// CPS: `imod` 2 enables, 3 disables the `aif` interrupts.
    pub(super) fn cps(&mut self, imod: u32, aif: u32, change_mode: bool, mode: u32) {
        if !self.privileged() {
            return;
        }
        let bits = (aif & 4) << 6 | (aif & 2) << 6 | (aif & 1) << 6;
        match imod {
            2 => self.cpsr &= !bits,
            3 => self.cpsr |= bits,
            _ => {}
        }
        if change_mode {
            self.switch_mode(mode);
        }
    }

    /// SRS: store LR and SPSR on the stack of `mode`.
    /// `pu`: 0 DA, 1 IA, 2 DB, 3 IB.
    pub(super) fn srs(&mut self, mem: &mut impl A9Mem, pu: u32, wb: bool, mode: u32) {
        let saved = self.mode();
        let (lr, spsr) = (self.r[14], self.spsr());
        self.switch_mode(mode);
        let base = self.r[13];
        let start = match pu {
            0 => base.wrapping_sub(4),
            1 => base,
            2 => base.wrapping_sub(8),
            _ => base.wrapping_add(4),
        };
        let ok = self.write_mem(mem, start, 4, lr).is_ok() && self.write_mem(mem, start.wrapping_add(4), 4, spsr).is_ok();
        if ok && wb {
            self.r[13] = if pu & 1 != 0 { base.wrapping_add(8) } else { base.wrapping_sub(8) };
        }
        self.switch_mode(saved);
    }

    /// RFE: load PC and CPSR from memory.
    pub(super) fn rfe(&mut self, mem: &mut impl A9Mem, rn: usize, pu: u32, wb: bool) {
        let base = self.r[rn];
        let start = match pu {
            0 => base.wrapping_sub(4),
            1 => base,
            2 => base.wrapping_sub(8),
            _ => base.wrapping_add(4),
        };
        let Ok(pc) = self.read_mem(mem, start, 4) else { return };
        let Ok(psr) = self.read_mem(mem, start.wrapping_add(4), 4) else { return };
        if wb {
            self.r[rn] = if pu & 1 != 0 { base.wrapping_add(8) } else { base.wrapping_sub(8) };
        }
        self.write_cpsr(psr);
        self.r[15] = if self.thumb() { pc & !1 } else { pc & !3 };
    }
}

/// SXTAB16 .. UXTAH: `kind` is ARM op1 & 7 (0 SXTB16, 2 SXTB, 3 SXTH,
/// 4 UXTB16, 6 UXTB, 7 UXTH); `a` is the addend (0 for the plain forms).
pub(super) fn extend(kind: u32, v: u32, a: u32) -> u32 {
    match kind {
        0 => {
            let lo = (v as i8 as i32 as u32).wrapping_add(a) & 0xffff;
            let hi = ((v >> 16) as i8 as i32 as u32).wrapping_add(a >> 16) & 0xffff;
            hi << 16 | lo
        }
        2 => (v as i8 as i32 as u32).wrapping_add(a),
        3 => (v as i16 as i32 as u32).wrapping_add(a),
        4 => {
            let lo = (v & 0xff).wrapping_add(a) & 0xffff;
            let hi = (v >> 16 & 0xff).wrapping_add(a >> 16) & 0xffff;
            hi << 16 | lo
        }
        6 => (v & 0xff).wrapping_add(a),
        _ => (v & 0xffff).wrapping_add(a),
    }
}

pub(super) fn bitfield_extract(v: u32, lsb: u32, width: u32, signed: bool) -> u32 {
    let width = width.min(32 - lsb);
    let x = v >> lsb;
    if width == 32 {
        x
    } else if signed {
        ((x << (32 - width)) as i32 >> (32 - width)) as u32
    } else {
        x & ((1 << width) - 1)
    }
}

pub(super) fn bitfield_insert(dst: u32, src: u32, lsb: u32, msb: u32) -> u32 {
    if msb < lsb {
        return dst;
    }
    let width = msb - lsb + 1;
    let mask = if width == 32 { u32::MAX } else { ((1 << width) - 1) << lsb };
    (dst & !mask) | ((src << lsb) & mask)
}

pub(super) fn sdiv(a: u32, b: u32) -> u32 {
    let (a, b) = (a as i32, b as i32);
    if b == 0 {
        0
    } else {
        a.wrapping_div(b) as u32
    }
}
