//! Loads and stores (general purpose and SIMD&FP registers).

use super::*;

impl Core {
    // --- vector register element helpers --------------------------------

    #[inline]
    pub fn velem(&self, reg: u32, idx: usize, ebytes: usize) -> u64 {
        let v = self.vreg[reg as usize];
        let sh = idx * ebytes * 8;
        let mask = if ebytes == 8 { u64::MAX } else { (1u64 << (ebytes * 8)) - 1 };
        ((v >> sh) as u64) & mask
    }

    #[inline]
    pub fn set_velem(&mut self, reg: u32, idx: usize, ebytes: usize, val: u64) {
        let sh = idx * ebytes * 8;
        let mask: u128 = if ebytes == 8 { u64::MAX as u128 } else { ((1u128 << (ebytes * 8)) - 1) as u128 };
        let r = &mut self.vreg[reg as usize];
        *r = (*r & !(mask << sh)) | (((val as u128) & mask) << sh);
    }

    /// Write a scalar SIMD&FP register, zeroing the upper bits.
    #[inline]
    pub fn set_vscalar(&mut self, reg: u32, bytes: usize, val: u128) {
        let mask: u128 = if bytes == 16 { u128::MAX } else { (1u128 << (bytes * 8)) - 1 };
        self.vreg[reg as usize] = val & mask;
    }

    fn load_v(&mut self, bus: &mut Bus, addr: u64, bytes: usize) -> Result<u128, Abort> {
        if bytes == 16 {
            self.read_mem128(bus, addr)
        } else {
            Ok(self.read_mem(bus, addr, bytes)? as u128)
        }
    }

    fn store_v(&mut self, bus: &mut Bus, addr: u64, bytes: usize, v: u128) -> Exec {
        if bytes == 16 {
            self.write_mem128(bus, addr, v)
        } else {
            self.write_mem(bus, addr, bytes, v as u64)
        }
    }

    /// Check CPACR/CPTR FP enable; raise the trap if disabled.
    pub fn check_fp_enabled(&mut self) -> Exec {
        let fpen = (self.cpacr_el1 >> 20) & 3;
        let trapped_el1 = match self.el {
            0 => fpen != 3,
            1 => fpen & 1 == 0,
            _ => false,
        };
        if trapped_el1 {
            let target = self.default_sync_target();
            let esr = ((ec::FP_ACCESS as u64) << 26) | (1 << 25);
            self.take_exception(target, ExcKind::Sync, esr, None, self.cur_pc);
            return Err(Abort);
        }
        if self.el < 3 && self.cptr_el3 & (1 << 10) != 0 {
            let esr = ((ec::FP_ACCESS as u64) << 26) | (1 << 25);
            self.take_exception(3, ExcKind::Sync, esr, None, self.cur_pc);
            return Err(Abort);
        }
        if self.el < 3 && self.el2_enabled() && self.cptr_el2 & (1 << 10) != 0 && self.el <= 2 {
            let esr = ((ec::FP_ACCESS as u64) << 26) | (1 << 25);
            self.take_exception(2, ExcKind::Sync, esr, None, self.cur_pc);
            return Err(Abort);
        }
        Ok(())
    }

    pub(super) fn exec_ldst(&mut self, bus: &mut Bus, i: u32) -> Exec {
        if i & 0x3f00_0000 == 0x0800_0000 {
            return self.ldst_exclusive(bus, i);
        }
        if i & 0x3b00_0000 == 0x1800_0000 {
            return self.ldr_literal(bus, i);
        }
        if i & 0x3a00_0000 == 0x2800_0000 {
            return self.ldst_pair(bus, i);
        }
        if i & 0x3b00_0000 == 0x3800_0000 {
            let rn = bits(i, 9, 5);
            if bit(i, 21) {
                if bits(i, 11, 10) != 2 {
                    return Err(self.undefined()); // v8.1 atomics / PAC
                }
                // register offset
                let rm = bits(i, 20, 16);
                let option = bits(i, 15, 13);
                let s = bit(i, 12);
                let scale = self.ldst_scale(i);
                let off = self.extend_reg(self.xr(rm), option, if s { scale } else { 0 });
                let addr = self.xr_sp(rn).wrapping_add(off);
                return self.ldst_reg(bus, i, addr, None);
            }
            let imm9 = sext(bits(i, 20, 12) as u64, 9);
            let base = self.xr_sp(rn);
            return match bits(i, 11, 10) {
                0 => self.ldst_reg(bus, i, base.wrapping_add(imm9), None),
                1 => self.ldst_reg(bus, i, base, Some(base.wrapping_add(imm9))),
                2 => {
                    // LDTR/STTR: unprivileged access
                    let saved = self.el;
                    if self.el == 1 {
                        self.el = 0;
                    }
                    let r = self.ldst_reg(bus, i, base.wrapping_add(imm9), None);
                    if self.el == 0 && saved == 1 {
                        self.el = saved;
                    }
                    r
                }
                _ => {
                    let a = base.wrapping_add(imm9);
                    self.ldst_reg(bus, i, a, Some(a))
                }
            };
        }
        if i & 0x3b00_0000 == 0x3900_0000 {
            let rn = bits(i, 9, 5);
            let scale = self.ldst_scale(i);
            let addr = self.xr_sp(rn).wrapping_add((bits(i, 21, 10) as u64) << scale);
            return self.ldst_reg(bus, i, addr, None);
        }
        if i & 0xbfbf_0000 == 0x0c00_0000 || i & 0xbfa0_0000 == 0x0c80_0000 {
            return self.simd_ldst_multiple(bus, i);
        }
        if i & 0xbf9f_0000 == 0x0d00_0000 || i & 0xbf80_0000 == 0x0d80_0000 {
            return self.simd_ldst_single(bus, i);
        }
        Err(self.undefined())
    }

    /// log2 of the access size for the single-register forms.
    fn ldst_scale(&self, i: u32) -> u32 {
        let size = bits(i, 31, 30);
        if bit(i, 26) {
            let opc1 = bits(i, 23, 23);
            if opc1 == 1 && size == 0 {
                4
            } else {
                size
            }
        } else {
            size
        }
    }

    /// LDR/STR family (single register). `wb` = Some(new_base) for writeback.
    fn ldst_reg(&mut self, bus: &mut Bus, i: u32, addr: u64, wb: Option<u64>) -> Exec {
        let size = bits(i, 31, 30);
        let opc = bits(i, 23, 22);
        let rt = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        if bit(i, 26) {
            self.check_fp_enabled()?;
            let scale = if opc & 2 != 0 && size == 0 {
                4
            } else if opc & 2 != 0 {
                return Err(self.undefined());
            } else {
                size
            };
            let bytes = 1usize << scale;
            if opc & 1 != 0 {
                let v = self.load_v(bus, addr, bytes)?;
                self.set_vscalar(rt, bytes, v);
            } else {
                let v = self.vreg[rt as usize];
                self.store_v(bus, addr, bytes, v)?;
            }
        } else {
            let bytes = 1usize << size;
            match opc {
                0 => {
                    let v = self.xr(rt);
                    self.write_mem(bus, addr, bytes, v)?;
                }
                1 => {
                    let v = self.read_mem(bus, addr, bytes)?;
                    self.set_xr(rt, v);
                }
                _ => {
                    if size == 3 {
                        // PRFM / PRFUM: no-op (no fault on bad addresses)
                        return Ok(());
                    }
                    if size == 2 && opc == 3 {
                        return Err(self.undefined());
                    }
                    let v = self.read_mem(bus, addr, bytes)?;
                    let s = sext(v, 8 * bytes as u32);
                    let s = if opc == 3 { s & 0xffff_ffff } else { s };
                    self.set_xr(rt, s);
                }
            }
        }
        if let Some(nb) = wb {
            self.set_xr_sp(rn, nb);
        }
        Ok(())
    }

    fn ldr_literal(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let opc = bits(i, 31, 30);
        let rt = bits(i, 4, 0);
        let addr = self.cur_pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
        if bit(i, 26) {
            self.check_fp_enabled()?;
            let bytes = match opc {
                0 => 4,
                1 => 8,
                2 => 16,
                _ => return Err(self.undefined()),
            };
            let v = self.load_v(bus, addr, bytes)?;
            self.set_vscalar(rt, bytes, v);
        } else {
            match opc {
                0 => {
                    let v = self.read_mem(bus, addr, 4)?;
                    self.set_xr(rt, v);
                }
                1 => {
                    let v = self.read_mem(bus, addr, 8)?;
                    self.set_xr(rt, v);
                }
                2 => {
                    let v = self.read_mem(bus, addr, 4)?;
                    self.set_xr(rt, sext(v, 32));
                }
                _ => {} // PRFM literal
            }
        }
        Ok(())
    }

    fn ldst_pair(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let opc = bits(i, 31, 30);
        let v = bit(i, 26);
        let mode = bits(i, 24, 23);
        let l = bit(i, 22);
        let rt = bits(i, 4, 0);
        let rt2 = bits(i, 14, 10);
        let rn = bits(i, 9, 5);
        let (bytes, signed) = if v {
            self.check_fp_enabled()?;
            match opc {
                0 => (4usize, false),
                1 => (8, false),
                2 => (16, false),
                _ => return Err(self.undefined()),
            }
        } else {
            match opc {
                0 => (4, false),
                1 if l => (4, true), // LDPSW
                2 => (8, false),
                _ => return Err(self.undefined()),
            }
        };
        let off = sext(bits(i, 21, 15) as u64, 7).wrapping_mul(bytes as u64);
        let base = self.xr_sp(rn);
        let (addr, wb) = match mode {
            0 | 2 => (base.wrapping_add(off), None),
            1 => (base, Some(base.wrapping_add(off))),
            _ => (base.wrapping_add(off), Some(base.wrapping_add(off))),
        };
        let addr2 = addr.wrapping_add(bytes as u64);
        if v {
            if l {
                let a = self.load_v(bus, addr, bytes)?;
                let b = self.load_v(bus, addr2, bytes)?;
                self.set_vscalar(rt, bytes, a);
                self.set_vscalar(rt2, bytes, b);
            } else {
                let a = self.vreg[rt as usize];
                let b = self.vreg[rt2 as usize];
                self.store_v(bus, addr, bytes, a)?;
                self.store_v(bus, addr2, bytes, b)?;
            }
        } else if l {
            let a = self.read_mem(bus, addr, bytes)?;
            let b = self.read_mem(bus, addr2, bytes)?;
            let (a, b) = if signed { (sext(a, 32), sext(b, 32)) } else { (a, b) };
            self.set_xr(rt, a);
            self.set_xr(rt2, b);
        } else {
            let a = self.xr(rt);
            let b = self.xr(rt2);
            self.write_mem(bus, addr, bytes, a)?;
            self.write_mem(bus, addr2, bytes, b)?;
        }
        if let Some(nb) = wb {
            self.set_xr_sp(rn, nb);
        }
        Ok(())
    }

    fn ldst_exclusive(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let size = bits(i, 31, 30);
        let o2 = bit(i, 23);
        let l = bit(i, 22);
        let o1 = bit(i, 21);
        let rs = bits(i, 20, 16);
        let rt2 = bits(i, 14, 10);
        let rn = bits(i, 9, 5);
        let rt = bits(i, 4, 0);
        let bytes = 1usize << size;
        let addr = self.xr_sp(rn);
        if o2 {
            if o1 {
                return Err(self.undefined()); // CAS family (v8.1)
            }
            // LDAR / STLR (and LDLAR / STLLR)
            if l {
                let v = self.read_mem(bus, addr, bytes)?;
                self.set_xr(rt, v);
            } else {
                let v = self.xr(rt);
                self.write_mem(bus, addr, bytes, v)?;
            }
            return Ok(());
        }
        let pair = o1;
        if pair && size < 2 {
            return Err(self.undefined());
        }
        if l {
            // LDXR / LDAXR / LDXP / LDAXP
            let pa = self.translate(bus, addr, mmu::Access::Read)?;
            if pair {
                let a = self.read_mem(bus, addr, bytes)?;
                let b = self.read_mem(bus, addr.wrapping_add(bytes as u64), bytes)?;
                self.set_xr(rt, a);
                self.set_xr(rt2, b);
            } else {
                let v = self.read_mem(bus, addr, bytes)?;
                self.set_xr(rt, v);
            }
            bus.exclusive[self.id] = Some(pa & !63);
        } else {
            // STXR / STLXR / STXP / STLXP
            let pa = self.translate(bus, addr, mmu::Access::Write)?;
            let ok = bus.exclusive[self.id] == Some(pa & !63);
            if ok {
                if pair {
                    let a = self.xr(rt);
                    let b = self.xr(rt2);
                    self.write_mem(bus, addr, bytes, a)?;
                    self.write_mem(bus, addr.wrapping_add(bytes as u64), bytes, b)?;
                } else {
                    let v = self.xr(rt);
                    self.write_mem(bus, addr, bytes, v)?;
                }
            }
            bus.exclusive[self.id] = None;
            self.set_xr(rs, if ok { 0 } else { 1 });
        }
        Ok(())
    }

    fn simd_ldst_multiple(&mut self, bus: &mut Bus, i: u32) -> Exec {
        self.check_fp_enabled()?;
        let q = bit(i, 30);
        let l = bit(i, 22);
        let post = bit(i, 23);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 12);
        let size = bits(i, 11, 10);
        let rn = bits(i, 9, 5);
        let rt = bits(i, 4, 0);
        let (rpt, selem) = match opcode {
            0b0000 => (1, 4),
            0b0010 => (4, 1),
            0b0100 => (1, 3),
            0b0110 => (3, 1),
            0b0111 => (1, 1),
            0b1000 => (1, 2),
            0b1010 => (2, 1),
            _ => return Err(self.undefined()),
        };
        if size == 3 && !q && selem != 1 {
            return Err(self.undefined());
        }
        let ebytes = 1usize << size;
        let elements = if q { 16 } else { 8 } / ebytes;
        let base = self.xr_sp(rn);
        let mut addr = base;
        if l {
            // Clear the destination registers' upper halves for 64-bit forms.
            for r in 0..rpt {
                for s in 0..selem {
                    let t = (rt + r + s) % 32;
                    if !q {
                        self.vreg[t as usize] &= u64::MAX as u128;
                    }
                }
            }
        }
        for r in 0..rpt {
            for e in 0..elements {
                for s in 0..selem {
                    let t = (rt + r as u32 + s as u32) % 32;
                    if l {
                        let v = self.read_mem(bus, addr, ebytes)?;
                        self.set_velem(t, e, ebytes, v);
                    } else {
                        let v = self.velem(t, e, ebytes);
                        self.write_mem(bus, addr, ebytes, v)?;
                    }
                    addr = addr.wrapping_add(ebytes as u64);
                }
            }
        }
        if post {
            let inc = if rm == 31 { addr.wrapping_sub(base) } else { self.xr(rm) };
            self.set_xr_sp(rn, base.wrapping_add(inc));
        }
        Ok(())
    }

    fn simd_ldst_single(&mut self, bus: &mut Bus, i: u32) -> Exec {
        self.check_fp_enabled()?;
        let q = bit(i, 30);
        let l = bit(i, 22);
        let post = bit(i, 23);
        let r = bit(i, 21);
        let rm = bits(i, 20, 16);
        let opcode = bits(i, 15, 13);
        let s = bit(i, 12);
        let size = bits(i, 11, 10);
        let rn = bits(i, 9, 5);
        let rt = bits(i, 4, 0);
        let selem = (((opcode & 1) << 1) | r as u32) as usize + 1;
        let base = self.xr_sp(rn);
        let mut addr = base;
        let replicate = opcode >> 1 == 3;
        let (ebytes, index) = match opcode >> 1 {
            0 => (1usize, ((q as u32) << 3 | (s as u32) << 2 | size) as usize),
            1 => {
                if size & 1 != 0 {
                    return Err(self.undefined());
                }
                (2, ((q as u32) << 2 | (s as u32) << 1 | (size >> 1)) as usize)
            }
            2 => {
                if size & 1 == 0 {
                    (4, ((q as u32) << 1 | s as u32) as usize)
                } else if !s && size == 1 {
                    (8, q as usize)
                } else {
                    return Err(self.undefined());
                }
            }
            _ => {
                if !l || s {
                    return Err(self.undefined());
                }
                (1usize << size, 0)
            }
        };
        for k in 0..selem {
            let t = (rt + k as u32) % 32;
            if replicate {
                let v = self.read_mem(bus, addr, ebytes)?;
                let n = 16 / ebytes;
                let mut full: u128 = 0;
                for e in 0..n {
                    full |= (v as u128) << (e * ebytes * 8);
                }
                self.vreg[t as usize] = if q { full } else { full & u64::MAX as u128 };
            } else if l {
                let v = self.read_mem(bus, addr, ebytes)?;
                self.set_velem(t, index, ebytes, v);
            } else {
                let v = self.velem(t, index, ebytes);
                self.write_mem(bus, addr, ebytes, v)?;
            }
            addr = addr.wrapping_add(ebytes as u64);
        }
        if post {
            let inc = if rm == 31 { addr.wrapping_sub(base) } else { self.xr(rm) };
            self.set_xr_sp(rn, base.wrapping_add(inc));
        }
        Ok(())
    }
}
