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
        let mask: u128 = if ebytes == 8 { u64::MAX as u128 } else { (1u128 << (ebytes * 8)) - 1 };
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
                if bits(i, 11, 10) == 0 && !bit(i, 26) {
                    return self.atomic_op(bus, i); // v8.1 LSE
                }
                if bits(i, 11, 10) != 2 {
                    return Err(self.undefined()); // PAC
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

    /// Read-modify-write at `addr` (fault on write permission first, so a
    /// failed atomic changes nothing). Cores run one at a time, so the
    /// pair is atomic; the store clears other cores' exclusive monitors.
    fn rmw(&mut self, bus: &mut Bus, addr: u64, bytes: usize, f: impl FnOnce(u64) -> Option<u64>) -> Result<u64, Abort> {
        self.translate(bus, addr, mmu::Access::Write)?;
        let old = self.read_mem(bus, addr, bytes)?;
        if let Some(new) = f(old) {
            self.write_mem(bus, addr, bytes, new)?;
        }
        Ok(old)
    }

    /// LDADD/LDCLR/LDEOR/LDSET/LDSMAX/LDSMIN/LDUMAX/LDUMIN, SWP, LDAPR.
    fn atomic_op(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let bytes = 1usize << bits(i, 31, 30);
        let rs = bits(i, 20, 16);
        let o3 = bit(i, 15);
        let opc = bits(i, 14, 12);
        let rn = bits(i, 9, 5);
        let rt = bits(i, 4, 0);
        let addr = self.xr_sp(rn);
        let bitsz = 8 * bytes as u32;
        let mask = if bytes == 8 { u64::MAX } else { (1u64 << bitsz) - 1 };
        if o3 {
            match opc {
                0 => {
                    let v = self.xr(rs) & mask;
                    let old = self.rmw(bus, addr, bytes, |_| Some(v))?;
                    self.set_xr(rt, old);
                }
                4 if bit(i, 23) && !bit(i, 22) && rs == 31 => {
                    // LDAPR (v8.3): a load-acquire
                    let v = self.read_mem(bus, addr, bytes)?;
                    self.set_xr(rt, v);
                }
                _ => return Err(self.undefined()),
            }
            return Ok(());
        }
        let src = self.xr(rs) & mask;
        let sx = |v: u64| sext(v, bitsz) as i64;
        let old = self.rmw(bus, addr, bytes, |old| {
            Some(
                match opc {
                    0 => old.wrapping_add(src),
                    1 => old & !src,
                    2 => old ^ src,
                    3 => old | src,
                    4 => if sx(old) >= sx(src) { old } else { src },
                    5 => if sx(old) <= sx(src) { old } else { src },
                    6 => old.max(src),
                    _ => old.min(src),
                } & mask,
            )
        })?;
        self.set_xr(rt, old);
        Ok(())
    }

    /// CAS / CASA / CASL / CASAL (and the byte and halfword forms).
    fn cas(&mut self, bus: &mut Bus, bytes: usize, rs: u32, rn: u32, rt: u32) -> Exec {
        let mask = if bytes == 8 { u64::MAX } else { (1u64 << (8 * bytes)) - 1 };
        let expected = self.xr(rs) & mask;
        let new = self.xr(rt) & mask;
        let addr = self.xr_sp(rn);
        let old = self.rmw(bus, addr, bytes, |old| (old == expected).then_some(new))?;
        self.set_xr(rs, old);
        Ok(())
    }

    /// CASP / CASPA / CASPL / CASPAL: compare and swap a pair of registers.
    fn casp(&mut self, bus: &mut Bus, bytes: usize, rs: u32, rn: u32, rt: u32) -> Exec {
        let addr = self.xr_sp(rn);
        let mask = if bytes == 8 { u64::MAX } else { 0xffff_ffff };
        let (e0, e1) = (self.xr(rs) & mask, self.xr(rs + 1) & mask);
        let (n0, n1) = (self.xr(rt) & mask, self.xr(rt + 1) & mask);
        let hi = addr.wrapping_add(bytes as u64);
        self.translate(bus, addr, mmu::Access::Write)?;
        self.translate(bus, hi, mmu::Access::Write)?;
        let o0 = self.read_mem(bus, addr, bytes)?;
        let o1 = self.read_mem(bus, hi, bytes)?;
        if o0 == e0 && o1 == e1 {
            self.write_mem(bus, addr, bytes, n0)?;
            self.write_mem(bus, hi, bytes, n1)?;
        }
        self.set_xr(rs, o0);
        self.set_xr(rs + 1, o1);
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
                if rt2 != 31 {
                    return Err(self.undefined());
                }
                return self.cas(bus, bytes, rs, rn, rt);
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
            if rt2 != 31 || rs & 1 != 0 || rt & 1 != 0 {
                return Err(self.undefined());
            }
            return self.casp(bus, 4 << size, rs, rn, rt); // CASP (v8.1)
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
            bus.set_exclusive(self.id, pa & !63);
        } else {
            // STXR / STLXR / STXP / STLXP
            let pa = self.translate(bus, addr, mmu::Access::Write)?;
            let ok = bus.exclusive[self.id] == pa & !63;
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
            bus.set_exclusive(self.id, crate::bus::NO_EXCLUSIVE);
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
                    let t = (rt + r + s) % 32;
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
