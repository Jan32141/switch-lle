//! VFPv3 and NEON (Advanced SIMD). The register file is 32 doublewords,
//! viewable as S (32-bit), D (64-bit) and Q (128-bit) registers.
//!
//! VFP scalar arithmetic is modelled with host f32/f64 (default rounding, no
//! trap handling). NEON covers the load/store, bitwise, immediate and the
//! common integer/float lane operations; anything else is reported once and
//! skipped (the mixer's heavier NEON is not needed to boot the ADSP OS).
//! FPSCR keeps the compare flags (for VMRS to APSR) and the enable bits.

use super::*;

#[derive(Clone)]
pub struct Vfp {
    /// 32 double words (d0..d31); the S and Q views alias these.
    pub d: [u64; 32],
    pub fpscr: u32,
    pub fpexc: u32,
}

impl Default for Vfp {
    fn default() -> Self {
        Vfp { d: [0; 32], fpscr: 0, fpexc: 0 }
    }
}

impl Vfp {
    fn s(&self, n: usize) -> u32 {
        (self.d[n / 2] >> (32 * (n & 1) as u64)) as u32
    }
    fn set_s(&mut self, n: usize, v: u32) {
        let sh = 32 * (n & 1) as u64;
        self.d[n / 2] = (self.d[n / 2] & !(0xffff_ffffu64 << sh)) | ((v as u64) << sh);
    }
    fn f32(&self, n: usize) -> f32 {
        f32::from_bits(self.s(n))
    }
    fn set_f32(&mut self, n: usize, v: f32) {
        self.set_s(n, v.to_bits());
    }
    fn f64(&self, n: usize) -> f64 {
        f64::from_bits(self.d[n])
    }
    fn set_f64(&mut self, n: usize, v: f64) {
        self.d[n] = v.to_bits();
    }
}

impl A9 {
    fn vfp_enabled(&mut self) -> bool {
        if self.cpacr >> 20 & 0xf == 0 {
            return false;
        }
        self.vfp.fpexc |= 1 << 30;
        true
    }

    fn report_simd(&mut self, op: u32, what: &str) {
        let first = *self.reported.get(&op).unwrap_or(&0) == 0;
        *self.reported.entry(op).or_insert(0) += 1;
        if first {
            crate::warn!("ADSP: unimplemented {} {:#010x} at {:#x}", what, op, self.cur_pc);
        }
    }

    /// VMSR/VMRS, VMOV between core and VFP registers, and VFP data ops.
    pub(super) fn vfp_op(&mut self, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        if op >> 24 & 0xf == 0xe && op & 0x10 != 0 {
            if op >> 21 & 7 == 7 && op & 0x0010_0000 == 0x0010_0000 && op & 0x000f_0000 != 0x000f_0000 {
                // coarse: fall through to register transfer
            }
            if op & 0x0f00_0010 == 0x0e00_0010 && (op >> 21 & 7 == 7) {
                return self.vfp_sysreg(op);
            }
            return self.vfp_single_transfer(op);
        }
        if op >> 24 & 0xf == 0xc {
            return self.vfp_double_transfer(op);
        }
        self.vfp_data(op);
    }

    fn vfp_sysreg(&mut self, op: u32) {
        let rt = (op >> 12 & 0xf) as usize;
        let reg = op >> 16 & 0xf;
        if op & (1 << 20) != 0 {
            let v = match reg {
                0 => 0x4100_0000, // FPSID
                1 => self.vfp.fpscr,
                6 => 0x0001_0000, // MVFR1 (D registers present)
                7 => 0x1011_1111, // MVFR0
                8 => self.vfp.fpexc,
                _ => 0,
            };
            if rt == 15 && reg == 1 {
                self.cpsr = (self.cpsr & 0x0fff_ffff) | (v & 0xf000_0000);
            } else {
                self.r[rt] = v;
            }
        } else {
            match reg {
                1 => self.vfp.fpscr = self.r[rt],
                8 => self.vfp.fpexc = self.r[rt],
                _ => {}
            }
        }
    }

    fn vfp_single_transfer(&mut self, op: u32) {
        let rt = (op >> 12 & 0xf) as usize;
        let to_core = op & (1 << 20) != 0;
        if op & 0x100 == 0 {
            // VMOV single <-> core (A1: op bits 6:5 = 00, cp 1010).
            let n = ((op >> 16 & 0xf) << 1 | (op >> 7 & 1)) as usize;
            if to_core {
                self.r[rt] = self.vfp.s(n);
            } else {
                let v = self.r[rt];
                self.vfp.set_s(n, v);
            }
        } else {
            // VMOV.32 Dn[x] <-> core.
            let d = ((op >> 7 & 0x10) | (op >> 16 & 0xf)) as usize;
            let x = (op >> 21 & 1) as u64;
            if to_core {
                self.r[rt] = (self.vfp.d[d] >> (32 * x)) as u32;
            } else {
                let v = self.r[rt] as u64;
                self.vfp.d[d] = (self.vfp.d[d] & !(0xffff_ffffu64 << (32 * x))) | (v << (32 * x));
            }
        }
    }

    fn vfp_double_transfer(&mut self, op: u32) {
        let rt = (op >> 12 & 0xf) as usize;
        let rt2 = (op >> 16 & 0xf) as usize;
        let to_core = op & (1 << 20) != 0;
        if op & (1 << 8) != 0 {
            let m = ((op >> 5 & 1) << 4 | (op & 0xf)) as usize;
            if to_core {
                self.r[rt] = self.vfp.d[m] as u32;
                self.r[rt2] = (self.vfp.d[m] >> 32) as u32;
            } else {
                self.vfp.d[m] = self.r[rt] as u64 | (self.r[rt2] as u64) << 32;
            }
        } else {
            let m = ((op & 0xf) << 1 | (op >> 5 & 1)) as usize;
            if to_core {
                self.r[rt] = self.vfp.s(m);
                self.r[rt2] = self.vfp.s(m + 1);
            } else {
                let (a, b) = (self.r[rt], self.r[rt2]);
                self.vfp.set_s(m, a);
                self.vfp.set_s(m + 1, b);
            }
        }
    }

    /// VLDR/VSTR and VLDM/VSTM (and VPUSH/VPOP).
    pub(super) fn vfp_ldst(&mut self, mem: &mut impl A9Mem, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        let rn = (op >> 16 & 0xf) as usize;
        let single = op & (1 << 8) == 0;
        let p = op & (1 << 24) != 0;
        let u = op & (1 << 23) != 0;
        let w = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let imm = (op & 0xff) << 2;
        if p && !w {
            // VLDR / VSTR.
            let base = if rn == 15 {
                self.cur_pc.wrapping_add(if self.thumb() { 4 } else { 8 }) & !3
            } else {
                self.r[rn]
            };
            let addr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
            if single {
                let s = ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize;
                if load {
                    if let Ok(v) = self.read_mem(mem, addr, 4) {
                        self.vfp.set_s(s, v);
                    }
                } else {
                    let v = self.vfp.s(s);
                    let _ = self.write_mem(mem, addr, 4, v);
                }
            } else {
                let d = ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize;
                self.vfp_mem_double(mem, addr, d, load);
            }
            return;
        }
        // VLDM / VSTM.
        let count = op & 0xff;
        let regs = if single { count } else { count / 2 };
        let base = self.r[rn];
        let bytes = count * 4;
        let start = if u { base } else { base.wrapping_sub(bytes) };
        let mut addr = start;
        let first = if single {
            ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize
        } else {
            ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize
        };
        for i in 0..regs as usize {
            if single {
                let s = first + i;
                if load {
                    if let Ok(v) = self.read_mem(mem, addr, 4) {
                        self.vfp.set_s(s, v);
                    }
                } else {
                    let v = self.vfp.s(s);
                    let _ = self.write_mem(mem, addr, 4, v);
                }
                addr = addr.wrapping_add(4);
            } else {
                self.vfp_mem_double(mem, addr, first + i, load);
                addr = addr.wrapping_add(8);
            }
        }
        if w {
            self.r[rn] = if u { base.wrapping_add(bytes) } else { start };
        }
    }

    fn vfp_mem_double(&mut self, mem: &mut impl A9Mem, addr: u32, d: usize, load: bool) {
        if load {
            let Ok(lo) = self.read_mem(mem, addr, 4) else { return };
            let Ok(hi) = self.read_mem(mem, addr.wrapping_add(4), 4) else { return };
            self.vfp.d[d] = lo as u64 | (hi as u64) << 32;
        } else {
            let v = self.vfp.d[d];
            let _ = self.write_mem(mem, addr, 4, v as u32);
            let _ = self.write_mem(mem, addr.wrapping_add(4), 4, (v >> 32) as u32);
        }
    }

    /// VFP data processing (coproc 10/11 CDP space).
    fn vfp_data(&mut self, op: u32) {
        let dp = op & (1 << 8) != 0;
        let (d, n, m) = if dp {
            (
                ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize,
                ((op >> 7 & 1) << 4 | (op >> 16 & 0xf)) as usize,
                ((op >> 5 & 1) << 4 | (op & 0xf)) as usize,
            )
        } else {
            (
                ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize,
                ((op >> 16 & 0xf) << 1 | (op >> 7 & 1)) as usize,
                ((op & 0xf) << 1 | (op >> 5 & 1)) as usize,
            )
        };
        if op >> 20 & 3 == 3 && op & 0x0080_0000 != 0 {
            return self.vfp_other(op, dp, d, m);
        }
        let opc = (op >> 23 & 1) << 2 | (op >> 20 & 3);
        let o4 = op & (1 << 6) != 0;
        match (opc, o4) {
            (0x0, false) => self.vfp_fma(dp, d, n, m, true, false),  // VMLA
            (0x0, true) => self.vfp_fma(dp, d, n, m, false, false),  // VMLS
            (0x1, false) => self.vfp_fma(dp, d, n, m, true, true),   // VNMLS
            (0x1, true) => self.vfp_fma(dp, d, n, m, false, true),   // VNMLA
            (0x2, false) => self.vfp_bin(dp, d, n, m, |a, b| a * b),       // VMUL
            (0x2, true) => self.vfp_bin(dp, d, n, m, |a, b| -(a * b)),     // VNMUL
            (0x3, false) => self.vfp_bin(dp, d, n, m, |a, b| a + b),       // VADD
            (0x3, true) => self.vfp_bin(dp, d, n, m, |a, b| a - b),        // VSUB
            (0x4, false) => self.vfp_bin(dp, d, n, m, |a, b| a / b),       // VDIV
            (0x5, _) | (0x6, _) => {
                // VFNMA/VFNMS/VFMA/VFMS (fusion not modelled).
                self.vfp_fma(dp, d, n, m, !o4, opc == 0x5)
            }
            _ => self.undefined(op),
        }
    }

    fn vfp_bin(&mut self, dp: bool, d: usize, n: usize, m: usize, f: impl Fn(f64, f64) -> f64) {
        if dp {
            let r = f(self.vfp.f64(n), self.vfp.f64(m));
            self.vfp.set_f64(d, r);
        } else {
            let r = f(self.vfp.f32(n) as f64, self.vfp.f32(m) as f64);
            self.vfp.set_f32(d, r as f32);
        }
    }

    /// d = (negate_d ? -d : d) +/- n*m.
    fn vfp_fma(&mut self, dp: bool, d: usize, n: usize, m: usize, add: bool, negate_d: bool) {
        if dp {
            let acc = if negate_d { -self.vfp.f64(d) } else { self.vfp.f64(d) };
            let p = self.vfp.f64(n) * self.vfp.f64(m);
            self.vfp.set_f64(d, if add { acc + p } else { acc - p });
        } else {
            let acc = if negate_d { -self.vfp.f32(d) } else { self.vfp.f32(d) };
            let p = self.vfp.f32(n) * self.vfp.f32(m);
            self.vfp.set_f32(d, if add { acc + p } else { acc - p });
        }
    }

    /// opc = 0b11 VFP operations (VMOV imm/reg, VABS, VNEG, VSQRT, VCMP, VCVT).
    fn vfp_other(&mut self, op: u32, dp: bool, d: usize, m: usize) {
        let opc2 = op >> 16 & 0xf;
        let op3 = op >> 6 & 3;
        if op & 0x40 == 0 && op & 0x20 == 0 {
            // VMOV (immediate): bits 7:4 of the second nibble are 0.
            let imm8 = (op >> 12 & 0xf0) | (op & 0xf);
            let v = vfp_expand_imm(imm8, dp);
            if dp {
                self.vfp.d[d] = v;
            } else {
                self.vfp.set_s(d, v as u32);
            }
            return;
        }
        match (opc2, op3) {
            (0x0, 0x1) => {
                if dp {
                    self.vfp.d[d] = self.vfp.d[m];
                } else {
                    let v = self.vfp.s(m);
                    self.vfp.set_s(d, v);
                }
            }
            (0x0, 0x3) => self.vfp_unary(dp, d, m, |x| x.abs()),
            (0x1, 0x1) => self.vfp_unary(dp, d, m, |x| -x),
            (0x1, 0x3) => self.vfp_unary(dp, d, m, |x| x.sqrt()),
            (0x4 | 0x5, _) => self.vfp_compare(op, dp, d, m),
            (0x7, 0x3) => {
                // VCVT between single and double precision.
                if dp {
                    let sd = ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize;
                    self.vfp.set_f32(sd, self.vfp.f64(m) as f32);
                } else {
                    let dd = ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize;
                    self.vfp.set_f64(dd, self.vfp.f32(m) as f64);
                }
            }
            (0x8, _) | (0xc, _) | (0xd, _) => self.vfp_cvt_int(op, dp),
            _ => self.undefined(op),
        }
    }

    fn vfp_unary(&mut self, dp: bool, d: usize, m: usize, f: impl Fn(f64) -> f64) {
        if dp {
            let r = f(self.vfp.f64(m));
            self.vfp.set_f64(d, r);
        } else {
            let r = f(self.vfp.f32(m) as f64) as f32;
            self.vfp.set_f32(d, r);
        }
    }

    fn vfp_compare(&mut self, op: u32, dp: bool, d: usize, m: usize) {
        let with_zero = op & (1 << 16) != 0;
        let (a, b) = if dp {
            (self.vfp.f64(d), if with_zero { 0.0 } else { self.vfp.f64(m) })
        } else {
            (self.vfp.f32(d) as f64, if with_zero { 0.0 } else { self.vfp.f32(m) as f64 })
        };
        let (n, z, c, v) = if a.is_nan() || b.is_nan() {
            (false, false, true, true)
        } else if a == b {
            (false, true, true, false)
        } else if a < b {
            (true, false, false, false)
        } else {
            (false, false, true, false)
        };
        self.vfp.fpscr = (self.vfp.fpscr & 0x0fff_ffff)
            | (n as u32) << 31
            | (z as u32) << 30
            | (c as u32) << 29
            | (v as u32) << 28;
    }

    fn vfp_cvt_int(&mut self, op: u32, dp: bool) {
        let opc2 = op >> 16 & 0xf;
        if opc2 == 0x8 {
            // Integer -> float; source is a single S register.
            let sm = ((op & 0xf) << 1 | (op >> 5 & 1)) as usize;
            let signed = op & (1 << 7) != 0;
            let i = self.vfp.s(sm);
            let val = if signed { i as i32 as f64 } else { i as f64 };
            let dd = if dp { ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize } else { ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize };
            if dp {
                self.vfp.set_f64(dd, val);
            } else {
                self.vfp.set_f32(dd, val as f32);
            }
        } else {
            // Float -> integer; destination is a single S register.
            let sd = ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize;
            let m = if dp { ((op >> 5 & 1) << 4 | (op & 0xf)) as usize } else { ((op & 0xf) << 1 | (op >> 5 & 1)) as usize };
            let signed = opc2 & 1 != 0;
            let val = if dp { self.vfp.f64(m) } else { self.vfp.f32(m) as f64 };
            let r = if signed {
                val.clamp(i32::MIN as f64, i32::MAX as f64) as i32 as u32
            } else {
                val.clamp(0.0, u32::MAX as f64) as u32
            };
            self.vfp.set_s(sd, r);
        }
    }

    // ---- NEON ----

    /// NEON data processing (ARM 0xf2.., Thumb 0xef../0xff..).
    pub(super) fn neon_dp(&mut self, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        let q = op & (1 << 6) != 0;
        let regs = if q { 2 } else { 1 };
        let (d, n, m) = (
            ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize,
            ((op >> 7 & 1) << 4 | (op >> 16 & 0xf)) as usize,
            ((op >> 5 & 1) << 4 | (op & 0xf)) as usize,
        );
        let u = op & (1 << 24) != 0;
        let a = op >> 8 & 0xf;
        let b4 = op & (1 << 4) != 0;
        let size = op >> 20 & 3;

        // One register and modified immediate (bit 23 set, low fields zero).
        if op & 0x0fb8_0090 == 0x0f80_0010 {
            return self.neon_imm(op, d, q);
        }

        // Three registers of the same length.
        match (a, b4) {
            (0x1, true) => {
                // Bitwise: VAND/VBIC/VORR/VORN/VEOR/VBSL/VBIT/VBIF.
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    let dd = self.vfp.d[d + i];
                    self.vfp.d[d + i] = match (u, size) {
                        (false, 0) => x & y,
                        (false, 1) => x & !y,
                        (false, 2) => x | y,
                        (false, 3) => x | !y,
                        (true, 0) => x ^ y,
                        (true, 1) => (dd & y) | (x & !y), // VBSL (d holds select mask)
                        (true, 2) => dd ^ ((dd ^ x) & y), // VBIT
                        _ => dd ^ ((dd ^ x) & !y),         // VBIF
                    };
                }
            }
            (0x8, false) => {
                // VADD / VSUB (integer).
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    self.vfp.d[d + i] = if u { lane_sub(x, y, size) } else { lane_add(x, y, size) };
                }
            }
            (0x8, true) => {
                // VTST / VCEQ.
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    self.vfp.d[d + i] = if u { lane_ceq(x, y, size) } else { lane_tst(x, y, size) };
                }
            }
            (0x9, true) => {
                // VMUL (integer, poly not modelled).
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    self.vfp.d[d + i] = lane_mul(x, y, size);
                }
            }
            (0xd, false) if !u => {
                // VADD/VSUB.f32 (bit21 selects sub).
                let sub = op & (1 << 21) != 0;
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    self.vfp.d[d + i] = lane_fop(x, y, |a, b| if sub { a - b } else { a + b });
                }
            }
            (0xd, true) if !u => {
                // VMUL.f32.
                for i in 0..regs {
                    let (x, y) = (self.vfp.d[n + i], self.vfp.d[m + i]);
                    self.vfp.d[d + i] = lane_fop(x, y, |a, b| a * b);
                }
            }
            _ => self.report_simd(op, "NEON data op"),
        }
    }

    fn neon_imm(&mut self, op: u32, d: usize, q: bool) {
        let cmode = op >> 8 & 0xf;
        let opbit = op >> 5 & 1;
        let imm8 = (op >> 24 & 1) << 7 | (op >> 16 & 0x70) | (op & 0xf);
        let imm = adv_simd_expand_imm(cmode, opbit, imm8);
        let regs = if q { 2 } else { 1 };
        for i in 0..regs {
            let cur = self.vfp.d[d + i];
            self.vfp.d[d + i] = match (cmode, opbit) {
                (c, 1) if c & 1 != 0 && c < 0xc => cur & imm, // VBIC imm
                (c, 0) if c & 1 != 0 && c < 0xc => cur | imm, // VORR imm
                (c, 1) if c < 0xe => !imm,                     // VMVN imm
                _ => imm,                                      // VMOV imm
            };
        }
    }

    /// NEON load/store. The contiguous VLD1/VST1 "multiple single element"
    /// forms are modelled; other structure forms fall back to a plain copy
    /// of the register count, which is correct for the 1-register cases.
    pub(super) fn neon_ldst(&mut self, mem: &mut impl A9Mem, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        let rn = (op >> 16 & 0xf) as usize;
        let rm = (op & 0xf) as usize;
        let d = ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize;
        let load = op & (1 << 21) != 0;
        let type_ = op >> 8 & 0xf;
        let regs = match type_ {
            0x7 => 1,
            0xa => 2,
            0x6 => 3,
            0x2 => 4,
            _ => {
                self.report_simd(op, "NEON structured ld/st");
                1
            }
        };
        let mut addr = self.r[rn];
        let bytes = (regs * 8) as u32;
        for i in 0..regs {
            if load {
                let Ok(lo) = self.read_mem(mem, addr, 4) else { return };
                let Ok(hi) = self.read_mem(mem, addr.wrapping_add(4), 4) else { return };
                self.vfp.d[(d + i) & 31] = lo as u64 | (hi as u64) << 32;
            } else {
                let v = self.vfp.d[(d + i) & 31];
                if self.write_mem(mem, addr, 4, v as u32).is_err() {
                    return;
                }
                let _ = self.write_mem(mem, addr.wrapping_add(4), 4, (v >> 32) as u32);
            }
            addr = addr.wrapping_add(8);
        }
        // Writeback: Rm = 15 none, Rm = 13 advance by size, else by Rm.
        if rm == 13 {
            self.r[rn] = self.r[rn].wrapping_add(bytes);
        } else if rm != 15 {
            self.r[rn] = self.r[rn].wrapping_add(self.r[rm]);
        }
    }
}

// ---- lanewise NEON helpers ----

/// Apply `f` to each `bits`-wide lane of two doublewords.
fn lanewise(x: u64, y: u64, bits: u32, f: impl Fn(u64, u64) -> u64) -> u64 {
    let mask = if bits == 64 { u64::MAX } else { (1u64 << bits) - 1 };
    let mut out = 0u64;
    let mut sh = 0;
    while sh < 64 {
        let r = f(x >> sh & mask, y >> sh & mask) & mask;
        out |= r << sh;
        sh += bits as u64;
    }
    out
}

fn lane_add(x: u64, y: u64, size: u32) -> u64 {
    lanewise(x, y, 8 << size, |a, b| a.wrapping_add(b))
}
fn lane_sub(x: u64, y: u64, size: u32) -> u64 {
    lanewise(x, y, 8 << size, |a, b| a.wrapping_sub(b))
}
fn lane_mul(x: u64, y: u64, size: u32) -> u64 {
    lanewise(x, y, 8 << size, |a, b| a.wrapping_mul(b))
}
fn lane_ceq(x: u64, y: u64, size: u32) -> u64 {
    // lanewise masks the result to the lane width, so return all-ones.
    lanewise(x, y, 8 << size, |a, b| if a == b { u64::MAX } else { 0 })
}
fn lane_tst(x: u64, y: u64, size: u32) -> u64 {
    let bits = 8 << size;
    lanewise(x, y, bits, move |a, b| if a & b != 0 { u64::MAX } else { 0 })
}
fn lane_fop(x: u64, y: u64, f: impl Fn(f32, f32) -> f32) -> u64 {
    lanewise(x, y, 32, move |a, b| f(f32::from_bits(a as u32), f32::from_bits(b as u32)).to_bits() as u64)
}

/// VFPExpandImm (VMOV immediate) for single or double precision.
fn vfp_expand_imm(imm8: u32, dp: bool) -> u64 {
    let sign = (imm8 >> 7 & 1) as u64;
    let b6 = (imm8 >> 6 & 1) as u64;
    let exp_lo = (imm8 >> 4 & 3) as u64;
    let frac = (imm8 & 0xf) as u64;
    if dp {
        // sign : NOT(b6) : Replicate(b6, 8) : imm8<5:4> : Zeros(48)
        let exp = (b6 ^ 1) << 10 | (if b6 == 1 { 0xff } else { 0 }) << 2 | exp_lo;
        sign << 63 | exp << 52 | frac << 48
    } else {
        // sign : NOT(b6) : Replicate(b6, 5) : imm8<5:4> : Zeros(19)
        let exp = (b6 ^ 1) << 7 | (if b6 == 1 { 0x1f } else { 0 }) << 2 | exp_lo;
        sign << 31 | exp << 23 | frac << 19
    }
}

/// AdvSIMDExpandImm for one 64-bit doubleword.
fn adv_simd_expand_imm(cmode: u32, op: u32, imm8: u32) -> u64 {
    let b = imm8 as u64;
    let rep32 = |v: u64| v << 32 | v;
    match cmode {
        0x0 | 0x1 => rep32(b),
        0x2 | 0x3 => rep32(b << 8),
        0x4 | 0x5 => rep32(b << 16),
        0x6 | 0x7 => rep32(b << 24),
        0x8 | 0x9 => rep32(b << 16 | b),
        0xa | 0xb => rep32(b << 24 | b << 8),
        0xc => rep32(b << 8 | 0xff),
        0xd => rep32(b << 16 | 0xffff),
        0xe if op == 0 => (0..8).fold(0u64, |a, i| a | b << (8 * i)),
        0xf if op == 0 => {
            let f = vfp_expand_imm(imm8, false);
            f << 32 | f
        }
        _ => (0..8).fold(0u64, |a, i| a | if imm8 >> i & 1 != 0 { 0xffu64 << (8 * i) } else { 0 }),
    }
}
