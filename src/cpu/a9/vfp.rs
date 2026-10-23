//! VFPv3 and NEON (Advanced SIMD). The register file is 32 doublewords,
//! viewable as S (32-bit), D (64-bit) and Q (128-bit) registers.
//!
//! VFP scalar arithmetic is modelled with host f32/f64 (default rounding, no
//! trap handling). NEON covers the load/store, bitwise, immediate and the
//! common integer/float lane operations; anything else is reported once and
//! skipped (the mixer's heavier NEON is not needed to boot the ADSP OS).
//! FPSCR keeps the compare flags (for VMRS to APSR) and the enable bits.

use super::fp;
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

    fn fp_ctl(&self) -> fp::Ctl {
        fp::Ctl::from_fpscr(self.vfp.fpscr)
    }

    /// A VFP register as raw bits (S registers in the low 32 bits).
    fn fget(&self, dp: bool, i: usize) -> u64 {
        if dp {
            self.vfp.d[i]
        } else {
            self.vfp.s(i) as u64
        }
    }

    fn fset(&mut self, dp: bool, i: usize, v: u64) {
        if dp {
            self.vfp.d[i] = v;
        } else {
            self.vfp.set_s(i, v as u32);
        }
    }

    /// Register transfers (MRC/MCR and MRRC/MCRR forms) and VFP data
    /// processing (CDP form) on CP10/11.
    pub(super) fn vfp_op(&mut self, op: u32) {
        if !self.vfp_enabled() {
            return self.undefined(op);
        }
        match op >> 24 & 0xf {
            0xc => self.vfp_double_transfer(op),
            0xe if op & 0x10 != 0 => {
                if op & 0x100 == 0 {
                    match op >> 21 & 7 {
                        0 => self.vfp_vmov_single(op),
                        7 => self.vfp_sysreg(op),
                        _ => self.undefined(op),
                    }
                } else if op & (1 << 20) != 0 {
                    self.vfp_scalar_to_core(op);
                } else if op & (1 << 23) == 0 {
                    self.vfp_core_to_scalar(op);
                } else {
                    self.vfp_vdup(op);
                }
            }
            0xe => self.vfp_data(op),
            _ => self.undefined(op),
        }
    }

    fn vfp_sysreg(&mut self, op: u32) {
        let rt = (op >> 12 & 0xf) as usize;
        let reg = op >> 16 & 0xf;
        if op & (1 << 20) != 0 {
            let v = match reg {
                0 => 0x4103_3094, // FPSID: Cortex-A9 VFPv3
                1 => self.vfp.fpscr,
                6 => 0x0111_1111, // MVFR1
                7 => 0x1011_0222, // MVFR0
                8 => self.vfp.fpexc,
                _ => return self.undefined(op),
            };
            if rt == 15 {
                // VMRS APSR_nzcv, FPSCR
                self.cpsr = (self.cpsr & 0x0fff_ffff) | (v & 0xf000_0000);
            } else {
                self.r[rt] = v;
            }
        } else {
            let v = self.r[rt];
            match reg {
                1 => {
                    if v >> 16 & 0x37 != 0 {
                        crate::warn!("ADSP: VFP short vectors (FPSCR {:#x}) are not supported", v);
                    }
                    self.vfp.fpscr = v & 0xfff7_009f;
                }
                8 => self.vfp.fpexc = v & 0xe000_0000 | (self.vfp.fpexc & 0x1fff_ffff),
                0 | 6 | 7 => {}
                _ => self.undefined(op),
            }
        }
    }

    /// VMOV between a core register and a single precision register.
    fn vfp_vmov_single(&mut self, op: u32) {
        let rt = (op >> 12 & 0xf) as usize;
        let n = ((op >> 16 & 0xf) << 1 | (op >> 7 & 1)) as usize;
        if op & (1 << 20) != 0 {
            self.r[rt] = self.vfp.s(n);
        } else {
            let v = self.r[rt];
            self.vfp.set_s(n, v);
        }
    }

    /// Element size and bit offset of a VMOV scalar (opc1:opc2).
    fn scalar_lane(op: u32) -> Option<(u32, u32)> {
        let opc1 = op >> 21 & 3;
        let opc2 = op >> 5 & 3;
        if opc1 & 2 != 0 {
            Some((8, ((opc1 & 1) << 2 | opc2) * 8))
        } else if opc2 & 1 != 0 {
            Some((16, ((opc1 & 1) << 1 | opc2 >> 1) * 16))
        } else if opc2 == 0 {
            Some((32, (opc1 & 1) * 32))
        } else {
            None
        }
    }

    /// VMOV.<size> Rt, Dn[x] (sign or zero extended).
    fn vfp_scalar_to_core(&mut self, op: u32) {
        let Some((size, shift)) = Self::scalar_lane(op) else { return self.undefined(op) };
        let unsigned = op & (1 << 23) != 0;
        if size == 32 && unsigned {
            return self.undefined(op);
        }
        let n = ((op >> 3 & 0x10) | (op >> 16 & 0xf)) as usize;
        let v = (self.vfp.d[n] >> shift) as u32;
        let v = match (size, unsigned) {
            (8, true) => v & 0xff,
            (8, false) => v as i8 as i32 as u32,
            (16, true) => v & 0xffff,
            (16, false) => v as i16 as i32 as u32,
            _ => v,
        };
        self.r[(op >> 12 & 0xf) as usize] = v;
    }

    /// VMOV.<size> Dd[x], Rt.
    fn vfp_core_to_scalar(&mut self, op: u32) {
        let Some((size, shift)) = Self::scalar_lane(op) else { return self.undefined(op) };
        let d = ((op >> 3 & 0x10) | (op >> 16 & 0xf)) as usize;
        let mask = ((1u64 << size) - 1) << shift;
        let v = (self.r[(op >> 12 & 0xf) as usize] as u64) << shift & mask;
        self.vfp.d[d] = (self.vfp.d[d] & !mask) | v;
    }

    /// VDUP (ARM core register): fill a D or Q register.
    fn vfp_vdup(&mut self, op: u32) {
        let q = op & (1 << 21) != 0;
        let d = ((op >> 3 & 0x10) | (op >> 16 & 0xf)) as usize;
        if q && d & 1 != 0 {
            return self.undefined(op);
        }
        let v = self.r[(op >> 12 & 0xf) as usize] as u64;
        let pattern = match (op >> 22 & 1, op >> 5 & 1) {
            (0, 0) => (v & 0xffff_ffff) * 0x0000_0001_0000_0001,
            (0, 1) => (v & 0xffff) * 0x0001_0001_0001_0001,
            (1, 0) => (v & 0xff) * 0x0101_0101_0101_0101,
            _ => return self.undefined(op),
        };
        self.vfp.d[d] = pattern;
        if q {
            self.vfp.d[d + 1] = pattern;
        }
    }

    /// VMOV between two core registers and a D register or two S registers.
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
            if m == 31 {
                return self.undefined(op);
            }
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
        let first = if single {
            ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize
        } else {
            ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize
        };
        if p && !w {
            // VLDR / VSTR
            let base = if rn == 15 { self.reg(15) & !3 } else { self.r[rn] };
            let addr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
            if single {
                if load {
                    if let Ok(v) = self.read_mem(mem, addr, 4) {
                        self.vfp.set_s(first, v);
                    }
                } else {
                    let v = self.vfp.s(first);
                    let _ = self.write_mem(mem, addr, 4, v);
                }
            } else {
                self.vfp_mem_double(mem, addr, first, load);
            }
            return;
        }
        if p == u {
            // P=1 U=1, or P=0 U=0 without writeback: not VLDM/VSTM.
            return self.undefined(op);
        }
        // VLDM / VSTM (IA, or DB with writeback)
        let words = op & 0xff;
        let regs = if single { words } else { words / 2 } as usize;
        if regs == 0 || first + regs > if single { 32 } else { 32 } {
            return self.undefined(op);
        }
        let base = self.r[rn];
        let start = if u { base } else { base.wrapping_sub(words * 4) };
        let mut addr = start;
        for i in 0..regs {
            if single {
                if load {
                    let Ok(v) = self.read_mem(mem, addr, 4) else { return };
                    self.vfp.set_s(first + i, v);
                } else {
                    let v = self.vfp.s(first + i);
                    if self.write_mem(mem, addr, 4, v).is_err() {
                        return;
                    }
                }
                addr = addr.wrapping_add(4);
            } else {
                if !self.vfp_mem_double(mem, addr, first + i, load) {
                    return;
                }
                addr = addr.wrapping_add(8);
            }
        }
        if w {
            self.r[rn] = if u { base.wrapping_add(words * 4) } else { start };
        }
    }

    fn vfp_mem_double(&mut self, mem: &mut impl A9Mem, addr: u32, d: usize, load: bool) -> bool {
        if load {
            let Ok(lo) = self.read_mem(mem, addr, 4) else { return false };
            let Ok(hi) = self.read_mem(mem, addr.wrapping_add(4), 4) else { return false };
            self.vfp.d[d] = lo as u64 | (hi as u64) << 32;
            true
        } else {
            let v = self.vfp.d[d];
            self.write_mem(mem, addr, 4, v as u32).is_ok() && self.write_mem(mem, addr.wrapping_add(4), 4, (v >> 32) as u32).is_ok()
        }
    }

    /// VFP data processing.
    fn vfp_data(&mut self, op: u32) {
        let dp = op & (1 << 8) != 0;
        let reg = |hi: u32, lo: u32| -> usize {
            if dp {
                (lo << 4 | hi) as usize
            } else {
                (hi << 1 | lo) as usize
            }
        };
        let d = reg(op >> 12 & 0xf, op >> 22 & 1);
        let n = reg(op >> 16 & 0xf, op >> 7 & 1);
        let m = reg(op & 0xf, op >> 5 & 1);
        let c = self.fp_ctl();
        if c.rmode != 0 {
            let first = *self.reported.get(&0xffff_fffe).unwrap_or(&0) == 0;
            *self.reported.entry(0xffff_fffe).or_insert(0) += 1;
            if first {
                crate::warn!("ADSP: VFP rounding mode {} only applies to conversions", c.rmode);
            }
        }
        let negate = op & (1 << 6) != 0;
        let (fd, fn_, fm) = (self.fget(dp, d), self.fget(dp, n), self.fget(dp, m));
        let r = match (op >> 23 & 1) << 2 | (op >> 20 & 3) {
            0 => {
                // VMLA / VMLS
                let p = fp::mul(c, dp, fn_, fm);
                fp::add(c, dp, fd, if negate { fp::neg(dp, p) } else { p })
            }
            1 => {
                // VNMLS / VNMLA
                let p = fp::mul(c, dp, fn_, fm);
                fp::add(c, dp, fp::neg(dp, fd), if negate { fp::neg(dp, p) } else { p })
            }
            2 => {
                // VMUL / VNMUL
                let p = fp::mul(c, dp, fn_, fm);
                if negate {
                    fp::neg(dp, p)
                } else {
                    p
                }
            }
            3 if negate => fp::sub(c, dp, fn_, fm),
            3 => fp::add(c, dp, fn_, fm),
            4 if !negate => fp::div(c, dp, fn_, fm),
            7 => return self.vfp_other(op, dp, d, m),
            // VFMA and friends are VFPv4: not on the Cortex-A9.
            _ => return self.undefined(op),
        };
        self.fset(dp, d, r);
    }

    /// The opc1 = 1x11 operations: VMOV (immediate, register), VABS, VNEG,
    /// VSQRT, VCVTB/VCVTT, VCMP, and the conversions.
    fn vfp_other(&mut self, op: u32, dp: bool, d: usize, m: usize) {
        let c = self.fp_ctl();
        let opc2 = op >> 16 & 0xf;
        let o7 = op & (1 << 7) != 0;
        // Single precision register numbers for the mixed conversions.
        let sd = ((op >> 12 & 0xf) << 1 | (op >> 22 & 1)) as usize;
        let sm = ((op & 0xf) << 1 | (op >> 5 & 1)) as usize;
        let dd = ((op >> 22 & 1) << 4 | (op >> 12 & 0xf)) as usize;
        if op & (1 << 6) == 0 {
            // VMOV (immediate)
            if op & 0xb0 != 0 {
                return self.undefined(op);
            }
            let imm8 = (op >> 12 & 0xf0) | (op & 0xf);
            let v = vfp_expand_imm(imm8, dp);
            return self.fset(dp, d, v);
        }
        let fm = self.fget(dp, m);
        match (opc2, o7) {
            (0x0, false) => self.fset(dp, d, fm),
            (0x0, true) => self.fset(dp, d, fp::abs(dp, fm)),
            (0x1, false) => self.fset(dp, d, fp::neg(dp, fm)),
            (0x1, true) => self.fset(dp, d, fp::sqrt(c, dp, fm)),
            (0x2, _) if !dp => {
                // VCVTB/VCVTT: half (bottom/top of Sm) to single
                let h = (self.vfp.s(sm) >> if o7 { 16 } else { 0 }) as u16;
                self.vfp.set_s(sd, fp::f16_to_f32(c, h));
            }
            (0x3, _) if !dp => {
                // VCVTB/VCVTT: single to half (bottom/top of Sd, other half kept)
                let h = fp::f32_to_f16(c, self.vfp.s(sm)) as u32;
                let old = self.vfp.s(sd);
                self.vfp.set_s(sd, if o7 { (old & 0xffff) | h << 16 } else { (old & 0xffff_0000) | h });
            }
            (0x4 | 0x5, _) => {
                let fd = self.fget(dp, d);
                if opc2 == 5 && op & 0x2f != 0 {
                    return self.undefined(op);
                }
                let b = if opc2 == 5 { 0 } else { fm };
                self.vfp.fpscr = (self.vfp.fpscr & 0x0fff_ffff) | fp::compare(c, dp, fd, b);
            }
            (0x7, true) => {
                // VCVT between double and single precision
                if dp {
                    self.vfp.set_s(sd, fp::convert(c, false, self.vfp.d[m]) as u32);
                } else {
                    self.vfp.d[dd] = fp::convert(c, true, self.vfp.s(sm) as u64);
                }
            }
            (0x8, _) => {
                // VCVT integer (in Sm) to float; o7 = signed
                let v = fp::from_int(c, dp, self.vfp.s(sm), !o7);
                self.fset(dp, d, v);
            }
            (0xc | 0xd, _) => {
                // VCVT{R} float to integer (into Sd); o7 = round towards zero
                let v = fp::to_int(c, dp, fm, opc2 == 0xc, o7);
                self.vfp.set_s(sd, v);
            }
            (0xa | 0xb | 0xe | 0xf, _) => {
                // VCVT between float and fixed point, in place in Dd/Sd
                let size = if o7 { 32 } else { 16 };
                let imm = (op & 0xf) << 1 | (op >> 5 & 1);
                if imm > size {
                    return self.undefined(op);
                }
                let frac = size - imm;
                let unsigned = op & (1 << 16) != 0;
                let cur = self.fget(dp, d);
                let v = if opc2 & 4 != 0 {
                    let r = fp::to_fixed(c, dp, cur, size, frac, unsigned);
                    if dp {
                        r
                    } else {
                        r & 0xffff_ffff
                    }
                } else {
                    fp::from_fixed(c, dp, cur, size, frac, unsigned)
                };
                self.fset(dp, d, v);
            }
            _ => self.undefined(op),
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
        if q && (d | n | m) & 1 != 0 {
            // Q registers must use even D indices.
            return self.undefined(op);
        }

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
