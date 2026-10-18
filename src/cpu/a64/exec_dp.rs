//! Data processing: immediate and register forms.

use super::*;

/// DecodeBitMasks from the ARM ARM: returns (wmask, tmask).
pub fn decode_bit_masks(n: u32, imms: u32, immr: u32, immediate: bool, datasize: u32) -> Option<(u64, u64)> {
    let combined = (n << 6) | (!imms & 0x3f);
    if combined == 0 {
        return None;
    }
    let len = 31 - combined.leading_zeros();
    if len < 1 {
        return None;
    }
    let levels = (1u32 << len) - 1;
    if immediate && (imms & levels) == levels {
        return None;
    }
    let s = imms & levels;
    let r = immr & levels;
    let diff = s.wrapping_sub(r) & levels;
    let esize = 1u32 << len;
    let d = diff & levels;
    let welem = ones(s + 1);
    let telem = ones(d + 1);
    let welem = ror(welem, r, esize);
    let wmask = replicate(welem, esize, datasize);
    let tmask = replicate(telem, esize, datasize);
    Some((wmask, tmask))
}

#[inline]
fn ones(n: u32) -> u64 {
    if n >= 64 {
        u64::MAX
    } else {
        (1u64 << n) - 1
    }
}

#[inline]
fn ror(v: u64, r: u32, esize: u32) -> u64 {
    if r == 0 {
        return v;
    }
    let mask = ones(esize);
    ((v >> r) | (v << (esize - r))) & mask
}

#[inline]
fn replicate(v: u64, esize: u32, datasize: u32) -> u64 {
    let mut out = 0u64;
    let mut i = 0;
    while i < datasize {
        out |= v << i;
        i += esize;
    }
    out
}

impl Core {
    /// AddWithCarry; returns result and sets flags when `set`.
    #[inline]
    pub fn add_with_carry(&mut self, sf: bool, a: u64, b: u64, carry: bool, set: bool) -> u64 {
        if sf {
            let (r1, c1) = a.overflowing_add(b);
            let (r, c2) = r1.overflowing_add(carry as u64);
            if set {
                self.n = (r as i64) < 0;
                self.z = r == 0;
                self.c = c1 || c2;
                self.v = ((a ^ r) & (b ^ r)) >> 63 != 0;
            }
            r
        } else {
            let a = a as u32;
            let b = b as u32;
            let wide = a as u64 + b as u64 + carry as u64;
            let r = wide as u32;
            if set {
                self.n = (r as i32) < 0;
                self.z = r == 0;
                self.c = wide >> 32 != 0;
                self.v = ((a ^ r) & (b ^ r)) >> 31 != 0;
            }
            r as u64
        }
    }

    #[inline]
    fn set_nz_logic(&mut self, sf: bool, r: u64) {
        if sf {
            self.n = (r as i64) < 0;
            self.z = r == 0;
        } else {
            self.n = (r as u32 as i32) < 0;
            self.z = r as u32 == 0;
        }
        self.c = false;
        self.v = false;
    }

    pub(super) fn exec_dp_imm(&mut self, i: u32) -> Exec {
        let sf = bit(i, 31);
        let rd = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        match bits(i, 25, 23) {
            0b000 | 0b001 => {
                // ADR / ADRP
                let immlo = bits(i, 30, 29) as u64;
                let immhi = bits(i, 23, 5) as u64;
                let imm = sext((immhi << 2) | immlo, 21);
                let v = if bit(i, 31) {
                    (self.cur_pc & !0xfff).wrapping_add(imm << 12)
                } else {
                    self.cur_pc.wrapping_add(imm)
                };
                self.set_xr(rd, v);
            }
            0b010 => {
                // ADD/SUB (immediate)
                let op = bit(i, 30);
                let s = bit(i, 29);
                let sh = bit(i, 22);
                let mut imm = bits(i, 21, 10) as u64;
                if sh {
                    imm <<= 12;
                }
                let a = self.xr_sp(rn);
                let r = if op {
                    self.add_with_carry(sf, a, !imm, true, s)
                } else {
                    self.add_with_carry(sf, a, imm, false, s)
                };
                let r = if sf { r } else { r & 0xffff_ffff };
                if s {
                    self.set_xr(rd, r);
                } else {
                    self.set_xr_sp(rd, r);
                }
            }
            0b100 => {
                // Logical (immediate)
                let opc = bits(i, 30, 29);
                let n = bits(i, 22, 22);
                if !sf && n != 0 {
                    return Err(self.undefined());
                }
                let Some((imm, _)) =
                    decode_bit_masks(n, bits(i, 15, 10), bits(i, 21, 16), true, if sf { 64 } else { 32 })
                else {
                    return Err(self.undefined());
                };
                let a = self.xr(rn);
                let r = match opc {
                    0 => a & imm,
                    1 => a | imm,
                    2 => a ^ imm,
                    _ => a & imm,
                };
                let r = if sf { r } else { r & 0xffff_ffff };
                if opc == 3 {
                    self.set_nz_logic(sf, r);
                    self.set_xr(rd, r);
                } else {
                    self.set_xr_sp(rd, r);
                }
            }
            0b101 => {
                // Move wide
                let opc = bits(i, 30, 29);
                let hw = bits(i, 22, 21);
                if !sf && hw >= 2 {
                    return Err(self.undefined());
                }
                let pos = hw * 16;
                let imm = (bits(i, 20, 5) as u64) << pos;
                let r = match opc {
                    0 => !imm,                                      // MOVN
                    2 => imm,                                       // MOVZ
                    3 => (self.xr(rd) & !(0xffffu64 << pos)) | imm, // MOVK
                    _ => return Err(self.undefined()),
                };
                self.set_reg(sf, rd, r);
            }
            0b110 => {
                // Bitfield
                let opc = bits(i, 30, 29);
                let n = bits(i, 22, 22);
                let immr = bits(i, 21, 16);
                let imms = bits(i, 15, 10);
                let datasize = if sf { 64 } else { 32 };
                if (sf as u32) != n {
                    return Err(self.undefined());
                }
                let Some((wmask, tmask)) = decode_bit_masks(n, imms, immr, false, datasize) else {
                    return Err(self.undefined());
                };
                let src = self.xr(rn);
                let dst = self.xr(rd);
                let rot = |v: u64| -> u64 {
                    if datasize == 64 {
                        v.rotate_right(immr)
                    } else {
                        (v as u32).rotate_right(immr) as u64
                    }
                };
                let bot = |inzero: bool| -> u64 {
                    let base = if inzero { 0 } else { dst };
                    (base & !wmask) | (rot(src) & wmask)
                };
                let r = match opc {
                    0 => {
                        // SBFM
                        let b = bot(true);
                        let sign = (src >> imms) & 1;
                        let top = if sign != 0 { ones(datasize) } else { 0 };
                        (top & !tmask) | (b & tmask)
                    }
                    1 => {
                        // BFM
                        let b = bot(false);
                        (dst & !tmask) | (b & tmask)
                    }
                    2 => bot(true) & tmask, // UBFM
                    _ => return Err(self.undefined()),
                };
                self.set_reg(sf, rd, r);
            }
            0b111 => {
                // EXTR
                let rm = bits(i, 20, 16);
                let lsb = bits(i, 15, 10);
                let a = self.xr(rn);
                let b = self.xr(rm);
                let r = if sf {
                    if lsb == 0 {
                        b
                    } else {
                        (b >> lsb) | (a << (64 - lsb))
                    }
                } else {
                    let v = ((a as u32 as u64) << 32) | (b as u32 as u64);
                    (v >> lsb) & 0xffff_ffff
                };
                self.set_reg(sf, rd, r);
            }
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    #[inline]
    fn shift_reg(&self, sf: bool, v: u64, typ: u32, amount: u32) -> u64 {
        if sf {
            match typ {
                0 => v << amount,
                1 => v >> amount,
                2 => ((v as i64) >> amount) as u64,
                _ => v.rotate_right(amount),
            }
        } else {
            let v = v as u32;
            (match typ {
                0 => v << amount,
                1 => v >> amount,
                2 => ((v as i32) >> amount) as u32,
                _ => v.rotate_right(amount),
            }) as u64
        }
    }

    /// Extended register operand (UXTB..SXTX with shift).
    #[inline]
    pub fn extend_reg(&self, v: u64, option: u32, shift: u32) -> u64 {
        let e = match option {
            0 => v & 0xff,
            1 => v & 0xffff,
            2 => v & 0xffff_ffff,
            3 => v,
            4 => v as u8 as i8 as i64 as u64,
            5 => v as u16 as i16 as i64 as u64,
            6 => v as u32 as i32 as i64 as u64,
            _ => v,
        };
        e << shift
    }

    pub(super) fn exec_dp_reg(&mut self, i: u32) -> Exec {
        let sf = bit(i, 31);
        let rd = bits(i, 4, 0);
        let rn = bits(i, 9, 5);
        let rm = bits(i, 20, 16);
        let op1 = bit(i, 28);
        let op2 = bits(i, 24, 21);
        if !op1 {
            if op2 & 0b1000 == 0 {
                // Logical (shifted register)
                let typ = bits(i, 23, 22);
                let amount = bits(i, 15, 10);
                if !sf && amount >= 32 {
                    return Err(self.undefined());
                }
                let mut b = self.shift_reg(sf, self.xr(rm), typ, amount);
                if bit(i, 21) {
                    b = !b;
                }
                let a = self.xr(rn);
                let opc = bits(i, 30, 29);
                let r = match opc {
                    0 => a & b,
                    1 => a | b,
                    2 => a ^ b,
                    _ => a & b,
                };
                let r = if sf { r } else { r & 0xffff_ffff };
                if opc == 3 {
                    self.set_nz_logic(sf, r);
                }
                self.set_xr(rd, r);
            } else if op2 & 1 == 0 {
                // Add/sub (shifted register)
                let typ = bits(i, 23, 22);
                let amount = bits(i, 15, 10);
                if typ == 3 || (!sf && amount >= 32) {
                    return Err(self.undefined());
                }
                let b = self.shift_reg(sf, self.xr(rm), typ, amount);
                let a = self.xr(rn);
                let s = bit(i, 29);
                let r = if bit(i, 30) {
                    self.add_with_carry(sf, a, !b, true, s)
                } else {
                    self.add_with_carry(sf, a, b, false, s)
                };
                self.set_reg(sf, rd, r);
            } else {
                // Add/sub (extended register)
                let option = bits(i, 15, 13);
                let shift = bits(i, 12, 10);
                if shift > 4 {
                    return Err(self.undefined());
                }
                let b = self.extend_reg(self.xr(rm), option, shift);
                let a = self.xr_sp(rn);
                let s = bit(i, 29);
                let r = if bit(i, 30) {
                    self.add_with_carry(sf, a, !b, true, s)
                } else {
                    self.add_with_carry(sf, a, b, false, s)
                };
                let r = if sf { r } else { r & 0xffff_ffff };
                if s {
                    self.set_xr(rd, r);
                } else {
                    self.set_xr_sp(rd, r);
                }
            }
            return Ok(());
        }
        match op2 {
            0b0000 => {
                if bits(i, 15, 10) != 0 {
                    return Err(self.undefined());
                }
                // ADC/ADCS/SBC/SBCS
                let a = self.xr(rn);
                let mut b = self.xr(rm);
                if bit(i, 30) {
                    b = !b;
                }
                let c = self.c;
                let r = self.add_with_carry(sf, a, b, c, bit(i, 29));
                self.set_reg(sf, rd, r);
            }
            0b0010 => {
                // CCMN/CCMP (register or immediate)
                if !bit(i, 29) || bit(i, 10) || bit(i, 4) {
                    return Err(self.undefined());
                }
                let cond = bits(i, 15, 12);
                let nzcv = bits(i, 3, 0) as u64;
                let a = self.xr(rn);
                let b = if bit(i, 11) { rm as u64 } else { self.xr(rm) };
                if self.condition(cond) {
                    if bit(i, 30) {
                        self.add_with_carry(sf, a, !b, true, true);
                    } else {
                        self.add_with_carry(sf, a, b, false, true);
                    }
                } else {
                    self.set_nzcv(nzcv << 28);
                }
            }
            0b0100 => {
                // Conditional select
                if bit(i, 29) || bit(i, 11) {
                    return Err(self.undefined());
                }
                let cond = bits(i, 15, 12);
                let op = bit(i, 30);
                let o2 = bit(i, 10);
                let r = if self.condition(cond) {
                    self.xr(rn)
                } else {
                    let b = self.xr(rm);
                    match (op, o2) {
                        (false, false) => b,
                        (false, true) => b.wrapping_add(1),
                        (true, false) => !b,
                        (true, true) => b.wrapping_neg(),
                    }
                };
                self.set_reg(sf, rd, r);
            }
            0b0110 => {
                if bit(i, 30) {
                    self.dp_1src(i, sf, rd, rn)?;
                } else {
                    self.dp_2src(i, sf, rd, rn, rm)?;
                }
            }
            o if o & 0b1000 != 0 => self.dp_3src(i, sf, rd, rn, rm)?,
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn dp_1src(&mut self, i: u32, sf: bool, rd: u32, rn: u32) -> Exec {
        if bits(i, 20, 16) != 0 || bit(i, 29) {
            return Err(self.undefined());
        }
        let a = self.xr(rn);
        let r = match (bits(i, 15, 10), sf) {
            (0, true) => a.reverse_bits(),
            (0, false) => (a as u32).reverse_bits() as u64,
            (1, true) => {
                // REV16
                let mut r = 0u64;
                for h in 0..4 {
                    let x = (a >> (16 * h)) as u16;
                    r |= (x.swap_bytes() as u64) << (16 * h);
                }
                r
            }
            (1, false) => {
                let lo = (a as u16).swap_bytes() as u64;
                let hi = ((a >> 16) as u16).swap_bytes() as u64;
                lo | (hi << 16)
            }
            (2, true) => {
                // REV32
                let lo = (a as u32).swap_bytes() as u64;
                let hi = ((a >> 32) as u32).swap_bytes() as u64;
                lo | (hi << 32)
            }
            (2, false) => (a as u32).swap_bytes() as u64,
            (3, true) => a.swap_bytes(),
            (4, true) => a.leading_zeros() as u64,
            (4, false) => (a as u32).leading_zeros() as u64,
            (5, true) => {
                let x = a ^ (a << 1);
                (x | 1).leading_zeros() as u64
            }
            (5, false) => {
                let a = a as u32;
                let x = a ^ (a << 1);
                (x | 1).leading_zeros() as u64
            }
            _ => return Err(self.undefined()),
        };
        self.set_reg(sf, rd, r);
        Ok(())
    }

    fn dp_2src(&mut self, i: u32, sf: bool, rd: u32, rn: u32, rm: u32) -> Exec {
        if bit(i, 29) {
            return Err(self.undefined());
        }
        let a = self.xr(rn);
        let b = self.xr(rm);
        let opcode = bits(i, 15, 10);
        let r = match opcode {
            0b000010 => {
                // UDIV
                if sf {
                    if b == 0 {
                        0
                    } else {
                        a / b
                    }
                } else {
                    let (a, b) = (a as u32, b as u32);
                    if b == 0 {
                        0
                    } else {
                        (a / b) as u64
                    }
                }
            }
            0b000011 => {
                // SDIV
                if sf {
                    let (a, b) = (a as i64, b as i64);
                    if b == 0 {
                        0
                    } else {
                        a.wrapping_div(b) as u64
                    }
                } else {
                    let (a, b) = (a as i32, b as i32);
                    if b == 0 {
                        0
                    } else {
                        a.wrapping_div(b) as u32 as u64
                    }
                }
            }
            0b001000..=0b001011 => {
                let typ = opcode & 3;
                let amount = if sf { (b & 63) as u32 } else { (b & 31) as u32 };
                self.shift_reg(sf, a, typ, amount)
            }
            0b010000..=0b010111 => {
                // CRC32 / CRC32C
                let sz = opcode & 3;
                let castagnoli = opcode & 4 != 0;
                if (sz == 3) != sf {
                    return Err(self.undefined());
                }
                crc32(a as u32, b, 1 << sz, castagnoli) as u64
            }
            _ => return Err(self.undefined()),
        };
        self.set_reg(sf, rd, r);
        Ok(())
    }

    fn dp_3src(&mut self, i: u32, sf: bool, rd: u32, rn: u32, rm: u32) -> Exec {
        let ra = bits(i, 14, 10);
        let op31 = bits(i, 23, 21);
        let o0 = bit(i, 15);
        let a = self.xr(rn);
        let b = self.xr(rm);
        let acc = self.xr(ra);
        let r = match (op31, o0) {
            (0, false) => acc.wrapping_add(a.wrapping_mul(b)),
            (0, true) => acc.wrapping_sub(a.wrapping_mul(b)),
            (1, _) if sf => {
                let p = (a as i32 as i64).wrapping_mul(b as i32 as i64) as u64;
                if o0 {
                    acc.wrapping_sub(p)
                } else {
                    acc.wrapping_add(p)
                }
            }
            (5, _) if sf => {
                let p = (a as u32 as u64).wrapping_mul(b as u32 as u64);
                if o0 {
                    acc.wrapping_sub(p)
                } else {
                    acc.wrapping_add(p)
                }
            }
            (2, false) if sf => (((a as i64 as i128) * (b as i64 as i128)) >> 64) as u64,
            (6, false) if sf => (((a as u128) * (b as u128)) >> 64) as u64,
            _ => return Err(self.undefined()),
        };
        self.set_reg(sf, rd, r);
        Ok(())
    }
}

/// CRC32 (poly 0x04C11DB7, reflected) or CRC32C (0x1EDC6F41) over `bytes`
/// little-endian bytes of `val`.
pub fn crc32(mut crc: u32, val: u64, bytes: usize, castagnoli: bool) -> u32 {
    let poly: u32 = if castagnoli { 0x82f6_3b78 } else { 0xedb8_8320 };
    for k in 0..bytes {
        crc ^= ((val >> (8 * k)) & 0xff) as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ poly } else { crc >> 1 };
        }
    }
    crc
}
