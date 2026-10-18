//! MAX77620 PMIC real-time clock (I2C address 0x68 on the power bus).
//!
//! This is the battery-backed wall clock of the console (the Tegra RTC only
//! counts since power-on). It is seeded from the host clock and advances
//! with emulated time; the guest can set it.
//!
//! Registers used by boot software:
//!   0x03 RTCCNTL: [0] BCD (1 = BCD, 0 = binary), [1] HRMODE (1 = 24 h)
//!   0x04 RTCUPDATE0: [0] UDR (write buffer -> clock), [4] RBUDR (clock ->
//!        read buffer); both complete immediately
//!   0x05 RTCUPDATE1: [0] UDF, [1] RBUDF (update done flags)
//!   0x07 SEC 0x08 MIN 0x09 HOUR ([6] PM in 12 h mode) 0x0A DOW (one-hot)
//!   0x0B MONTH (1-12) 0x0C YEAR (since 2000) 0x0D DOM (1-31)

use super::i2c::I2cDevice;
use super::Ctx;

const RTCCNTL: u8 = 0x03;
const RTCUPDATE0: u8 = 0x04;
const RTCUPDATE1: u8 = 0x05;
const TIME_FIRST: usize = 0x07;
const TIME_LAST: usize = 0x0d;

const CNTL_BCD: u8 = 1 << 0;
const CNTL_24H: u8 = 1 << 1;
const UPDATE0_UDR: u8 = 1 << 0;
const UPDATE0_RBUDR: u8 = 1 << 4;

/// Days since 1970-01-01 for a proleptic Gregorian date.
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m as i64 + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// (year, month, day) for days since 1970-01-01.
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + if m <= 2 { 1 } else { 0 };
    (y, m, d)
}

fn to_bcd(v: u32) -> u8 {
    (((v / 10) << 4) | (v % 10)) as u8
}

fn from_bcd(v: u8) -> u32 {
    (v >> 4) as u32 * 10 + (v & 0xf) as u32
}

pub struct Max77620Rtc {
    regs: [u8; 256],
    ptr: u8,
    /// Unix time at emulated time zero.
    base_unix: i64,
}

impl Max77620Rtc {
    pub fn new(base_unix: i64) -> Max77620Rtc {
        let mut regs = [0u8; 256];
        regs[RTCCNTL as usize] = CNTL_24H;
        Max77620Rtc { regs, ptr: 0, base_unix }
    }

    fn now(&self, ctx: &Ctx) -> i64 {
        self.base_unix + (ctx.clock.us() / 1_000_000) as i64
    }

    fn enc(&self, v: u32) -> u8 {
        if self.regs[RTCCNTL as usize] & CNTL_BCD != 0 {
            to_bcd(v)
        } else {
            v as u8
        }
    }

    fn dec(&self, v: u8) -> u32 {
        if self.regs[RTCCNTL as usize] & CNTL_BCD != 0 {
            from_bcd(v)
        } else {
            v as u32
        }
    }

    /// Copy the running clock into the time registers.
    fn latch(&mut self, ctx: &Ctx) {
        let t = self.now(ctx);
        let days = t.div_euclid(86400);
        let secs = t.rem_euclid(86400) as u32;
        let (y, m, d) = civil_from_days(days);
        let (h, min, s) = (secs / 3600, (secs / 60) % 60, secs % 60);
        let dow = (days + 4).rem_euclid(7) as u32; // 1970-01-01 was a Thursday
        self.regs[0x07] = self.enc(s);
        self.regs[0x08] = self.enc(min);
        self.regs[0x09] = if self.regs[RTCCNTL as usize] & CNTL_24H != 0 {
            self.enc(h)
        } else {
            let h12 = if h % 12 == 0 { 12 } else { h % 12 };
            self.enc(h12) | if h >= 12 { 1 << 6 } else { 0 }
        };
        self.regs[0x0a] = 1 << dow;
        self.regs[0x0b] = self.enc(m);
        self.regs[0x0c] = self.enc((y - 2000).clamp(0, 99) as u32);
        self.regs[0x0d] = self.enc(d);
    }

    /// Set the running clock from the time registers.
    fn commit(&mut self, ctx: &Ctx) {
        let r = &self.regs;
        let s = self.dec(r[0x07] & 0x7f);
        let min = self.dec(r[0x08] & 0x7f);
        let h = if r[RTCCNTL as usize] & CNTL_24H != 0 {
            self.dec(r[0x09] & 0x3f)
        } else {
            let h12 = self.dec(r[0x09] & 0x1f) % 12;
            h12 + if r[0x09] & (1 << 6) != 0 { 12 } else { 0 }
        };
        let m = self.dec(r[0x0b] & 0x1f).clamp(1, 12);
        let y = 2000 + self.dec(r[0x0c]) as i64;
        let d = self.dec(r[0x0d] & 0x3f).max(1);
        let t = days_from_civil(y, m, d) * 86400 + (h * 3600 + min * 60 + s) as i64;
        self.base_unix += t - self.now(ctx);
        crate::debug!("MAX77620 RTC set to {}-{:02}-{:02} {:02}:{:02}:{:02}", y, m, d, h, min, s);
    }
}

impl I2cDevice for Max77620Rtc {
    fn name(&self) -> &'static str {
        "MAX77620 RTC"
    }

    fn write(&mut self, data: &[u8], ctx: &mut Ctx) {
        let Some((&reg, vals)) = data.split_first() else { return };
        self.ptr = reg;
        for &v in vals {
            match self.ptr {
                RTCUPDATE0 => {
                    if v & UPDATE0_RBUDR != 0 {
                        self.latch(ctx);
                    }
                    if v & UPDATE0_UDR != 0 {
                        self.commit(ctx);
                    }
                    self.regs[RTCUPDATE0 as usize] = v & !(UPDATE0_UDR | UPDATE0_RBUDR);
                    self.regs[RTCUPDATE1 as usize] |= 0x03;
                }
                RTCUPDATE1 => {}
                p => self.regs[p as usize] = v,
            }
            self.ptr = self.ptr.wrapping_add(1);
        }
    }

    fn read(&mut self, out: &mut [u8], ctx: &mut Ctx) {
        // Reading the time without a read-buffer update still returns a
        // consistent current value.
        if (TIME_FIRST..=TIME_LAST).contains(&(self.ptr as usize)) && self.regs[0x0b] == 0 {
            self.latch(ctx);
        }
        for b in out.iter_mut() {
            *b = self.regs[self.ptr as usize];
            self.ptr = self.ptr.wrapping_add(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_roundtrip() {
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(days_from_civil(2026, 10, 18), 20744);
        assert_eq!(civil_from_days(20744), (2026, 10, 18));
        for z in [-1000i64, 0, 59, 60, 11016, 20744, 30000] {
            let (y, m, d) = civil_from_days(z);
            assert_eq!(days_from_civil(y, m, d), z);
        }
    }
}
