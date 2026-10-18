//! Tegra I2C controllers (I2C1..6) in "normal" (register, non-packet) master
//! mode, plus models of the chips that sit on the Switch's buses.
//!
//! Controller registers used by boot firmware:
//!   0x00 CNFG: [3:1] LENGTH (bytes-1), [6] CMD1 (1 = read), [9] SEND (starts
//!        the transfer, self clearing), [11] NEW_MASTER_FSM
//!   0x04 CMD_ADDR0: 7-bit slave address << 1 (| 1 for read)
//!   0x0C CMD_DATA1 / 0x10 CMD_DATA2: up to 8 data bytes, little endian
//!   0x1C STATUS: [3:0] CMD1_STAT (0 = ACK, 1 = NACK), [8] BUSY
//!   0x8C CONFIG_LOAD: [0] MSTR_CONFIG_LOAD, self clearing
//!   0x88 BUS_CLEAR_STATUS: [0] done

use super::{Ctx, Mmio, RegFile};
use std::collections::BTreeMap;

const CNFG: u32 = 0x00;
const CMD_ADDR0: u32 = 0x04;
const CMD_DATA1: u32 = 0x0c;
const CMD_DATA2: u32 = 0x10;
const STATUS: u32 = 0x1c;
const INTERRUPT_STATUS: u32 = 0x68;
const BUS_CLEAR_CONFIG: u32 = 0x84;
const BUS_CLEAR_STATUS: u32 = 0x88;
const CONFIG_LOAD: u32 = 0x8c;

const CNFG_READ: u32 = 1 << 6;
const CNFG_SEND: u32 = 1 << 9;

/// Something on the bus.
pub trait I2cDevice {
    fn name(&self) -> &'static str;
    /// Master writes bytes (first byte is normally the register pointer).
    fn write(&mut self, data: &[u8], ctx: &mut Ctx);
    /// Master reads `out.len()` bytes.
    fn read(&mut self, out: &mut [u8], ctx: &mut Ctx);
}

/// Byte-register chip with an auto-incrementing register pointer.
pub struct RegChip {
    pub name: &'static str,
    pub regs: [u8; 256],
    pub ptr: u8,
    /// Called after every register write: (register, value).
    pub on_write: Option<fn(&mut [u8; 256], u8, u8, &mut Ctx)>,
}

impl RegChip {
    pub fn new(name: &'static str) -> RegChip {
        RegChip { name, regs: [0; 256], ptr: 0, on_write: None }
    }
}

impl I2cDevice for RegChip {
    fn name(&self) -> &'static str {
        self.name
    }

    fn write(&mut self, data: &[u8], ctx: &mut Ctx) {
        if let Some((&reg, vals)) = data.split_first() {
            self.ptr = reg;
            for &v in vals {
                self.regs[self.ptr as usize] = v;
                if let Some(cb) = self.on_write {
                    cb(&mut self.regs, self.ptr, v, ctx);
                }
                self.ptr = self.ptr.wrapping_add(1);
            }
        }
    }

    fn read(&mut self, out: &mut [u8], _ctx: &mut Ctx) {
        for b in out.iter_mut() {
            *b = self.regs[self.ptr as usize];
            self.ptr = self.ptr.wrapping_add(1);
        }
    }
}

/// Chip with 16-bit little-endian registers (MAX17050 fuel gauge style).
pub struct WordChip {
    pub name: &'static str,
    pub regs: [u16; 256],
    ptr: u8,
}

impl WordChip {
    pub fn new(name: &'static str) -> WordChip {
        WordChip { name, regs: [0; 256], ptr: 0 }
    }
}

impl I2cDevice for WordChip {
    fn name(&self) -> &'static str {
        self.name
    }

    fn write(&mut self, data: &[u8], _ctx: &mut Ctx) {
        if let Some((&reg, vals)) = data.split_first() {
            self.ptr = reg;
            for pair in vals.chunks(2) {
                let lo = pair[0] as u16;
                let hi = pair.get(1).copied().unwrap_or(0) as u16;
                self.regs[self.ptr as usize] = lo | (hi << 8);
                self.ptr = self.ptr.wrapping_add(1);
            }
        }
    }

    fn read(&mut self, out: &mut [u8], _ctx: &mut Ctx) {
        for (i, b) in out.iter_mut().enumerate() {
            let r = self.regs[self.ptr.wrapping_add((i / 2) as u8) as usize];
            *b = if i % 2 == 0 { r as u8 } else { (r >> 8) as u8 };
        }
        self.ptr = self.ptr.wrapping_add(out.len().div_ceil(2) as u8);
    }
}

pub struct I2c {
    pub index: u8,
    regs: RegFile,
    status: u32,
    pub devices: BTreeMap<u8, Box<dyn I2cDevice>>,
}

impl I2c {
    pub fn new(index: u8) -> I2c {
        I2c { index, regs: RegFile::default(), status: 0, devices: BTreeMap::new() }
    }

    pub fn attach(&mut self, addr: u8, dev: Box<dyn I2cDevice>) {
        self.devices.insert(addr, dev);
    }

    fn transfer(&mut self, cnfg: u32, ctx: &mut Ctx) {
        let addr = ((self.regs.get(CMD_ADDR0) >> 1) & 0x7f) as u8;
        let len = (((cnfg >> 1) & 7) + 1) as usize;
        let read = cnfg & CNFG_READ != 0;
        let Some(dev) = self.devices.get_mut(&addr) else {
            crate::debug!("I2C{}: NACK from absent slave {:#04x}", self.index, addr);
            self.status = 1;
            return;
        };
        self.status = 0;
        if read {
            let mut buf = [0u8; 8];
            dev.read(&mut buf[..len], ctx);
            self.regs.set(CMD_DATA1, u32::from_le_bytes(buf[0..4].try_into().unwrap()));
            self.regs.set(CMD_DATA2, u32::from_le_bytes(buf[4..8].try_into().unwrap()));
            crate::trace!("I2C{}: read {:#04x} ({}) -> {:02x?}", self.index, addr, dev.name(), &buf[..len]);
        } else {
            let mut buf = [0u8; 8];
            buf[0..4].copy_from_slice(&self.regs.get(CMD_DATA1).to_le_bytes());
            buf[4..8].copy_from_slice(&self.regs.get(CMD_DATA2).to_le_bytes());
            crate::trace!("I2C{}: write {:#04x} ({}) <- {:02x?}", self.index, addr, dev.name(), &buf[..len]);
            dev.write(&buf[..len], ctx);
        }
    }
}

impl Mmio for I2c {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            CNFG => {
                if val & CNFG_SEND != 0 {
                    self.transfer(val, ctx);
                }
                self.regs.set(off, val & !CNFG_SEND);
            }
            INTERRUPT_STATUS => {
                let v = self.regs.get(off) & !val;
                self.regs.set(off, v);
            }
            CONFIG_LOAD => self.regs.set(off, 0),
            BUS_CLEAR_CONFIG => {
                self.regs.set(off, val & !1);
                self.regs.set(BUS_CLEAR_STATUS, 1);
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            STATUS => self.status,
            _ => self.regs.get(off),
        }
    }
}

// ---------------------------------------------------------------------------
// Board devices
// ---------------------------------------------------------------------------

pub const MAX77620_PMIC_ADDR: u8 = 0x3c;
pub const MAX77620_RTC_ADDR: u8 = 0x68;
pub const MAX77621_CPU_ADDR: u8 = 0x1b;
pub const MAX77621_GPU_ADDR: u8 = 0x1c;
pub const MAX17050_ADDR: u8 = 0x36;
pub const BQ24193_ADDR: u8 = 0x6b;

const MAX77620_ONOFFCNFG1: u8 = 0x41;
const ONOFFCNFG1_PWR_OFF: u8 = 1 << 1;
const ONOFFCNFG1_SFT_RST: u8 = 1 << 7;

fn max77620_write(regs: &mut [u8; 256], reg: u8, v: u8, ctx: &mut Ctx) {
    if reg == MAX77620_ONOFFCNFG1 {
        if v & ONOFFCNFG1_PWR_OFF != 0 {
            crate::info!("MAX77620: power off requested");
            ctx.sig.poweroff_requested = true;
        }
        if v & ONOFFCNFG1_SFT_RST != 0 {
            crate::info!("MAX77620: software reset requested");
            ctx.sig.reboot_requested = true;
        }
        regs[reg as usize] = v & !(ONOFFCNFG1_PWR_OFF | ONOFFCNFG1_SFT_RST);
    }
}

fn max77620_rtc_write(regs: &mut [u8; 256], reg: u8, v: u8, _ctx: &mut Ctx) {
    // RTCUPDATE0: UDR / RBUDR complete immediately.
    if reg == 0x04 {
        regs[reg as usize] = v & !0x11;
    }
}

/// Populate the power I2C bus (I2C5) and the battery bus (I2C1).
pub fn attach_board_devices(i2c1: &mut I2c, i2c5: &mut I2c) {
    let mut pmic = RegChip::new("MAX77620 PMIC");
    pmic.on_write = Some(max77620_write);
    // CID registers: OTP option identifying the Switch's PMIC variant.
    pmic.regs[0x5c] = 0x00;
    pmic.regs[0x5d] = 0x35;
    pmic.regs[0x5e] = 0x53;
    i2c5.attach(MAX77620_PMIC_ADDR, Box::new(pmic));

    let mut rtc = RegChip::new("MAX77620 RTC");
    rtc.on_write = Some(max77620_rtc_write);
    rtc.regs[0x0c] = 26; // year 2026 (years since 2000)
    rtc.regs[0x0b] = 1;
    rtc.regs[0x0d] = 1;
    i2c5.attach(MAX77620_RTC_ADDR, Box::new(rtc));

    let mut cpu = RegChip::new("MAX77621 CPU");
    cpu.regs[0x03] = 0x08; // CHIPID1
    i2c5.attach(MAX77621_CPU_ADDR, Box::new(cpu));
    i2c5.attach(MAX77621_GPU_ADDR, Box::new(RegChip::new("MAX77621 GPU")));

    let mut fg = WordChip::new("MAX17050 fuel gauge");
    fg.regs[0x06] = 100 << 8; // RepSOC: 100 %
    fg.regs[0x09] = 0xc800; // VCELL ~ 4.0 V
    fg.regs[0x08] = 25 << 8; // TEMP 25 C
    fg.regs[0x21] = 0x00ac; // DevName
    i2c1.attach(MAX17050_ADDR, Box::new(fg));

    let mut chg = RegChip::new("BQ24193 charger");
    chg.regs[0x0a] = 0x2f; // vendor / part / revision
    i2c1.attach(BQ24193_ADDR, Box::new(chg));
}
