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
//!   0x64 INTERRUPT_MASK / 0x68 INTERRUPT_STATUS: [0] RX FIFO data request,
//!        [1] TX FIFO data request (never raised: packets are consumed at
//!        once), [3] no ack, [6] all packets done (also [8], as before),
//!        [7] packet done; the
//!        controller's interrupt line is STATUS & MASK
//!   0x70 INTERRUPT_SOURCE: STATUS & MASK; 0x74 INTERRUPT_SET: sets latched bits

use super::{Ctx, Mmio, RegFile};
use std::collections::BTreeMap;

const CNFG: u32 = 0x00;
const CMD_ADDR0: u32 = 0x04;
const CMD_DATA1: u32 = 0x0c;
const CMD_DATA2: u32 = 0x10;
const STATUS: u32 = 0x1c;
const INTERRUPT_MASK: u32 = 0x64;
const INTERRUPT_STATUS: u32 = 0x68;
const INTERRUPT_SOURCE: u32 = 0x70;
const INTERRUPT_SET: u32 = 0x74;
const BUS_CLEAR_CONFIG: u32 = 0x84;
const BUS_CLEAR_STATUS: u32 = 0x88;
const CONFIG_LOAD: u32 = 0x8c;
// Packet (FIFO) mode
const TX_PACKET_FIFO: u32 = 0x50;
const RX_FIFO: u32 = 0x54;
const PACKET_TRANSFER_STATUS: u32 = 0x58;
const FIFO_CONTROL: u32 = 0x5c;
const FIFO_STATUS: u32 = 0x60;

const PKT_STATUS_NOACK_ADDR: u32 = 1 << 2;
const PKT_STATUS_COMPLETE: u32 = 1 << 24;
const INT_RFIFO_DATA_REQ: u32 = 1 << 0;
const INT_TFIFO_DATA_REQ: u32 = 1 << 1;
const INT_NOACK: u32 = 1 << 3;
const INT_PACKET_XFER_COMPLETE: u32 = 1 << 7;
const INT_ALL_PACKETS_XFER_COMPLETE: u32 = 1 << 6;
/// Bit 8 was set for "all packets done" before; kept alongside bit 6 so
/// nothing changes for Horizon, which was run against it.
const INT_ALL_PACKETS_LEGACY: u32 = 1 << 8;
const HDR_READ: u32 = 1 << 19;
const FIFO_DEPTH_WORDS: usize = 8;

const CNFG_READ: u32 = 1 << 6;
const CNFG_SEND: u32 = 1 << 9;

/// Whether SL_LOG_I2C=1 was set (looked up once).
fn log_i2c_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_LOG_I2C", false))
}

/// SL_LOG_I2C=1: raise every I2C transfer log (controller, device,
/// direction, bytes) to a visible level, so a driver's register reads and
/// writes can be followed without the firehose of `--log trace`. Off, the
/// same lines stay at `trace`.
fn log_i2c_level() -> crate::log::Level {
    if log_i2c_on() {
        crate::log::Level::Info
    } else {
        crate::log::Level::Trace
    }
}

/// Level for a NACK from an absent slave: visible (info) under SL_LOG_I2C,
/// otherwise `debug` as before — so an unanswered address can be spotted
/// alongside the transfer log.
fn nack_i2c_level() -> crate::log::Level {
    if log_i2c_on() {
        crate::log::Level::Info
    } else {
        crate::log::Level::Debug
    }
}

/// Something on the bus.
pub trait I2cDevice {
    fn name(&self) -> &'static str;
    /// Master writes bytes (first byte is normally the register pointer).
    fn write(&mut self, data: &[u8], ctx: &mut Ctx);
    /// Master reads `out.len()` bytes.
    fn read(&mut self, out: &mut [u8], ctx: &mut Ctx);
    /// Level of the chip's reset input (true = held in reset).
    fn set_reset(&mut self, _held: bool) {}
    /// USB-PD controllers: a USB-C cable to a PC plugged in or out.
    fn plug_usb(&mut self, _plugged: bool) {}
    /// USB-PD controllers: a USB-C device (the LAN adapter) plugged in or
    /// out, the console being the host and powering it.
    fn plug_adapter(&mut self, _plugged: bool) {}
    /// Whether the chip drives its (active low) alert output.
    fn alert(&self) -> bool {
        false
    }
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

/// Realtek ALC5639 (RT5639) audio codec: 8-bit register addresses and
/// 16-bit big-endian values. Writing register 0 resets it; the vendor
/// registers identify it to the audio sysmodule.
pub struct Rt5639 {
    regs: [u16; 256],
    ptr: u8,
}

const RT5639_RESET: u8 = 0x00;

impl Rt5639 {
    pub fn new() -> Rt5639 {
        let mut c = Rt5639 { regs: [0; 256], ptr: 0 };
        c.reset();
        c
    }

    fn reset(&mut self) {
        self.regs = [0; 256];
        self.regs[0xfd] = 0x0002; // revision
        self.regs[0xfe] = 0x10ec; // vendor: Realtek
        self.regs[0xff] = 0x6231; // RT5639/RT5640 device ID
    }
}

impl Default for Rt5639 {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Rt5639 {
    fn name(&self) -> &'static str {
        "ALC5639 audio codec"
    }

    fn write(&mut self, data: &[u8], _ctx: &mut Ctx) {
        if let Some((&reg, vals)) = data.split_first() {
            self.ptr = reg;
            if let [hi, lo, ..] = *vals {
                if reg == RT5639_RESET {
                    self.reset();
                } else if reg < 0xfd {
                    self.regs[reg as usize] = (hi as u16) << 8 | lo as u16;
                }
            }
        }
    }

    fn read(&mut self, out: &mut [u8], _ctx: &mut Ctx) {
        let r = self.regs[self.ptr as usize];
        for (i, b) in out.iter_mut().enumerate() {
            *b = if i % 2 == 0 { (r >> 8) as u8 } else { r as u8 };
        }
    }
}

/// BM92T30MWV USB-PD controller: 16-bit registers like [`WordChip`], plus
/// its reset input (PdRstN, GPIO V5) and alert output (CradleIrq, GPIO K4).
/// Coming out of reset the chip raises an alert, which the host takes as
/// "booted"; reading ALERT_STATUS acknowledges it.
pub struct Bm92t {
    chip: WordChip,
    held: bool,
    alert: bool,
}

const BM92T_ALERT_STATUS: u8 = 0x02;
const BM92T_STATUS1: usize = 0x03;
/// STATUS1: cable inserted, data role (bits 9:8; 1 = UFP / device).
const STATUS1_INSERT: u16 = 1 << 7;
const STATUS1_DR_UFP: u16 = 1 << 8;
/// STATUS1: data role 2 = DFP (the console is the USB host), and source
/// mode (the console powers VBUS), as with a USB-C adapter (OTG).
const STATUS1_DR_SHIFT: u16 = 8;
const STATUS1_SRC_MODE: u16 = 1 << 12;
/// STATUS1: 5 V on VBUS; the console takes power as a sink.
const STATUS1_VSAFE: u16 = 1 << 10;
const STATUS1_SPDSNK: u16 = 1 << 14;
/// ALERT_STATUS: plug inserted or pulled.
const ALERT_PLUGPULL: u16 = 1 << 3;
/// ALERT_STATUS: a device to power (OTG) was plugged in.
const ALERT_SRC_PLUGIN: u16 = 1 << 13;
const BM92T_STATUS2: usize = 0x04;
/// STATUS2: an OTG device (the console powers it) is inserted.
const STATUS2_OTG_INSERT: u16 = 1 << 13;
/// ALERT_STATUS: a command written to COMMAND finished.
const ALERT_CMD_DONE: u16 = 1 << 2;
const BM92T_COMMAND: u8 = 0x05;
/// STATUS1 bits 6:4: result of the last command (1 = accepted).
const STATUS1_LASTCMD_OK: u16 = 1 << 4;

impl Bm92t {
    pub fn new() -> Bm92t {
        let mut chip = WordChip::new("BM92T30MWV USB-PD");
        // Identity as hekate checks it: firmware type 0x36, ROHM, BM92T.
        chip.regs[0x4b] = 0x0603;
        chip.regs[0x4d] = 0x04b5;
        chip.regs[0x4e] = 0x03b0;
        // SL_USB_LAN=1: a USB-C adapter with the LAN chip, the console being
        // the host (SL_USB_LAN_DR picks the data role value, 2 = DFP by
        // default). It is plugged in as a plug event (alert) once the
        // system's USB service runs (see `LanPlug`); with SL_USB_LAN_AT=0
        // it is in from power-on instead (Horizon then never starts its USB
        // host: it acts on the plug event).
        let mut pd = Bm92t { chip, held: false, alert: false };
        if crate::log::flag("SL_USB_LAN", false) && lan_plug_at_start() {
            pd.chip.regs[BM92T_STATUS1] = adapter_status1();
            pd.chip.regs[BM92T_STATUS2] = STATUS2_OTG_INSERT;
            crate::info!("USB-C: a USB device (adapter) is plugged in, the console is the host (STATUS1 {:#06x})", pd.chip.regs[BM92T_STATUS1]);
        }
        pd
    }
}

/// SL_USB_LAN_AT=<ms>: when the LAN adapter is plugged in (emulated
/// milliseconds); 0: from power-on; unset: see `LanPlug`.
pub fn lan_plug_at_ms() -> Option<u64> {
    std::env::var("SL_USB_LAN_AT").ok().and_then(|v| v.trim().parse().ok()).filter(|&ms| ms > 0)
}

/// SL_USB_LAN_AT=0: the adapter is in from power-on.
pub fn lan_plug_at_start() -> bool {
    std::env::var("SL_USB_LAN_AT").is_ok_and(|v| v.trim() == "0")
}

/// When the system first gave the USB-C controller a command: its USB
/// service runs and will act on a plug event (boot loaders only read the
/// controller's identity).
pub static PD_COMMANDED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// When SL_USB_LAN plugs the adapter in, unless SL_USB_LAN_AT says.
pub struct LanPlug {
    /// Emulated ms to plug at, once known.
    at: Option<u64>,
    done: bool,
}

impl LanPlug {
    /// Milliseconds after the USB service's first command.
    pub const AFTER_COMMAND_MS: u64 = 3000;
    /// If no command ever comes, plug in at this time anyway.
    pub const FALLBACK_MS: u64 = 40_000;

    pub fn new() -> LanPlug {
        let on = crate::log::flag("SL_USB_LAN", false) && !lan_plug_at_start();
        LanPlug { at: lan_plug_at_ms(), done: !on }
    }

    /// Whether to plug the adapter in now (true once).
    pub fn due(&mut self, now_ms: u64) -> bool {
        if self.done {
            return false;
        }
        if self.at.is_none() && PD_COMMANDED.load(std::sync::atomic::Ordering::Relaxed) {
            self.at = Some(now_ms + Self::AFTER_COMMAND_MS);
        }
        let at = self.at.unwrap_or(Self::FALLBACK_MS);
        if now_ms >= at {
            self.done = true;
            return true;
        }
        false
    }
}

impl Default for LanPlug {
    fn default() -> Self {
        Self::new()
    }
}

/// STATUS1 with the adapter in: inserted, the data role (SL_USB_LAN_DR, 2 =
/// DFP by default) and source mode.
fn adapter_status1() -> u16 {
    let dr = std::env::var("SL_USB_LAN_DR").ok().and_then(|v| v.parse::<u16>().ok()).unwrap_or(2) & 3;
    STATUS1_INSERT | dr << STATUS1_DR_SHIFT | STATUS1_SRC_MODE
}

impl Bm92t {
    /// Plug a USB-C cable to a PC in (the Switch is the USB device, a
    /// sink without a PD contract) or pull it out, and raise an alert.
    pub fn plug_pc(&mut self, plugged: bool) {
        let keep = self.chip.regs[BM92T_STATUS1] & (7 << 4);
        // A PC powers the port: 5 V on VBUS (VSAFE) and the console as the
        // sink (SPDSNK), as the switchroot kernel's driver reads them.
        self.chip.regs[BM92T_STATUS1] = keep | if plugged { STATUS1_INSERT | STATUS1_DR_UFP | STATUS1_VSAFE | STATUS1_SPDSNK } else { 0 };
        self.chip.regs[BM92T_ALERT_STATUS as usize] |= ALERT_PLUGPULL;
        self.alert = true;
        crate::info!("USB-C: cable to a PC {}", if plugged { "plugged in" } else { "pulled out" });
    }

    fn log(&self) -> bool {
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *ON.get_or_init(|| std::env::var_os("SL_PD_LOG").is_some())
    }
}

impl Default for Bm92t {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Bm92t {
    fn name(&self) -> &'static str {
        self.chip.name
    }

    fn write(&mut self, data: &[u8], ctx: &mut Ctx) {
        if self.log() {
            crate::info!("PD: write {:02x?}", data);
        }
        self.chip.write(data, ctx);
        if data.len() > 1 && data[0] == BM92T_COMMAND {
            PD_COMMANDED.store(true, std::sync::atomic::Ordering::Relaxed);
            // Commands complete at once.
            self.chip.regs[BM92T_STATUS1] = (self.chip.regs[BM92T_STATUS1] & !(7 << 4)) | STATUS1_LASTCMD_OK;
            self.chip.regs[BM92T_ALERT_STATUS as usize] |= ALERT_CMD_DONE;
            self.alert = true;
        }
    }

    fn read(&mut self, out: &mut [u8], ctx: &mut Ctx) {
        let reg = self.chip.ptr;
        let ack = reg == BM92T_ALERT_STATUS;
        self.chip.read(out, ctx);
        if ack {
            // Reading ALERT_STATUS acknowledges (clears) it.
            self.alert = false;
            self.chip.regs[BM92T_ALERT_STATUS as usize] = 0;
        }
        if self.log() {
            crate::info!("PD: read reg {:#04x} -> {:02x?}", reg, out);
        }
    }

    fn plug_usb(&mut self, plugged: bool) {
        self.plug_pc(plugged);
    }

    fn plug_adapter(&mut self, plugged: bool) {
        let keep = self.chip.regs[BM92T_STATUS1] & (7 << 4);
        self.chip.regs[BM92T_STATUS1] = keep | if plugged { adapter_status1() } else { 0 };
        // A real BM92T marks an OTG device in STATUS2 and with its own alert
        // bit (as the switchroot kernel's driver reads them).
        self.chip.regs[BM92T_STATUS2] = if plugged { STATUS2_OTG_INSERT } else { 0 };
        self.chip.regs[BM92T_ALERT_STATUS as usize] |= ALERT_PLUGPULL | if plugged { ALERT_SRC_PLUGIN } else { 0 };
        self.alert = true;
        crate::info!(
            "USB-C: USB device (adapter) {} (STATUS1 {:#06x}, STATUS2 {:#06x})",
            if plugged { "plugged in, the console is the host" } else { "pulled out" },
            self.chip.regs[BM92T_STATUS1],
            self.chip.regs[BM92T_STATUS2]
        );
    }

    fn set_reset(&mut self, held: bool) {
        if self.held && !held {
            self.alert = true;
        }
        self.held = held;
    }

    fn alert(&self) -> bool {
        self.alert
    }
}

pub struct I2c {
    pub index: u8,
    regs: RegFile,
    status: u32,
    pub devices: BTreeMap<u8, Box<dyn I2cDevice>>,
    /// Packet mode: words written to TX_PACKET_FIFO not yet consumed.
    tx: Vec<u32>,
    rx: std::collections::VecDeque<u32>,
    pkt_status: u32,
    int_status: u32,
}

impl I2c {
    pub fn new(index: u8) -> I2c {
        I2c {
            index,
            regs: RegFile::default(),
            status: 0,
            devices: BTreeMap::new(),
            tx: Vec::new(),
            rx: Default::default(),
            pkt_status: 0,
            int_status: 0,
        }
    }

    /// Packet mode (as used for transfers longer than 8 bytes): every
    /// packet is three header words – generic header (protocol, controller
    /// and packet id), payload size - 1, I2C header ([19] read, [16] repeated
    /// start, [9:0] slave address << 1) – followed by the payload for writes.
    /// Reads deliver their payload into RX_FIFO.
    fn process_packets(&mut self, ctx: &mut Ctx) {
        loop {
            if self.tx.len() < 3 {
                return;
            }
            let pkt_id = (self.tx[0] >> 16) & 0xff;
            let len = (self.tx[1] & 0xfff) as usize + 1;
            let hdr = self.tx[2];
            let read = hdr & HDR_READ != 0;
            let data_words = if read { 0 } else { len.div_ceil(4) };
            if self.tx.len() < 3 + data_words {
                return;
            }
            let words: Vec<u32> = self.tx.drain(..3 + data_words).collect();
            let addr = ((hdr >> 1) & 0x7f) as u8;
            let mut status = PKT_STATUS_COMPLETE | (pkt_id << 16);
            match self.devices.get_mut(&addr) {
                None => {
                    crate::log_at!(nack_i2c_level(), "I2C{}: packet NACK from absent slave {:#04x}", self.index, addr);
                    status |= PKT_STATUS_NOACK_ADDR;
                    self.int_status |= INT_NOACK;
                }
                Some(dev) if read => {
                    let mut buf = vec![0u8; len];
                    dev.read(&mut buf, ctx);
                    crate::log_at!(log_i2c_level(), "I2C{}: packet read {:#04x} ({}) -> {:02x?}", self.index, addr, dev.name(), buf);
                    for c in buf.chunks(4) {
                        let mut w = [0u8; 4];
                        w[..c.len()].copy_from_slice(c);
                        self.rx.push_back(u32::from_le_bytes(w));
                    }
                    status |= ((len as u32 - 1) & 0xfff) << 4; // TRANSFER_BYTENUM: last byte index
                }
                Some(dev) => {
                    let buf: Vec<u8> = words[3..].iter().flat_map(|w| w.to_le_bytes()).take(len).collect();
                    crate::log_at!(log_i2c_level(), "I2C{}: packet write {:#04x} ({}) <- {:02x?}", self.index, addr, dev.name(), buf);
                    dev.write(&buf, ctx);
                    status |= ((len as u32 - 1) & 0xfff) << 4; // TRANSFER_BYTENUM: last byte index
                }
            }
            self.pkt_status = status;
            self.int_status |= INT_PACKET_XFER_COMPLETE | INT_ALL_PACKETS_LEGACY;
            if !crate::legacy!("I2C") {
                self.int_status |= INT_ALL_PACKETS_XFER_COMPLETE;
            }
        }
    }

    /// INTERRUPT_STATUS: latched bits plus the RX FIFO request. Packets
    /// are consumed as soon as they are written, so the TX FIFO never
    /// asks for data.
    fn interrupt_status(&self) -> u32 {
        let mut v = self.int_status;
        if !self.rx.is_empty() {
            v |= INT_RFIFO_DATA_REQ;
        }
        v
    }

    /// The controller's interrupt output.
    pub fn interrupt_line(&self) -> bool {
        self.interrupt_status() & self.regs.get(INTERRUPT_MASK) != 0
    }

    pub fn attach(&mut self, addr: u8, dev: Box<dyn I2cDevice>) {
        self.devices.insert(addr, dev);
    }

    fn transfer(&mut self, cnfg: u32, ctx: &mut Ctx) {
        let addr = ((self.regs.get(CMD_ADDR0) >> 1) & 0x7f) as u8;
        let len = (((cnfg >> 1) & 7) + 1) as usize;
        let read = cnfg & CNFG_READ != 0;
        let Some(dev) = self.devices.get_mut(&addr) else {
            crate::log_at!(nack_i2c_level(), "I2C{}: NACK from absent slave {:#04x}", self.index, addr);
            self.status = 1;
            return;
        };
        self.status = 0;
        if read {
            let mut buf = [0u8; 8];
            dev.read(&mut buf[..len], ctx);
            self.regs.set(CMD_DATA1, u32::from_le_bytes(buf[0..4].try_into().unwrap()));
            self.regs.set(CMD_DATA2, u32::from_le_bytes(buf[4..8].try_into().unwrap()));
            crate::log_at!(log_i2c_level(), "I2C{}: read {:#04x} ({}) -> {:02x?}", self.index, addr, dev.name(), &buf[..len]);
        } else {
            let mut buf = [0u8; 8];
            buf[0..4].copy_from_slice(&self.regs.get(CMD_DATA1).to_le_bytes());
            buf[4..8].copy_from_slice(&self.regs.get(CMD_DATA2).to_le_bytes());
            crate::log_at!(log_i2c_level(), "I2C{}: write {:#04x} ({}) <- {:02x?}", self.index, addr, dev.name(), &buf[..len]);
            dev.write(&buf[..len], ctx);
        }
    }
}

impl Mmio for I2c {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        match off {
            RX_FIFO => self.rx.pop_front().unwrap_or(0),
            _ => self.peek(off),
        }
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            TX_PACKET_FIFO => {
                self.tx.push(val);
                self.process_packets(ctx);
            }
            FIFO_CONTROL => {
                // [0] RX flush, [1] TX flush (self clearing)
                if val & 1 != 0 {
                    self.rx.clear();
                }
                if val & 2 != 0 {
                    self.tx.clear();
                }
                self.regs.set(off, val & !3);
            }
            PACKET_TRANSFER_STATUS => {}
            CNFG => {
                if val & CNFG_SEND != 0 {
                    self.transfer(val, ctx);
                }
                self.regs.set(off, val & !CNFG_SEND);
            }
            INTERRUPT_STATUS => {
                self.int_status &= !val;
                if val & INT_PACKET_XFER_COMPLETE != 0 {
                    self.pkt_status &= !PKT_STATUS_COMPLETE;
                }
            }
            INTERRUPT_SET => self.int_status |= val & !(INT_RFIFO_DATA_REQ | INT_TFIFO_DATA_REQ),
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
            PACKET_TRANSFER_STATUS => self.pkt_status,
            INTERRUPT_STATUS => self.interrupt_status(),
            INTERRUPT_SOURCE => self.interrupt_status() & self.regs.get(INTERRUPT_MASK),
            // [7:4] TX FIFO empty slots, [3:0] RX FIFO full slots
            FIFO_STATUS => ((FIFO_DEPTH_WORDS as u32) << 4) | (self.rx.len().min(15) as u32),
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
pub const TMP451_ADDR: u8 = 0x4c;
pub const BM92T_ADDR: u8 = 0x18;
pub const ALC5639_ADDR: u8 = 0x1c;

const MAX77620_ONOFFCNFG1: u8 = 0x41;
/// LDO0..LDO8 configuration pairs: CNFG1_Lx at 0x23 + 2x, CNFG2_Lx after it.
const MAX77620_CNFG1_L0: u8 = 0x23;
const MAX77620_CNFG2_L8: u8 = 0x34;
/// CNFG1_Lx[7:6] power mode (0 = off).
const CNFG1_PWR_MD_SHIFT: u8 = 6;
/// CNFG2_Lx[3]: output above the power-OK threshold (read only).
const CNFG2_POK: u8 = 1 << 3;
const ONOFFCNFG1_PWR_OFF: u8 = 1 << 1;
const ONOFFCNFG1_SFT_RST: u8 = 1 << 7;

fn max77620_write(regs: &mut [u8; 256], reg: u8, v: u8, ctx: &mut Ctx) {
    if (MAX77620_CNFG1_L0..=MAX77620_CNFG2_L8).contains(&reg) {
        // Regulators settle at once: an LDO reports power OK while its
        // power mode is anything but off.
        let cnfg1 = reg - (reg - MAX77620_CNFG1_L0) % 2;
        let on = regs[cnfg1 as usize] >> CNFG1_PWR_MD_SHIFT != 0;
        let cnfg2 = &mut regs[cnfg1 as usize + 1];
        *cnfg2 = if on { *cnfg2 | CNFG2_POK } else { *cnfg2 & !CNFG2_POK };
    }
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

/// Command/status mailbox the prototype's hid/bt sysmodule probes at I2C1
/// 0x52 (absent on retail boards). The module writes command packets led by
/// `0xf0 0x55` and then polls status register `0xfe` for completion; a plain
/// register chip echoes the written command straight back, so the poll never
/// sees "done" and the module aborts on `openResult` after ~465 tries.
/// Model it as always-idle: ACK every write and report registers as cleared,
/// so the completion poll succeeds on the first read.
struct ProtoHidMailbox;

impl I2cDevice for ProtoHidMailbox {
    fn name(&self) -> &'static str {
        "I2C1 0x52 (proto hid mailbox)"
    }
    fn write(&mut self, _data: &[u8], _ctx: &mut Ctx) {}
    fn read(&mut self, out: &mut [u8], _ctx: &mut Ctx) {
        out.fill(0);
    }
}

/// Populate the power I2C bus (I2C5) and the battery bus (I2C1).
pub fn attach_board_devices(i2c1: &mut I2c, i2c5: &mut I2c, mariko: bool) {
    let mut pmic = RegChip::new("MAX77620 PMIC");
    pmic.on_write = Some(max77620_write);
    // CID4: OTP version identifying the Switch's PMIC variant (0x35 on
    // T210 boards, 0x53 on T210B01 boards); pcv checks it.
    pmic.regs[0x5c] = if mariko { 0x53 } else { 0x35 };
    i2c5.attach(MAX77620_PMIC_ADDR, Box::new(pmic));

    // SL_RTC=<unix seconds>: a fixed start time, so runs are repeatable.
    let now = std::env::var("SL_RTC").ok().and_then(|v| v.parse().ok()).unwrap_or_else(|| {
        std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0)
    });
    i2c5.attach(MAX77620_RTC_ADDR, Box::new(super::max77620_rtc::Max77620Rtc::new(now)));

    let mut cpu = RegChip::new("MAX77621 CPU");
    cpu.regs[0x03] = 0x08; // CHIPID1
    i2c5.attach(MAX77621_CPU_ADDR, Box::new(cpu));
    i2c5.attach(MAX77621_GPU_ADDR, Box::new(RegChip::new("MAX77621 GPU")));

    // Fuel gauge: a healthy, mostly charged battery at room temperature.
    let mut fg = WordChip::new("MAX17050 fuel gauge");
    for (reg, v) in [
        (0x00, 0x0002), // Status
        (0x01, 0xff00), // VALRT threshold
        (0x02, 0x7f80), // TALRT threshold
        (0x03, 0xff00), // SALRT threshold
        (0x05, 0x22f3), // RepCap
        (0x06, 0x63ab), // RepSOC: ~99 %
        (0x07, 0x6018), // Age
        (0x08, 0x18ff), // Temp: ~25 C
        (0x09, 0xd274), // VCELL: ~4.2 V
        (0x0a, 0x04fb), // Current
        (0x0b, 0x0537), // AvgCurrent
        (0x0d, 0x3200), // SOC
        (0x0e, 0x63ea), // AvSOC
        (0x0f, 0x230a), // RemCap
        (0x10, 0x2311), // FullCap
        (0x11, 0xffff), // TTE
        (0x13, 0x5f00), // FullSOCThr
        (0x16, 0x1877), // AvgTA
        (0x17, 0x00f9), // Cycles
        (0x18, 0x2476), // DesignCap
        (0x19, 0xd25e), // AvgVCELL
        (0x1a, 0x807f), // MaxMinTemp
        (0x1b, 0xd37f), // MaxMinVolt
        (0x1c, 0x807f), // MaxMinCurr
        (0x1d, 0x2350), // Config
        (0x1e, 0x0333), // IChgTerm
        (0x1f, 0x22f3), // AvCap
        (0x21, 0x00ac), // DevName
        (0x23, 0x07d0), // FullCapNom
        (0x24, 0x1400), // TempNom
        (0x25, 0x2305), // TempLim
        (0x27, 0x8600), // AIN
        (0x28, 0x2602), // LearnCfg
        (0x29, 0x4ea4), // FilterCfg
        (0x2a, 0x203b), // RelaxCfg
        (0x2b, 0x0870), // MiscCfg
        (0x2c, 0xe3e1), // TGAIN
        (0x2d, 0x290e), // TOFF
        (0x2e, 0x4000), // CGAIN
        (0x38, 0x004b), // RCOMP0
        (0x39, 0x262b), // TempCo
        (0x3a, 0xa05f), // V_empty
        (0x3d, 0x0000), // FSTAT: data ready
        (0x3f, 0xe000), // SHDNTIMER
        (0xfb, 0xd031), // VFOCV
        (0xff, 0x6289), // SOCVF
    ] {
        fg.regs[reg] = v;
    }
    i2c1.attach(MAX17050_ADDR, Box::new(fg));

    // TMP451 temperature sensor: local (PCB) and remote (SoC diode) channels.
    let mut tmp = RegChip::new("TMP451 thermal sensor");
    tmp.regs[0x00] = 30; // local temperature, integer part
    tmp.regs[0x01] = 38; // remote (SoC) temperature, integer part
    tmp.regs[0x10] = 0x80; // remote fractional part: .5
    tmp.regs[0x15] = 0x00; // local fractional part
    tmp.regs[0xfe] = 0x55; // manufacturer ID (TI)
    i2c1.attach(TMP451_ADDR, Box::new(tmp));

    // Charger: power-on defaults, adapter present, charging done.
    let mut chg = RegChip::new("BQ24193 charger");
    for (reg, v) in
        [(0x00, 0x30), (0x01, 0x1b), (0x02, 0x60), (0x03, 0x03), (0x04, 0xb2), (0x05, 0x9a), (0x06, 0x03), (0x07, 0x4b)]
    {
        chg.regs[reg] = v;
    }
    chg.regs[0x08] = 2 << 6 | 3 << 4 | 1 << 2; // system status: adapter, charge done, power good
    chg.regs[0x0a] = 0x2f; // vendor / part / revision
    i2c1.attach(BQ24193_ADDR, Box::new(chg));

    // USB Power Delivery controller; nothing attached.
    i2c1.attach(BM92T_ADDR, Box::new(Bm92t::new()));

    i2c1.attach(ALC5639_ADDR, Box::new(Rt5639::new()));

    // A command/status mailbox the prototype's hid/bt sysmodule probes at
    // I2C1 0x52 (absent on retail); see ProtoHidMailbox. Without it the
    // module's device open NoAcks and it aborts on `openResult`.
    i2c1.attach(0x52, Box::new(ProtoHidMailbox));
}

#[cfg(test)]
mod tests {
    #[test]
    fn lan_plug_waits_for_the_usb_service() {
        use std::sync::atomic::Ordering;
        PD_COMMANDED.store(false, Ordering::Relaxed);
        let mut p = LanPlug { at: None, done: false };
        assert!(!p.due(10_000), "no command yet, before the fallback");
        PD_COMMANDED.store(true, Ordering::Relaxed);
        assert!(!p.due(12_000));
        assert!(!p.due(12_000 + LanPlug::AFTER_COMMAND_MS - 1));
        assert!(p.due(12_000 + LanPlug::AFTER_COMMAND_MS));
        assert!(!p.due(60_000), "only once");
        PD_COMMANDED.store(false, Ordering::Relaxed);
        let mut p = LanPlug { at: None, done: false };
        assert!(p.due(LanPlug::FALLBACK_MS));
        let mut p = LanPlug { at: Some(5000), done: false };
        assert!(!p.due(4999) && p.due(5000));
    }

    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    #[test]
    fn usb_pd_alerts_after_reset_until_acknowledged() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x1000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        };
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        let mut pd = Bm92t::new();
        pd.set_reset(false);
        assert!(!pd.alert());
        // usb pulses PdRstN, then waits for CradleIrq to go low.
        pd.set_reset(true);
        assert!(!pd.alert());
        pd.set_reset(false);
        assert!(pd.alert());
        let mut v = [0u8; 2];
        pd.write(&[0x4e], &mut ctx);
        pd.read(&mut v, &mut ctx);
        assert_eq!((v, pd.alert()), ([0xb0, 0x03], true));
        pd.write(&[BM92T_ALERT_STATUS], &mut ctx);
        pd.read(&mut v, &mut ctx);
        assert!(!pd.alert());
        // The LAN adapter plugged in later: a plug alert, then the status.
        pd.plug_adapter(true);
        assert!(pd.alert());
        pd.write(&[BM92T_ALERT_STATUS], &mut ctx);
        pd.read(&mut v, &mut ctx);
        assert_eq!(u16::from_le_bytes(v), ALERT_PLUGPULL | ALERT_SRC_PLUGIN);
        pd.write(&[BM92T_STATUS2 as u8], &mut ctx);
        pd.read(&mut v, &mut ctx);
        assert_eq!(u16::from_le_bytes(v), STATUS2_OTG_INSERT);
        pd.write(&[BM92T_STATUS1 as u8], &mut ctx);
        pd.read(&mut v, &mut ctx);
        assert_eq!(u16::from_le_bytes(v) & !(7 << 4), STATUS1_INSERT | 2 << STATUS1_DR_SHIFT | STATUS1_SRC_MODE);
    }
}
