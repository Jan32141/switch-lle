//! Tegra UART (16550-compatible register set, 32-bit stride).
//!
//! Transmitted bytes are line-buffered and printed on stdout tagged with the
//! port letter, and additionally collected so tests can inspect them.

use super::{Ctx, Mmio};
use std::collections::VecDeque;
use std::io::Write;

/// SL_UART_PORT=<port>: the UARTs over TCP on 127.0.0.1 (`switch-lle-tm
/// uart`). A client sends its port's letter and a newline first ("A\n");
/// it then gets every byte that UART sends, and what it sends arrives on
/// the UART's receive line as if typed.
pub mod net {
    use std::io::{BufRead, Read, Write};
    use std::net::{TcpListener, TcpStream};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Mutex;

    static ACTIVE: AtomicBool = AtomicBool::new(false);
    static CLIENTS: Mutex<Vec<(char, TcpStream)>> = Mutex::new(Vec::new());
    static INPUT: Mutex<Vec<(char, Vec<u8>)>> = Mutex::new(Vec::new());
    static PENDING: AtomicBool = AtomicBool::new(false);

    /// Start listening (SL_UART_PORT), if set.
    pub fn start() {
        static STARTED: AtomicBool = AtomicBool::new(false);
        if STARTED.swap(true, Ordering::SeqCst) {
            return;
        }
        let Some(port) = std::env::var("SL_UART_PORT").ok().and_then(|p| p.parse::<u16>().ok()) else { return };
        let l = match TcpListener::bind(("127.0.0.1", port)) {
            Ok(l) => l,
            Err(e) => {
                crate::warn!("SL_UART_PORT: cannot listen on 127.0.0.1:{}: {}", port, e);
                return;
            }
        };
        crate::info!("UART: on 127.0.0.1:{} (switch-lle-tm --port {} uart [A-E])", port, port);
        std::thread::spawn(move || {
            for c in l.incoming().flatten() {
                std::thread::spawn(move || serve(c));
            }
        });
    }

    fn serve(c: TcpStream) {
        c.set_nodelay(true).ok();
        let Ok(read) = c.try_clone() else { return };
        let mut r = std::io::BufReader::new(read);
        let mut first = String::new();
        if r.read_line(&mut first).is_err() {
            return;
        }
        let port = first.trim().chars().next().map_or('A', |p| p.to_ascii_uppercase());
        if !('A'..='E').contains(&port) {
            let mut c = c;
            let _ = writeln!(c, "no UART {:?} (A to E)", port);
            return;
        }
        crate::info!("UART: a client follows uart{}", port);
        let Ok(w) = c.try_clone() else { return };
        write_timeout(&w);
        CLIENTS.lock().unwrap_or_else(|e| e.into_inner()).push((port, w));
        ACTIVE.store(true, Ordering::Release);
        let mut buf = [0u8; 256];
        loop {
            match r.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => {
                    INPUT.lock().unwrap_or_else(|e| e.into_inner()).push((port, buf[..n].to_vec()));
                    PENDING.store(true, Ordering::Release);
                }
            }
        }
        let _ = c.shutdown(std::net::Shutdown::Both);
    }

    /// A byte uart `port` sends, to its clients.
    #[inline]
    pub fn sent(port: char, b: u8) {
        if !ACTIVE.load(Ordering::Relaxed) {
            return;
        }
        let mut cl = CLIENTS.lock().unwrap_or_else(|e| e.into_inner());
        // A client that is gone (or stalls for a second) is dropped.
        cl.retain_mut(|(p, s)| *p != port || s.write_all(&[b]).is_ok());
    }

    /// What clients typed, for the UARTs (the machine calls this often).
    pub fn take_input(uarts: &mut [super::Uart]) {
        if !PENDING.swap(false, Ordering::Acquire) {
            return;
        }
        for (port, data) in std::mem::take(&mut *INPUT.lock().unwrap_or_else(|e| e.into_inner())) {
            if let Some(u) = uarts.iter_mut().find(|u| u.port == port) {
                u.feed(&data);
            }
        }
    }

    /// Clients get a second to take a byte before they are dropped.
    pub fn write_timeout(s: &TcpStream) {
        let _ = s.set_write_timeout(Some(std::time::Duration::from_secs(1)));
    }
}

const THR_RBR_DLL: u32 = 0x00;
const IER_DLH: u32 = 0x04;
const IIR_FCR: u32 = 0x08;
const LCR: u32 = 0x0c;
const MCR: u32 = 0x10;
const LSR: u32 = 0x14;
const MSR: u32 = 0x18;
const SPR: u32 = 0x1c;

const LCR_DLAB: u32 = 1 << 7;
/// IER: receive data, transmit holding empty, receive timeout, end of
/// receive data (Tegra).
const IER_RDI: u32 = 1 << 0;
const IER_THRI: u32 = 1 << 1;
const IER_RTOIE: u32 = 1 << 4;
const IER_EORD: u32 = 1 << 5;
const LSR_DR: u32 = 1 << 0;
const LSR_THRE: u32 = 1 << 5;
const LSR_TEMT: u32 = 1 << 6;
const LSR_RX_EMPTY: u32 = 1 << 9;

pub struct Uart {
    pub port: char,
    ier: u32,
    lcr: u32,
    mcr: u32,
    spr: u32,
    dll: u32,
    dlh: u32,
    fcr: u32,
    line: Vec<u8>,
    pub output: Vec<u8>,
    pub rx: VecDeque<u8>,
    pub echo: bool,
    /// --serial: what the port sends goes straight to the host's stdout
    /// (no "[uartA]" prefix, no line buffering, so prompts show).
    pub raw: bool,
    /// A Joy-Con on this port's rail: transmitted bytes go to it and its
    /// replies come back as received data.
    pub joycon: Option<super::joycon::JoyCon>,
    /// The Bluetooth controller (on UART-D): HCI over H4.
    pub bt: Option<super::bthci::BtController>,
    /// End of receive data: a burst of received bytes has ended.
    pub eord: bool,
    /// Transmit holding register empty interrupt pending.
    thre: bool,
    /// Line timing on a Joy-Con rail (microseconds of emulated time): the
    /// transmitter is busy until `tx_busy_until`; the Joy-Con's reply bytes
    /// arrive at their scheduled times; end of receive data after that.
    pub now_us: u64,
    pub tx_busy_until: u64,
    rx_sched: VecDeque<(u64, u8)>,
    eord_at: Option<u64>,
    /// When the last byte was received.
    last_rx_us: u64,
}

/// Microseconds per byte on the rail (10 bits at 1 Mbaud).
const BYTE_US: u64 = 10;

impl Uart {
    pub fn new(port: char) -> Uart {
        Uart {
            port,
            ier: 0,
            lcr: 0,
            mcr: 0,
            spr: 0,
            dll: 0,
            dlh: 0,
            fcr: 0,
            line: Vec::new(),
            output: Vec::new(),
            rx: VecDeque::new(),
            echo: true,
            raw: false,
            joycon: None,
            bt: None,
            eord: false,
            thre: false,
            now_us: 0,
            tx_busy_until: 0,
            rx_sched: VecDeque::new(),
            eord_at: None,
            last_rx_us: 0,
        }
    }

    /// Something is attached that talks back (a Joy-Con, the Bluetooth
    /// controller): the line, its DMA and its interrupts are modelled.
    pub fn attached(&self) -> bool {
        self.joycon.is_some() || self.bt.is_some()
    }

    /// Whether this port's interrupts are modelled: ports with something
    /// attached, and UART-A, the debug console (Linux' serial driver sends
    /// from its transmit-empty interrupt; Horizon leaves UART-A alone).
    pub fn interrupts_modelled(&self) -> bool {
        self.attached() || (self.port == 'A' && !crate::legacy!("UART"))
    }

    /// Advance the rail's line timing to `now` (microseconds).
    pub fn tick(&mut self, now: u64) {
        self.now_us = now;
        if let Some(jc) = self.joycon.as_mut() {
            jc.now_us = now;
        }
        while let Some(&(t, b)) = self.rx_sched.front() {
            if t > now {
                break;
            }
            self.rx.push_back(b);
            self.rx_sched.pop_front();
            self.last_rx_us = t;
            self.eord = false;
        }
        if let Some(t) = self.eord_at {
            if t <= now && self.rx_sched.is_empty() {
                self.eord = true;
                self.eord_at = None;
            }
        }
    }

    /// Bytes sent by the CPU or a DMA channel.
    pub fn transmit(&mut self, data: &[u8]) {
        if self.joycon.is_some() || self.bt.is_some() {
            let start = self.tx_busy_until.max(self.now_us);
            self.tx_busy_until = start + data.len() as u64 * BYTE_US;
            let reply = match (self.joycon.as_mut(), self.bt.as_mut()) {
                (Some(jc), _) => jc.receive(data),
                (None, Some(bt)) => {
                    let r = bt.receive(data);
                    bt_log(format_args!("uartD: host sent {} bytes, controller answers {:02x?}", data.len(), &r[..r.len().min(32)]));
                    r
                }
                _ => Vec::new(),
            };
            if !reply.is_empty() {
                // The Joy-Con answers after the request has gone out.
                let mut t = self.tx_busy_until.max(self.rx_sched.back().map_or(0, |b| b.0)) + 50;
                for b in reply {
                    t += BYTE_US;
                    self.rx_sched.push_back((t, b));
                }
                self.eord_at = Some(t + 3 * BYTE_US);
            }
            return;
        }
        // SL_UART_LOG: what goes out on a port with nothing attached (such
        // as the Bluetooth controller's HCI UART).
        if self.port != 'A' && std::env::var_os("SL_UART_LOG").is_some() && !data.is_empty() {
            let hex: Vec<String> = data.iter().take(64).map(|b| format!("{:02x}", b)).collect();
            crate::info!("uart{}: sent {} bytes, nothing attached: {}", self.port, data.len(), hex.join(" "));
        }
        for &b in data {
            self.tx(b);
        }
    }

    fn read_reg(&mut self, off: u32) -> u32 {
        match off {
            THR_RBR_DLL if self.lcr & LCR_DLAB != 0 => self.dll,
            THR_RBR_DLL => self.rx.pop_front().unwrap_or(0) as u32,
            IIR_FCR => {
                // Reading IIR acknowledges THRE. End of receive data stays
                // pending (Horizon's driver reads IIR once per condition it
                // tests) until new data arrives, the interrupt is disabled
                // or the FIFO is reset.
                let id = self.iir_id();
                if id == 0x02 {
                    self.thre = false;
                }
                id | if self.fcr & 1 != 0 { 0xc0 } else { 0 }
            }
            IER_DLH if self.lcr & LCR_DLAB != 0 => self.dlh,
            IER_DLH => self.ier,
            LCR => self.lcr,
            MCR => self.mcr,
            // Tegra extension: [9] RX FIFO empty (Horizon drains the FIFO
            // until it is set).
            LSR => LSR_THRE | LSR_TEMT | if self.rx.is_empty() { LSR_RX_EMPTY } else { LSR_DR },
            MSR => 0xb0, // CTS, DSR, DCD asserted
            SPR => self.spr,
            _ => 0,
        }
    }

    /// The interrupt identification: the highest priority pending source.
    fn iir_id(&self) -> u32 {
        // Interrupts are only modelled where something is attached (and on
        // the console).
        if !self.interrupts_modelled() {
            return 0x01;
        }
        // Receive data at the FIFO trigger level (FCR [7:6]: 1, 4, 8, 16
        // bytes); receive timeout once the line has been idle for four
        // character times with data left in the FIFO.
        let trigger = [1, 4, 8, 16][(self.fcr >> 6) as usize & 3];
        let idle = self.now_us >= self.last_rx_us + 4 * BYTE_US;
        if self.rx.len() >= trigger && self.ier & IER_RDI != 0 {
            0x04
        } else if !self.rx.is_empty() && idle && self.ier & (IER_RTOIE | IER_RDI) != 0 {
            0x0c
        } else if self.eord && self.rx.is_empty() && self.ier & IER_EORD != 0 {
            0x08
        } else if self.thre && self.ier & IER_THRI != 0 {
            0x02
        } else {
            0x01
        }
    }

    /// The UART's interrupt output.
    pub fn interrupt_line(&self) -> bool {
        self.iir_id() != 0x01
    }

    /// Bytes arriving on the receive line (typed on the host), one
    /// character time apart after anything already on its way.
    pub fn feed(&mut self, data: &[u8]) {
        let mut t = self.rx_sched.back().map_or(self.now_us, |b| b.0.max(self.now_us));
        for &b in data {
            t += BYTE_US;
            self.rx_sched.push_back((t, b));
        }
    }

    /// When the next byte on the receive line arrives (µs), if any.
    pub fn next_rx_us(&self) -> Option<u64> {
        self.rx_sched.front().map(|b| b.0)
    }

    fn tx(&mut self, b: u8) {
        self.output.push(b);
        net::sent(self.port, b);
        if self.raw {
            let mut out = std::io::stdout().lock();
            let _ = out.write_all(&[b]);
            let _ = out.flush();
            return;
        }
        if b == b'\n' {
            self.flush_line();
        } else if b != b'\r' {
            self.line.push(b);
        }
    }

    pub fn flush_line(&mut self) {
        if self.line.is_empty() {
            return;
        }
        if self.echo {
            let mut out = std::io::stdout().lock();
            let _ = writeln!(out, "[uart{}] {}", self.port, String::from_utf8_lossy(&self.line));
            let _ = out.flush();
        }
        self.line.clear();
    }
}

impl Mmio for Uart {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        let v = self.read_reg(off);
        if self.bt.is_some() {
            bt_log_regs(format_args!("uartD: read {:#04x} -> {:#x} (rx {} queued {})", off, v, self.rx.len(), self.rx_sched.len()));
        }
        if self.joycon.is_some() && off != MSR && std::env::var_os("SL_UART_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < log_limit() {
                let (pc, asid) = crate::bus::last_pc();
                crate::info!("uart{}: read {:#04x} -> {:#04x} (rx {}) pc {:#x} asid {:#x}", self.port, off, v, self.rx.len(), pc, asid);
            }
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        if self.bt.is_some() {
            bt_log_regs(format_args!("uartD: write {:#04x} <- {:#x}", off, val));
        }
        // SL_UART_LOG=1: register writes and bytes sent on UARTs B-D
        // (the Joy-Con rails), the first few thousand.
        if self.port != 'A' && std::env::var_os("SL_UART_LOG").is_some() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < log_limit() {
                crate::info!("uart{}: reg {:#04x} <- {:#04x} (lcr {:#x})", self.port, off, val, self.lcr);
            }
        }
        match off {
            THR_RBR_DLL if self.lcr & LCR_DLAB != 0 => self.dll = val & 0xff,
            THR_RBR_DLL => {
                self.transmit(&[val as u8]);
                self.thre = true;
            }
            IER_DLH if self.lcr & LCR_DLAB != 0 => self.dlh = val & 0xff,
            IER_DLH => {
                // Enabling THRE with an empty transmitter interrupts at once.
                if val & IER_THRI != 0 && self.ier & IER_THRI == 0 {
                    self.thre = true;
                }
                if val & IER_EORD == 0 {
                    self.eord = false;
                }
                self.ier = val & 0xff;
            }
            IIR_FCR => {
                if val & 2 != 0 {
                    self.rx.clear();
                    self.eord = false;
                }
                self.fcr = val & 0xff;
            }
            LCR => self.lcr = val & 0xff,
            MCR => self.mcr = val & 0xff,
            SPR => self.spr = val & 0xff,
            _ => {}
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            LCR => self.lcr,
            MCR => self.mcr,
            IER_DLH => self.ier,
            SPR => self.spr,
            _ => 0,
        }
    }
}

/// SL_BT_LOG=1 (or 2): the Bluetooth controller's UART traffic (the first
/// 20000 lines).
pub fn bt_log(what: std::fmt::Arguments) {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if *ON.get_or_init(|| std::env::var("SL_BT_LOG").is_ok_and(|v| v != "0"))
        && N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 20000
    {
        crate::info!("{}", what);
    }
}

/// SL_BT_LOG=2: also every register access on the Bluetooth UART (very
/// many lines: the driver polls).
pub fn bt_log_regs(what: std::fmt::Arguments) {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ON.get_or_init(|| std::env::var("SL_BT_LOG").as_deref() == Ok("2")) {
        bt_log(what);
    }
}

/// SL_UART_LOG=<n>: how many register accesses to log (default 3000).
pub fn log_limit() -> u32 {
    static N: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *N.get_or_init(|| std::env::var("SL_UART_LOG").ok().and_then(|v| v.parse().ok()).unwrap_or(3000))
}
