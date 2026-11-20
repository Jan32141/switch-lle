//! Audio Processing Engine, the parts the host talks to when it boots the
//! audio DSP (ADSP, a Cortex-A9 in the APE):
//!   AMISC (0x702ec000): hardware mailboxes at 0x58/0x5c (bit 31 = valid;
//!     short messages carry a mailbox id in [29:20] and data in [19:0]).
//!     As in NVIDIA's nvadsp driver the host receives on mailbox 0 and
//!     sends on mailbox 1.
//!   AGIC (distributor 0x702f9000, CPU interface 0x702fa000): a GIC-400
//!     whose host output is the host's interrupt 0x86 (Tegra SPI 102).
//!     Mailbox interrupts: FULL0 = 32 (message for the host), EMPTY1 = 37
//!     (the DSP took the host's message). The host enables the ones it
//!     handles; target masks are kept but not used for routing.
//!
//! The DSP firmware is not run. When the host releases the ADSP from reset
//! a stand-in answers like NVIDIA's ADSP OS does once booted: a boot
//! complete message on the OS mailbox (id 2). Messages the host sends are
//! taken and acknowledged (mailbox empty). The audio service talks to
//! its DSP app on mailbox 70 in commands of a word and its arguments:
//!   1, addr >> 16, addr & 0xffff  shared buffer (a 4 KiB device address)
//!                                 -> 0xb, status word at +0xfc0 = 0
//!   2                             -> 0xc
//!   0x15, n                       open n -> 0x29, a handle at +0xfc0
//!   0x16..0x1e                    -> cmd + 0x14; arguments and results
//!                                 are in the shared buffer
//! Results start at +0xfc0: a status (0 = success, negative = error) or,
//! for 0x15 and 0x1b, a nonzero handle; words after it stay zero.
//! Replies wait while the host has not yet taken the previous message
//! (it writes 0 to the receive mailbox once it has).
//!
//! The ADSP OS's app service shares memory with the host at device
//! address 0x80300000: two nvadsp message queues ({size, write index,
//! read index, words}; a message is its length in words, then the words),
//! host to DSP at +0 and DSP to host at +0x1000. Before it reports booted
//! the OS announces each static app of its image (which the host copied to
//! 0x80500000) with a 0x30-word message, then an empty one:
//!   +0x08 name (0x80 bytes)   +0x88 app descriptor +0x28 (0x28 bytes)
//!   +0xb0 descriptor address  +0xb4 descriptor +0x54, +0xb8..+0xc0
//!                             descriptor +0xc, +0x10, +0x14
//! Host commands are 0x99 words: [1] descriptor or [4] instance, [2..3]
//! a host cookie, [0x98] the command (1, 2 = create an instance, 3 = start
//! it). The reply is [5, 4, cookie, instance, status] on the queue and a
//! message with data 4 on the mailbox the command came in on.

use super::{Ctx, Mmio, RegFile};
use std::collections::VecDeque;

pub const AMISC_BASE: u64 = 0x702e_c000;
pub const AMISC_END: u64 = 0x702e_e000;
/// The ADSP's Cortex-A9 private region, seen only by the ADSP:
///   +0x0000 SCU            +0x0100 LIC CPU interface  +0x0200 global timer
///   +0x0600 private timer and watchdog                +0x1000 LIC distributor
///   +0x2000 PL310 L2 cache controller
/// The LIC is the core's own GIC; the AGIC's ADSP output (CPU interface 1)
/// is its PPI 31.
pub const ADSP_PERIPH_BASE: u32 = 0x00c0_0000;
pub const ADSP_PERIPH_END: u32 = 0x00c0_3000;
pub const AGIC_DIST_BASE: u64 = 0x702f_9000;
pub const AGIC_CPU_BASE: u64 = 0x702f_a000;
pub const AGIC_END: u64 = 0x702f_b000;

/// Tegra interrupt number of the AGIC's host output.
pub const HOST_IRQ: usize = 102;

/// AMISC_TSC: the system counter (CNTPCT), read high word first (which
/// latches the low word), then low; AMISC_DEBUG bit 31 shows the latch.
const AMISC_TSC: u32 = 0x48;
const AMISC_DEBUG: u32 = 0x4c;
const MBOX_RECV: u32 = 0x58;
const MBOX_SEND: u32 = 0x5c;
const MBOX_VALID: u32 = 1 << 31;
const INT_MBOX_FULL0: usize = 32;
const INT_MBOX_FULL1: usize = 33;
const INT_MBOX_EMPTY0: usize = 36;
const INT_MBOX_EMPTY1: usize = 37;
/// AGIC CPU interfaces: the host is 0, the ADSP is 1 (target mask bits).
const CPU_HOST: usize = 0;
const CPU_ADSP: usize = 1;
/// NVIDIA ADSP OS: OS mailbox id and its boot complete message.
const ADSP_COM_MBOX_ID: u32 = 2;
const ADSP_OS_BOOT_COMPLETE: u32 = 0;
/// The audio service's setup mailbox and the reply it waits for.
const AUDIO_MBOX_ID: u32 = 70;
const AUDIO_CMD_SETUP: u32 = 1;
const AUDIO_CMD_OPEN: u32 = 0x15;
/// Commands whose result is a handle.
const AUDIO_HANDLE_CMDS: [u32; 2] = [AUDIO_CMD_OPEN, 0x1b];
/// Where the app leaves a command's result in the shared buffer.
const AUDIO_RESULT_OFF: u64 = 0xfc0;

/// The app service's message queues (device addresses).
const APP_TO_DSP_QUEUE: u64 = 0x8030_0000;
const APP_TO_HOST_QUEUE: u64 = 0x8030_1000;
const MSGQ_WORDS: u32 = 0x3fd;
/// The static app table of the ADSP OS image in the audio sysmodule
/// (gmix, AudioRenderer, OpusDecoder).
const APP_TABLE: u64 = 0x8055_22f0;
const APP_DESC_SIZE: u64 = 0x68;
const APP_COUNT: u64 = 3;
const APP_ANNOUNCE_WORDS: usize = 0x30;
const APP_CMD_WORDS: usize = 0x99;
const APP_REPLY: u32 = 4;
/// Where the stand-in places app instances (opaque to the host).
const APP_INSTANCE_BASE: u32 = 0x807c_0000;

const NUM_IRQS: usize = 192;
/// A9 private peripheral interrupts (PPIs) to the ADSP.
const PPI_GLOBAL_TIMER: usize = 27;
const PPI_PRIVATE_TIMER: usize = 29;
const PPI_WATCHDOG: usize = 30;
const PPI_AGIC: usize = 31;
/// AMISC timer (Tegra TMR layout): PTV, PCR. The host's audio service runs
/// its frame tick on it; its interrupt is AGIC 87 (the one the host enables
/// when it programs the timer). The host acknowledges it through a
/// write-1-to-clear status at +0x820 gated by an enable mask at +0x824;
/// the timer is bit 8 (the bit the host enables).
const AMISC_TMR_PTV: u32 = 0x800;
const AMISC_TMR_PCR: u32 = 0x804;
const AMISC_TMR_STATUS: u32 = 0x820;
const AMISC_TMR_ENABLE: u32 = 0x824;
const TMR_STATUS_BIT: u32 = 1 << 8;
const INT_AMISC_TMR: usize = 87;
/// PERIPHCLK of the ADSP's private timers (assumed: half a 600 MHz core).
const PERIPH_MHZ: u64 = 300;
const SPURIOUS: u32 = 1023;

// Distributor registers.
const GICD_CTLR: u32 = 0x000;
const GICD_ISENABLER: u32 = 0x100;
const GICD_ICENABLER: u32 = 0x180;
const GICD_ISPENDR: u32 = 0x200;
const GICD_ICPENDR: u32 = 0x280;
const GICD_ITARGETSR: u32 = 0x800;
// CPU interface registers.
const GICC_CTLR: u32 = 0x00;
const GICC_IAR: u32 = 0x0c;
const GICC_EOIR: u32 = 0x10;
const GICC_HPPIR: u32 = 0x18;

/// A set of interrupt IDs (0..NUM_IRQS) as a bitmap.
#[derive(Clone, Copy, Default, PartialEq)]
struct Bits([u64; NUM_IRQS / 64]);

impl Bits {
    #[inline]
    fn set(&mut self, id: usize, v: bool) {
        if v {
            self.0[id / 64] |= 1 << (id % 64);
        } else {
            self.0[id / 64] &= !(1 << (id % 64));
        }
    }

    /// The 32 bits of register word `w` (IDs 32w..32w+31).
    fn word(&self, w: usize) -> u32 {
        self.0.get(w / 2).map_or(0, |v| (v >> (32 * (w % 2))) as u32)
    }

    /// Lowest ID set in `a & b & c & !d`.
    #[inline]
    fn first(a: &Bits, b: &Bits, c: &Bits, d: &Bits) -> Option<usize> {
        (0..a.0.len()).find_map(|i| {
            let v = a.0[i] & b.0[i] & c.0[i] & !d.0[i];
            (v != 0).then(|| i * 64 + v.trailing_zeros() as usize)
        })
    }
}

/// A GIC distributor and its CPU interfaces. Level sources are passed in
/// by the owner as `level`; edge interrupts latch in `pending`.
struct Gic {
    ncpu: usize,
    dist: RegFile,
    cpu: [RegFile; 2],
    enabled: Bits,
    pending: Bits,
    active: [Bits; 2],
    targets: [u8; NUM_IRQS],
    /// Interrupts routed to each CPU interface (from `targets`).
    route: [Bits; 2],
}

type Levels = Bits;

impl Gic {
    fn new(ncpu: usize) -> Self {
        let mut g = Gic {
            ncpu,
            dist: RegFile::default(),
            cpu: Default::default(),
            enabled: Bits::default(),
            pending: Bits::default(),
            active: Default::default(),
            targets: [0; NUM_IRQS],
            route: Default::default(),
        };
        g.update_routes();
        g
    }

    /// Whether interrupt `id` goes to CPU interface `cpu` (private ones go
    /// to every CPU; an unset target mask means CPU 0).
    fn routed_to(&self, id: usize, cpu: usize) -> bool {
        if id < 32 || self.ncpu == 1 {
            return true;
        }
        match self.targets[id] {
            0 => cpu == 0,
            t => t >> cpu & 1 != 0,
        }
    }

    fn update_routes(&mut self) {
        for cpu in 0..2 {
            let mut r = Bits::default();
            for id in 0..NUM_IRQS {
                r.set(id, self.routed_to(id, cpu));
            }
            self.route[cpu] = r;
        }
    }

    /// Highest priority (lowest numbered) interrupt for a CPU interface.
    #[inline]
    fn pending_for(&self, cpu: usize, level: &Levels) -> Option<usize> {
        if self.dist.get(GICD_CTLR) & 3 == 0 || self.cpu[cpu].get(GICC_CTLR) & 3 == 0 {
            return None;
        }
        let mut raised = self.pending;
        for (r, l) in raised.0.iter_mut().zip(level.0) {
            *r |= l;
        }
        Bits::first(&raised, &self.enabled, &self.route[cpu], &self.active[cpu])
    }

    fn dist_write(&mut self, off: u32, val: u32) {
        let first = ((off & 0x7f) / 4 * 32) as usize;
        let each = |arr: &mut Bits, v: bool| {
            (0..32).filter(|b| val >> b & 1 != 0 && first + b < NUM_IRQS).for_each(|b| arr.set(first + b, v))
        };
        match off {
            GICD_ISENABLER..0x180 => each(&mut self.enabled, true),
            GICD_ICENABLER..0x200 => each(&mut self.enabled, false),
            GICD_ISPENDR..0x280 => each(&mut self.pending, true),
            GICD_ICPENDR..0x300 => each(&mut self.pending, false),
            GICD_ITARGETSR..0xc00 => {
                for i in 0..4 {
                    if let Some(t) = self.targets.get_mut((off - GICD_ITARGETSR) as usize + i) {
                        *t = (val >> (8 * i)) as u8;
                    }
                }
                self.update_routes();
            }
            _ => self.dist.set(off, val),
        }
    }

    fn dist_read(&self, off: u32, cpu: usize, level: &Levels) -> u32 {
        let w = ((off & 0x7f) / 4) as usize;
        match off {
            GICD_ISENABLER..0x200 => self.enabled.word(w),
            GICD_ISPENDR..0x300 => self.pending.word(w) | level.word(w),
            // ITARGETSR0..7 read as the reading CPU's own mask.
            GICD_ITARGETSR..0x820 => 0x0101_0101 << cpu,
            GICD_ITARGETSR..0xc00 => (0..4).fold(0, |v, i| {
                v | (*self.targets.get((off - GICD_ITARGETSR) as usize + i).unwrap_or(&0) as u32) << (8 * i)
            }),
            // GICD_TYPER: lines and CPUs.
            0x004 => (NUM_IRQS as u32 / 32 - 1) | (self.ncpu as u32 - 1) << 5,
            _ => self.dist.get(off),
        }
    }

    fn cpu_read(&mut self, cpu: usize, off: u32, level: &Levels) -> u32 {
        match off {
            GICC_IAR => match self.pending_for(cpu, level) {
                Some(id) => {
                    self.active[cpu].set(id, true);
                    self.pending.set(id, false);
                    id as u32
                }
                None => SPURIOUS,
            },
            GICC_HPPIR => self.pending_for(cpu, level).map_or(SPURIOUS, |id| id as u32),
            _ => self.cpu[cpu].get(off),
        }
    }

    fn cpu_write(&mut self, cpu: usize, off: u32, val: u32) {
        match off {
            GICC_EOIR => {
                let id = (val & 0x3ff) as usize;
                if id < NUM_IRQS {
                    self.active[cpu].set(id, false);
                }
            }
            _ => self.cpu[cpu].set(off, val),
        }
    }
}

pub struct Ape {
    amisc: RegFile,
    /// The AGIC: the host is CPU interface 0, the ADSP 1.
    agic: Gic,
    /// The ADSP core's own interrupt controller.
    lic: Gic,
    /// The ADSP's L2 cache controller.
    l2c: RegFile,
    /// DSP messages waiting for the host to take the previous one.
    outbox: VecDeque<u32>,
    /// Words of the audio command being received.
    audio_cmd: Vec<u32>,
    /// The audio app's shared buffer (device address).
    audio_buf: Option<u64>,
    handles: u32,
    instances: u32,
    pub booted: bool,
    /// Run the real ADSP firmware (true) instead of the HLE stand-in.
    pub lle: bool,
    scu: RegFile,
    ptimer: DownTimer,
    wdt: DownTimer,
    gtimer: GlobalTimer,
    tmr: TegraTimer,
    reads_logged: u32,
    tmr_acks: u64,
    /// TSC low word latched by reading the high word.
    tsc_latch: Option<u32>,
    /// The audio hub and audio DMA below AMISC.
    pub audio: super::ahub::AudioHub,
}

/// A9 private timer / watchdog: counts down at PERIPHCLK / (prescaler + 1).
#[derive(Default)]
struct DownTimer {
    load: u32,
    ctrl: u32,
    status: u32,
    /// Counter value at `base` (prescaled cycles).
    start: u32,
    base: u64,
    expired: bool,
}

impl DownTimer {
    fn scale(&self) -> u64 {
        (self.ctrl >> 8 & 0xff) as u64 + 1
    }

    fn update(&mut self, cycles: u64) {
        let now = cycles / self.scale();
        if self.ctrl & 1 == 0 || self.expired {
            return;
        }
        let elapsed = now.saturating_sub(self.base);
        if elapsed > self.start as u64 {
            self.status |= 1;
            if self.ctrl & 2 != 0 {
                let period = self.load as u64 + 1;
                let k = (elapsed - self.start as u64 - 1) / period;
                self.base += self.start as u64 + 1 + k * period;
                self.start = self.load;
            } else {
                self.start = 0;
                self.base = now;
                self.expired = true;
            }
        }
    }

    fn counter(&self, cycles: u64) -> u32 {
        if self.ctrl & 1 == 0 || self.expired {
            return self.start;
        }
        let elapsed = (cycles / self.scale()).saturating_sub(self.base);
        self.start.saturating_sub(elapsed as u32)
    }

    fn set_counter(&mut self, cycles: u64, v: u32) {
        self.start = v;
        self.base = cycles / self.scale();
        self.expired = false;
    }

    fn irq(&self) -> bool {
        self.status & 1 != 0 && self.ctrl & 4 != 0
    }

    /// PERIPHCLK cycle of the next event, if counting.
    fn deadline(&self) -> Option<u64> {
        if self.ctrl & 1 == 0 || self.expired || self.irq() {
            return None;
        }
        Some((self.base + self.start as u64 + 1) * self.scale())
    }

    fn read(&self, off: u32, cycles: u64) -> u32 {
        match off {
            0x0 => self.load,
            0x4 => self.counter(cycles),
            0x8 => self.ctrl,
            0xc => self.status,
            _ => 0,
        }
    }

    fn write(&mut self, off: u32, v: u32, cycles: u64) {
        self.update(cycles);
        match off {
            0x0 => {
                self.load = v;
                self.set_counter(cycles, v);
            }
            0x4 => self.set_counter(cycles, v),
            0x8 => {
                let cur = self.counter(cycles);
                self.ctrl = v;
                self.set_counter(cycles, cur);
            }
            0xc => self.status &= !v,
            _ => {}
        }
    }
}

/// A Tegra TMR timer counting microseconds: PTV bit 31 enables, bit 30
/// reloads, bits 28:0 are the period minus one; it interrupts until bit 30
/// is written to PCR.
#[derive(Default)]
struct TegraTimer {
    ptv: u32,
    /// Reload whatever PTV bit 30 says (the AMISC timer, which the host
    /// arms once and expects to keep ticking).
    periodic: bool,
    /// Microsecond time the current period started.
    start: u64,
    irq: bool,
}

impl TegraTimer {
    fn period(&self) -> u64 {
        (self.ptv & 0x1fff_ffff) as u64 + 1
    }

    fn update(&mut self, now: u64) {
        if self.ptv >> 31 == 0 || now < self.start + self.period() {
            return;
        }
        self.irq = true;
        if self.periodic || self.ptv >> 30 & 1 != 0 {
            self.start += (now - self.start) / self.period() * self.period();
        } else {
            self.ptv &= !(1 << 31);
        }
    }

    /// Microsecond time of the next expiry.
    fn deadline(&self) -> Option<u64> {
        (self.ptv >> 31 != 0).then(|| self.start + self.period())
    }

    fn read(&self, off: u32, now: u64) -> u32 {
        match off {
            AMISC_TMR_PTV => self.ptv,
            _ => {
                let left = self.deadline().map_or(0, |d| d.saturating_sub(now));
                (left as u32 & 0x1fff_ffff) | (self.irq as u32) << 30
            }
        }
    }

    fn write(&mut self, off: u32, val: u32, now: u64) {
        self.update(now);
        match off {
            AMISC_TMR_PTV => {
                self.ptv = val;
                self.start = now;
            }
            _ => {
                if val >> 30 & 1 != 0 {
                    self.irq = false;
                }
            }
        }
    }
}

/// A9 global timer: a 64-bit up-counter with a comparator.
#[derive(Default)]
struct GlobalTimer {
    ctrl: u32,
    status: u32,
    comparator: u64,
    increment: u32,
    /// Counter value at `base` (prescaled cycles).
    start: u64,
    base: u64,
}

impl GlobalTimer {
    fn scale(&self) -> u64 {
        (self.ctrl >> 8 & 0xff) as u64 + 1
    }

    fn counter(&self, cycles: u64) -> u64 {
        if self.ctrl & 1 == 0 {
            return self.start;
        }
        self.start + (cycles / self.scale()).saturating_sub(self.base)
    }

    fn update(&mut self, cycles: u64) {
        if self.ctrl & 3 != 3 {
            return;
        }
        let c = self.counter(cycles);
        if c >= self.comparator {
            self.status |= 1;
            if self.ctrl & 8 != 0 && self.increment != 0 {
                let k = (c - self.comparator) / self.increment as u64 + 1;
                self.comparator += k * self.increment as u64;
            }
        }
    }

    fn irq(&self) -> bool {
        self.status & 1 != 0 && self.ctrl & 4 != 0
    }

    fn deadline(&self) -> Option<u64> {
        if self.ctrl & 3 != 3 || self.irq() {
            return None;
        }
        Some((self.comparator.saturating_sub(self.start) + self.base) * self.scale())
    }

    fn read(&self, off: u32, cycles: u64) -> u32 {
        match off {
            0x00 => self.counter(cycles) as u32,
            0x04 => (self.counter(cycles) >> 32) as u32,
            0x08 => self.ctrl,
            0x0c => self.status,
            0x10 => self.comparator as u32,
            0x14 => (self.comparator >> 32) as u32,
            0x18 => self.increment,
            _ => 0,
        }
    }

    fn write(&mut self, off: u32, v: u32, cycles: u64) {
        let c = self.counter(cycles);
        let rebase = |t: &mut Self, value: u64| {
            t.start = value;
            t.base = cycles / t.scale();
        };
        match off {
            0x00 => rebase(self, (c & !0xffff_ffff) | v as u64),
            0x04 => rebase(self, (c & 0xffff_ffff) | (v as u64) << 32),
            0x08 => {
                self.ctrl = v;
                rebase(self, c);
            }
            0x0c => self.status &= !v,
            0x10 => self.comparator = (self.comparator & !0xffff_ffff) | v as u64,
            0x14 => self.comparator = (self.comparator & 0xffff_ffff) | (v as u64) << 32,
            0x18 => self.increment = v,
            _ => {}
        }
        self.update(cycles);
    }
}

/// PERIPHCLK cycles at emulated time `clock`.
fn periph_cycles(clock: &crate::soc::Clock) -> u64 {
    match clock.ticks.checked_mul(PERIPH_MHZ as u64) {
        Some(t) => t / clock.ticks_per_us,
        None => (clock.ticks as u128 * PERIPH_MHZ as u128 / clock.ticks_per_us as u128) as u64,
    }
}

impl Default for Ape {
    fn default() -> Self {
        Ape {
            amisc: {
                let mut r = RegFile::default();
                // ADSP_CONFIG, PERIPHBASE, L2_CONFIG, L2_REGFILEBASE
                r.set(0x04, 0xe080_0000);
                r.set(0x08, ADSP_PERIPH_BASE);
                r.set(0x0c, 0x0200_0000);
                r.set(0x10, ADSP_PERIPH_BASE + 0x2000);
                r
            },
            agic: Gic::new(2),
            lic: Gic::new(1),
            l2c: RegFile::default(),
            outbox: VecDeque::new(),
            audio_cmd: Vec::new(),
            audio_buf: None,
            handles: 0,
            instances: 0,
            booted: false,
            lle: true,
            scu: RegFile::default(),
            ptimer: DownTimer::default(),
            wdt: DownTimer::default(),
            gtimer: GlobalTimer::default(),
            tmr: TegraTimer { periodic: true, ..Default::default() },
            reads_logged: 0,
            tmr_acks: 0,
            tsc_latch: None,
            audio: Default::default(),
        }
    }
}

impl Ape {
    /// The ADSP reset handler address the host programmed into AMC_EVP.
    pub fn reset_addr(&self) -> u32 {
        self.amisc.get(0x3720)
    }

    /// The host released the ADSP from reset: its OS reports booted (HLE).
    pub fn adsp_released(&mut self, ctx: &mut Ctx) {
        if !self.booted {
            self.booted = true;
            crate::info!("ADSP: released from reset, stand-in reports boot complete");
        }
        for q in [APP_TO_DSP_QUEUE, APP_TO_HOST_QUEUE] {
            write_words(ctx, q, &[MSGQ_WORDS, 0, 0]);
        }
        self.announce_apps(ctx);
        self.post(ADSP_COM_MBOX_ID, ADSP_OS_BOOT_COMPLETE);
    }

    fn announce_apps(&mut self, ctx: &mut Ctx) {
        for i in 0..APP_COUNT {
            let desc = APP_TABLE + i * APP_DESC_SIZE;
            let d = read_words(ctx, desc, APP_DESC_SIZE as usize / 4);
            let mut msg = vec![0u32; APP_ANNOUNCE_WORDS + 1];
            msg[0] = APP_ANNOUNCE_WORDS as u32;
            let mut name = [0u8; 0x80];
            ctx.dma_read(d[0] as u64, &mut name);
            name[0x7f] = 0;
            for (w, c) in msg[2..0x22].iter_mut().zip(name.chunks(4)) {
                *w = u32::from_le_bytes(c.try_into().unwrap());
            }
            msg[0x22..0x2c].copy_from_slice(&d[10..20]);
            msg[0x2c] = desc as u32;
            msg[0x2d] = d[0x15];
            msg[0x2e..0x31].copy_from_slice(&d[3..6]);
            let len = name.iter().position(|&c| c == 0).unwrap_or(0);
            crate::info!("ADSP: app {}", String::from_utf8_lossy(&name[..len]));
            msgq_enqueue(ctx, APP_TO_HOST_QUEUE, &msg);
        }
        let mut end = vec![0u32; APP_ANNOUNCE_WORDS + 1];
        end[0] = APP_ANNOUNCE_WORDS as u32;
        msgq_enqueue(ctx, APP_TO_HOST_QUEUE, &end);
    }

    /// Commands the host queued for the app service.
    fn app_commands(&mut self, mbox: u32, ctx: &mut Ctx) {
        while let Some(cmd) = msgq_dequeue(ctx, APP_TO_DSP_QUEUE) {
            if cmd.len() < APP_CMD_WORDS {
                crate::warn!("ADSP: short app service message ({} words)", cmd.len());
                continue;
            }
            let instance = match cmd[0x98] {
                1 | 2 => {
                    self.instances += 1;
                    APP_INSTANCE_BASE + self.instances * 0x1000
                }
                3 => cmd[4],
                c => {
                    crate::warn!("ADSP: unknown app service command {}", c);
                    continue;
                }
            };
            crate::info!("ADSP: app service command {} (app {:#x}) -> instance {:#x}", cmd[0x98], cmd[1], instance);
            msgq_enqueue(ctx, APP_TO_HOST_QUEUE, &[5, APP_REPLY, cmd[2], cmd[3], instance, 0]);
            self.post(mbox, APP_REPLY);
        }
    }

    /// A short message from the DSP to the host.
    fn post(&mut self, mbox: u32, data: u32) {
        let msg = MBOX_VALID | mbox << 20 | data & 0xfffff;
        if self.amisc.get(MBOX_RECV) & MBOX_VALID == 0 {
            self.amisc.set(MBOX_RECV, msg);
        } else {
            self.outbox.push_back(msg);
        }
    }

    /// What the stand-in DSP does with a host message.
    fn handle(&mut self, mbox: u32, data: u32, ctx: &mut Ctx) {
        if mbox != AUDIO_MBOX_ID {
            self.app_commands(mbox, ctx);
            return;
        }
        self.audio_cmd.push(data);
        let args = match self.audio_cmd[0] {
            AUDIO_CMD_SETUP => 2,
            AUDIO_CMD_OPEN => 1,
            2 | 0x16..=0x1e => 0,
            cmd => {
                crate::warn!("ADSP: unknown audio command {:#x}", cmd);
                self.audio_cmd.clear();
                return;
            }
        };
        if self.audio_cmd.len() <= args {
            return;
        }
        let cmd = std::mem::take(&mut self.audio_cmd);
        if cmd[0] == AUDIO_CMD_SETUP {
            self.audio_buf = Some((cmd[1] as u64) << 16 | cmd[2] as u64);
        }
        let reply = if cmd[0] < AUDIO_CMD_OPEN { cmd[0] + 10 } else { cmd[0] + 0x14 };
        // Any nonzero handle will do; the host only hands it back.
        self.handles += AUDIO_HANDLE_CMDS.contains(&cmd[0]) as u32;
        let status = if AUDIO_HANDLE_CMDS.contains(&cmd[0]) { self.handles } else { 0 };
        if let Some(buf) = self.audio_buf {
            let mut result = [0u8; 0x40];
            result[..4].copy_from_slice(&status.to_le_bytes());
            ctx.dma_write(buf + AUDIO_RESULT_OFF, &result);
        }
        crate::info!("ADSP: audio command {:x?} -> {:#x}", cmd, reply);
        self.post(AUDIO_MBOX_ID, reply);
    }

    /// AGIC level interrupts: a mailbox is full while it holds a message.
    fn agic_levels(&self) -> Levels {
        let mut l = Bits::default();
        l.set(INT_MBOX_FULL0, self.amisc.get(MBOX_RECV) & MBOX_VALID != 0);
        l.set(INT_MBOX_FULL1, self.amisc.get(MBOX_SEND) & MBOX_VALID != 0);
        l.set(INT_AMISC_TMR, self.tmr.irq && self.amisc.get(AMISC_TMR_ENABLE) & TMR_STATUS_BIT != 0);
        for ch in 0..super::ahub::ADMA_CHANNELS {
            l.set(super::ahub::ADMA_IRQ_BASE + ch, self.audio.adma_irq(ch));
        }
        l
    }

    /// LIC level interrupts: the private timers and the AGIC's ADSP output.
    fn lic_levels(&self) -> Levels {
        let mut l = Bits::default();
        l.set(PPI_PRIVATE_TIMER, self.ptimer.irq());
        l.set(PPI_WATCHDOG, self.wdt.irq());
        l.set(PPI_GLOBAL_TIMER, self.gtimer.irq());
        l.set(PPI_AGIC, self.agic.pending_for(CPU_ADSP, &self.agic_levels()).is_some());
        l
    }

    pub fn host_irq_line(&self) -> bool {
        self.agic.pending_for(CPU_HOST, &self.agic_levels()).is_some()
    }

    /// Bring the private timers up to emulated time `clock`.
    pub fn update_timers(&mut self, clock: &crate::soc::Clock) {
        let c = periph_cycles(clock);
        self.ptimer.update(c);
        self.wdt.update(c);
        self.gtimer.update(c);
        self.tmr.update(clock.us());
    }

    /// Emulated tick of the next private timer event (for idle skipping).
    pub fn next_timer_tick(&self, clock: &crate::soc::Clock) -> Option<u64> {
        let private = [self.ptimer.deadline(), self.wdt.deadline(), self.gtimer.deadline()]
            .into_iter()
            .flatten()
            .min()
            .map(|c| (c as u128 * clock.ticks_per_us as u128 / PERIPH_MHZ as u128) as u64 + 1);
        let tmr = self.tmr.deadline().map(|us| us * clock.ticks_per_us);
        [private, tmr].into_iter().flatten().min()
    }

    /// The ADSP's IRQ input.
    pub fn adsp_irq_line(&self) -> bool {
        self.lic.pending_for(0, &self.lic_levels()).is_some()
    }

    fn amisc_write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if off == AMISC_TMR_PTV || off == AMISC_TMR_PCR {
            crate::debug!("ADSP: {} AMISC {:#x} <- {:#x}", if cpu_of(ctx) == CPU_ADSP { "DSP" } else { "host" }, off, val);
            return self.tmr.write(off, val, ctx.clock.us());
        }
        if off == AMISC_TMR_STATUS {
            self.tmr.update(ctx.clock.us());
            self.tmr_acks += 1;
            if self.tmr_acks <= 4 || self.tmr_acks % 1000 == 0 {
                crate::debug!("ADSP: host acks AMISC timer ({})", self.tmr_acks);
            }
            if val & TMR_STATUS_BIT != 0 {
                self.tmr.irq = false;
            }
            return;
        }
        let was = self.amisc.get(off);
        self.amisc.set(off, val);
        if self.lle {
            if off != MBOX_RECV && off != MBOX_SEND && off < 0x3000 {
                crate::debug!("ADSP: {} AMISC {:#x} <- {:#x}", if cpu_of(ctx) == CPU_ADSP { "DSP" } else { "host" }, off, val);
            }
            if (off == MBOX_RECV || off == MBOX_SEND) && val & MBOX_VALID != 0 {
                crate::debug!(
                    "ADSP: {} -> mailbox {} ({:#x}: id {}, data {:#x})",
                    if cpu_of(ctx) == CPU_ADSP { "DSP" } else { "host" },
                    if off == MBOX_RECV { 0 } else { 1 },
                    val,
                    val >> 20 & 0x3ff,
                    val & 0xfffff
                );
            }
            // Hardware mailboxes: taking a message (valid -> empty) raises
            // that mailbox's EMPTY interrupt.
            if (off == MBOX_RECV || off == MBOX_SEND) && was & MBOX_VALID != 0 && val & MBOX_VALID == 0 {
                self.agic.pending.set(if off == MBOX_RECV { INT_MBOX_EMPTY0 } else { INT_MBOX_EMPTY1 }, true);
            }
            return;
        }
        if off == MBOX_SEND && val & MBOX_VALID != 0 {
            // The DSP takes the message at once.
            crate::info!("ADSP: host message {:#x} (mailbox {}, data {:#x})", val, val >> 20 & 0x3ff, val & 0xfffff);
            self.amisc.set(MBOX_SEND, 0);
            self.agic.pending.set(INT_MBOX_EMPTY1, true);
            self.handle(val >> 20 & 0x3ff, val & 0xfffff, ctx);
        } else if off == MBOX_RECV && val & MBOX_VALID == 0 {
            if let Some(next) = self.outbox.pop_front() {
                self.amisc.set(MBOX_RECV, next);
            }
        }
    }
}

fn read_words(ctx: &mut Ctx, addr: u64, n: usize) -> Vec<u32> {
    let mut b = vec![0u8; n * 4];
    ctx.dma_read(addr, &mut b);
    b.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
}

fn write_words(ctx: &mut Ctx, addr: u64, w: &[u32]) {
    let b: Vec<u8> = w.iter().flat_map(|v| v.to_le_bytes()).collect();
    ctx.dma_write(addr, &b);
}

/// nvadsp msgq_queue: `msg` is the length word and the message words.
fn msgq_enqueue(ctx: &mut Ctx, q: u64, msg: &[u32]) {
    let [size, write, read] = read_words(ctx, q, 3)[..] else { unreachable!() };
    let free = if write >= read { size - write + read } else { read - write };
    if size == 0 || msg.len() as u32 >= free {
        crate::warn!("ADSP: message queue {:#x} full", q);
        return;
    }
    for (i, &w) in msg.iter().enumerate() {
        write_words(ctx, q + 12 + ((write + i as u32) % size) as u64 * 4, &[w]);
    }
    write_words(ctx, q + 4, &[(write + msg.len() as u32) % size]);
}

/// nvadsp msgq_dequeue: the length word and the message words.
fn msgq_dequeue(ctx: &mut Ctx, q: u64) -> Option<Vec<u32>> {
    let [size, write, read] = read_words(ctx, q, 3)[..] else { unreachable!() };
    if size == 0 || write == read || read >= size {
        return None;
    }
    let len = read_words(ctx, q + 12 + read as u64 * 4, 1)[0];
    let msg: Vec<u32> =
        (0..=len).map(|i| read_words(ctx, q + 12 + ((read + i) % size) as u64 * 4, 1)[0]).collect();
    write_words(ctx, q + 8, &[(read + len + 1) % size]);
    Some(msg)
}

/// Register offsets are relative to AMISC_BASE; the AGIC lives further up.
const AGIC_DIST_OFF: u32 = (AGIC_DIST_BASE - AMISC_BASE) as u32;
const AGIC_CPU_OFF: u32 = (AGIC_CPU_BASE - AMISC_BASE) as u32;

/// The AGIC CPU interface an access goes to.
fn cpu_of(ctx: &Ctx) -> usize {
    if ctx.cpu == crate::soc::REQ_ADSP {
        CPU_ADSP
    } else {
        CPU_HOST
    }
}

impl Ape {
    /// An ADSP access to its private region (offset from ADSP_PERIPH_BASE).
    pub fn dsp_priv_read(&mut self, off: u32, clock: &crate::soc::Clock) -> u32 {
        let c = periph_cycles(clock);
        match off {
            0x100..=0x1ff => {
                let l = self.lic_levels();
                self.lic.cpu_read(0, off - 0x100, &l)
            }
            0x200..=0x21c => {
                self.gtimer.update(c);
                self.gtimer.read(off - 0x200, c)
            }
            0x600..=0x60c => {
                self.ptimer.update(c);
                self.ptimer.read(off - 0x600, c)
            }
            0x620..=0x62c => {
                self.wdt.update(c);
                self.wdt.read(off - 0x620, c)
            }
            0x1000..=0x1fff => self.lic.dist_read(off - 0x1000, 0, &self.lic_levels()),
            // PL310 CACHE_ID (r3p3); maintenance operations complete at once.
            0x2000 => 0x4100_00c9,
            0x2700..=0x27ff => 0,
            0x2000..=0x2fff => self.l2c.get(off - 0x2000),
            // SCU configuration: one Cortex-A9, 4-way 32 KiB caches.
            0x004 => 0x30,
            _ => self.scu.get(off),
        }
    }

    pub fn dsp_priv_write(&mut self, off: u32, val: u32, clock: &crate::soc::Clock) {
        let c = periph_cycles(clock);
        match off {
            0x100..=0x1ff => self.lic.cpu_write(0, off - 0x100, val),
            0x200..=0x21c => self.gtimer.write(off - 0x200, val, c),
            0x600..=0x60c => self.ptimer.write(off - 0x600, val, c),
            0x620..=0x62c => self.wdt.write(off - 0x620, val, c),
            0x1000..=0x1fff => self.lic.dist_write(off - 0x1000, val),
            0x2000..=0x2fff => self.l2c.set(off - 0x2000, val),
            _ => self.scu.set(off, val),
        }
    }
}

impl Mmio for Ape {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let l = self.agic_levels();
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            return self.agic.cpu_read(cpu_of(ctx), off - AGIC_CPU_OFF, &l);
        }
        if (AGIC_DIST_OFF..AGIC_CPU_OFF).contains(&off) {
            return self.agic.dist_read(off - AGIC_DIST_OFF, cpu_of(ctx), &l);
        }
        if off == AMISC_TMR_PTV || off == AMISC_TMR_PCR {
            self.tmr.update(ctx.clock.us());
            return self.tmr.read(off, ctx.clock.us());
        }
        if off == AMISC_TMR_STATUS {
            self.tmr.update(ctx.clock.us());
            return if self.tmr.irq { TMR_STATUS_BIT } else { 0 };
        }
        if off == AMISC_TSC {
            return match self.tsc_latch.take() {
                Some(lo) => lo,
                None => {
                    let t = ctx.clock.cntpct();
                    self.tsc_latch = Some(t as u32);
                    (t >> 32) as u32
                }
            };
        }
        if off == AMISC_DEBUG {
            return (self.tsc_latch.is_some() as u32) << 31;
        }
        if (0x800..0x900).contains(&off) && self.reads_logged < 64 {
            self.reads_logged += 1;
            crate::debug!("ADSP: {} reads AMISC {:#x} = {:#x}", if cpu_of(ctx) == CPU_ADSP { "DSP" } else { "host" }, off, self.amisc.get(off));
        }
        self.amisc.get(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            self.agic.cpu_write(cpu_of(ctx), off - AGIC_CPU_OFF, val);
        } else if (AGIC_DIST_OFF..AGIC_CPU_OFF).contains(&off) {
            let o = off - AGIC_DIST_OFF;
            if (GICD_ITARGETSR..0xc00).contains(&o) || (GICD_ISENABLER..0x200).contains(&o) {
                crate::debug!("ADSP: {} AGIC {:#x} <- {:#x}", if cpu_of(ctx) == CPU_ADSP { "DSP" } else { "host" }, o, val);
            }
            self.agic.dist_write(o, val);
        } else {
            self.amisc_write(off, val, ctx);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        let l = self.agic_levels();
        if (AGIC_CPU_OFF..AGIC_CPU_OFF + 0x1000).contains(&off) {
            let o = off - AGIC_CPU_OFF;
            return if o == GICC_IAR {
                self.agic.pending_for(CPU_HOST, &l).map_or(SPURIOUS, |id| id as u32)
            } else {
                self.agic.cpu[CPU_HOST].get(o)
            };
        }
        if (AGIC_DIST_OFF..AGIC_CPU_OFF).contains(&off) {
            return self.agic.dist_read(off - AGIC_DIST_OFF, CPU_HOST, &l);
        }
        self.amisc.get(off)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    #[test]
    fn boots_and_answers_the_audio_app() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x1000_0000),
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
        let mut a = Ape { lle: false, ..Default::default() };
        let d = |a: &mut Ape, off: u32, v: u32| a.agic.dist_write(off, v);
        // What audio enables: 32 and 37.
        d(&mut a, GICD_ISENABLER + 4, 1 << 5);
        d(&mut a, GICD_ISENABLER + 4, 1);
        d(&mut a, GICD_CTLR, 3);
        a.agic.cpu_write(CPU_HOST, GICC_CTLR, 0x1f);
        assert!(!a.host_irq_line());
        // A static app descriptor: its name and fields at +0x28.
        let desc = APP_TABLE;
        let dw = |ctx: &mut Ctx, a: u64, v: u32| assert!(ctx.mem.write_bytes(a, &v.to_le_bytes()));
        dw(&mut ctx, desc, 0x8050_1000);
        assert!(ctx.mem.write_bytes(0x8050_1000, b"gmix\0"));
        dw(&mut ctx, desc + 0x30, 0x2edc8);
        a.adsp_released(&mut ctx);
        let first = msgq_dequeue(&mut ctx, APP_TO_HOST_QUEUE).unwrap();
        assert_eq!(first.len(), 0x31);
        assert_eq!(&first[2..4], &[u32::from_le_bytes(*b"gmix"), 0]);
        assert_eq!((first[0x24], first[0x2c]), (0x2edc8, desc as u32));
        for _ in 1..APP_COUNT {
            assert_ne!(msgq_dequeue(&mut ctx, APP_TO_HOST_QUEUE).unwrap()[0x2c], 0);
        }
        assert_eq!(msgq_dequeue(&mut ctx, APP_TO_HOST_QUEUE).unwrap()[0x2c], 0);
        assert_eq!(msgq_dequeue(&mut ctx, APP_TO_HOST_QUEUE), None);
        assert!(a.host_irq_line());
        assert_eq!(a.agic.cpu_read(CPU_HOST, GICC_IAR, &a.agic_levels()), 32);
        assert_eq!(a.amisc.get(MBOX_RECV), 0x8020_0000);
        a.amisc_write(MBOX_RECV, 0, &mut ctx);
        a.agic.cpu_write(CPU_HOST, GICC_EOIR, 32);
        assert!(!a.host_irq_line());

        let send = |a: &mut Ape, ctx: &mut Ctx, w: u32| a.amisc_write(MBOX_SEND, MBOX_VALID | 70 << 20 | w, ctx);
        let result = |ctx: &mut Ctx| {
            let mut b = [0u8; 4];
            ctx.mem.read_bytes(0x8002_0fc0, &mut b);
            u32::from_le_bytes(b)
        };
        assert!(ctx.mem.write_bytes(0x8002_0fc0, &[0xff; 4]));
        for w in [1, 0x8002, 0] {
            send(&mut a, &mut ctx, w);
        }
        assert_eq!(a.amisc.get(MBOX_SEND), 0);
        assert_eq!(a.agic.cpu_read(CPU_HOST, GICC_IAR, &a.agic_levels()), 32);
        assert_eq!(a.amisc.get(MBOX_RECV), MBOX_VALID | 70 << 20 | 0xb);
        assert_eq!(result(&mut ctx), 0);
        // The next reply waits until the host has taken this one.
        send(&mut a, &mut ctx, 0x15);
        send(&mut a, &mut ctx, 2);
        assert_eq!(a.amisc.get(MBOX_RECV), MBOX_VALID | 70 << 20 | 0xb);
        a.amisc_write(MBOX_RECV, 0, &mut ctx);
        assert_eq!(a.amisc.get(MBOX_RECV), MBOX_VALID | 70 << 20 | 0x29);
        assert_ne!(result(&mut ctx), 0);
        a.amisc_write(MBOX_RECV, 0, &mut ctx);

        // The app service creates an instance and answers on the
        // mailbox the command came in on.
        let mut cmd = vec![0u32; APP_CMD_WORDS];
        cmd[0] = APP_CMD_WORDS as u32 - 1;
        (cmd[1], cmd[2], cmd[3], cmd[0x98]) = (desc as u32, 0x1234, 0x7b, 1);
        msgq_enqueue(&mut ctx, APP_TO_DSP_QUEUE, &cmd);
        a.amisc_write(MBOX_SEND, MBOX_VALID | 1 << 20, &mut ctx);
        assert_eq!(a.amisc.get(MBOX_RECV), MBOX_VALID | 1 << 20 | APP_REPLY);
        let reply = msgq_dequeue(&mut ctx, APP_TO_HOST_QUEUE).unwrap();
        assert_eq!(&reply[..4], &[5, APP_REPLY, 0x1234, 0x7b]);
        assert_ne!(reply[4], 0);
        assert_eq!(reply[5], 0);
    }

    #[test]
    fn private_timer_interrupts_the_adsp() {
        let mut a = Ape::default();
        let mut clock = Clock { ticks: 0, ticks_per_us: 1000 };
        // LIC on, PPI 29 enabled, its CPU interface on
        a.dsp_priv_write(0x1000 + GICD_CTLR, 1, &clock);
        a.dsp_priv_write(0x1000 + GICD_ISENABLER, 1 << PPI_PRIVATE_TIMER, &clock);
        a.dsp_priv_write(0x100 + GICC_CTLR, 1, &clock);
        // 300 cycles (1 us) period, auto-reload, IRQ enabled
        a.dsp_priv_write(0x600, 299, &clock);
        a.dsp_priv_write(0x608, 0x7, &clock);
        clock.ticks = 500; // 0.5 us
        a.update_timers(&clock);
        assert!(!a.adsp_irq_line());
        assert!(a.dsp_priv_read(0x604, &clock) < 160);
        clock.ticks = 1100;
        a.update_timers(&clock);
        assert!(a.adsp_irq_line() && !a.host_irq_line());
        a.dsp_priv_write(0x60c, 1, &clock);
        assert!(!a.adsp_irq_line());
        let next = a.next_timer_tick(&clock).unwrap();
        assert!((1900..=2100).contains(&next), "{}", next);
    }

    #[test]
    fn amisc_timer_interrupts_the_host() {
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
        let mut clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut a = Ape::default();
        a.agic.dist_write(GICD_CTLR, 1);
        a.agic.dist_write(GICD_ISENABLER + 8, 1 << (INT_AMISC_TMR - 64));
        a.agic.cpu_write(CPU_HOST, GICC_CTLR, 1);
        // 100 us, periodic
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        a.write(AMISC_TMR_ENABLE, TMR_STATUS_BIT, &mut ctx);
        a.write(AMISC_TMR_PTV, 1 << 31 | 1 << 30 | 99, &mut ctx);
        clock.ticks = 50;
        a.update_timers(&clock);
        assert!(!a.host_irq_line());
        assert_eq!(a.next_timer_tick(&clock), Some(100));
        clock.ticks = 130;
        a.update_timers(&clock);
        assert!(a.host_irq_line() && !a.adsp_irq_line());
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        assert_eq!(a.read(AMISC_TMR_PCR, &mut ctx), 1 << 30 | 70);
        assert_eq!(a.read(AMISC_TMR_STATUS, &mut ctx), TMR_STATUS_BIT);
        a.write(AMISC_TMR_STATUS, !0, &mut ctx);
        assert!(!a.host_irq_line());
        assert_eq!(a.read(AMISC_TMR_STATUS, &mut ctx), 0);
        assert_eq!(a.next_timer_tick(&clock), Some(200));
    }
}

/// The APE shared between the machine and a DSP worker thread
/// (SL_ADSP_THREAD): every access takes the lock.
#[derive(Default, Clone)]
pub struct Shared(pub std::sync::Arc<std::sync::Mutex<Ape>>);

impl Shared {
    #[inline]
    pub fn lock(&self) -> std::sync::MutexGuard<'_, Ape> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// The audio hub / ADMA range (offsets from `ahub::AUDIO_BASE`) on the
/// CCPLEX's bus.
pub struct AudioPort<'a>(pub &'a Shared);

impl Mmio for AudioPort<'_> {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        self.0.lock().audio.read(off, ctx)
    }
    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        self.0.lock().audio.write(off, val, ctx)
    }
    fn peek(&self, off: u32) -> u32 {
        self.0.lock().audio.peek(off)
    }
}

impl Mmio for Shared {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        self.lock().read(off, ctx)
    }
    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        self.lock().write(off, val, ctx)
    }
    fn peek(&self, off: u32) -> u32 {
        self.lock().peek(off)
    }
}
