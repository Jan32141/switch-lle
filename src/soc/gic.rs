//! ARM GIC-400 (GICv2) used by the CCPLEX: distributor at 0x50041000, CPU
//! interface at 0x50042000. Per-CPU banking of SGIs/PPIs and of the whole
//! CPU interface follows the GICv2 architecture specification.
//!
//! Security Extensions: group 0 interrupts are secure (the secure monitor
//! takes them as FIQs) and invisible to non-secure accesses, which see the
//! non-secure views of GICD_CTLR, GICC_CTLR, priorities and the PMR. The bus
//! records each core's security state in `ns` before its accesses.
//!
//! Interrupt ids: 0..15 SGI, 16..31 PPI (26 hyp timer, 27 virtual timer,
//! 29 secure phys timer, 30 non-secure phys timer), 32.. SPIs
//! (SPI n = Tegra interrupt line n).

use super::{Ctx, Mmio};

pub const NUM_CPUS: usize = 4;
pub const NUM_IRQS: usize = 224;
pub const SPURIOUS: u32 = 1023;

pub const PPI_HYP_TIMER: usize = 26;
pub const PPI_VIRT_TIMER: usize = 27;
pub const PPI_SEC_PHYS_TIMER: usize = 29;
pub const PPI_NS_PHYS_TIMER: usize = 30;

#[derive(Clone, Copy, Default)]
struct IrqState {
    enabled: bool,
    pending: bool,
    active: bool,
    level: bool,
    priority: u8,
    group1: bool,
    edge: bool,
    targets: u8,
    sgi_source: u8,
    /// For SGIs (ids 0..16): one pending bit per source CPU. GICv2 tracks SGI
    /// pending state separately for each sending core, so e.g. all four cores
    /// can have SGI 8 pending at the same target at once (the SMP boot
    /// handshake relies on this). Non-SGI interrupts use `pending`.
    sgi_pending: u8,
}

pub struct Gic {
    dist_ctlr: u32,
    /// [cpu][0..32] banked + shared SPIs at [0][32..]
    banked: [[IrqState; 32]; NUM_CPUS],
    spis: Vec<IrqState>,
    cpu_ctlr: [u32; NUM_CPUS],
    pmr: [u8; NUM_CPUS],
    bpr: [u32; NUM_CPUS],
    /// Stack of (irq, priority) currently active per CPU.
    active_stack: [Vec<(u32, u8)>; NUM_CPUS],
    /// Whether each CPU's current accesses are non-secure.
    pub ns: [bool; NUM_CPUS],
    /// SL_SGI_LOG=1: SGIs sent since the machine last looked, as (sending
    /// cpu, SGI number, target cpus mask).
    pub sgi_log: Vec<(usize, u32, u32)>,
    /// How often each interrupt was acknowledged (all CPUs): the stop
    /// report lists the busiest, which shows an interrupt storm.
    pub ack_counts: Vec<u64>,
    /// Enabled interrupts as bit masks (bit = GIC id): the banked 0..31 per
    /// CPU, and the shared ones in `spi_enabled` (bits 32..). Only enabled
    /// interrupts can be pending for a CPU, so the scan looks at these.
    banked_enabled: [u32; NUM_CPUS],
    spi_enabled: [u64; NUM_IRQS.div_ceil(64)],
    /// Cached `highest_pending` per CPU (None = recompute); every state
    /// change clears it.
    hp_cache: [std::cell::Cell<Option<Option<(u32, u8, bool)>>>; NUM_CPUS],
    /// Bumped on every change that can move the outputs, so cores can
    /// resample their lines as soon as a device raises an interrupt instead
    /// of at the next scheduling slice (a level interrupt can be raised and
    /// masked again within one slice).
    changes: std::cell::Cell<u64>,
}

pub enum GicRegion {
    Distributor,
    CpuInterface,
}

impl Gic {
    pub fn new() -> Gic {
        // On the GIC-400 the 16 SGIs (ids 0..16) are permanently enabled: their
        // GICD_ISENABLER0/ICENABLER0 bits are RAO/WI. Software (e.g. the Horizon
        // kernel's SMP boot handshake) fires and expects to receive SGIs without
        // ever setting an enable bit for them, so they must start enabled.
        let mut banked = [[IrqState::default(); 32]; NUM_CPUS];
        for cpu in banked.iter_mut() {
            for sgi in cpu[0..16].iter_mut() {
                sgi.enabled = true;
            }
        }
        Gic {
            dist_ctlr: 0,
            banked,
            spis: vec![IrqState { targets: 1, ..Default::default() }; NUM_IRQS - 32],
            cpu_ctlr: [0; NUM_CPUS],
            pmr: [0; NUM_CPUS],
            bpr: [0; NUM_CPUS],
            active_stack: Default::default(),
            ns: [false; NUM_CPUS],
            sgi_log: Vec::new(),
            ack_counts: vec![0; NUM_IRQS],
            banked_enabled: [0xffff; NUM_CPUS],
            spi_enabled: [0; NUM_IRQS.div_ceil(64)],
            hp_cache: Default::default(),
            changes: Default::default(),
        }
    }

    /// Counter of output-affecting changes (see `changes`).
    pub fn changes(&self) -> u64 {
        self.changes.get()
    }

    fn invalidate(&self) {
        self.changes.set(self.changes.get().wrapping_add(1));
        for c in &self.hp_cache {
            c.set(None);
        }
    }

    fn st(&mut self, cpu: usize, id: usize) -> &mut IrqState {
        if id < 32 {
            &mut self.banked[cpu][id]
        } else {
            &mut self.spis[id - 32]
        }
    }

    fn st_ref(&self, cpu: usize, id: usize) -> &IrqState {
        if id < 32 {
            &self.banked[cpu][id]
        } else {
            &self.spis[id - 32]
        }
    }

    /// Drive a private peripheral interrupt line (level sensitive).
    pub fn set_ppi(&mut self, cpu: usize, id: usize, level: bool) {
        if self.banked[cpu][id].level != level {
            self.banked[cpu][id].level = level;
            self.hp_cache[cpu].set(None);
        }
    }

    /// Drive a shared peripheral interrupt line (Tegra interrupt number).
    pub fn set_spi(&mut self, tegra_irq: usize, level: bool) {
        if let Some(s) = self.spis.get_mut(tegra_irq) {
            if s.level == level {
                return;
            }
            if level && s.edge {
                s.pending = true;
            }
            s.level = level;
            self.invalidate();
        }
    }

    fn is_pending(s: &IrqState) -> bool {
        s.pending || s.sgi_pending != 0 || (s.level && !s.edge)
    }

    fn running_priority(&self, cpu: usize) -> u8 {
        self.active_stack[cpu].last().map(|&(_, p)| p).unwrap_or(0xff)
    }

    /// Highest priority pending interrupt for `cpu`: (id, priority, group1).
    fn highest_pending(&self, cpu: usize) -> Option<(u32, u8, bool)> {
        if let Some(hp) = self.hp_cache[cpu].get() {
            return hp;
        }
        let hp = self.scan_pending(cpu);
        self.hp_cache[cpu].set(Some(hp));
        hp
    }

    fn scan_pending(&self, cpu: usize) -> Option<(u32, u8, bool)> {
        if self.dist_ctlr & 3 == 0 {
            return None;
        }
        let mut best: Option<(u32, u8, bool)> = None;
        let mut words = self.spi_enabled;
        words[0] = (words[0] & !0xffff_ffff) | self.banked_enabled[cpu] as u64;
        if crate::legacy!("GIC") {
            words = [!0; NUM_IRQS.div_ceil(64)]; // scan them all, as before
        }
        // Enabled interrupts in id order (ties keep the lowest id).
        let ids = words.into_iter().enumerate().flat_map(|(w, mut bits)| {
            std::iter::from_fn(move || {
                (bits != 0).then(|| {
                    let b = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    w * 64 + b
                })
            })
        });
        for id in ids.take_while(|&id| id < NUM_IRQS) {
            let s = self.st_ref(cpu, id);
            if !s.enabled || s.active || !Self::is_pending(s) {
                continue;
            }
            if self.dist_ctlr & (1 << s.group1 as u32) == 0 {
                continue;
            }
            if id >= 32 && s.targets & (1 << cpu) == 0 {
                continue;
            }
            if best.is_none_or(|(_, p, _)| s.priority < p) {
                best = Some((id as u32, s.priority, s.group1));
            }
        }
        best
    }

    /// (irq, fiq) outputs for a CPU.
    pub fn outputs(&self, cpu: usize) -> (bool, bool) {
        let ctlr = self.cpu_ctlr[cpu];
        if ctlr & 3 == 0 {
            return (false, false);
        }
        match self.highest_pending(cpu) {
            Some((_, prio, group1))
                if prio < self.pmr[cpu]
                    && prio < self.running_priority(cpu)
                    && ctlr & (1 << group1 as u32) != 0 =>
            {
                let fiq_en = ctlr & (1 << 3) != 0;
                if !group1 && fiq_en {
                    (false, true)
                } else {
                    (true, false)
                }
            }
            _ => (false, false),
        }
    }

    fn acknowledge(&mut self, cpu: usize, alias: bool) -> u32 {
        self.invalidate();
        match self.highest_pending(cpu) {
            // A non-secure read (or the secure alias register) acknowledges
            // only group 1; a secure GICC_IAR read reports group 1 as 1022
            // unless AckCtl is set.
            Some((_, _, false)) if self.ns[cpu] || alias => SPURIOUS,
            Some((_, _, true)) if !self.ns[cpu] && !alias && self.cpu_ctlr[cpu] & (1 << 2) == 0 => 1022,
            Some((id, prio, _)) if prio < self.pmr[cpu] && prio < self.running_priority(cpu) => {
                let s = self.st(cpu, id as usize);
                let src = if id < 16 {
                    // Acknowledge the lowest-numbered source with this SGI
                    // pending, clearing only that source's pending bit.
                    let b = s.sgi_pending.trailing_zeros().min(7);
                    s.sgi_pending &= !(1 << b);
                    b
                } else {
                    s.pending = false;
                    0
                };
                s.active = true;
                self.active_stack[cpu].push((id, prio));
                self.ack_counts[id as usize] += 1;
                if id < 16 {
                    id | (src << 10)
                } else {
                    id
                }
            }
            _ => SPURIOUS,
        }
    }

    /// The most acknowledged interrupts: (GIC id, count), busiest first.
    pub fn busiest(&self, n: usize) -> Vec<(usize, u64)> {
        let mut v: Vec<(usize, u64)> = self.ack_counts.iter().copied().enumerate().filter(|&(_, c)| c > 0).collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        v.truncate(n);
        v
    }

    fn end_of_interrupt(&mut self, cpu: usize, val: u32) {
        self.invalidate();
        let id = (val & 0x3ff) as usize;
        if id >= NUM_IRQS {
            return;
        }
        self.st(cpu, id).active = false;
        if let Some(pos) = self.active_stack[cpu].iter().rposition(|&(i, _)| i as usize == id) {
            self.active_stack[cpu].remove(pos);
        }
    }

    fn send_sgi(&mut self, src: usize, val: u32) {
        self.invalidate();
        let id = (val & 0xf) as usize;
        // Non-secure writes (and secure ones with NSATT) raise only group 1 SGIs.
        let group1 = self.ns[src] || val & (1 << 15) != 0;
        let filter = (val >> 24) & 3;
        let list = (val >> 16) & 0xff;
        if sgi_log_enabled() {
            let mask = match filter {
                0 => list,
                1 => 0xf & !(1 << src),
                2 => 1 << src,
                _ => 0,
            };
            if self.sgi_log.len() < 64 {
                self.sgi_log.push((src, id as u32, mask));
            }
        }
        for cpu in 0..NUM_CPUS {
            let hit = match filter {
                0 => list & (1 << cpu) != 0,
                1 => cpu != src,
                2 => cpu == src,
                _ => false,
            };
            if hit && self.banked[cpu][id].group1 == group1 {
                let s = &mut self.banked[cpu][id];
                s.sgi_pending |= 1 << src;
                s.sgi_source = src as u8;
            }
        }
    }

    // --- bit-array register helpers -------------------------------------

    /// Group 0 interrupts are not accessible to non-secure accesses.
    fn hidden(&self, cpu: usize, id: usize) -> bool {
        self.ns[cpu] && !self.st_ref(cpu, id).group1
    }

    fn read_bits(&self, cpu: usize, base_id: usize, f: impl Fn(&IrqState) -> bool) -> u32 {
        (0..32).fold(0, |acc, b| {
            let id = base_id + b;
            if id < NUM_IRQS && !self.hidden(cpu, id) && f(self.st_ref(cpu, id)) {
                acc | (1 << b)
            } else {
                acc
            }
        })
    }

    /// Bring the enabled masks up to date for the 32 interrupts from
    /// `base_id` (after a write to an enable register).
    fn update_enabled(&mut self, cpu: usize, base_id: usize) {
        if base_id == 0 {
            self.banked_enabled[cpu] = (0..32).fold(0, |m, id| m | ((self.banked[cpu][id].enabled as u32) << id));
            return;
        }
        for id in base_id..(base_id + 32).min(NUM_IRQS) {
            let bit = 1u64 << (id % 64);
            if self.spis[id - 32].enabled {
                self.spi_enabled[id / 64] |= bit;
            } else {
                self.spi_enabled[id / 64] &= !bit;
            }
        }
    }

    fn write_bits(&mut self, cpu: usize, base_id: usize, val: u32, f: impl Fn(&mut IrqState, bool)) {
        for b in 0..32 {
            let id = base_id + b;
            if id < NUM_IRQS && !self.hidden(cpu, id) {
                f(self.st(cpu, id), val & (1 << b) != 0);
            }
        }
    }

    pub fn dist_read(&mut self, cpu: usize, off: u32) -> u32 {
        let o = off as usize;
        match o {
            0x000 if self.ns[cpu] => (self.dist_ctlr >> 1) & 1,
            0x000 => self.dist_ctlr,
            0x004 => ((NUM_IRQS / 32 - 1) as u32) | (((NUM_CPUS - 1) as u32) << 5),
            0x008 => 0x0200_043b, // ARM GIC-400
            0x080..=0x0fc if self.ns[cpu] => 0,
            0x080..=0x0fc => self.read_bits(cpu, (o - 0x080) * 8, |s| s.group1),
            0x100..=0x17c => self.read_bits(cpu, (o - 0x100) * 8, |s| s.enabled),
            0x180..=0x1fc => self.read_bits(cpu, (o - 0x180) * 8, |s| s.enabled),
            0x200..=0x27c => self.read_bits(cpu, (o - 0x200) * 8, Self::is_pending),
            0x280..=0x2fc => self.read_bits(cpu, (o - 0x280) * 8, Self::is_pending),
            0x300..=0x37c => self.read_bits(cpu, (o - 0x300) * 8, |s| s.active),
            0x380..=0x3fc => self.read_bits(cpu, (o - 0x380) * 8, |s| s.active),
            0x400..=0x7f8 => (0..4).fold(0, |acc, i| {
                let id = o - 0x400 + i;
                if id < NUM_IRQS && !self.hidden(cpu, id) {
                    let p = self.st_ref(cpu, id).priority;
                    let p = if self.ns[cpu] { p << 1 } else { p };
                    acc | ((p as u32) << (8 * i))
                } else {
                    acc
                }
            }),
            0x800..=0xbf8 => (0..4).fold(0, |acc, i| {
                let id = o - 0x800 + i;
                let t = if id < 32 {
                    1u32 << cpu
                } else if id < NUM_IRQS {
                    self.st_ref(cpu, id).targets as u32
                } else {
                    0
                };
                acc | (t << (8 * i))
            }),
            0xc00..=0xcfc => (0..16).fold(0, |acc, i| {
                let id = (o - 0xc00) * 4 + i;
                if id < NUM_IRQS && self.st_ref(cpu, id).edge {
                    acc | (2 << (2 * i))
                } else {
                    acc
                }
            }),
            0xfe8 => 0x2b, // ICPIDR2: GICv2
            _ => 0,
        }
    }

    pub fn dist_write(&mut self, cpu: usize, off: u32, val: u32) {
        self.invalidate();
        let o = off as usize;
        match o {
            0x000 if self.ns[cpu] => self.dist_ctlr = (self.dist_ctlr & 1) | ((val & 1) << 1),
            0x000 => self.dist_ctlr = val & 3,
            0x080..=0x0fc if self.ns[cpu] => {}
            0x080..=0x0fc => self.write_bits(cpu, (o - 0x080) * 8, val, |s, b| s.group1 = b),
            0x100..=0x17c => {
                self.write_bits(cpu, (o - 0x100) * 8, val, |s, b| s.enabled |= b);
                self.update_enabled(cpu, (o - 0x100) * 8);
            }
            0x180..=0x1fc => {
                let base = (o - 0x180) * 8;
                // SGIs (ids 0..16) are always enabled on the GIC-400; ignore
                // attempts to disable them (enable is RAO/WI).
                let val = if base == 0 { val & !0xffff } else { val };
                self.write_bits(cpu, base, val, |s, b| s.enabled &= !b);
                self.update_enabled(cpu, base);
            }
            0x200..=0x27c => self.write_bits(cpu, (o - 0x200) * 8, val, |s, b| s.pending |= b),
            0x280..=0x2fc => self.write_bits(cpu, (o - 0x280) * 8, val, |s, b| s.pending &= !b),
            0x300..=0x37c => self.write_bits(cpu, (o - 0x300) * 8, val, |s, b| s.active |= b),
            0x380..=0x3fc => self.write_bits(cpu, (o - 0x380) * 8, val, |s, b| s.active &= !b),
            0x400..=0x7f8 | 0x800..=0xbf8 => {
                for i in 0..4 {
                    self.write_byte_field(cpu, o + i, (val >> (8 * i)) as u8);
                }
            }
            0xc00..=0xcfc => {
                for i in 0..16 {
                    let id = (o - 0xc00) * 4 + i;
                    if (16..NUM_IRQS).contains(&id) && !self.hidden(cpu, id) {
                        self.st(cpu, id).edge = (val >> (2 * i)) & 2 != 0;
                    }
                }
            }
            0xf00 => self.send_sgi(cpu, val),
            _ => {}
        }
    }

    /// GICD_IPRIORITYR / GICD_ITARGETSR byte at offset `o`.
    fn write_byte_field(&mut self, cpu: usize, o: usize, b: u8) {
        if o < 0x800 {
            let id = o - 0x400;
            if id < NUM_IRQS && !self.hidden(cpu, id) {
                // Non-secure priorities occupy the lower half.
                self.st(cpu, id).priority = if self.ns[cpu] { 0x80 | (b >> 1) } else { b };
            }
        } else {
            let id = o - 0x800;
            if (32..NUM_IRQS).contains(&id) && !self.hidden(cpu, id) {
                self.st(cpu, id).targets = b;
            }
        }
    }

    /// Byte or halfword distributor write. The priority and target
    /// registers are byte-accessible, so only the addressed bytes change;
    /// elsewhere the other bytes keep their value (set/clear-style
    /// registers take zeros, which leave them alone).
    pub fn dist_write_sized(&mut self, cpu: usize, off: u32, size: usize, val: u32) {
        let o = off as usize;
        if (0x400..0xc00).contains(&o) {
            self.invalidate();
            for i in 0..size.min(4) {
                self.write_byte_field(cpu, o + i, (val >> (8 * i)) as u8);
            }
            return;
        }
        let word = off & !3;
        let shift = (off & 3) * 8;
        let mask = (((1u64 << (size * 8)) - 1) as u32) << shift;
        let keep = match word {
            0x000 | 0x080..=0x0fc | 0xc00..=0xcfc => self.dist_read(cpu, word) & !mask,
            _ => 0,
        };
        self.dist_write(cpu, word, keep | ((val << shift) & mask));
    }

    pub fn cpu_read(&mut self, cpu: usize, off: u32) -> u32 {
        match off {
            0x00 if self.ns[cpu] => (self.cpu_ctlr[cpu] >> 1) & 1,
            0x00 => self.cpu_ctlr[cpu],
            0x04 if self.ns[cpu] => if self.pmr[cpu] & 0x80 != 0 { ((self.pmr[cpu] as u32) << 1) & 0xff } else { 0 },
            0x04 => self.pmr[cpu] as u32,
            0x08 => self.bpr[cpu],
            0x0c => self.acknowledge(cpu, false),
            0x20 => self.acknowledge(cpu, true),
            0x14 => self.running_priority(cpu) as u32,
            0x18 | 0x28 => self.highest_pending(cpu).map(|(id, _, _)| id).unwrap_or(SPURIOUS),
            0xfc => 0x0202_043b,
            _ => 0,
        }
    }

    pub fn cpu_write(&mut self, cpu: usize, off: u32, val: u32) {
        self.invalidate();
        match off {
            0x00 if self.ns[cpu] => self.cpu_ctlr[cpu] = (self.cpu_ctlr[cpu] & !2) | ((val & 1) << 1),
            0x00 => self.cpu_ctlr[cpu] = val,
            0x04 if self.ns[cpu] => {
                // Non-secure writes can only set a mask in the lower half.
                if self.pmr[cpu] & 0x80 != 0 {
                    self.pmr[cpu] = 0x80 | ((val as u8) >> 1);
                }
            }
            0x04 => self.pmr[cpu] = val as u8,
            0x08 => self.bpr[cpu] = val & 7,
            0x10 | 0x24 | 0x1000 => self.end_of_interrupt(cpu, val),
            _ => {}
        }
    }
}

impl Default for Gic {
    fn default() -> Self {
        Self::new()
    }
}

/// MMIO adaptor for one of the two GIC regions.
pub struct GicPort<'a> {
    pub gic: &'a mut Gic,
    pub region: GicRegion,
}

impl Mmio for GicPort<'_> {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        let cpu = ctx.cpu.min(NUM_CPUS - 1);
        match self.region {
            GicRegion::Distributor => self.gic.dist_read(cpu, off),
            GicRegion::CpuInterface => self.gic.cpu_read(cpu, off),
        }
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        let cpu = ctx.cpu.min(NUM_CPUS - 1);
        match self.region {
            GicRegion::Distributor => {
                // A write to GICD_SGIR that targets another core is an IPI.
                // Yield the sender's slice so the targets acknowledge it
                // before the sender runs on (and possibly reconfigures the
                // GIC), matching hardware where all cores run at once.
                if off == 0xf00 && cpu < NUM_CPUS && (val >> 24) & 3 != 2 {
                    ctx.sig.yield_master = true;
                }
                self.gic.dist_write(cpu, off, val)
            }
            GicRegion::CpuInterface => self.gic.cpu_write(cpu, off, val),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sgi_roundtrip() {
        let mut g = Gic::new();
        g.dist_write(0, 0x000, 1);
        g.cpu_write(1, 0x00, 1);
        g.cpu_write(1, 0x04, 0xff);
        g.dist_write(1, 0x100, 1 << 5); // enable SGI 5 on cpu1
        g.dist_write(0, 0xf00, (1 << 17) | 5); // cpu0 -> cpu1 SGI 5
        assert_eq!(g.outputs(1), (true, false));
        assert_eq!(g.outputs(0), (false, false));
        let iar = g.cpu_read(1, 0x0c);
        assert_eq!(iar, 5);
        assert_eq!(g.outputs(1), (false, false));
        g.cpu_write(1, 0x10, iar);
        assert_eq!(g.cpu_read(1, 0x0c), SPURIOUS);
    }

    #[test]
    fn the_scan_sees_only_enabled_interrupts_up_to_the_last() {
        let mut g = Gic::new();
        g.dist_write(0, 0x000, 1);
        g.cpu_write(0, 0x00, 1);
        g.cpu_write(0, 0x04, 0xff);
        // SPI 179 (id 211, TMR13) and SPI 0 (id 32), both at priority 0.
        g.set_spi(179, true);
        g.set_spi(0, true);
        assert_eq!(g.outputs(0), (false, false), "nothing enabled yet");
        g.dist_write(0, 0x100 + 211 / 32 * 4, 1 << (211 % 32));
        assert_eq!(g.cpu_read(0, 0x0c), 211);
        g.cpu_write(0, 0x10, 211);
        // Both enabled: the lower id wins a priority tie.
        g.dist_write(0, 0x104, 1);
        assert_eq!(g.cpu_read(0, 0x0c), 32);
        g.cpu_write(0, 0x10, 32);
        // Disabled again: no longer offered.
        g.dist_write(0, 0x180 + 211 / 32 * 4, 1 << (211 % 32));
        g.dist_write(0, 0x184, 1);
        assert_eq!(g.cpu_read(0, 0x0c), SPURIOUS);
    }

    #[test]
    fn byte_writes_keep_neighbouring_priority_and_targets() {
        let mut g = Gic::new();
        g.dist_write(0, 0x82c, 0x0808_0808); // ids 44..47 -> cpu3
        g.dist_write(0, 0x42c, 0x4040_4040);
        g.dist_write_sized(0, 0x82d, 1, 0x01); // id 45 -> cpu0
        g.dist_write_sized(0, 0x42e, 2, 0x2020); // ids 46, 47
        assert_eq!(g.dist_read(0, 0x82c), 0x0808_0108);
        assert_eq!(g.dist_read(0, 0x42c), 0x2020_4040);
        g.dist_write(0, 0x084, 0xffff_ffff);
        g.dist_write_sized(0, 0x085, 1, 0x00); // group of ids 40..47 only
        assert_eq!(g.dist_read(0, 0x084), 0xffff_00ff);
    }
}

/// SL_SGI_LOG=1: log inter-processor interrupts with who sent them.
pub fn sgi_log_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_SGI_LOG", false))
}
