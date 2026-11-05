//! VMSAv8-64 stage 1 translation (4 KiB granule) and a direct-mapped
//! software TLB.

use super::{ec, Abort, Core};
use crate::bus::Bus;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Access {
    Read,
    Write,
    Exec,
}

// Permission bits cached in TLB entries.
const P_R0: u8 = 1 << 0;
const P_W0: u8 = 1 << 1;
const P_X0: u8 = 1 << 2;
const P_R1: u8 = 1 << 3;
const P_W1: u8 = 1 << 4;
const P_X1: u8 = 1 << 5;

const TLB_SIZE: usize = 2048;

/// SL_TLB_CHECK=1: check every TLB hit against a new table walk.
fn tlb_check() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::log::flag("SL_TLB_CHECK", false))
}

#[derive(Clone, Copy)]
struct Entry {
    /// VA page number | regime << 54 | valid << 63
    tag: u64,
    pa_page: u64,
    perms: u8,
    /// ASID the entry belongs to (user half of EL1&0), or GLOBAL.
    asid: u16,
    /// Physical addresses of the descriptors the walk read (0 = unused).
    descs: [u64; 4],
    /// That TTBR's table address.
    root: u64,
}

/// ASID tag of entries that are the same in every address space.
const GLOBAL: u16 = 0xffff;

pub struct Tlb {
    entries: Vec<Entry>,
    /// Bumped on every flush (the JIT's host TLBs follow it).
    pub gen: u64,
    pub hits: u64,
    pub misses: u64,
    /// Position in the translation-table write log (`PtPages`).
    pub pt_cursor: u64,
    /// Valid entries per ASID (GLOBAL included).
    counts: Vec<u32>,
    /// The TTBR table every valid entry of an ASID was walked from
    /// (MIXED: not all the same).
    roots: Vec<u64>,
}

const MIXED: u64 = u64::MAX;

impl Default for Tlb {
    fn default() -> Self {
        Self::new()
    }
}

impl Tlb {
    pub fn new() -> Tlb {
        Tlb { entries: vec![Entry { tag: 0, pa_page: 0, perms: 0, asid: GLOBAL, descs: [0; 4], root: 0 }; TLB_SIZE], gen: 0, hits: 0, misses: 0, pt_cursor: 0, counts: vec![0; 1 << 16], roots: vec![0; 1 << 16] }
    }

    pub fn flush(&mut self) {
        self.gen += 1;
        for e in self.entries.iter_mut() {
            e.tag = 0;
        }
        self.counts.fill(0);
    }

    /// Drop entry `idx`.
    #[inline]
    fn kill(&mut self, idx: usize) {
        let e = &mut self.entries[idx];
        if e.tag != 0 {
            e.tag = 0;
            self.counts[e.asid as usize] -= 1;
        }
    }

    #[inline]
    fn fill(&mut self, idx: usize, e: Entry) {
        self.kill(idx);
        let a = e.asid as usize;
        if self.counts[a] == 0 {
            self.roots[a] = e.root;
        } else if self.roots[a] != e.root {
            self.roots[a] = MIXED;
        }
        self.counts[a] += 1;
        self.entries[idx] = e;
    }

    pub fn flush_va(&mut self, va: u64) {
        self.gen += 1;
        let page = (va >> 12) & ((1 << 52) - 1);
        self.kill((page as usize) & (TLB_SIZE - 1));
    }

    /// Drop the entry of VA page `page` (VA[55:12]), any ASID. The
    /// generation is not bumped: the JIT drops that page itself.
    pub fn invalidate_page(&mut self, page: u64) {
        self.kill((page as usize) & (TLB_SIZE - 1));
    }

    /// Drop the entries of one ASID, except those walked from table
    /// `keep_root`, and every entry whose walk read a descriptor in the
    /// `written` ranges (sorted; see `Core::tlb_invalidate`). The
    /// generation is not bumped: the JIT drops what it cached for that
    /// ASID itself.
    pub fn invalidate_asid(&mut self, asid: u16, keep_root: Option<u64>, written: &[(u64, u64)]) {
        // Nothing of this ASID to drop (none held, or all walked from the
        // table kept) and no table written: no need to look.
        let a = asid as usize;
        if written.is_empty() && (self.counts[a] == 0 || keep_root.is_some_and(|r| self.roots[a] == r)) {
            return;
        }
        // Quick reject: a bit per 8-byte slot (address bits 8:3) of the
        // written descriptors; all set for long writes.
        let mut bloom = 0u64;
        for &(a, b) in written {
            if b - a > 64 {
                bloom = !0;
                break;
            }
            let mut x = a & !7;
            while x < b {
                bloom |= 1 << ((x >> 3) & 63);
                x += 8;
            }
        }
        let hit = |d: u64| {
            let k = written.partition_point(|r| r.1 <= d);
            k < written.len() && written[k].0 < d + 8
        };
        for i in 0..TLB_SIZE {
            let e = &self.entries[i];
            if e.tag == 0 {
                continue;
            }
            let drop = (e.asid == asid && Some(e.root) != keep_root) || (bloom != 0 && e.descs.iter().any(|&d| d != 0 && bloom & (1 << ((d >> 3) & 63)) != 0 && hit(d)));
            if drop {
                self.kill(i);
            }
        }
        // What is left of this ASID came from the table kept.
        if let Some(r) = keep_root {
            self.roots[a] = r;
        }
    }

    #[inline]
    fn tag(va: u64, regime: u8) -> u64 {
        ((va >> 12) & ((1 << 52) - 1)) | ((regime as u64) << 54) | (1 << 63)
    }
}

/// Fault status codes (DFSC/IFSC) without the level.
#[derive(Clone, Copy, Debug)]
pub enum FaultKind {
    AddressSize,
    Translation,
    AccessFlag,
    Permission,
}

#[derive(Clone, Copy, Debug)]
pub struct Fault {
    pub kind: FaultKind,
    pub level: u8,
}

impl Fault {
    pub fn fsc(&self) -> u32 {
        let base = match self.kind {
            FaultKind::AddressSize => 0b0000_00,
            FaultKind::Translation => 0b0001_00,
            FaultKind::AccessFlag => 0b0010_00,
            FaultKind::Permission => 0b0011_00,
        };
        base | (self.level as u32 & 3)
    }
}

impl Core {
    /// The current EL1&0 ASID (TTBR0_EL1[63:48]; TCR_EL1.A1 = 0).
    #[inline]
    pub fn cur_asid(&self) -> u16 {
        (self.ttbr0[1] >> 48) as u16
    }

    /// Translation regime for the current EL: 1 (EL1&0), 2 or 3.
    #[inline]
    pub fn regime(&self) -> u8 {
        if self.el == 0 {
            1
        } else {
            self.el
        }
    }

    #[inline]
    pub fn mmu_enabled(&self, regime: u8) -> bool {
        self.sctlr[regime as usize] & 1 != 0
    }

    /// Walk the page tables. Returns (pa_page_base, perms, final descriptor).
    fn walk(&self, bus: &mut Bus, va: u64, regime: u8) -> Result<(u64, u8, u64), Fault> {
        self.walk_tables(bus, va, regime, &mut [0; 4], &mut 0)
    }

    /// `walk`, also giving the descriptors read (see `Entry::descs`) and
    /// the TTBR table address; their pages are marked as table pages.
    fn walk_tables(&self, bus: &mut Bus, va: u64, regime: u8, descs: &mut [u64; 4], root: &mut u64) -> Result<(u64, u8, u64), Fault> {
        let r = regime as usize;
        let tcr = self.tcr[r];
        let (ttbr, tsz, tg, epd) = if regime == 1 && (va >> 55) & 1 != 0 {
            (self.ttbr1_el1, (tcr >> 16) & 0x3f, (tcr >> 30) & 3, (tcr >> 23) & 1)
        } else if regime == 1 {
            (self.ttbr0[1], tcr & 0x3f, (tcr >> 14) & 3, (tcr >> 7) & 1)
        } else {
            (self.ttbr0[r], tcr & 0x3f, (tcr >> 14) & 3, 0)
        };
        let fault0 = Fault { kind: FaultKind::Translation, level: 0 };
        if epd != 0 {
            return Err(fault0);
        }
        let tsz = tsz.clamp(16, 39) as u32;
        let ia_bits = 64 - tsz;
        // Range check: upper bits must be all 0 (TTBR0) or all 1 (TTBR1).
        let upper = va >> ia_bits;
        let upper_ok = if regime == 1 && (va >> 55) & 1 != 0 { upper == (u64::MAX >> ia_bits) } else { upper == 0 };
        if !upper_ok {
            return Err(fault0);
        }
        // Granule: TG0 encoding 0=4K,1=64K,2=16K; TG1 encoding 2=4K,1=16K,3=64K.
        let is_4k = if regime == 1 && (va >> 55) & 1 != 0 { tg == 2 || tg == 0 } else { tg == 0 };
        if !is_4k {
            crate::warn!("core{}: only the 4 KiB translation granule is supported (TCR {:#x})", self.id, tcr);
        }
        let start_level = 4 - (ia_bits - 12).div_ceil(9);
        let mut level = start_level;
        // BADDR; ASID (63:48) and CnP (bit 0) are not part of the address.
        let mut table = ttbr & 0x0000_ffff_ffff_fffe;
        *root = table;
        // Hierarchical permissions
        let mut ap_no_el0 = false;
        let mut ap_ro = false;
        let mut xn = false;
        let mut pxn = false;
        loop {
            let shift = 12 + 9 * (3 - level);
            let idx_bits = if level == start_level { ia_bits - shift } else { 9 };
            let idx = (va >> shift) & ((1u64 << idx_bits) - 1);
            descs[(level - start_level) as usize & 3] = table + idx * 8;
            bus.mem.pt_pages.mark(((table + idx * 8) >> 12) as u32);
            let desc = bus.read(table + idx * 8, 8, self.id);
            let fault = |k| Fault { kind: k, level: level as u8 };
            if desc & 1 == 0 {
                return Err(fault(FaultKind::Translation));
            }
            let is_table = desc & 2 != 0 && level < 3;
            if is_table {
                ap_no_el0 |= (desc >> 61) & 1 != 0;
                ap_ro |= (desc >> 62) & 1 != 0;
                xn |= (desc >> 60) & 1 != 0;
                pxn |= (desc >> 59) & 1 != 0;
                table = desc & 0x0000_ffff_ffff_f000;
                level += 1;
                continue;
            }
            if level == 3 && desc & 2 == 0 {
                return Err(fault(FaultKind::Translation)); // reserved encoding
            }
            if level == 0 {
                return Err(fault(FaultKind::Translation)); // no level 0 blocks with 4K
            }
            if desc & (1 << 10) == 0 {
                return Err(fault(FaultKind::AccessFlag));
            }
            let block_mask = (1u64 << shift) - 1;
            let out = desc & 0x0000_ffff_ffff_f000 & !block_mask;
            let pa_page = (out | (va & block_mask)) & !0xfff;
            let ap = (desc >> 6) & 3;
            let uxn = (desc >> 54) & 1 != 0 || xn;
            let pxn_d = (desc >> 53) & 1 != 0 || pxn;
            let mut perms = 0u8;
            if regime == 1 {
                let el0_access = ap & 1 != 0 && !ap_no_el0;
                let ro = ap & 2 != 0 || ap_ro;
                perms |= P_R1;
                if !ro {
                    perms |= P_W1;
                }
                if el0_access {
                    perms |= P_R0;
                    if !ro {
                        perms |= P_W0;
                    }
                    if !uxn {
                        perms |= P_X0;
                    }
                }
                // Memory writable at EL0 is never executable at EL1.
                if !pxn_d && perms & P_W0 == 0 {
                    perms |= P_X1;
                }
            } else {
                let ro = ap & 2 != 0 || ap_ro;
                perms |= P_R1;
                if !ro {
                    perms |= P_W1;
                }
                if !uxn {
                    perms |= P_X1;
                }
            }
            if self.sctlr[regime as usize] & (1 << 19) != 0 && perms & P_W1 != 0 {
                perms &= !P_X1; // WXN
            }
            return Ok((pa_page, perms, desc));
        }
    }

    fn check_perms(&self, perms: u8, acc: Access, el: u8) -> bool {
        let user = el == 0;
        let need = match (acc, user) {
            (Access::Read, true) => P_R0,
            (Access::Write, true) => P_W0,
            (Access::Exec, true) => P_X0,
            (Access::Read, false) => P_R1,
            (Access::Write, false) => P_W1,
            (Access::Exec, false) => P_X1,
        };
        perms & need != 0
    }

    /// Translate without raising exceptions.
    pub fn translate_raw(&mut self, bus: &mut Bus, va: u64, acc: Access, el: u8) -> Result<u64, Fault> {
        let regime = if el == 0 { 1 } else { el };
        if !self.mmu_enabled(regime) {
            return Ok(va & 0x0000_ffff_ffff_ffff);
        }
        let tag = Tlb::tag(va, regime);
        // User-half translations of EL1&0 belong to the current ASID, so a
        // context switch (TTBR0_EL1 write) needs no flush.
        let asid = if regime == 1 && va >> 63 == 0 { self.cur_asid() } else { GLOBAL };
        let idx = ((va >> 12) as usize) & (TLB_SIZE - 1);
        let e = self.tlb.entries[idx];
        let (pa_page, perms) = if e.tag == tag && e.asid == asid {
            self.tlb.hits += 1;
            if tlb_check() {
                // SL_TLB_CHECK=1: an entry must match a new walk.
                let w = self.walk(bus, va, regime);
                if !matches!(w, Ok((p, pm, _)) if p == e.pa_page && pm == e.perms) {
                    crate::warn!("core{}: stale TLB entry for {:#x} (asid {}): {:#x} {:#x}, walk {:?}", self.id, va, asid, e.pa_page, e.perms, w.map(|r| (r.0, r.1)));
                }
            }
            (e.pa_page, e.perms)
        } else {
            self.tlb.misses += 1;
            let (mut descs, mut root) = ([0; 4], 0);
            let (p, perms, _) = self.walk_tables(bus, va, regime, &mut descs, &mut root)?;
            self.tlb.fill(idx, Entry { tag, pa_page: p, perms, asid, descs, root });
            (p, perms)
        };
        if !self.check_perms(perms, acc, el) {
            return Err(Fault { kind: FaultKind::Permission, level: 3 });
        }
        Ok(pa_page | (va & 0xfff))
    }

    /// Translate, raising an abort exception on failure.
    #[inline]
    pub fn translate(&mut self, bus: &mut Bus, va: u64, acc: Access) -> Result<u64, Abort> {
        let el = self.el;
        self.translate_el(bus, va, acc, el)
    }

    pub fn translate_el(&mut self, bus: &mut Bus, va: u64, acc: Access, el: u8) -> Result<u64, Abort> {
        match self.translate_raw(bus, va, acc, el) {
            Ok(pa) => Ok(pa),
            Err(f) => {
                let target = self.default_sync_target();
                let lower = target > self.el;
                let (ecv, iss) = match acc {
                    Access::Exec => (if lower { ec::IABT_LOWER } else { ec::IABT_SAME }, f.fsc()),
                    Access::Read => (if lower { ec::DABT_LOWER } else { ec::DABT_SAME }, f.fsc()),
                    Access::Write => (if lower { ec::DABT_LOWER } else { ec::DABT_SAME }, f.fsc() | (1 << 6)),
                };
                crate::debug!(
                    "core{}: {:?} fault ({:?} level {}) at VA {:#x}, PC {:#x}",
                    self.id,
                    acc,
                    f.kind,
                    f.level,
                    va,
                    self.cur_pc
                );
                let ret = self.cur_pc;
                self.sync_exception(ecv, iss, Some(va), ret);
                Err(Abort)
            }
        }
    }

    #[inline]
    pub fn fetch(&mut self, bus: &mut Bus, va: u64) -> Result<u32, Abort> {
        let pa = self.translate(bus, va, Access::Exec)?;
        Ok(bus.read(pa, 4, self.id) as u32)
    }

    /// Data read of 1/2/4/8 bytes.
    pub fn read_mem(&mut self, bus: &mut Bus, va: u64, size: usize) -> Result<u64, Abort> {
        if (va & 0xfff) as usize + size > 0x1000 {
            let mut v = 0u64;
            for i in 0..size {
                let pa = self.translate(bus, va.wrapping_add(i as u64), Access::Read)?;
                v |= bus.read(pa, 1, self.id) << (8 * i);
            }
            return Ok(v);
        }
        let pa = self.translate(bus, va, Access::Read)?;
        if pa & (size as u64 - 1) != 0 && !bus.is_ram(pa) {
            // Unaligned device access: split into bytes.
            let mut v = 0u64;
            for i in 0..size {
                v |= bus.read(pa + i as u64, 1, self.id) << (8 * i);
            }
            return Ok(v);
        }
        bus.set_cpu_ns(self.id, self.is_ns());
        Ok(bus.read(pa, size, self.id))
    }

    pub fn write_mem(&mut self, bus: &mut Bus, va: u64, size: usize, val: u64) -> Result<(), Abort> {
        if !self.watch.is_empty() && self.watch.iter().any(|&(lo, hi)| va < hi && va + size as u64 > lo) {
            crate::info!(
                "watch: core{} EL{} asid {:#x} pc {:#x} writes {} bytes at {:#x} <- {:#x}",
                self.id,
                self.el,
                self.ttbr0[1] >> 48,
                self.cur_pc,
                size,
                va,
                val
            );
        }
        if (va & 0xfff) as usize + size > 0x1000 {
            // Check all pages first so a fault leaves memory untouched.
            let pa_first = self.translate(bus, va, Access::Write)?;
            let pa_last = self.translate(bus, va.wrapping_add(size as u64 - 1), Access::Write)?;
            let _ = (pa_first, pa_last);
            for i in 0..size {
                let pa = self.translate(bus, va.wrapping_add(i as u64), Access::Write)?;
                bus.write(pa, 1, (val >> (8 * i)) & 0xff, self.id);
            }
            return Ok(());
        }
        let pa = self.translate(bus, va, Access::Write)?;
        bus.set_cpu_ns(self.id, self.is_ns());
        bus.write(pa, size, val, self.id);
        Ok(())
    }

    pub fn read_mem128(&mut self, bus: &mut Bus, va: u64) -> Result<u128, Abort> {
        let lo = self.read_mem(bus, va, 8)?;
        let hi = self.read_mem(bus, va.wrapping_add(8), 8)?;
        Ok(lo as u128 | ((hi as u128) << 64))
    }

    pub fn write_mem128(&mut self, bus: &mut Bus, va: u64, v: u128) -> Result<(), Abort> {
        self.write_mem(bus, va, 8, v as u64)?;
        self.write_mem(bus, va.wrapping_add(8), 8, (v >> 64) as u64)
    }

    /// Execute an AT (address translate) instruction into PAR_EL1.
    pub fn address_translate(&mut self, bus: &mut Bus, va: u64, el: u8, write: bool) {
        let acc = if write { Access::Write } else { Access::Read };
        self.par_el1 = match self.translate_raw(bus, va, acc, el) {
            Ok(pa) => {
                // PAR_EL1 also reports the memory attributes (MAIR byte of
                // the descriptor's AttrIndx) and shareability; the kernel
                // checks them before atomic accesses to user memory.
                let regime = if el == 0 { 1 } else { el };
                let (attr, sh) = match self.mmu_enabled(regime) {
                    true => match self.walk(bus, va, regime) {
                        Ok((_, _, desc)) => {
                            let idx = (desc >> 2) & 7;
                            ((self.mair[regime as usize] >> (8 * idx)) & 0xff, (desc >> 8) & 3)
                        }
                        Err(_) => (0, 0),
                    },
                    false => (0, 0),
                };
                (attr << 56) | (pa & 0x0000_ffff_ffff_f000) | (sh << 7)
            }
            Err(f) => 1 | ((f.fsc() as u64) << 1),
        };
    }
}
