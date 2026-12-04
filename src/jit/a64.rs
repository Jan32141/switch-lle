//! AArch64 to x86-64 block translator for the Cortex-A57 cores.
//!
//! A block is a straight run of guest instructions inside one 4 KiB page,
//! ending at a branch, a system instruction or a length limit. Inside a
//! block:
//! * guest registers and NZCV stay in the `Core` struct (rbx points at it),
//! * integer data processing (add/sub, logical, moves, bitfield extracts,
//!   conditional selects), ADR/ADRP and all branches are native, with exact
//!   flag semantics,
//! * every other instruction calls the interpreter for that one opcode
//!   (loads/stores, system registers, SIMD/FP, exceptions...).
//!
//! The translation depends on the exception level and SPSel (they select
//! the stack pointer), so blocks are keyed by (VA, PA, EL, SPSel). An
//! interpreted instruction that changes the PC, the exception level, SPSel,
//! DAIF or the core's run state ends the block, as does every system
//! instruction, so interrupts and mode changes are seen at block bounds.

use super::x86::{
    cc, Alu, Emitter, Label, Shift, R10, R11, R12, R13, R14, R15, R8, R9, RAX, RBP, RBX, RCX, RDI, RDX, RSI,
};
use crate::bus::Bus;
use crate::cpu::a64::mmu::Access;
use crate::cpu::a64::{decode_bit_masks, Core};
use crate::soc::map::DRAM_BASE;

pub const MAX_BLOCK: usize = 64;

#[repr(C)]
pub struct A64Ctx {
    pub core: *mut Core,
    pub bus: *mut Bus,
    pub htlb: *mut HostTlb,
    /// The JIT epoch: link cells filled under another one are stale.
    pub epoch: u64,
    /// Chained blocks stop once this many instructions have run.
    pub budget: u64,
    /// Set by a linkable exit that could not chain: the cell to fill
    /// with the block at `core.pc`.
    pub last_cell: *mut LinkCell,
    /// The core's jump table for indirect branches (JTABLE_ENTRIES).
    pub jtable: *const JEntry,
    /// Indirect branches that missed the jump table (statistics).
    pub jmisses: u64,
    /// The host address of the base register's value while a group of
    /// loads / stores on it runs (see `Translator::group`), else 0.
    pub memo: u64,
}

/// Indirect branches (BR, BLR, RET) look their target up here: entries
/// are filled by the dispatcher for every block it enters, and hold while
/// the stamp matches (see `LinkCell`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct JEntry {
    pub pc: u64,
    pub stamp: u64,
    /// The block's chain entry.
    pub code: u64,
    _pad: u64,
}

pub const JTABLE_ENTRIES: usize = 1 << 16;

impl JEntry {
    pub fn new(pc: u64, stamp: u64, code: u64) -> JEntry {
        JEntry { pc, stamp, code, _pad: 0 }
    }
}

/// The jump table slot of `pc`.
pub fn jtable_slot(pc: u64) -> usize {
    ((pc >> 2) as usize) & (JTABLE_ENTRIES - 1)
}

/// Where a block's direct exit continues: the target block's chain entry,
/// valid while `epoch` is the JIT's.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct LinkCell {
    pub code: u64,
    pub epoch: u64,
}

/// Link cells for the translated blocks; they never move, and are
/// recycled when the code buffer is.
pub struct LinkCells {
    cells: Box<[LinkCell]>,
    used: usize,
}

impl LinkCells {
    pub fn new(n: usize) -> LinkCells {
        LinkCells { cells: vec![LinkCell::default(); n].into_boxed_slice(), used: 0 }
    }

    fn alloc(&mut self) -> Option<*mut LinkCell> {
        let c = self.cells.get_mut(self.used)?;
        *c = LinkCell::default();
        self.used += 1;
        Some(c)
    }

    pub fn reset(&mut self) {
        self.used = 0;
    }
}

/// Host TLB: guest page -> host address of a RAM page, per access kind.
/// Filled by the slow path, consulted inline by translated loads/stores.
pub const HTLB_ENTRIES: usize = 512;
/// Host TLBs kept per core (one per recent address space).
pub const HTLB_SETS: usize = 8;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct HEntry {
    /// (VA >> 12) | EL << 56 | 1 << 63, or 0.
    pub tag: u64,
    pub host: u64,
    /// The page's physical address (stores check exclusive reservations
    /// against it).
    pub pa: u64,
    _pad: u64,
}

#[repr(C)]
pub struct HostTlb {
    pub r: [HEntry; HTLB_ENTRIES],
    pub w: [HEntry; HTLB_ENTRIES],
    /// `core.tlb.gen` the entries were filled under.
    pub gen: u64,
    /// ASID the entries were filled under (they are not ASID-tagged).
    pub asid: u16,
    /// Watched-page marks (`marks` of the page trackers) the write entries
    /// were filled under: newly watched pages must take the slow path, so
    /// the write entries are dropped when it changes.
    pub wmarks: u64,
}

impl HostTlb {
    pub fn new() -> Box<HostTlb> {
        Box::new(HostTlb { r: [HEntry::default(); HTLB_ENTRIES], w: [HEntry::default(); HTLB_ENTRIES], gen: 0, asid: 0, wmarks: 0 })
    }

    pub fn clear(&mut self) {
        self.r = [HEntry::default(); HTLB_ENTRIES];
        self.w = [HEntry::default(); HTLB_ENTRIES];
    }
}

fn htlb_tag(va: u64, el: u8) -> u64 {
    ((va >> 12) & ((1 << 52) - 1)) | (el as u64) << 56 | 1 << 63
}

/// Slow path of a translated load/store: if the page is plain DRAM (and,
/// for writes, holds no translated code), enter it in the host TLB. Never
/// raises an exception; the interpreter then performs the access.
extern "sysv64" fn h_fill(ctx: *mut A64Ctx, va: u64, write: u32) {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus, t) = unsafe { (&mut *(*ctx).core, &mut *(*ctx).bus, &mut *(*ctx).htlb) };
    // Bit 1: an unprivileged access (LDTR / STTR at EL1), checked and
    // entered as EL0's.
    let el = if write & 2 != 0 { 0 } else { core.el };
    let write = write & 1;
    // SL_HTLB=0: no host TLB (every access takes the full path; debugging).
    static OFF: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *OFF.get_or_init(|| std::env::var("SL_HTLB").is_ok_and(|v| v == "0")) {
        return;
    }
    let acc = if write != 0 { Access::Write } else { Access::Read };
    let res = core.translate_raw(bus, va, acc, el);
    let Ok(pa) = res else {
        fill_stat(0, 0);
        return;
    };
    let page = pa & !0xfff;
    if page < DRAM_BASE || page + 0x1000 > DRAM_BASE + bus.mem.dram.size() {
        fill_stat(1, page);
        return;
    }
    let m = &bus.mem;
    if write != 0 && (m.code_pages_a64.is_marked(pa >> 12) || m.code_pages.is_marked(pa >> 12) || m.gpu_pages.is_marked(pa >> 12)) {
        return;
    }
    let host = bus.mem.dram.host_ptr(page - DRAM_BASE) as u64;
    let e = HEntry { tag: htlb_tag(va, el), host, pa: page, _pad: 0 };
    let idx = ((va >> 12) as usize) & (HTLB_ENTRIES - 1);
    if write != 0 {
        t.w[idx] = e;
    } else {
        t.r[idx] = e;
    }
}

/// SL_JIT_STATS: host TLB fills refused (translation fault, not DRAM by
/// physical page).
static FILL_REFUSED: std::sync::Mutex<Option<std::collections::HashMap<(u8, u64), u64>>> = std::sync::Mutex::new(None);

fn fill_stat(kind: u8, page: u64) {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ON.get_or_init(|| std::env::var_os("SL_JIT_STATS").is_some()) {
        *FILL_REFUSED.lock().unwrap().get_or_insert_with(Default::default).entry((kind, page)).or_default() += 1;
    }
}

/// The most frequent refused host TLB fills (SL_JIT_STATS).
pub fn fill_report() -> String {
    let m = FILL_REFUSED.lock().unwrap();
    let mut v: Vec<_> = m.iter().flat_map(|m| m.iter()).map(|(k, n)| (*k, *n)).collect();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    let total: u64 = v.iter().map(|e| e.1).sum();
    let mut out = format!("     host TLB fills refused: {}", total);
    for ((kind, page), n) in v.iter().take(8) {
        out += &if *kind == 0 { format!("; translation fault {}", n) } else { format!("; PA {:#x} {}", page, n) };
    }
    out + "\n"
}

/// MRS CNTPCT_EL0 (`virt` = 0) / CNTVCT_EL0.
extern "sysv64" fn h_counter(ctx: *mut A64Ctx, virt: u32) -> u64 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus) = unsafe { (&*(*ctx).core, &*(*ctx).bus) };
    let count = bus.clock.cntpct();
    if virt != 0 { count.wrapping_sub(core.cntvoff_el2) } else { count }
}

/// LDXR's reservation: core `ctx.core` now holds `granule`.
extern "sysv64" fn h_reserve(ctx: *mut A64Ctx, granule: u64) {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus) = unsafe { (&*(*ctx).core, &mut *(*ctx).bus) };
    bus.set_exclusive(core.id, granule);
}

/// STXR's reservation bookkeeping after it stored (`stored` = 1) or not:
/// a store clears the other cores' reservations on the granule, as the
/// bus does; the core's own reservation is cleared either way. Returns
/// `stored`.
extern "sysv64" fn h_excl_done(ctx: *mut A64Ctx, granule: u64, stored: u32) -> u32 {
    // SAFETY: as above.
    let (core, bus) = unsafe { (&*(*ctx).core, &mut *(*ctx).bus) };
    if stored != 0 {
        bus.clear_exclusive_others(granule, core.id);
    }
    bus.set_exclusive(core.id, crate::bus::NO_EXCLUSIVE);
    stored
}

/// Generated block: ctx -> guest instructions executed. The block leaves
/// `core.pc` pointing at the next instruction to run.
pub type A64BlockFn = unsafe extern "sysv64" fn(*mut A64Ctx) -> u32;

/// Run one instruction in the interpreter; non-zero ends the block.
extern "sysv64" fn h_interp(ctx: *mut A64Ctx, instr: u32, pc: u64) -> u32 {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let (core, bus) = unsafe { (&mut *(*ctx).core, &mut *(*ctx).bus) };
    if hist_enabled() {
        *HIST.lock().unwrap().get_or_insert_with(Default::default).entry(instr & 0xffe0_fc00).or_default() += 1;
    }
    let marks = |b: &Bus| b.mem.code_pages.marks() + b.mem.code_pages_a64.marks() + b.mem.gpu_pages.marks();
    let before = marks(bus);
    let r = core.jit_exec(bus, instr, pc) as u32;
    // The instruction may have newly watched pages (an MMIO write that
    // kicks the GPU marks the textures and constant buffers it read):
    // drop this core's host TLB so the chained blocks that follow take
    // the slow path for them. The dispatcher flushes the other cores'.
    if marks(bus) != before {
        // SAFETY: as above.
        unsafe {
            let t = &mut *(*ctx).htlb;
            t.w = [HEntry::default(); HTLB_ENTRIES];
            t.wmarks = marks(bus);
        }
    }
    r
}

/// SL_JIT_HIST=1: interpreted instructions by their top 11 bits.
static HIST: std::sync::Mutex<Option<std::collections::HashMap<u32, u64>>> = std::sync::Mutex::new(None);

fn hist_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_JIT_HIST").is_ok_and(|v| v == "1"))
}

/// The most frequently interpreted instruction classes (SL_JIT_HIST=1).
pub fn hist_report() -> String {
    let h = HIST.lock().unwrap();
    let Some(h) = h.as_ref() else { return String::new() };
    let total: u64 = h.values().sum();
    let mut v: Vec<_> = h.iter().collect();
    v.sort_by(|a, b| b.1.cmp(a.1));
    let mut s = format!("A64 JIT interpreter fallbacks ({} total), opcode with register fields cleared:\n", total);
    for (k, n) in v.iter().take(50) {
        s += &format!("  {:08x}  {:6.2}%\n", k, **n as f64 * 100.0 / total.max(1) as f64);
    }
    s
}

/// SHA1/SHA256 (FP access checked by the caller): 3-register forms when
/// `three` is non-zero.
extern "sysv64" fn h_sha(ctx: *mut A64Ctx, instr: u32, three: u32) {
    // SAFETY: the dispatcher passes valid, exclusively owned pointers.
    let core = unsafe { &mut *(*ctx).core };
    core.jit_sha(instr, three != 0);
}

const OFF_CTX_HTLB: i32 = std::mem::offset_of!(A64Ctx, htlb) as i32;
const OFF_CTX_EPOCH: i32 = std::mem::offset_of!(A64Ctx, epoch) as i32;
const OFF_CTX_BUDGET: i32 = std::mem::offset_of!(A64Ctx, budget) as i32;
const OFF_CTX_LAST: i32 = std::mem::offset_of!(A64Ctx, last_cell) as i32;
const OFF_CTX_BUS: i32 = std::mem::offset_of!(A64Ctx, bus) as i32;
const OFF_CTX_JTABLE: i32 = std::mem::offset_of!(A64Ctx, jtable) as i32;
const OFF_CTX_JMISSES: i32 = std::mem::offset_of!(A64Ctx, jmisses) as i32;
const OFF_CTX_MEMO: i32 = std::mem::offset_of!(A64Ctx, memo) as i32;
/// Host registers that hold guest registers inside a block (callee-saved,
/// so they survive helper calls; written back before them). R15 counts
/// the chain's instructions.
const CACHE_REGS: [u8; 2] = [RBP, R13];
const OFF_HTLB_W: i32 = std::mem::offset_of!(HostTlb, w) as i32;
const OFF_EXCL_FREE: i32 = std::mem::offset_of!(Bus, exclusive_all_free) as i32;
const OFF_EXCL: i32 = std::mem::offset_of!(Bus, exclusive) as i32;
const OFF_X: i32 = std::mem::offset_of!(Core, x) as i32;
const OFF_SP: i32 = std::mem::offset_of!(Core, sp_el) as i32;
const OFF_PC: i32 = std::mem::offset_of!(Core, pc) as i32;
const OFF_VREG: i32 = std::mem::offset_of!(Core, vreg) as i32;
const OFF_TPIDR0: i32 = std::mem::offset_of!(Core, tpidr) as i32;
const OFF_SCTLR: i32 = std::mem::offset_of!(Core, sctlr) as i32;
const OFF_CORE_ID: i32 = std::mem::offset_of!(Core, id) as i32;
const OFF_EVENT: i32 = std::mem::offset_of!(Core, event_register) as i32;
const OFF_DAIF: i32 = std::mem::offset_of!(Core, daif) as i32;
const OFF_TPIDRRO: i32 = std::mem::offset_of!(Core, tpidrro_el0) as i32;
const OFF_CPACR: i32 = std::mem::offset_of!(Core, cpacr_el1) as i32;
const OFF_CPTR2: i32 = std::mem::offset_of!(Core, cptr_el2) as i32;
const OFF_CPTR3: i32 = std::mem::offset_of!(Core, cptr_el3) as i32;
/// xmm register numbers.
const XMM0: u8 = 0;
const XMM1: u8 = 1;
const XMM2: u8 = 2;
const OFF_N: i32 = std::mem::offset_of!(Core, n) as i32;
const OFF_Z: i32 = std::mem::offset_of!(Core, z) as i32;
const OFF_C: i32 = std::mem::offset_of!(Core, c) as i32;
const OFF_V: i32 = std::mem::offset_of!(Core, v) as i32;

fn bits(i: u32, hi: u32, lo: u32) -> u32 {
    (i >> lo) & ((1u32 << (hi - lo + 1)) - 1)
}

fn bit(i: u32, n: u32) -> bool {
    (i >> n) & 1 != 0
}

fn sext(v: u64, width: u32) -> u64 {
    let s = 64 - width;
    (((v << s) as i64) >> s) as u64
}

fn ones(n: u32) -> u64 {
    if n >= 64 {
        u64::MAX
    } else {
        (1u64 << n) - 1
    }
}

/// A memory access's slow path, placed after the block's code so the hot
/// path stays compact: `fill` jumps fill the host TLB first (rsi = VA),
/// `plain` ones go straight to the interpreter; then back to `back`.
struct Cold {
    fill: Vec<Label>,
    plain: Vec<Label>,
    flag: u32,
    i: u32,
    pc: u64,
    idx: u32,
    back: usize,
}

pub struct Compiled {
    pub code: Vec<u8>,
    /// Guest instructions covered.
    pub len: u32,
}

struct Translator<'a> {
    e: Emitter,
    /// An FP access check was made earlier in the block (see `fp_guard`).
    fp_ok: bool,
    /// Slow paths emitted after the block's code (see `slow_path`).
    cold: Vec<Cold>,
    /// The exception level the current load / store accesses memory as
    /// (LDTR / STTR at EL1: 0), when not the block's.
    acc_el: Option<u8>,
    /// The instruction after the one being translated, if in the block.
    next_op: Option<u32>,
    /// The current translation covered `next_op` too.
    skip_next: bool,
    cells: &'a mut LinkCells,
    /// First guest pc of the block (direct exits within its page chain).
    #[allow(dead_code)]
    start: u64,
    /// Exits: (jump to patch, instruction count to return).
    exits: Vec<(Label, u32)>,
    /// Offset of the current stack pointer (sp_el[EL or 0]).
    sp_off: i32,
    el: u8,
    /// Guest registers (0..=30) kept in host registers: (guest, host).
    cached: Vec<(u32, u8)>,
    /// The x86 flags hold NZCV of this kind for the next instruction (set
    /// by a flag-setting instruction whose last flag-changing x86
    /// instruction produced them), and for the current one.
    flags_next: Option<FlagOp>,
    flags_now: Option<FlagOp>,
    /// Cached guest registers written so far in the block (bit g): only
    /// these need writing back; the others still match the core.
    dirty: u32,
    /// The block's instruction words (as far as it may reach).
    words: Vec<u32>,
    /// A group of loads / stores on one base register being translated:
    /// its first access checked the whole range and left the host address
    /// in `A64Ctx::memo`.
    group: Option<Group>,
}

/// Consecutive loads / stores with immediate offsets from the same base
/// register (which none of them changes before the last): one host TLB
/// check covers them all when their bytes lie in one page.
#[derive(Clone, Copy)]
struct Group {
    rn: u32,
    /// Index of the next member and of the last.
    next: u32,
    last: u32,
}

/// The parts of an integer load / store the translator needs.
#[derive(Clone, Copy)]
struct LdSt {
    rt: u32,
    rt2: u32,
    rn: u32,
    /// Bytes per register.
    size: u32,
    pair: bool,
    load: bool,
    /// Sign extension of loads (0, 32 or 64 bits).
    sx: u8,
    off: Off,
    /// 0 none, 1 post-index, 2 pre-index.
    wbmode: u32,
    /// LDTR / STTR (unprivileged when run at EL1).
    unpriv: bool,
}

#[derive(Clone, Copy)]
enum Off {
    Imm(i64),
    Reg(u32, u32, u32),
}

/// Decode the integer loads / stores `ldst` translates.
fn decode_ldst(i: u32) -> Option<LdSt> {
    if bit(i, 26) {
        return None;
    }
    let rt = bits(i, 4, 0);
    let rn = bits(i, 9, 5);
    let mut unpriv = false;
    let (size, pair, load, sx, wbmode, rt2);
    let off;
    if i & 0x3a00_0000 == 0x2800_0000 {
        let opc = bits(i, 31, 30);
        size = match opc {
            0 => 4u32,
            2 => 8,
            _ => return None,
        };
        pair = true;
        load = bit(i, 22);
        sx = 0;
        rt2 = bits(i, 14, 10);
        off = Off::Imm(sext(bits(i, 21, 15) as u64, 7) as i64 * size as i64);
        wbmode = match bits(i, 24, 23) {
            1 => 1,
            3 => 2,
            _ => 0,
        };
        if load && rt == rt2 {
            return None;
        }
        if wbmode != 0 && rn != 31 && (rn == rt || rn == rt2) {
            return None;
        }
    } else {
        let sz = bits(i, 31, 30);
        let opc = bits(i, 23, 22);
        size = 1 << sz;
        pair = false;
        rt2 = 0;
        (load, sx) = match opc {
            0 => (false, 0),
            1 => (true, 0),
            2 if sz < 3 => (true, 64),
            3 if sz < 2 => (true, 32),
            _ => return None,
        };
        if i & 0x3b00_0000 == 0x3900_0000 {
            off = Off::Imm((bits(i, 21, 10) as i64) << sz);
            wbmode = 0;
        } else if i & 0x3b20_0000 == 0x3800_0000 {
            off = Off::Imm(sext(bits(i, 20, 12) as u64, 9) as i64);
            wbmode = match bits(i, 11, 10) {
                0 => 0,
                1 => 1,
                3 => 2,
                // LDTR / STTR
                _ => {
                    unpriv = true;
                    0
                }
            };
        } else if i & 0x3b20_0c00 == 0x3820_0800 {
            let option = bits(i, 15, 13);
            if !matches!(option, 2 | 3 | 6 | 7) {
                return None;
            }
            off = Off::Reg(bits(i, 20, 16), option, if bit(i, 12) { sz } else { 0 });
            wbmode = 0;
        } else {
            return None;
        }
        if wbmode != 0 && rn == rt && rn != 31 {
            return None;
        }
    }
    Some(LdSt { rt, rt2, rn, size, pair, load, sx: sx as u8, off, wbmode, unpriv })
}

impl LdSt {
    /// A plain access at base + immediate (a group member), as (offset,
    /// bytes).
    fn plain_imm(&self) -> Option<(i64, i64)> {
        match self.off {
            Off::Imm(v) if self.wbmode == 0 && !self.unpriv => Some((v, (if self.pair { 2 } else { 1 }) * self.size as i64)),
            _ => None,
        }
    }

    /// Whether it changes register `r` (31: never, loads write XZR).
    fn writes(&self, r: u32) -> bool {
        r != 31 && self.load && (self.rt == r || (self.pair && self.rt2 == r))
    }
}

#[derive(PartialEq, Eq)]
enum Flow {
    Continue,
    End,
}

impl Translator<'_> {
    fn prologue(&mut self) {
        let e = &mut self.e;
        for r in [RBX, RBP, R12, R13, R14, R15] {
            e.push(r);
        }
        e.sub_rsp(8);
        e.mov_rr64(R12, RDI);
        e.code.extend_from_slice(&[0x48, 0x8b, 0x1f]); // mov rbx, [rdi]
        e.load64(R14, RDI, OFF_CTX_HTLB);
        // r15d counts the instructions run by this chain of blocks.
        e.alu_rr(Alu::Xor, R15, R15);
    }

    /// At block entry (after the prologue or a chained jump): rbp holds
    /// the host-TLB tag bits of this block's EL, unless rbp caches a guest
    /// register.
    fn load_tag(&mut self) {
        if self.cached.is_empty() {
            self.e.mov_ri64(RBP, (self.el as u64) << 56 | 1 << 63);
        }
    }

    fn cache_off(&self, g: u32) -> i32 {
        OFF_X + 8 * g as i32
    }

    /// Load the cached guest registers (block entry, after helper calls).
    fn reload(&mut self) {
        for i in 0..self.cached.len() {
            let (g, h) = self.cached[i];
            let off = self.cache_off(g);
            self.e.load64(h, RBX, off);
        }
    }

    /// Write the cached guest registers the block changed back to the core.
    fn writeback(&mut self) {
        for i in 0..self.cached.len() {
            let (g, h) = self.cached[i];
            if self.dirty & (1 << g) == 0 {
                continue;
            }
            let off = self.cache_off(g);
            self.e.store64(RBX, off, h);
        }
    }

    /// The core field behind a system register that is read and written
    /// without side effects, if this block's EL may access it.
    fn plain_sysreg(&self, key: u32, read: bool) -> Option<i32> {
        use crate::cpu::a64::sysregs::*;
        let f = |base: usize, k: usize| Some((base + 8 * k) as i32);
        let el = self.el;
        // SP_EL0 from EL1+ only while SP_ELx is selected (else UNDEFINED).
        let spx = self.sp_off != OFF_SP;
        match key {
            SPSR_EL1 if el >= 1 => f(std::mem::offset_of!(Core, spsr), 1),
            ELR_EL1 if el >= 1 => f(std::mem::offset_of!(Core, elr), 1),
            ESR_EL1 if el >= 1 => f(std::mem::offset_of!(Core, esr), 1),
            FAR_EL1 if el >= 1 => f(std::mem::offset_of!(Core, far), 1),
            TPIDR_EL1 if el >= 1 => f(std::mem::offset_of!(Core, tpidr), 1),
            SP_EL0 if el >= 1 && spx => f(std::mem::offset_of!(Core, sp_el), 0),
            TPIDRRO_EL0 if el >= 1 || read => Some(std::mem::offset_of!(Core, tpidrro_el0) as i32),
            SPSR_EL2 if el >= 2 => f(std::mem::offset_of!(Core, spsr), 2),
            ELR_EL2 if el >= 2 => f(std::mem::offset_of!(Core, elr), 2),
            SP_EL1 if el >= 2 => f(std::mem::offset_of!(Core, sp_el), 1),
            SPSR_EL3 if el >= 3 => f(std::mem::offset_of!(Core, spsr), 3),
            ELR_EL3 if el >= 3 => f(std::mem::offset_of!(Core, elr), 3),
            SP_EL2 if el >= 3 => f(std::mem::offset_of!(Core, sp_el), 2),
            ESR_EL3 if el >= 3 => f(std::mem::offset_of!(Core, esr), 3),
            _ => None,
        }
    }

    fn host_of(&self, g: u32) -> Option<u8> {
        self.cached.iter().find(|c| c.0 == g).map(|c| c.1)
    }

    fn epilogue(&mut self) {
        let e = &mut self.e;
        e.add_rsp(8);
        for r in [R15, R14, R13, R12, RBP, RBX] {
            e.pop(r);
        }
        e.ret();
    }

    /// Return `n` executed instructions (core.pc already set).
    fn exit(&mut self, n: u32) {
        let l = self.e.jmp_fwd();
        self.exits.push((l, n));
    }

    fn set_pc_imm(&mut self, pc: u64) {
        self.e.mov_ri64(RAX, pc);
        self.e.store64(RBX, OFF_PC, RAX);
    }

    /// Continue at `target` after `n` instructions: jump straight into
    /// the target block when linked under the current stamp (see the
    /// dispatcher's `stamp`), else return to the dispatcher.
    fn exit_to(&mut self, target: u64, n: u32) {
        self.set_pc_imm(target);
        // Any target: the cell's stamp says whether its block still holds.
        let cell = self.cells.alloc();
        let Some(cell) = cell else {
            self.exit(n);
            return;
        };
        self.writeback();
        let e = &mut self.e;
        e.alu_ri(Alu::Add, R15, n);
        e.mov_ri64(RAX, cell as u64);
        e.load64(RCX, RAX, 8);
        e.cmp_rm64(RCX, R12, OFF_CTX_EPOCH);
        let stale = e.jcc_fwd(cc::NE);
        e.cmp_rm64(R15, R12, OFF_CTX_BUDGET);
        let spent = e.jcc_fwd(cc::AE);
        e.load64(RAX, RAX, 0);
        e.jmp_reg(RAX);
        e.bind(stale);
        e.bind(spent);
        e.store64(R12, OFF_CTX_LAST, RAX);
        self.exit(0);
    }

    /// Load Xn (31 = SP if `sp`, else XZR).
    fn ld(&mut self, dst: u8, n: u32, sp: bool) {
        if n == 31 {
            if sp {
                self.e.load64(dst, RBX, self.sp_off);
            } else {
                self.e.alu_rr(Alu::Xor, dst, dst);
            }
        } else if let Some(h) = self.host_of(n) {
            self.e.mov_rr64(dst, h);
        } else {
            self.e.load64(dst, RBX, OFF_X + 8 * n as i32);
        }
    }

    /// Store Xn/Wn (31 = SP if `sp`, else discarded). A 32-bit result is
    /// zero-extended first.
    fn st(&mut self, n: u32, src: u8, sp: bool, w64: bool) {
        if n == 31 && !sp {
            return;
        }
        if !w64 {
            self.e.mov_rr(src, src);
        }
        if n == 31 {
            self.e.store64(RBX, self.sp_off, src);
        } else if let Some(h) = self.host_of(n) {
            self.e.mov_rr64(h, src);
            self.dirty |= 1 << n;
        } else {
            self.e.store64(RBX, OFF_X + 8 * n as i32, src);
        }
    }

    /// NZCV from the x86 flags of the last add/sub (C inverted for sub).
    fn arith_flags(&mut self, sub: bool) {
        let e = &mut self.e;
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.setcc(if sub { cc::AE } else { cc::B }, R10);
        e.setcc(cc::O, R11);
        e.store8(RBX, OFF_N, R8);
        e.store8(RBX, OFF_Z, R9);
        e.store8(RBX, OFF_C, R10);
        e.store8(RBX, OFF_V, R11);
        self.flags_next = Some(if sub { FlagOp::Sub } else { FlagOp::Add });
    }

    /// NZCV for a logical result in `r`: N, Z from it, C = V = 0.
    fn logic_flags(&mut self, r: u8, w64: bool) {
        let e = &mut self.e;
        if w64 {
            e.test_rr64(r, r);
        } else {
            e.test_rr(r, r);
        }
        e.setcc(cc::S, R8);
        e.setcc(cc::E, R9);
        e.store8(RBX, OFF_N, R8);
        e.store8(RBX, OFF_Z, R9);
        // mov, not xor: the x86 flags stay as the test left them (see
        // `flags_next`).
        e.mov_ri(R10, 0);
        e.store8(RBX, OFF_C, R10);
        e.store8(RBX, OFF_V, R10);
        self.flags_next = Some(FlagOp::Logic);
    }

    /// eax = ConditionHolds(cond) (0/1); clobbers rcx.
    fn cond(&mut self, cond: u32) {
        // Right after a flag-setting instruction: read the x86 flags.
        if let Some(c) = self.flags_now.and_then(|op| fused_cc(op, cond)) {
            self.e.mov_ri(RAX, 0); // mov: keeps the flags
            self.e.setcc(c, RAX);
            return;
        }
        let e = &mut self.e;
        match cond >> 1 {
            0 => e.load8(RAX, RBX, OFF_Z),
            1 => e.load8(RAX, RBX, OFF_C),
            2 => e.load8(RAX, RBX, OFF_N),
            3 => e.load8(RAX, RBX, OFF_V),
            4 => {
                e.load8(RAX, RBX, OFF_C);
                e.load8(RCX, RBX, OFF_Z);
                e.alu_ri(Alu::Xor, RCX, 1);
                e.alu_rr(Alu::And, RAX, RCX);
            }
            5 | 6 => {
                e.load8(RAX, RBX, OFF_N);
                e.load8(RCX, RBX, OFF_V);
                e.alu_rr(Alu::Xor, RAX, RCX);
                e.alu_ri(Alu::Xor, RAX, 1);
                if cond >> 1 == 6 {
                    e.load8(RCX, RBX, OFF_Z);
                    e.alu_ri(Alu::Xor, RCX, 1);
                    e.alu_rr(Alu::And, RAX, RCX);
                }
            }
            _ => e.mov_ri(RAX, 1),
        }
        if cond & 1 != 0 && cond != 0xf {
            e.alu_ri(Alu::Xor, RAX, 1);
        }
    }

    /// Interpret one instruction; `ends` forces the block to end after it.
    fn interp(&mut self, op: u32, pc: u64, idx: u32, ends: bool) -> Flow {
        self.writeback();
        let e = &mut self.e;
        e.mov_rr64(RDI, R12);
        e.mov_ri(RSI, op);
        e.mov_ri64(RDX, pc);
        e.call_abs(h_interp as *const () as u64);
        self.reload();
        if ends {
            self.exit(idx + 1);
            return Flow::End;
        }
        self.e.test_rr(RAX, RAX);
        let cont = self.e.jcc_fwd(cc::E);
        self.exit(idx + 1);
        self.e.bind(cont);
        Flow::Continue
    }

    /// Branch to `target` when the x86 condition `c` holds, else fall
    /// through to pc + 4; ends the block.
    fn cond_branch(&mut self, c: u8, target: u64, pc: u64, idx: u32) -> Flow {
        let taken = self.e.jcc_fwd(c);
        self.exit_to(pc.wrapping_add(4), idx + 1);
        self.e.bind(taken);
        self.exit_to(target, idx + 1);
        Flow::End
    }

    fn insn(&mut self, i: u32, pc: u64, idx: u32) -> Flow {
        self.flags_now = self.flags_next.take();
        // A group only holds for its consecutive members.
        if self.group.is_some_and(|g| g.next != idx) {
            self.group = None;
        }
        match self.native(i, pc, idx) {
            Some(f) => f,
            None => {
                // System instructions (MSR/MRS, barriers, TLBI, hints...)
                // and exception generation end the block.
                // MRS only reads (the interpreter still ends the block itself
                // when it raises an exception).
                let mrs = i & 0xfff0_0000 == 0xd530_0000;
                let ends = (i & 0xffc0_0000 == 0xd500_0000 && !mrs) || i & 0xff00_0000 == 0xd400_0000;
                self.interp(i, pc, idx, ends)
            }
        }
    }

    /// Inline host-TLB lookup for an access of `span` bytes at the VA in
    /// rsi. Falls through with the host address in rax; jumps to the
    /// returned labels when the slow path must be taken. Clobbers rcx, rdx.
    fn fast_access(&mut self, span: u32, write: bool) -> Vec<Label> {
        self.fast_access_with(span, write, true)
    }

    /// `fast_access` for a group's whole range: with any exclusive
    /// reservation armed, a store group takes the slow path (its range
    /// may cover several granules).
    fn fast_access_group(&mut self, span: u32, write: bool) -> Vec<Label> {
        let mut slow = Vec::new();
        if write {
            let e = &mut self.e;
            e.load64(R9, R12, OFF_CTX_BUS);
            e.load_sized(RAX, R9, OFF_EXCL_FREE, 1, 0);
            e.test_rr(RAX, RAX);
            slow.push(e.jcc_fwd(cc::E));
        }
        slow.extend(self.fast_access_with(span, write, false));
        slow
    }

    /// `fast_access`; `check_resv` = false skips the exclusive reservation
    /// check of stores (STXR does its own).
    fn fast_access_with(&mut self, span: u32, write: bool, check_resv: bool) -> Vec<Label> {
        let tag_in_rbp = self.acc_el.is_none() && self.cached.is_empty();
        let e = &mut self.e;
        let mut slow = Vec::new();
        // Entry: rcx = htlb + ((va >> 12) % entries) * 32, straight from va.
        e.mov_rr(RDX, RSI);
        e.shift_ri(Shift::Shr, RDX, 7);
        e.alu_ri(Alu::And, RDX, ((HTLB_ENTRIES - 1) << 5) as u32);
        e.lea_rr64(RCX, R14, RDX);
        // Tag: va >> 12 (it fits the 52 bits) | EL | valid.
        e.mov_rr64(RAX, RSI);
        e.shift_ri64(Shift::Shr, RAX, 12);
        if tag_in_rbp {
            e.alu_rr64(Alu::Or, RAX, RBP);
        } else {
            e.mov_ri64(RDX, (self.acc_el.unwrap_or(self.el) as u64) << 56 | 1 << 63);
            e.alu_rr64(Alu::Or, RAX, RDX);
        }
        let table = if write { OFF_HTLB_W } else { 0 };
        e.cmp_rm64(RAX, RCX, table);
        slow.push(e.jcc_fwd(cc::NE));
        e.mov_rr(RDX, RSI);
        e.alu_ri(Alu::And, RDX, 0xfff);
        // A single byte never crosses into the next page.
        if span > 1 {
            e.alu_ri(Alu::Cmp, RDX, 0x1000 - span);
            slow.push(e.jcc_fwd(cc::A));
        }
        if write && check_resv {
            // A store to a granule some core has reserved (exclusive
            // monitor) must clear the reservation: leave those to the bus.
            // Nothing armed (Bus::exclusive_all_free) is the common case;
            // otherwise compare the store's granule with each slot.
            e.load64(R9, R12, OFF_CTX_BUS);
            e.load_sized(RAX, R9, OFF_EXCL_FREE, 1, 0);
            e.test_rr(RAX, RAX);
            let free = e.jcc_fwd(cc::NE);
            e.load64(R8, RCX, table + 16);
            e.alu_rr64(Alu::Add, R8, RDX);
            e.alu_ri64(Alu::And, R8, !63);
            for k in 0..6 {
                e.cmp_rm64(R8, R9, OFF_EXCL + 8 * k);
                slow.push(e.jcc_fwd(cc::E));
            }
            e.bind(free);
        }
        e.load64(RAX, RCX, table + 8);
        e.alu_rr64(Alu::Add, RAX, RDX);
        slow
    }

    /// Integer loads/stores (single and pair) with a host-TLB fast path;
    /// the slow path fills the host TLB and interprets the instruction.
    /// SIMD&FP loads/stores with an immediate offset: LDP/STP (S, D, Q),
    /// LDR/STR (unsigned offset), LDUR/STUR and pre/post-indexed forms.
    fn ldst_simd(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        if i & 0xbfbf_0000 == 0x0c00_0000 || i & 0xbfa0_0000 == 0x0c80_0000 {
            return self.ld1_multiple(i, pc, idx);
        }
        let (rt, rn) = (bits(i, 4, 0), bits(i, 9, 5));
        let (size, pair, load, imm, wbmode, rt2): (u32, bool, bool, i64, u32, u32);
        if i & 0x3e00_0000 == 0x2c00_0000 {
            let opc = bits(i, 31, 30);
            if opc == 3 {
                return None;
            }
            size = 4 << opc;
            pair = true;
            load = bit(i, 22);
            rt2 = bits(i, 14, 10);
            imm = sext(bits(i, 21, 15) as u64, 7) as i64 * size as i64;
            wbmode = match bits(i, 24, 23) {
                1 => 1,
                3 => 2,
                _ => 0,
            };
            if load && rt == rt2 {
                return None;
            }
        } else {
            let sz = bits(i, 31, 30);
            let opc = bits(i, 23, 22);
            size = if opc >= 2 {
                if sz != 0 {
                    return None;
                }
                16
            } else {
                1 << sz
            };
            pair = false;
            rt2 = 0;
            load = opc & 1 != 0;
            if i & 0x3f00_0000 == 0x3d00_0000 {
                imm = (bits(i, 21, 10) as i64) * size as i64;
                wbmode = 0;
            } else if i & 0x3f20_0000 == 0x3c00_0000 {
                imm = sext(bits(i, 20, 12) as u64, 9) as i64;
                wbmode = match bits(i, 11, 10) {
                    0 => 0,
                    1 => 1,
                    3 => 2,
                    _ => return None,
                };
            } else {
                return None;
            }
        }
        let vr = |r: u32| OFF_VREG + 16 * r as i32;
        let guard = self.fp_guard();
        self.ld(RSI, rn, true);
        if wbmode != 1 && imm != 0 {
            self.e.alu_ri64(Alu::Add, RSI, imm as i32);
        }
        let span = if pair { 2 * size } else { size };
        let slow = self.fast_access(span, !load);
        let regs: &[(u32, i32)] = if pair { &[(rt, 0), (rt2, size as i32)] } else { &[(rt, 0)] };
        for &(r, o) in regs {
            let e = &mut self.e;
            match (load, size) {
                (true, 16) => {
                    e.movdqu_load(XMM0, RAX, o);
                    e.movdqu_store(RBX, vr(r), XMM0);
                }
                (true, _) => {
                    // Scalar loads clear the rest of the register.
                    e.load_sized(RCX, RAX, o, size as u8, 0);
                    e.store64(RBX, vr(r), RCX);
                    e.alu_rr(Alu::Xor, RCX, RCX);
                    e.store64(RBX, vr(r) + 8, RCX);
                }
                (false, 16) => {
                    e.movdqu_load(XMM0, RBX, vr(r));
                    e.movdqu_store(RAX, o, XMM0);
                }
                (false, _) => {
                    e.load_sized(RCX, RBX, vr(r), size as u8, 0);
                    e.store_sized(RAX, o, RCX, size as u8);
                }
            }
        }
        if wbmode != 0 {
            if wbmode == 1 {
                self.e.alu_ri64(Alu::Add, RSI, imm as i32);
            }
            self.st(rn, RSI, true, true);
        }
        // (The FP guard, when taken, skips the host TLB fill.)
        self.slow_path(slow, vec![guard], !load as u32, i, pc, idx);
        Some(Flow::Continue)
    }

    /// LD1 / ST1 (multiple structures) with one to four registers, no
    /// offset or post-indexed: consecutive registers to or from contiguous
    /// memory (the element size does not matter for these).
    fn ld1_multiple(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        let nregs = match bits(i, 15, 12) {
            0b0111 => 1,
            0b1010 => 2,
            0b0110 => 3,
            0b0010 => 4,
            _ => return None,
        };
        let (q, load, post) = (bit(i, 30), bit(i, 22), bit(i, 23));
        let (rt, rn, rm) = (bits(i, 4, 0), bits(i, 9, 5), bits(i, 20, 16));
        let rbytes: u32 = if q { 16 } else { 8 };
        let span = nregs * rbytes;
        let vr = |r: u32| OFF_VREG + 16 * r as i32;
        let guard = self.fp_guard();
        self.ld(RSI, rn, true);
        let slow = self.fast_access(span, !load);
        for k in 0..nregs {
            let r = (rt + k) % 32;
            let o = (k * rbytes) as i32;
            let e = &mut self.e;
            match (load, q) {
                (true, true) => {
                    e.movdqu_load(XMM0, RAX, o);
                    e.movdqu_store(RBX, vr(r), XMM0);
                }
                (true, false) => {
                    e.movq_load(XMM0, RAX, o); // upper half cleared
                    e.movdqu_store(RBX, vr(r), XMM0);
                }
                (false, true) => {
                    e.movdqu_load(XMM0, RBX, vr(r));
                    e.movdqu_store(RAX, o, XMM0);
                }
                (false, false) => {
                    e.load64(RCX, RBX, vr(r));
                    e.store64(RAX, o, RCX);
                }
            }
        }
        if post {
            if rm == 31 {
                self.e.alu_ri64(Alu::Add, RSI, span as i32);
            } else {
                self.ld(RCX, rm, false);
                self.e.alu_rr64(Alu::Add, RSI, RCX);
            }
            self.st(rn, RSI, true, true);
        }
        self.slow_path(slow, vec![guard], !load as u32, i, pc, idx);
        Some(Flow::Continue)
    }

    /// rsi = Xn (SP allowed); slow-path labels for a misaligned address.
    fn excl_address(&mut self, i: u32, size: u32) -> Vec<Label> {
        self.ld(RSI, bits(i, 9, 5), true);
        self.e.test_ri(RSI, size - 1);
        vec![self.e.jcc_fwd(cc::NE)]
    }

    /// r8 = the physical granule (64 bytes) of the access just looked up
    /// (rcx = host TLB entry in `table`, rdx = offset in the page).
    fn excl_granule(&mut self, table: i32) {
        let e = &mut self.e;
        e.load64(R8, RCX, table + 16);
        e.alu_rr64(Alu::Add, R8, RDX);
        e.alu_ri64(Alu::And, R8, !63);
    }

    /// The slow path shared by the exclusives: fill the host TLB, then
    /// interpret the instruction.
    fn excl_slow(&mut self, slow: Vec<Label>, write: bool, i: u32, pc: u64, idx: u32) {
        self.slow_path(slow, Vec::new(), write as u32, i, pc, idx);
    }

    fn load_exclusive(&mut self, i: u32, pc: u64, idx: u32) -> Flow {
        let size = 1u32 << bits(i, 31, 30);
        let mut slow = self.excl_address(i, size);
        slow.extend(self.fast_access(size, false));
        self.excl_granule(0);
        self.e.load_sized(RCX, RAX, 0, size as u8, 0);
        self.st(bits(i, 4, 0), RCX, false, true);
        // Arm this core's reservation.
        self.writeback();
        let e = &mut self.e;
        e.mov_rr64(RDI, R12);
        e.mov_rr64(RSI, R8);
        e.call_abs(h_reserve as *const () as u64);
        self.reload();
        self.excl_slow(slow, false, i, pc, idx);
        Flow::Continue
    }

    fn store_exclusive(&mut self, i: u32, pc: u64, idx: u32) -> Flow {
        let size = 1u32 << bits(i, 31, 30);
        let mut slow = self.excl_address(i, size);
        slow.extend(self.fast_access_with(size, true, false));
        self.excl_granule(OFF_HTLB_W);
        // Does this core still hold the granule? (Bus::exclusive[core.id])
        let e = &mut self.e;
        e.load64(R9, R12, OFF_CTX_BUS);
        e.load64(R10, RBX, OFF_CORE_ID);
        e.shift_ri64(Shift::Shl, R10, 3);
        e.alu_rr64(Alu::Add, R9, R10);
        e.cmp_rm64(R8, R9, OFF_EXCL);
        let lost = e.jcc_fwd(cc::NE);
        // Held: store, then clear the reservations on the granule.
        self.ld(RCX, bits(i, 4, 0), false);
        let e = &mut self.e;
        e.store_sized(RAX, 0, RCX, size as u8);
        e.mov_ri(RDX, 1);
        let after = e.jmp_fwd();
        e.bind(lost);
        e.mov_ri(RDX, 0);
        e.bind(after);
        self.writeback();
        let e = &mut self.e;
        e.mov_rr64(RDI, R12);
        e.mov_rr64(RSI, R8);
        e.call_abs(h_excl_done as *const () as u64);
        // Status: 0 stored, 1 not.
        e.alu_ri(Alu::Xor, RAX, 1);
        self.reload();
        self.st(bits(i, 20, 16), RAX, false, true);
        self.excl_slow(slow, true, i, pc, idx);
        Flow::Continue
    }

    fn dc_zva(&mut self, i: u32, pc: u64, idx: u32) -> Flow {
        self.ld(RSI, bits(i, 4, 0), false);
        self.e.alu_ri64(Alu::And, RSI, !63);
        let mut slow = Vec::new();
        if self.el == 0 {
            self.e.load64(RCX, RBX, OFF_SCTLR + 8);
            self.e.test_ri(RCX, 1 << 14);
            slow.push(self.e.jcc_fwd(cc::E));
        }
        slow.extend(self.fast_access(64, true));
        let e = &mut self.e;
        e.sse_rr(0x66, 0xef, XMM0, XMM0); // pxor xmm0, xmm0
        for o in [0, 16, 32, 48] {
            e.movdqu_store(RAX, o, XMM0);
        }
        self.slow_path(slow, Vec::new(), 1, i, pc, idx);
        Flow::Continue
    }

    fn ldst(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        if bit(i, 26) {
            return if simd_enabled() { self.ldst_simd(i, pc, idx) } else { None };
        }
        let d = decode_ldst(i)?;
        let LdSt { rt, rt2, rn, size, pair, load, sx, off, wbmode, .. } = d;
        // LDTR / STTR: as EL0 from EL1.
        let unpriv = d.unpriv && self.el == 1;
        // A member of a group whose first access left the host address in
        // ctx.memo: no host TLB lookup of its own (unless the first one
        // took its slow path: then memo is 0 and this one does its own).
        let mut grouped = None;
        if let Some(g) = self.group {
            if g.next == idx && g.rn == rn && d.plain_imm().is_some() {
                self.group = (idx < g.last).then_some(Group { next: idx + 1, ..g });
                let (v, _) = d.plain_imm().unwrap();
                let e = &mut self.e;
                e.load64(RAX, R12, OFF_CTX_MEMO);
                e.test_rr64(RAX, RAX);
                let own = e.jcc_fwd(cc::E);
                self.access_at(&d, v as i32);
                grouped = Some((own, self.e.jmp_fwd()));
                self.e.bind(own);
            } else {
                self.group = None;
            }
        } else if let Some((lo, hi, last)) = self.group_ahead(&d, idx) {
            // The first member: check the whole range, then do its own
            // access from the address found.
            let (v, _) = d.plain_imm().unwrap();
            let store = !self.words[idx as usize..=last as usize].iter().all(|&w| decode_ldst(w).is_some_and(|m| m.load));
            let e = &mut self.e;
            e.mov_ri(RAX, 0);
            e.store64(R12, OFF_CTX_MEMO, RAX);
            self.ld(RSI, rn, true);
            if lo != 0 {
                self.e.alu_ri64(Alu::Add, RSI, lo as i32);
            }
            let slow = self.fast_access_group((hi - lo) as u32, store);
            let e = &mut self.e;
            e.mov_rr64(RDX, RAX);
            if lo != 0 {
                e.alu_ri64(Alu::Sub, RDX, lo as i32);
            }
            e.store64(R12, OFF_CTX_MEMO, RDX);
            self.access_at(&d, (v - lo) as i32);
            self.group = Some(Group { rn, next: idx + 1, last });
            // The slow path: fill the host TLB and run this one in the
            // interpreter (memo stays 0: the others do their own).
            self.slow_path(slow, Vec::new(), !load as u32, i, pc, idx);
            return Some(Flow::Continue);
        }
        // rsi = base (+ offset unless post-indexed)
        self.ld(RSI, rn, true);
        match off {
            Off::Imm(v) => {
                if wbmode != 1 && v != 0 {
                    self.e.alu_ri64(Alu::Add, RSI, v as i32);
                }
            }
            Off::Reg(rm, option, shift) => {
                self.ld(RCX, rm, false);
                match option {
                    2 => self.e.mov_rr(RCX, RCX),
                    6 => self.e.movsxd_rr(RCX, RCX),
                    _ => {}
                }
                if shift != 0 {
                    self.e.shift_ri64(Shift::Shl, RCX, shift as u8);
                }
                self.e.alu_rr64(Alu::Add, RSI, RCX);
            }
        }
        let span = if pair { 2 * size } else { size };
        self.acc_el = unpriv.then_some(0);
        let slow = self.fast_access(span, !load);
        self.acc_el = None;
        let sz = size as u8;
        if load {
            self.e.load_sized(RCX, RAX, 0, sz, sx);
            if pair {
                self.e.load_sized(RDX, RAX, size as i32, sz, 0);
            }
            self.st(rt, RCX, false, true);
            if pair {
                self.st(rt2, RDX, false, true);
            }
        } else {
            self.ld(RCX, rt, false);
            self.e.store_sized(RAX, 0, RCX, sz);
            if pair {
                self.ld(RCX, rt2, false);
                self.e.store_sized(RAX, size as i32, RCX, sz);
            }
        }
        if wbmode != 0 {
            if let (1, Off::Imm(v)) = (wbmode, &off) {
                self.e.alu_ri64(Alu::Add, RSI, *v as i32);
            }
            self.st(rn, RSI, true, true);
        }
        self.slow_path(slow, Vec::new(), !load as u32 | (unpriv as u32) << 1, i, pc, idx);
        if let Some((_, done)) = grouped {
            self.e.bind(done);
        }
        Some(Flow::Continue)
    }

    /// A group of loads / stores starting with `d` (at `idx`): its byte
    /// range relative to the base register and its last member, when it
    /// has at least two.
    fn group_ahead(&self, d: &LdSt, idx: u32) -> Option<(i64, i64, u32)> {
        let (v, n) = d.plain_imm()?;
        if d.writes(d.rn) {
            return None;
        }
        let (mut lo, mut hi, mut last) = (v, v + n, idx);
        for (k, &w) in self.words.iter().enumerate().skip(idx as usize + 1) {
            let Some(m) = decode_ldst(w).filter(|m| m.rn == d.rn) else { break };
            let Some((v, n)) = m.plain_imm() else { break };
            let (l, h) = (lo.min(v), hi.max(v + n));
            // Bytes that may well share a page.
            if h - l > 0x400 {
                break;
            }
            (lo, hi, last) = (l, h, k as u32);
            if m.writes(d.rn) {
                break;
            }
        }
        (last > idx).then_some((lo, hi, last))
    }

    /// The load / store `d` at host address rax + `disp`.
    fn access_at(&mut self, d: &LdSt, disp: i32) {
        let sz = d.size as u8;
        if d.load {
            self.e.load_sized(RCX, RAX, disp, sz, d.sx);
            if d.pair {
                self.e.load_sized(RDX, RAX, disp + d.size as i32, sz, 0);
            }
            self.st(d.rt, RCX, false, true);
            if d.pair {
                self.st(d.rt2, RDX, false, true);
            }
        } else {
            self.ld(RCX, d.rt, false);
            self.e.store_sized(RAX, disp, RCX, sz);
            if d.pair {
                self.ld(RCX, d.rt2, false);
                self.e.store_sized(RAX, disp + d.size as i32, RCX, sz);
            }
        }
    }

    /// Jump to the returned label unless FP/SIMD is enabled for this EL
    /// without traps (then the interpreter raises the trap).
    fn fp_guard(&mut self) -> Label {
        // CPACR / CPTR and the exception level only change through
        // instructions that end the block (MSR, exceptions, ERET), so one
        // check per block is enough: a later FP instruction runs only if
        // an earlier one did not trap.
        if self.fp_ok {
            return Label::NONE;
        }
        self.fp_ok = true;
        let e = &mut self.e;
        e.load64(RAX, RBX, OFF_CPACR);
        e.shift_ri64(Shift::Shr, RAX, 20);
        e.alu_ri(Alu::And, RAX, 3);
        e.alu_ri(Alu::Cmp, RAX, 3);
        let off = e.jcc_fwd(cc::NE);
        e.load64(RAX, RBX, OFF_CPTR3);
        e.load64(RCX, RBX, OFF_CPTR2);
        e.alu_rr64(Alu::Or, RAX, RCX);
        e.bt_ri64(RAX, 10);
        let trap = e.jcc_fwd(cc::B);
        // Both lead to the same slow path.
        let skip = e.jmp_fwd();
        e.bind(off);
        e.bind(trap);
        let slow = e.jmp_fwd();
        e.bind(skip);
        slow
    }

    /// The slow path of a load / store: the `fill` jumps call `h_fill`
    /// (`flag`: write | unprivileged << 1) and then, like `plain` ones, the
    /// interpreter runs the instruction. Out of line (after the block) when
    /// no guest registers are cached in host registers (then nothing it
    /// does depends on where it is placed).
    fn slow_path(&mut self, fill: Vec<Label>, plain: Vec<Label>, flag: u32, i: u32, pc: u64, idx: u32) {
        if self.cached.is_empty() {
            let back = self.e.pos();
            self.cold.push(Cold { fill, plain, flag, i, pc, idx, back });
            return;
        }
        let done = self.e.jmp_fwd();
        self.emit_slow(fill, plain, flag, i, pc, idx);
        self.e.bind(done);
    }

    fn emit_slow(&mut self, fill: Vec<Label>, plain: Vec<Label>, flag: u32, i: u32, pc: u64, idx: u32) {
        if !fill.is_empty() {
            for l in fill {
                self.e.bind(l);
            }
            let e = &mut self.e;
            e.mov_rr64(RDI, R12);
            // rsi = VA already
            e.mov_ri(RDX, flag);
            e.call_abs(h_fill as *const () as u64);
        }
        for l in plain {
            self.e.bind(l);
        }
        self.interp(i, pc, idx, false);
    }

    /// The end of a natively translated FP / SIMD instruction: the
    /// interpreter runs it instead when `slow` (from `fp_guard`) is taken.
    fn fp_tail(&mut self, slow: Label, i: u32, pc: u64, idx: u32) {
        if slow.is_none() {
            return;
        }
        let done = self.e.jmp_fwd();
        self.e.bind(slow);
        self.interp(i, pc, idx, false);
        self.e.bind(done);
    }

    /// SHA256H / SHA256H2 / SHA256SU1 (`three`, opcode 4/5/6) and
    /// SHA256SU0 on SHA-NI. ARM keeps the state as ABCD / EFGH (element 0
    /// = a / e); sha256rnds2 wants ABEF / CDGH (dword 3 = a / c).
    fn sha256_native(&mut self, three: bool, opc: u32, rd: u32, rn: u32, rm: u32) {
        let v = |r: u32| OFF_VREG + 16 * r as i32;
        let e = &mut self.e;
        if !three {
            // SHA256SU0: W0..3 + sigma0(W1..4)
            e.movdqu_load(1, RBX, v(rd));
            e.movdqu_load(2, RBX, v(rn));
            e.sha_rr(0xcc, 1, 2);
            e.movdqu_store(RBX, v(rd), 1);
            return;
        }
        if opc == 6 {
            // SHA256SU1: d + W9..12 (n1, n2, n3, m0), then sigma1 of m.
            e.movdqu_load(1, RBX, v(rd));
            e.movdqu_load(2, RBX, v(rn));
            e.movdqu_load(3, RBX, v(rm));
            e.sse_rr(0x66, 0x6f, 4, 3);
            e.palignr(4, 2, 4);
            e.pop_rr(0xfe, 1, 4);
            e.sha_rr(0xcd, 1, 3);
            e.movdqu_store(RBX, v(rd), 1);
            return;
        }
        // H: X = Vd (ABCD), Y = Vn (EFGH); H2: X = Vn, Y = Vd.
        let (x, y) = if opc == 4 { (rd, rn) } else { (rn, rd) };
        e.movdqu_load(1, RBX, v(x));
        e.movdqu_load(2, RBX, v(y));
        e.pshufd(1, 1, 0x1b); // [d, c, b, a]
        e.pshufd(2, 2, 0x1b); // [h, g, f, e]
        e.sse_rr(0x66, 0x6f, 3, 2);
        e.sse_rr(0x66, 0x6d, 3, 1); // punpckhqdq: ABEF = [f, e, b, a]
        e.sse_rr(0x66, 0x6f, 4, 2);
        e.sse_rr(0x66, 0x6c, 4, 1); // punpcklqdq: CDGH = [h, g, d, c]
        e.movdqu_load(XMM0, RBX, v(rm));
        e.sha_rr(0xcb, 4, 3);
        e.pshufd(XMM0, XMM0, 0x0e);
        e.sha_rr(0xcb, 3, 4);
        e.pshufd(3, 3, 0x1b); // [a, b, e, f]
        e.pshufd(4, 4, 0x1b); // [c, d, g, h]
        e.sse_rr(0x66, 0x6f, 1, 3);
        e.sse_rr(0x66, if opc == 4 { 0x6c } else { 0x6d }, 1, 4);
        e.movdqu_store(RBX, v(rd), 1);
    }

    /// Native SIMD: vector logic, add/sub and AES. None: interpreter.
    fn simd(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        let q = bit(i, 30);
        let (rd, rn, rm) = (bits(i, 4, 0), bits(i, 9, 5), bits(i, 20, 16));
        let v = |r: u32| OFF_VREG + 16 * r as i32;
        enum Op {
            Logic(bool, u32),
            AddSub(bool, u32),
            Aes(u32),
            Sha(bool),
            Ins,
            Umov,
            Rev32,
            /// CMGT / CMGE / CMHI / CMHS / CMEQ / CMTST (registers)
            Cmp(u32, u32),
            /// CMGT / CMGE / CMEQ / CMLE / CMLT against zero
            CmpZero(u32, u32),
            /// DUP from a general register (false) or an element (true)
            Dup(bool),
            /// BSL / BIT / BIF
            Bsl(u32),
        }
        // SQRSHRN / SQRSHRN2 Vd.2S/4S, Vn.2D, #shift: each 64-bit element
        // shifted right with rounding, narrowed to 32 bits. Only when
        // neither element saturates (else the interpreter, which also sets
        // FPSR.QC).
        if i & 0xbfe0_fc00 == 0x0f20_9c00 {
            let sh = (64 - bits(i, 22, 16)) as u8; // 1..=32
            let slow = self.fp_guard();
            let e = &mut self.e;
            let mut sat = Vec::new();
            for lane in 0..2 {
                e.load64(RAX, RBX, v(rn) + 8 * lane);
                // (x >> (sh - 1) + 1) >> 1 without overflowing.
                if sh > 1 {
                    e.shift_ri64(Shift::Sar, RAX, sh - 1);
                }
                e.mov_rr(RCX, RAX);
                e.alu_ri(Alu::And, RCX, 1);
                e.shift_ri64(Shift::Sar, RAX, 1);
                e.alu_rr64(Alu::Add, RAX, RCX);
                e.movsxd_rr(RCX, RAX);
                e.alu_rr64(Alu::Cmp, RCX, RAX);
                sat.push(e.jcc_fwd(cc::NE));
                if lane == 0 {
                    e.mov_rr(RDX, RAX);
                }
            }
            e.shift_ri64(Shift::Shl, RAX, 32);
            e.alu_rr64(Alu::Or, RAX, RDX);
            if q {
                e.store64(RBX, v(rd) + 8, RAX);
            } else {
                e.store64(RBX, v(rd), RAX);
                e.alu_rr(Alu::Xor, RCX, RCX);
                e.store64(RBX, v(rd) + 8, RCX);
            }
            let done = e.jmp_fwd();
            e.bind(slow);
            for l in sat {
                e.bind(l);
            }
            self.interp(i, pc, idx, false);
            self.e.bind(done);
            return Some(Flow::Continue);
        }
        // SHRN / SHRN2: each element shifted right, the low half kept
        // (pshufb gathers it), into the lower (SHRN) or upper half (SHRN2,
        // the lower kept) of Vd.
        if i & 0xbf80_fc00 == 0x0f00_8400 && bits(i, 22, 19) != 0 && bits(i, 22, 22) == 0 && host_ssse3() {
            let immh = bits(i, 22, 19);
            let esize = 8u32 << (31 - immh.leading_zeros()); // narrow element bits
            let shift = (2 * esize - bits(i, 22, 16)) as u8;
            static GATHER: [[u8; 16]; 3] = [
                [0, 2, 4, 6, 8, 10, 12, 14, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80],
                [0, 1, 4, 5, 8, 9, 12, 13, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80],
                [0, 1, 2, 3, 8, 9, 10, 11, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80],
            ];
            let k = (esize / 16) as usize; // 8 -> 0, 16 -> 1, 32 -> 2
            let slow = self.fp_guard();
            let e = &mut self.e;
            e.movdqu_load(XMM0, RBX, v(rn));
            e.psrl_ri([0x71, 0x72, 0x73][k], XMM0, shift);
            e.mov_ri64(RAX, GATHER[k].as_ptr() as u64);
            e.movdqu_load(XMM1, RAX, 0);
            e.sse38_rr(0x00, XMM0, XMM1); // pshufb
            if q {
                e.movq_store(RBX, v(rd) + 8, XMM0);
            } else {
                e.movdqu_store(RBX, v(rd), XMM0);
            }
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // FABS / FNEG (scalar, S or D): the sign bit cleared or flipped,
        // the rest of Vd cleared.
        if matches!(i & 0xff3f_fc00, 0x1e20_c000 | 0x1e21_4000) && bits(i, 23, 22) <= 1 {
            let dbl = bit(i, 22);
            let slow = self.fp_guard();
            let e = &mut self.e;
            e.load_sized(RAX, RBX, v(rn), if dbl { 8 } else { 4 }, 0);
            let sign: u64 = if dbl { 1 << 63 } else { 1 << 31 };
            if bit(i, 16) {
                e.mov_ri64(RCX, sign);
                e.alu_rr64(Alu::Xor, RAX, RCX);
            } else {
                e.mov_ri64(RCX, !sign & if dbl { u64::MAX } else { 0xffff_ffff });
                e.alu_rr64(Alu::And, RAX, RCX);
            }
            e.store64(RBX, v(rd), RAX);
            e.alu_rr(Alu::Xor, RCX, RCX);
            e.store64(RBX, v(rd) + 8, RCX);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // SMULL / UMULL (2) by element, 32-bit elements: Vd.2D = Vn.2S
        // (upper half for the 2 form) * Vm.S[index] (pmuldq / pmuludq on
        // the dwords at positions 0 and 2).
        if i & 0x9fc0_f400 == 0x0f80_a000 && (bit(i, 29) || host_sse41()) {
            let (u, index) = (bit(i, 29), (bits(i, 11, 11) << 1) | bits(i, 21, 21));
            let slow = self.fp_guard();
            let e = &mut self.e;
            e.movdqu_load(XMM0, RBX, v(rn));
            e.pshufd(XMM0, XMM0, if q { 0xfa } else { 0x50 }); // [a, _, b, _]
            e.movdqu_load(XMM1, RBX, v(rm));
            e.pshufd(XMM1, XMM1, (index * 0x55) as u8); // broadcast Vm.S[index]
            if u {
                e.pop_rr(0xf4, XMM0, XMM1); // pmuludq
            } else {
                e.sse38_rr(0x28, XMM0, XMM1); // pmuldq
            }
            e.movdqu_store(RBX, v(rd), XMM0);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // FMOV Wd, Sn / Sd, Wn / Xd, Dn / Dd, Xn: a move (writing Vd clears
        // the rest of it).
        if matches!(i & 0xffff_fc00, 0x1e26_0000 | 0x1e27_0000 | 0x9e66_0000 | 0x9e67_0000) {
            let (to_v, sf) = (bit(i, 16), bit(i, 31));
            let slow = self.fp_guard();
            if to_v {
                self.ld(RAX, rn, false);
                if !sf {
                    self.e.mov_rr(RAX, RAX);
                }
                self.e.store64(RBX, v(rd), RAX);
                self.e.alu_rr(Alu::Xor, RCX, RCX);
                self.e.store64(RBX, v(rd) + 8, RCX);
            } else {
                self.e.load_sized(RAX, RBX, v(rn), if sf { 8 } else { 4 }, 0);
                self.st(rd, RAX, false, sf);
            }
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // MOVI / MVNI / FMOV (vector, immediate): a constant.
        if let Some(val) = crate::cpu::a64::movi_value(i) {
            let slow = self.fp_guard();
            let e = &mut self.e;
            e.mov_ri64(RAX, val as u64);
            e.store64(RBX, v(rd), RAX);
            e.mov_ri64(RAX, (val >> 64) as u64);
            e.store64(RBX, v(rd) + 8, RAX);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // Scalar FMUL / FDIV / FADD / FSUB and FMOV (register), single and
        // double: the interpreter computes these with the host's own
        // operations, so SSE gives identical results. A scalar write
        // zeroes the rest of the register (the zero-extending loads do).
        let ftype = bits(i, 23, 22);
        let fp2 = i & 0xff20_cc00 == 0x1e20_0800 && ftype <= 1; // opcode 0..3
        let fmov = i & 0xff3f_fc00 == 0x1e20_4000 && ftype <= 1;
        if fp2 || fmov {
            let slow = self.fp_guard();
            let e = &mut self.e;
            let load = |e: &mut Emitter, x: u8, r: u32| if ftype == 0 { e.movd_load(x, RBX, v(r)) } else { e.movq_load(x, RBX, v(r)) };
            load(e, XMM0, rn);
            let mut nan = None;
            if fp2 {
                load(e, XMM1, rm);
                let op = [0x59, 0x5e, 0x58, 0x5c][bits(i, 13, 12) as usize]; // mul, div, add, sub
                e.sse_rr(if ftype == 0 { 0xf3 } else { 0xf2 }, op, XMM0, XMM1);
                // A NaN result: which NaN comes out is the interpreter's
                // call (operand order, default NaN): take its path.
                if ftype == 0 {
                    e.sse_rr(0xf3, 0x5a, 2, XMM0); // cvtss2sd xmm2, xmm0
                    e.pop_rr(0x2e, 2, 2);
                } else {
                    e.pop_rr(0x2e, XMM0, XMM0);
                }
                nan = Some(e.jcc_fwd(cc::P));
            }
            e.movdqu_store(RBX, v(rd), XMM0);
            let done = self.e.jmp_fwd();
            if let Some(l) = nan {
                self.e.bind(l);
            }
            self.e.bind(slow);
            self.interp(i, pc, idx, false);
            self.e.bind(done);
            return Some(Flow::Continue);
        }
        // FMADD / FMSUB / FNMADD / FNMSUB, single and double, with the
        // host's fused multiply-add: rounded once, like the interpreter's
        // mul_add. A NaN result goes to the interpreter (which NaN).
        if i & 0xff00_0000 == 0x1f00_0000 && ftype <= 1 && host_fma() {
            let ra = bits(i, 14, 10);
            // (o1, o0): FMADD a + n*m, FMSUB a - n*m, FNMADD -a - n*m,
            // FNMSUB n*m - a.
            let op = [0xb9, 0xbd, 0xbf, 0xbb][((bit(i, 21) as usize) << 1) | bit(i, 15) as usize];
            let slow = self.fp_guard();
            let e = &mut self.e;
            let load = |e: &mut Emitter, x: u8, r: u32| if ftype == 0 { e.movd_load(x, RBX, v(r)) } else { e.movq_load(x, RBX, v(r)) };
            load(e, XMM0, ra);
            load(e, XMM1, rn);
            load(e, XMM2, rm);
            e.vfma231(op, ftype == 1, XMM0, XMM1, XMM2);
            if ftype == 0 {
                e.sse_rr(0xf3, 0x5a, XMM1, XMM0); // cvtss2sd xmm1, xmm0
                e.pop_rr(0x2e, XMM1, XMM1);
            } else {
                e.pop_rr(0x2e, XMM0, XMM0);
            }
            let nan = e.jcc_fwd(cc::P);
            e.movdqu_store(RBX, v(rd), XMM0);
            let done = self.e.jmp_fwd();
            self.e.bind(nan);
            self.e.bind(slow);
            self.interp(i, pc, idx, false);
            self.e.bind(done);
            return Some(Flow::Continue);
        }
        // FCSEL, single and double: the selected register's low bits, the
        // rest of Vd cleared.
        if i & 0xff20_0c00 == 0x1e20_0c00 && ftype <= 1 {
            let size = if ftype == 0 { 4 } else { 8 };
            // The condition before the FP check (which changes the x86 flags).
            self.cond(bits(i, 15, 12));
            self.e.mov_rr(RDX, RAX);
            let slow = self.fp_guard();
            let e = &mut self.e;
            e.load_sized(RSI, RBX, v(rn), size, 0);
            e.load_sized(RDI, RBX, v(rm), size, 0);
            e.test_rr(RDX, RDX);
            e.cmov64(cc::E, RSI, RDI);
            e.store64(RBX, v(rd), RSI);
            e.mov_ri(RSI, 0);
            e.store64(RBX, v(rd) + 8, RSI);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // [SU]ADDL / [SU]SUBL / [SU]ADDW / [SU]SUBW (and the "2" forms, on
        // the upper halves): elements widened with pmovzx / pmovsx, then
        // added or subtracted at double width.
        if i & 0x9f20_cc00 == 0x0e20_0000 && bits(i, 23, 22) < 3 && host_sse41() {
            let size = bits(i, 23, 22) as usize;
            let (wide, sub) = (bit(i, 12), bit(i, 13));
            let ext = if bit(i, 29) { [0x30, 0x33, 0x35] } else { [0x20, 0x23, 0x25] }[size];
            let slow = self.fp_guard();
            let e = &mut self.e;
            let widen = |e: &mut Emitter, x: u8, r: u32| {
                e.movdqu_load(x, RBX, v(r));
                if q {
                    e.pshufd(x, x, 0xee); // upper half down
                }
                e.sse38_rr(ext, x, x);
            };
            if wide {
                e.movdqu_load(XMM0, RBX, v(rn));
            } else {
                widen(e, XMM0, rn);
            }
            widen(e, XMM1, rm);
            let op = if sub { [0xf9, 0xfa, 0xfb] } else { [0xfd, 0xfe, 0xd4] }[size]; // psub / padd w d q
            e.pop_rr(op, XMM0, XMM1);
            e.movdqu_store(RBX, v(rd), XMM0);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        // FCMP / FCMPE (with a register or #0.0), single and double: ucomisd
        // (singles widened exactly first), NZCV as the interpreter sets
        // them: equal 0110, less 1000, greater 0010, unordered 0011.
        if i & 0xff20_fc07 == 0x1e20_2000 && ftype <= 1 {
            let slow = self.fp_guard();
            let e = &mut self.e;
            if ftype == 0 {
                e.movd_load(XMM0, RBX, v(rn));
                e.sse_rr(0xf3, 0x5a, XMM0, XMM0); // cvtss2sd
            } else {
                e.movq_load(XMM0, RBX, v(rn));
            }
            if bit(i, 3) {
                e.pop_rr(0xef, XMM1, XMM1); // pxor: 0.0
            } else if ftype == 0 {
                e.movd_load(XMM1, RBX, v(rm));
                e.sse_rr(0xf3, 0x5a, XMM1, XMM1);
            } else {
                e.movq_load(XMM1, RBX, v(rm));
            }
            e.pop_rr(0x2e, XMM0, XMM1); // ucomisd xmm0, xmm1
            e.setcc(cc::B, R8); // less or unordered
            e.setcc(cc::E, R9); // equal or unordered
            e.setcc(cc::AE, R10); // greater or equal
            e.setcc(cc::P, R11); // unordered
            e.setcc(cc::NP, RCX);
            e.alu_rr(Alu::And, R8, RCX); // N: less
            e.alu_rr(Alu::And, R9, RCX); // Z: equal
            e.alu_rr(Alu::Or, R10, R11); // C: not less
            e.store8(RBX, OFF_N, R8);
            e.store8(RBX, OFF_Z, R9);
            e.store8(RBX, OFF_C, R10);
            e.store8(RBX, OFF_V, R11);
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        let op = if i & 0x9f20_fc00 == 0x0e20_1c00 && !(bit(i, 29) && bits(i, 23, 22) != 0) {
            Op::Logic(bit(i, 29), bits(i, 23, 22))
        } else if i & 0x9f20_fc00 == 0x0e20_8400 && (q || bits(i, 23, 22) != 3) {
            Op::AddSub(bit(i, 29), bits(i, 23, 22))
        } else if i & 0xffff_cc00 == 0x4e28_4800 && host_aes() {
            Op::Aes(bits(i, 13, 12))
        } else if i & 0xffe0_fc00 == 0x4e00_1c00 && bits(i, 20, 16) & 0xf != 0 {
            Op::Ins
        } else if i & 0xbfe0_fc00 == 0x0e00_3c00 && bits(i, 20, 16) & 0xf != 0 && (bits(i, 20, 16).trailing_zeros() == 3) == q {
            Op::Umov
        } else if i & 0xbffffc00 == 0x2e20_0800 && host_ssse3() {
            Op::Rev32
        } else if let Some(k) = cmp_kind(i).filter(|_| bits(i, 23, 22) < 3 || (q && host_sse42())) {
            Op::Cmp(k, bits(i, 23, 22))
        } else if let Some(k) = cmpz_kind(i).filter(|_| bits(i, 23, 22) < 3 || (q && host_sse42())) {
            Op::CmpZero(k, bits(i, 23, 22))
        } else if i & 0xbfe0_fc00 == 0x0e00_0c00 && bits(i, 19, 16) != 0 && (bits(i, 20, 16) & 0xf == 8) <= q {
            Op::Dup(false)
        } else if i & 0xbfe0_fc00 == 0x0e00_0400 && bits(i, 19, 16) != 0 && (bits(i, 20, 16) & 0xf == 8) <= q {
            Op::Dup(true)
        } else if i & 0xbf20_fc00 == 0x2e20_1c00 && bits(i, 23, 22) != 0 {
            Op::Bsl(bits(i, 23, 22))
        } else if i & 0xff20_8c00 == 0x5e00_0000 && bits(i, 14, 12) != 7 {
            Op::Sha(true)
        } else if i & 0xff3e_0c00 == 0x5e28_0800 && bits(i, 16, 12) <= 2 {
            Op::Sha(false)
        } else {
            return None;
        };
        // AESE / AESD Vd followed by AESMC / AESIMC Vd, Vd.
        let fused = match op {
            Op::Aes(k @ (0 | 1)) => self.next_op == Some(0x4e28_6800 | (k << 12) | (rd << 5) | rd),
            _ => false,
        };
        let slow = self.fp_guard();
        if matches!(op, Op::Ins | Op::Umov) {
            // Element <-> general register: imm5's lowest set bit is the size.
            let imm5 = bits(i, 20, 16);
            let sz = imm5.trailing_zeros();
            let off = (imm5 >> (sz + 1)) as i32 * (1 << sz);
            if let Op::Ins = op {
                self.ld(RAX, rn, false);
                self.e.store_sized(RBX, v(rd) + off, RAX, 1 << sz);
            } else {
                self.e.load_sized(RAX, RBX, v(rn) + off, (1 << sz) as u8, 0);
                self.st(rd, RAX, false, true);
            }
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        if let Op::Sha(three) = op {
            let opc = if three { bits(i, 14, 12) } else { bits(i, 16, 12) };
            if host_sha() && ((three && (4..=6).contains(&opc)) || (!three && opc == 2)) {
                self.sha256_native(three, opc, rd, rn, rm);
                self.fp_tail(slow, i, pc, idx);
                return Some(Flow::Continue);
            }
            // Registers live in the core: write back / reload around the call.
            self.writeback();
            let e = &mut self.e;
            e.mov_rr64(RDI, R12);
            e.mov_ri(RSI, i);
            e.mov_ri(RDX, three as u32);
            e.call_abs(h_sha as *const () as u64);
            self.reload();
            self.fp_tail(slow, i, pc, idx);
            return Some(Flow::Continue);
        }
        let e = &mut self.e;
        match op {
            Op::Logic(u, opc) => {
                e.movdqu_load(XMM0, RBX, v(rn));
                e.movdqu_load(XMM1, RBX, v(rm));
                match (u, opc) {
                    (false, 0) => e.pop_rr(0xdb, XMM0, XMM1), // AND
                    (false, 1) => {
                        // BIC: n & !m
                        e.pop_rr(0xdf, XMM1, XMM0);
                        e.sse_rr(0x66, 0x6f, XMM0, XMM1); // movdqa xmm0, xmm1
                    }
                    (false, 2) => e.pop_rr(0xeb, XMM0, XMM1), // ORR (MOV)
                    (false, _) => {
                        // ORN: n | !m
                        e.sse_rr(0x66, 0x76, 2, 2); // pcmpeqd xmm2, xmm2 = all ones
                        e.pop_rr(0xef, XMM1, 2);
                        e.pop_rr(0xeb, XMM0, XMM1);
                    }
                    _ => e.pop_rr(0xef, XMM0, XMM1), // EOR
                }
            }
            Op::AddSub(sub, size) => {
                e.movdqu_load(XMM0, RBX, v(rn));
                e.movdqu_load(XMM1, RBX, v(rm));
                let opc = if sub { [0xf8, 0xf9, 0xfa, 0xfb] } else { [0xfc, 0xfd, 0xfe, 0xd4] }[size as usize];
                e.pop_rr(opc, XMM0, XMM1);
            }
            Op::Sha(_) | Op::Ins | Op::Umov => unreachable!(),
            Op::Cmp(kind, size) => {
                e.movdqu_load(XMM0, RBX, v(rn));
                e.movdqu_load(XMM1, RBX, v(rm));
                let eq = [0x74, 0x75, 0x76, 0][size as usize];
                let gt = [0x64, 0x65, 0x66, 0][size as usize];
                // pcmpeq / pcmpgt of the size (64-bit: SSE4.1 / 4.2)
                let peq = |e: &mut Emitter, d: u8, s: u8| if size == 3 { e.sse38_rr(0x29, d, s) } else { e.pop_rr(eq, d, s) };
                let pgt = |e: &mut Emitter, d: u8, s: u8| if size == 3 { e.sse38_rr(0x37, d, s) } else { e.pop_rr(gt, d, s) };
                let ones = |e: &mut Emitter, x: u8| e.pop_rr(0x76, x, x);
                if kind >= 2 && kind <= 3 {
                    // unsigned: flip the sign bits, then compare signed
                    e.mov_ri64(RAX, SIGN_BITS[size as usize]);
                    e.movq_xr(2, RAX);
                    e.pop_rr(0x6c, 2, 2); // punpcklqdq
                    e.pop_rr(0xef, XMM0, 2);
                    e.pop_rr(0xef, XMM1, 2);
                }
                match kind {
                    0 | 2 => pgt(e, XMM0, XMM1), // n > m
                    1 | 3 => {
                        // n >= m: !(m > n)
                        pgt(e, XMM1, XMM0);
                        ones(e, XMM0);
                        e.pop_rr(0xef, XMM0, XMM1);
                    }
                    4 => peq(e, XMM0, XMM1), // CMEQ
                    _ => {
                        // CMTST: (n & m) != 0
                        e.pop_rr(0xdb, XMM0, XMM1);
                        e.pop_rr(0xef, XMM1, XMM1);
                        peq(e, XMM0, XMM1);
                        ones(e, XMM1);
                        e.pop_rr(0xef, XMM0, XMM1);
                    }
                }
            }
            Op::CmpZero(kind, size) => {
                let eq = [0x74, 0x75, 0x76, 0][size as usize];
                let gt = [0x64, 0x65, 0x66, 0][size as usize];
                let peq = |e: &mut Emitter, d: u8, s: u8| if size == 3 { e.sse38_rr(0x29, d, s) } else { e.pop_rr(eq, d, s) };
                let pgt = |e: &mut Emitter, d: u8, s: u8| if size == 3 { e.sse38_rr(0x37, d, s) } else { e.pop_rr(gt, d, s) };
                e.movdqu_load(XMM1, RBX, v(rn));
                e.pop_rr(0xef, XMM0, XMM0); // zero
                match kind {
                    0 => {
                        // n > 0
                        pgt(e, XMM1, XMM0);
                        e.sse_rr(0x66, 0x6f, XMM0, XMM1);
                    }
                    1 => {
                        // n >= 0: !(0 > n)
                        pgt(e, XMM0, XMM1);
                        e.pop_rr(0x76, XMM1, XMM1);
                        e.pop_rr(0xef, XMM0, XMM1);
                    }
                    2 => peq(e, XMM0, XMM1), // n == 0
                    3 => {
                        // n <= 0: !(n > 0)
                        pgt(e, XMM1, XMM0);
                        e.pop_rr(0x76, XMM0, XMM0);
                        e.pop_rr(0xef, XMM0, XMM1);
                    }
                    _ => pgt(e, XMM0, XMM1), // n < 0: 0 > n
                }
            }
            Op::Dup(elem) => {
                let imm5 = bits(i, 20, 16);
                let sz = imm5.trailing_zeros();
                if elem {
                    let off = (imm5 >> (sz + 1)) as i32 * (1 << sz);
                    e.load_sized(RAX, RBX, v(rn) + off, (1u32 << sz) as u8, 0);
                } else {
                    self.ld(RAX, rn, false);
                    if sz < 3 {
                        self.e.mov_rr(RAX, RAX); // 32 bits
                    }
                }
                let e = &mut self.e;
                if sz < 3 {
                    if sz < 2 {
                        e.alu_ri(Alu::And, RAX, if sz == 0 { 0xff } else { 0xffff });
                    }
                    e.mov_ri64(RCX, [0x0101_0101_0101_0101, 0x0001_0001_0001_0001, 0x0000_0001_0000_0001][sz as usize]);
                    e.imul_rr64(RAX, RCX);
                }
                e.movq_xr(XMM0, RAX);
                e.pop_rr(0x6c, XMM0, XMM0); // punpcklqdq: both halves
            }
            Op::Bsl(opc) => {
                e.movdqu_load(XMM0, RBX, v(rd));
                e.movdqu_load(XMM1, RBX, v(rn));
                e.movdqu_load(2, RBX, v(rm));
                match opc {
                    1 => {
                        // BSL: m ^ ((m ^ n) & d)
                        e.pop_rr(0xef, XMM1, 2);
                        e.pop_rr(0xdb, XMM0, XMM1);
                        e.pop_rr(0xef, XMM0, 2);
                    }
                    2 => {
                        // BIT: d ^ ((d ^ n) & m)
                        e.pop_rr(0xef, XMM1, XMM0);
                        e.pop_rr(0xdb, XMM1, 2);
                        e.pop_rr(0xef, XMM0, XMM1);
                    }
                    _ => {
                        // BIF: d ^ ((d ^ n) & !m)
                        e.pop_rr(0xef, XMM1, XMM0);
                        e.pop_rr(0xdf, 2, XMM1); // pandn: !m & (d ^ n)
                        e.pop_rr(0xef, XMM0, 2);
                    }
                }
            }
            Op::Rev32 => {
                // Bytes within each 32-bit word reversed (pshufb).
                static MASK: [u8; 16] = [3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12];
                e.movdqu_load(XMM0, RBX, v(rn));
                e.mov_ri64(RAX, MASK.as_ptr() as u64);
                e.movdqu_load(XMM1, RAX, 0);
                e.sse38_rr(0x00, XMM0, XMM1);
            }
            Op::Aes(k) => {
                if fused {
                    self.skip_next = true;
                }
                let e = &mut self.e;
                e.sse_rr(0x66, 0xef, XMM1, XMM1); // pxor xmm1, xmm1 (zero key)
                match k {
                    0 | 1 => {
                        // AESE / AESD: (d ^ n) through the last round;
                        // followed by AESMC / AESIMC of the result (how
                        // AES rounds are written), a full round.
                        e.movdqu_load(XMM0, RBX, v(rd));
                        e.movdqu_load(2, RBX, v(rn));
                        e.pop_rr(0xef, XMM0, 2);
                        let opc = match (k, fused) {
                            (0, false) => 0xdd, // aesenclast
                            (_, false) => 0xdf, // aesdeclast
                            (0, true) => 0xdc,  // aesenc
                            (_, true) => 0xde,  // aesdec
                        };
                        e.sse38_rr(opc, XMM0, XMM1);
                    }
                    2 => {
                        // AESMC: aesenc(aesdeclast(n, 0), 0)
                        e.movdqu_load(XMM0, RBX, v(rn));
                        e.sse38_rr(0xdf, XMM0, XMM1);
                        e.sse38_rr(0xdc, XMM0, XMM1);
                    }
                    _ => {
                        e.movdqu_load(XMM0, RBX, v(rn));
                        e.sse38_rr(0xdb, XMM0, XMM0); // AESIMC
                    }
                }
            }
        }
        let e = &mut self.e;
        if !q {
            e.movq_rr(XMM0, XMM0);
        }
        e.movdqu_store(RBX, v(rd), XMM0);
        if fused && !slow.is_none() {
            let done = self.e.jmp_fwd();
            self.e.bind(slow);
            self.interp(i, pc, idx, false);
            self.interp(self.next_op.unwrap(), pc.wrapping_add(4), idx + 1, false);
            self.e.bind(done);
        } else {
            self.fp_tail(slow, i, pc, idx);
        }
        Some(Flow::Continue)
    }

    /// Native translation if supported.
    fn native(&mut self, i: u32, pc: u64, idx: u32) -> Option<Flow> {
        // LDAR / STLR (and the byte / halfword forms): ordinary loads and
        // stores here, where cores run one at a time; translated as LDR /
        // STR [Xn] of the same size.
        if i & 0x3fbf_fc00 == 0x089f_fc00 {
            let ldr = (i & 0xc000_0000) | 0x3900_0000 | (i & 0x0040_0000) | (i & 0x3ff);
            return self.ldst(ldr, pc, idx);
        }
        // LDXR / LDAXR, STXR / STLXR (8, 16, 32 and 64 bits, one register).
        if i & 0x3fff_7c00 == 0x085f_7c00 {
            return Some(self.load_exclusive(i, pc, idx));
        }
        if i & 0x3fe0_7c00 == 0x0800_7c00 {
            let (rs, rn, rt) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            if rs != rt && (rs != rn || rn == 31) {
                return Some(self.store_exclusive(i, pc, idx));
            }
        }
        // PRFM (immediate, register, literal): no effect, never faults.
        if i & 0xffc0_0000 == 0xf980_0000 || i & 0xffe0_0c00 == 0xf8a0_0800 || i & 0xff00_0000 == 0xd800_0000 {
            return Some(Flow::Continue);
        }
        if i & 0x0a00_0000 == 0x0800_0000 {
            return self.ldst(i, pc, idx);
        }
        if i & 0x0e00_0000 == 0x0e00_0000 && simd_enabled() {
            return self.simd(i, pc, idx);
        }
        let sf = bit(i, 31);
        // SEVL: the event register set (WFE then passes once).
        if i == 0xd503_20bf {
            let e = &mut self.e;
            e.mov_ri(RAX, 1);
            e.store8(RBX, OFF_EVENT, RAX);
            return Some(Flow::Continue);
        }
        // WFE with the event register set (spinlocks: SEVL; WFE): clear it
        // and go on. Otherwise the interpreter makes the core wait and the
        // block ends.
        if i == 0xd503_205f {
            let e = &mut self.e;
            e.load_sized(RAX, RBX, OFF_EVENT, 1, 0);
            e.test_rr(RAX, RAX);
            let wait = e.jcc_fwd(cc::E);
            e.alu_rr(Alu::Xor, RAX, RAX);
            e.store8(RBX, OFF_EVENT, RAX);
            let go = e.jmp_fwd();
            e.bind(wait);
            self.interp(i, pc, idx, false);
            self.exit(idx + 1);
            self.e.bind(go);
            return Some(Flow::Continue);
        }
        // MSR DAIFSet (EL1+): masking can make no interrupt pending, so the
        // block goes on (DAIFClr still ends it, for the dispatcher to look).
        if i & 0xffff_f0ff == 0xd503_40df && self.el >= 1 {
            let e = &mut self.e;
            e.load32(RAX, RBX, OFF_DAIF);
            e.alu_ri(Alu::Or, RAX, bits(i, 11, 8) << 6);
            e.store32(RBX, OFF_DAIF, RAX);
            return Some(Flow::Continue);
        }
        // MRS DAIF (EL1+)
        if i & 0xffff_ffe0 == 0xd53b_4220 && self.el >= 1 {
            self.e.load32(RAX, RBX, OFF_DAIF);
            self.st(bits(i, 4, 0), RAX, false, true);
            return Some(Flow::Continue);
        }
        // Hints other than WFE/WFI/SEV/SEVL, and DMB/DSB: no effect here.
        if i & 0xffff_f01f == 0xd503_201f && !(2..=5).contains(&bits(i, 11, 5)) {
            return Some(Flow::Continue);
        }
        if i & 0xffff_f0df == 0xd503_309f {
            return Some(Flow::Continue);
        }
        // DC / IC by VA (SYS #3, C7): caches are not modelled, as in the
        // interpreter. Not DC ZVA (C4, writes memory) or AT (C8, C9).
        if i & 0xffff_f000 == 0xd50b_7000 && !matches!(bits(i, 11, 8), 4 | 8 | 9) {
            return Some(Flow::Continue);
        }
        // DC ZVA: zero the 64-byte block (DCZID_EL0 = 4) through the
        // store fast path; at EL0 only when SCTLR_EL1.DZE allows it (else
        // the interpreter raises the exception).
        if i & 0xffff_ffe0 == 0xd50b_7420 {
            return Some(self.dc_zva(i, pc, idx));
        }
        // MRS / MSR of system registers that are plain core fields (the
        // exception-level check is a compile-time one: blocks are compiled
        // per EL). Writes to them need not end the block.
        if i & 0xffd0_0000 == 0xd510_0000 {
            let (read, key, rt) = (bit(i, 21), bits(i, 20, 5), bits(i, 4, 0));
            if key == crate::cpu::a64::sysregs::NZCV {
                if read {
                    let e = &mut self.e;
                    e.alu_rr(Alu::Xor, RAX, RAX);
                    for (k, off) in [OFF_N, OFF_Z, OFF_C, OFF_V].into_iter().enumerate() {
                        e.load_sized(RCX, RBX, off, 1, 0);
                        e.shift_ri64(Shift::Shl, RCX, 31 - k as u8);
                        e.alu_rr64(Alu::Or, RAX, RCX);
                    }
                    self.st(rt, RAX, false, true);
                } else {
                    self.ld(RAX, rt, false);
                    let e = &mut self.e;
                    for (k, off) in [OFF_N, OFF_Z, OFF_C, OFF_V].into_iter().enumerate() {
                        e.mov_rr64(RCX, RAX);
                        e.shift_ri64(Shift::Shr, RCX, 31 - k as u8);
                        e.alu_ri(Alu::And, RCX, 1);
                        e.store8(RBX, off, RCX);
                    }
                }
                return Some(Flow::Continue);
            }
            if let Some(off) = self.plain_sysreg(key, read) {
                if read {
                    self.e.load64(RAX, RBX, off);
                    self.st(rt, RAX, false, true);
                } else {
                    self.ld(RAX, rt, false);
                    self.e.store64(RBX, off, RAX);
                }
                return Some(Flow::Continue);
            }
        }
        // MRS CNTPCT_EL0 / CNTVCT_EL0 (readable at any EL here, as in the
        // interpreter)
        if i & 0xffff_ffc0 == 0xd53b_e000 && matches!(bits(i, 7, 5), 1 | 2) {
            let virt = bits(i, 7, 5) == 2;
            self.writeback();
            let e = &mut self.e;
            e.mov_rr64(RDI, R12);
            e.mov_ri(RSI, virt as u32);
            e.call_abs(h_counter as *const () as u64);
            self.reload();
            self.st(bits(i, 4, 0), RAX, false, true);
            return Some(Flow::Continue);
        }
        // MRS TPIDR_EL0 / TPIDRRO_EL0, MSR TPIDR_EL0
        if i & 0xffff_ffe0 == 0xd53b_d040 || i & 0xffff_ffe0 == 0xd53b_d060 {
            let off = if i & 0x20 != 0 { OFF_TPIDRRO } else { OFF_TPIDR0 };
            self.e.load64(RAX, RBX, off);
            self.st(bits(i, 4, 0), RAX, false, true);
            return Some(Flow::Continue);
        }
        if i & 0xffff_ffe0 == 0xd51b_d040 {
            self.ld(RAX, bits(i, 4, 0), false);
            self.e.store64(RBX, OFF_TPIDR0, RAX);
            return Some(Flow::Continue);
        }
        // LSLV / LSRV / ASRV / RORV
        if i & 0x7fe0_f000 == 0x1ac0_2000 {
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            let op = [Shift::Shl, Shift::Shr, Shift::Sar, Shift::Ror][bits(i, 11, 10) as usize];
            // x86 masks the count to the operand width, as ARM does.
            if sf {
                self.e.shift_rcl64(op, RAX);
            } else {
                self.e.shift_rcl(op, RAX);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // REV16 is left to the interpreter; RBIT, REV (32/64), REV32 (64), CLZ
        if i & 0x7fff_e000 == 0x5ac0_0000 {
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            let opc = bits(i, 12, 10);
            match (sf, opc) {
                (false, 2) | (true, 3) => {
                    self.ld(RAX, rn, false);
                    self.e.bswap(RAX, sf);
                }
                (true, 2) => {
                    self.ld(RAX, rn, false);
                    self.e.bswap(RAX, true);
                    self.e.shift_ri64(Shift::Ror, RAX, 32);
                }
                (_, 0) => {
                    // RBIT: bytes reversed, then the bits of each byte.
                    self.ld(RAX, rn, false);
                    let e = &mut self.e;
                    e.bswap(RAX, sf);
                    for (k, m) in [(4u8, 0x0f0f_0f0f_0f0f_0f0fu64), (2, 0x3333_3333_3333_3333), (1, 0x5555_5555_5555_5555)] {
                        e.mov_ri64(RDX, m);
                        e.mov_rr64(RCX, RAX);
                        e.shift_ri64(Shift::Shr, RCX, k);
                        e.alu_rr64(Alu::And, RCX, RDX);
                        e.alu_rr64(Alu::And, RAX, RDX);
                        e.shift_ri64(Shift::Shl, RAX, k);
                        e.alu_rr64(Alu::Or, RAX, RCX);
                    }
                }
                (_, 4) if host_lzcnt() => {
                    self.ld(RCX, rn, false);
                    self.e.lzcnt(RAX, RCX, sf);
                }
                _ => return None,
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // SMADDL / UMADDL / SMSUBL / UMSUBL (UMULL / SMULL with XZR)
        if i & 0xff60_0000 == 0x9b20_0000 {
            let (rm, ra, rn, rd) = (bits(i, 20, 16), bits(i, 14, 10), bits(i, 9, 5), bits(i, 4, 0));
            let unsigned = bit(i, 23);
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if unsigned {
                self.e.mov_rr(RAX, RAX);
                self.e.mov_rr(RCX, RCX);
            } else {
                self.e.movsxd_rr(RAX, RAX);
                self.e.movsxd_rr(RCX, RCX);
            }
            self.e.imul_rr64(RAX, RCX);
            self.ld(RDX, ra, false);
            if bit(i, 15) {
                self.e.alu_rr64(Alu::Sub, RDX, RAX);
                self.st(rd, RDX, false, true);
            } else {
                self.e.alu_rr64(Alu::Add, RAX, RDX);
                self.st(rd, RAX, false, true);
            }
            return Some(Flow::Continue);
        }
        // MADD / MSUB (MUL / MNEG with XZR)
        if i & 0x7fe0_0000 == 0x1b00_0000 {
            let (rm, ra, rn, rd) = (bits(i, 20, 16), bits(i, 14, 10), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if sf {
                self.e.imul_rr64(RAX, RCX);
            } else {
                self.e.imul_rr(RAX, RCX);
            }
            self.ld(RDX, ra, false);
            if bit(i, 15) {
                self.e.alu_rr_w(Alu::Sub, RDX, RAX, sf);
                self.st(rd, RDX, false, sf);
            } else {
                self.e.alu_rr_w(Alu::Add, RAX, RDX, sf);
                self.st(rd, RAX, false, sf);
            }
            return Some(Flow::Continue);
        }
        // UDIV / SDIV: x / 0 = 0, and MIN / -1 = MIN (x86 would trap on both)
        if i & 0x7fe0_f800 == 0x1ac0_0800 {
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            let signed = bit(i, 10);
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            let e = &mut self.e;
            if sf {
                e.test_rr64(RCX, RCX);
            } else {
                e.test_rr(RCX, RCX);
            }
            let nonzero = e.jcc_fwd(cc::NE);
            e.alu_rr(Alu::Xor, RAX, RAX);
            let zero_done = e.jmp_fwd();
            e.bind(nonzero);
            let mut minus_one_done = None;
            if signed {
                if sf {
                    e.alu_ri64(Alu::Cmp, RCX, -1);
                } else {
                    e.alu_ri(Alu::Cmp, RCX, u32::MAX);
                }
                let divide = e.jcc_fwd(cc::NE);
                e.neg(RAX, sf);
                minus_one_done = Some(e.jmp_fwd());
                e.bind(divide);
                // cqo / cdq; idiv rcx / ecx
                e.code.extend_from_slice(if sf { &[0x48, 0x99, 0x48, 0xf7, 0xf9] } else { &[0x99, 0xf7, 0xf9] });
            } else {
                e.alu_rr(Alu::Xor, RDX, RDX);
                // div rcx / ecx
                e.code.extend_from_slice(if sf { &[0x48, 0xf7, 0xf1] } else { &[0xf7, 0xf1] });
            }
            e.bind(zero_done);
            if let Some(l) = minus_one_done {
                e.bind(l);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // ADD / SUB (extended register)
        if i & 0x1fe0_0000 == 0x0b20_0000 {
            let (rm, option, imm3, rn, rd) = (bits(i, 20, 16), bits(i, 15, 13), bits(i, 12, 10), bits(i, 9, 5), bits(i, 4, 0));
            if imm3 > 4 {
                return None;
            }
            let (sub, s) = (bit(i, 30), bit(i, 29));
            self.ld(RAX, rn, true);
            self.ld(RCX, rm, false);
            let e = &mut self.e;
            match option {
                0 => e.movzx_r8(RCX, RCX),
                1 => e.alu_ri(Alu::And, RCX, 0xffff),
                2 => e.mov_rr(RCX, RCX),
                4 | 5 => {
                    let k = if option == 4 { 56 } else { 48 };
                    e.shift_ri64(Shift::Shl, RCX, k);
                    e.shift_ri64(Shift::Sar, RCX, k);
                }
                6 => e.movsxd_rr(RCX, RCX),
                _ => {}
            }
            if imm3 != 0 {
                e.shift_ri64(Shift::Shl, RCX, imm3 as u8);
            }
            e.alu_rr_w(if sub { Alu::Sub } else { Alu::Add }, RAX, RCX, sf);
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, !s, sf);
            return Some(Flow::Continue);
        }
        // ADC / ADCS / SBC / SBCS
        if i & 0x1fe0_fc00 == 0x1a00_0000 {
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            let (sub, s) = (bit(i, 30), bit(i, 29));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            let e = &mut self.e;
            // x86 CF = carry in (ADC), or borrow = !C (SBC).
            e.load8(RDX, RBX, OFF_C);
            if sub {
                e.alu_ri(Alu::Xor, RDX, 1);
            }
            e.bt_ri(RDX, 0);
            e.alu_rr_w(if sub { Alu::Sbb } else { Alu::Adc }, RAX, RCX, sf);
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // CCMP / CCMN (register and immediate)
        if i & 0x1fe0_0410 == 0x1a40_0000 && bit(i, 29) {
            let (rm, cond, rn, nzcv) = (bits(i, 20, 16), bits(i, 15, 12), bits(i, 9, 5), bits(i, 3, 0));
            let sub = bit(i, 30);
            self.cond(cond);
            self.e.test_rr(RAX, RAX);
            let holds = self.e.jcc_fwd(cc::NE);
            // Condition false: NZCV from the immediate.
            for (k, off) in [(3, OFF_N), (2, OFF_Z), (1, OFF_C), (0, OFF_V)] {
                self.e.mov_ri(R8, (nzcv >> k) & 1);
                self.e.store8(RBX, off, R8);
            }
            let done = self.e.jmp_fwd();
            self.e.bind(holds);
            self.ld(RAX, rn, false);
            if bit(i, 11) {
                self.e.mov_ri(RCX, rm);
            } else {
                self.ld(RCX, rm, false);
            }
            self.e.alu_rr_w(if sub { Alu::Sub } else { Alu::Add }, RAX, RCX, sf);
            self.arith_flags(sub);
            // Two paths meet here: the x86 flags are only one path's.
            self.flags_next = None;
            self.e.bind(done);
            return Some(Flow::Continue);
        }
        // UMULH / SMULH
        if i & 0xff60_fc00 == 0x9b40_7c00 {
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            self.e.mul_wide(RCX, !bit(i, 23));
            self.st(rd, RDX, false, true);
            return Some(Flow::Continue);
        }
        // ADD/SUB (immediate)
        if i & 0x1f80_0000 == 0x1100_0000 {
            let sub = bit(i, 30);
            let s = bit(i, 29);
            let imm = (bits(i, 21, 10) << if bit(i, 22) { 12 } else { 0 }) as i32;
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, true);
            let op = if sub { Alu::Sub } else { Alu::Add };
            if sf {
                self.e.alu_ri64(op, RAX, imm);
            } else {
                self.e.alu_ri(op, RAX, imm as u32);
            }
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, !s, sf);
            return Some(Flow::Continue);
        }
        // ADD/SUB (shifted register)
        if i & 0x1f20_0000 == 0x0b00_0000 {
            let shift = bits(i, 23, 22);
            let amount = bits(i, 15, 10);
            if shift == 3 || (!sf && amount >= 32) {
                return None;
            }
            let sub = bit(i, 30);
            let s = bit(i, 29);
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if amount != 0 {
                let op = [Shift::Shl, Shift::Shr, Shift::Sar][shift as usize];
                self.e.shift_ri_w(op, RCX, amount as u8, sf);
            }
            self.e.alu_rr_w(if sub { Alu::Sub } else { Alu::Add }, RAX, RCX, sf);
            if s {
                self.arith_flags(sub);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // Logical (shifted register)
        if i & 0x1f00_0000 == 0x0a00_0000 {
            let amount = bits(i, 15, 10);
            if !sf && amount >= 32 {
                return None;
            }
            let opc = bits(i, 30, 29);
            let (rm, rn, rd) = (bits(i, 20, 16), bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.ld(RCX, rm, false);
            if amount != 0 {
                let op = [Shift::Shl, Shift::Shr, Shift::Sar, Shift::Ror][bits(i, 23, 22) as usize];
                self.e.shift_ri_w(op, RCX, amount as u8, sf);
            }
            if bit(i, 21) {
                if sf {
                    self.e.not64(RCX);
                } else {
                    self.e.not(RCX);
                }
            }
            let op = [Alu::And, Alu::Or, Alu::Xor, Alu::And][opc as usize];
            self.e.alu_rr_w(op, RAX, RCX, sf);
            if opc == 3 {
                self.logic_flags(RAX, sf);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // Logical (immediate)
        if i & 0x1f80_0000 == 0x1200_0000 {
            let n = bits(i, 22, 22);
            if !sf && n != 0 {
                return None;
            }
            let ds = if sf { 64 } else { 32 };
            let (imm, _) = decode_bit_masks(n, bits(i, 15, 10), bits(i, 21, 16), true, ds)?;
            let opc = bits(i, 30, 29);
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            self.e.mov_ri64(RCX, imm);
            let op = [Alu::And, Alu::Or, Alu::Xor, Alu::And][opc as usize];
            self.e.alu_rr_w(op, RAX, RCX, sf);
            if opc == 3 {
                self.logic_flags(RAX, sf);
            }
            self.st(rd, RAX, opc != 3, sf);
            return Some(Flow::Continue);
        }
        // Move wide (immediate)
        if i & 0x1f80_0000 == 0x1280_0000 {
            let opc = bits(i, 30, 29);
            let hw = bits(i, 22, 21);
            if opc == 1 || (!sf && hw >= 2) {
                return None;
            }
            let sh = hw * 16;
            let imm = (bits(i, 20, 5) as u64) << sh;
            let rd = bits(i, 4, 0);
            match opc {
                0 => self.e.mov_ri64(RAX, if sf { !imm } else { !imm & 0xffff_ffff }),
                2 => self.e.mov_ri64(RAX, imm),
                _ => {
                    self.ld(RAX, rd, false);
                    self.e.mov_ri64(RCX, !(0xffffu64 << sh));
                    self.e.alu_rr64(Alu::And, RAX, RCX);
                    self.e.mov_ri64(RCX, imm);
                    self.e.alu_rr64(Alu::Or, RAX, RCX);
                }
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // ADR / ADRP
        if i & 0x1f00_0000 == 0x1000_0000 {
            let imm = sext(((bits(i, 23, 5) << 2) | bits(i, 30, 29)) as u64, 21);
            let v = if sf { (pc & !0xfff).wrapping_add(imm << 12) } else { pc.wrapping_add(imm) };
            self.e.mov_ri64(RAX, v);
            self.st(bits(i, 4, 0), RAX, false, true);
            return Some(Flow::Continue);
        }
        // BFM (BFI / BFXIL): Rd = (Rd & !m) | (ROR(Rn, immr) & m) with
        // m = wmask & tmask, as the interpreter computes it.
        if i & 0x7f80_0000 == 0x3300_0000 {
            let n = bit(i, 22);
            let (immr, imms) = (bits(i, 21, 16), bits(i, 15, 10));
            let ds = if sf { 64 } else { 32 };
            if n != sf || (!sf && (immr >= 32 || imms >= 32)) {
                return None;
            }
            let (wmask, tmask) = crate::cpu::a64::decode_bit_masks(n as u32, imms, immr, false, ds)?;
            let m = wmask & tmask & ones(ds);
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            if !sf {
                self.e.mov_rr(RAX, RAX);
            }
            if immr != 0 {
                if sf {
                    self.e.shift_ri64(Shift::Ror, RAX, immr as u8);
                } else {
                    self.e.shift_ri(Shift::Ror, RAX, immr as u8);
                }
            }
            self.e.mov_ri64(RCX, m);
            self.e.alu_rr64(Alu::And, RAX, RCX);
            self.ld(RDX, rd, false);
            self.e.mov_ri64(RCX, !m & ones(ds));
            self.e.alu_rr64(Alu::And, RDX, RCX);
            self.e.alu_rr64(Alu::Or, RAX, RDX);
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // EXTR (ROR immediate when Rn = Rm): (Rn:Rm) >> lsb.
        if i & 0x7fa0_0000 == 0x1380_0000 && bit(i, 22) == sf && (sf || bits(i, 15, 10) < 32) {
            let (rm, lsb, rn, rd) = (bits(i, 20, 16), bits(i, 15, 10) as u8, bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rm, false);
            if rn == rm {
                if lsb != 0 {
                    self.e.shift_ri_w(Shift::Ror, RAX, lsb, sf);
                }
            } else {
                self.ld(RCX, rn, false);
                self.e.shrd_ri(RAX, RCX, lsb, sf);
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // SBFM / UBFM
        if i & 0x1f80_0000 == 0x1300_0000 {
            let opc = bits(i, 30, 29);
            let n = bit(i, 22);
            let (immr, imms) = (bits(i, 21, 16), bits(i, 15, 10));
            if opc == 1 || opc == 3 || n != sf || (!sf && (immr >= 32 || imms >= 32)) {
                return None;
            }
            let ds = if sf { 64 } else { 32 };
            let (rn, rd) = (bits(i, 9, 5), bits(i, 4, 0));
            self.ld(RAX, rn, false);
            if !sf {
                self.e.mov_rr(RAX, RAX);
            }
            let e = &mut self.e;
            if opc == 2 {
                // UBFM
                if imms >= immr {
                    if immr != 0 {
                        e.shift_ri64(Shift::Shr, RAX, immr as u8);
                    }
                    let w = imms - immr + 1;
                    if w < 64 {
                        e.mov_ri64(RCX, ones(w));
                        e.alu_rr64(Alu::And, RAX, RCX);
                    }
                } else {
                    e.mov_ri64(RCX, ones(imms + 1));
                    e.alu_rr64(Alu::And, RAX, RCX);
                    e.shift_ri64(Shift::Shl, RAX, (ds - immr) as u8);
                }
            } else {
                // SBFM: sign-extend the field [imms:0] or [imms:immr]
                let up = 63 - imms;
                if up != 0 {
                    e.shift_ri64(Shift::Shl, RAX, up as u8);
                }
                if imms >= immr {
                    if up + immr != 0 {
                        e.shift_ri64(Shift::Sar, RAX, (up + immr) as u8);
                    }
                } else {
                    if up != 0 {
                        e.shift_ri64(Shift::Sar, RAX, up as u8);
                    }
                    e.shift_ri64(Shift::Shl, RAX, (ds - immr) as u8);
                }
            }
            self.st(rd, RAX, false, sf);
            return Some(Flow::Continue);
        }
        // CSEL / CSINC / CSINV / CSNEG
        if i & 0x1fe0_0800 == 0x1a80_0000 && !bit(i, 29) {
            let op = bit(i, 30);
            let o2 = bit(i, 10);
            let (rm, cond, rn, rd) = (bits(i, 20, 16), bits(i, 15, 12), bits(i, 9, 5), bits(i, 4, 0));
            // The condition first: the operand arithmetic below changes
            // the x86 flags (and eax/ecx are not used by it).
            self.cond(cond);
            self.ld(RSI, rn, false);
            self.ld(RDI, rm, false);
            match (op, o2) {
                (false, true) => self.e.alu_ri64(Alu::Add, RDI, 1),
                (true, false) => self.e.not64(RDI),
                (true, true) => self.e.neg(RDI, true),
                _ => {}
            }
            self.e.test_rr(RAX, RAX);
            self.e.cmov64(cc::E, RSI, RDI);
            self.st(rd, RSI, false, sf);
            return Some(Flow::Continue);
        }
        // B / BL
        if i & 0x7c00_0000 == 0x1400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 25, 0) as u64) << 2, 28));
            if bit(i, 31) {
                self.e.mov_ri64(RAX, pc.wrapping_add(4));
                self.st(30, RAX, false, true);
            }
            self.exit_to(target, idx + 1);
            return Some(Flow::End);
        }
        // B.cond
        if i & 0xff00_0010 == 0x5400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            self.cond(bits(i, 3, 0));
            self.e.test_rr(RAX, RAX);
            return Some(self.cond_branch(cc::NE, target, pc, idx));
        }
        // CBZ / CBNZ
        if i & 0x7e00_0000 == 0x3400_0000 {
            let target = pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            self.ld(RAX, bits(i, 4, 0), false);
            if sf {
                self.e.test_rr64(RAX, RAX);
            } else {
                self.e.test_rr(RAX, RAX);
            }
            let c = if bit(i, 24) { cc::NE } else { cc::E };
            return Some(self.cond_branch(c, target, pc, idx));
        }
        // TBZ / TBNZ
        if i & 0x7e00_0000 == 0x3600_0000 {
            let b = (bits(i, 31, 31) << 5) | bits(i, 23, 19);
            let target = pc.wrapping_add(sext((bits(i, 18, 5) as u64) << 2, 16));
            self.ld(RAX, bits(i, 4, 0), false);
            self.e.bt_ri64(RAX, b as u8);
            let c = if bit(i, 24) { cc::B } else { cc::AE };
            return Some(self.cond_branch(c, target, pc, idx));
        }
        // BR / BLR / RET
        if i & 0xff9f_fc1f == 0xd61f_0000 && bits(i, 22, 21) != 3 {
            let opc = bits(i, 22, 21);
            self.ld(RAX, bits(i, 9, 5), false);
            if opc == 1 {
                self.e.mov_ri64(RCX, pc.wrapping_add(4));
                self.st(30, RCX, false, true);
            }
            self.e.store64(RBX, OFF_PC, RAX);
            self.jump_indirect(idx + 1);
            return Some(Flow::End);
        }
        None
    }

    /// Continue at the pc in rax (already stored) after `n` instructions:
    /// through the jump table when the target block is there under the
    /// current stamp and budget remains, else back to the dispatcher.
    fn jump_indirect(&mut self, n: u32) {
        self.writeback();
        let e = &mut self.e;
        e.alu_ri(Alu::Add, R15, n);
        e.mov_rr64(RCX, RAX);
        e.shift_ri64(Shift::Shr, RCX, 2);
        e.alu_ri(Alu::And, RCX, (JTABLE_ENTRIES - 1) as u32);
        e.shift_ri64(Shift::Shl, RCX, 5);
        e.load64(RDX, R12, OFF_CTX_JTABLE);
        e.alu_rr64(Alu::Add, RCX, RDX);
        e.cmp_rm64(RAX, RCX, 0);
        let miss = e.jcc_fwd(cc::NE);
        e.load64(RDX, RCX, 8);
        e.cmp_rm64(RDX, R12, OFF_CTX_EPOCH);
        let stale = e.jcc_fwd(cc::NE);
        e.cmp_rm64(R15, R12, OFF_CTX_BUDGET);
        let spent = e.jcc_fwd(cc::AE);
        e.load64(RAX, RCX, 16);
        e.jmp_reg(RAX);
        e.bind(miss);
        e.bind(stale);
        e.load64(RCX, R12, OFF_CTX_JMISSES);
        e.alu_ri64(Alu::Add, RCX, 1);
        e.store64(R12, OFF_CTX_JMISSES, RCX);
        e.bind(spent);
        self.exit(0);
    }

    fn finish(mut self) -> Vec<u8> {
        for c in std::mem::take(&mut self.cold) {
            self.emit_slow(c.fill, c.plain, c.flag, c.i, c.pc, c.idx);
            let j = self.e.jmp_fwd();
            self.e.bind_to(j, c.back);
        }
        let mut ret_points = Vec::new();
        for (l, n) in std::mem::take(&mut self.exits) {
            self.e.bind(l);
            self.writeback();
            self.e.mov_rr(RAX, R15);
            if n != 0 {
                self.e.alu_ri(Alu::Add, RAX, n);
            }
            ret_points.push(self.e.jmp_fwd());
        }
        for l in ret_points {
            self.e.bind(l);
        }
        self.epilogue();
        self.e.code
    }
}

/// Translate the block at guest `pc` (physical `pa`, in RAM) for the core's
/// current EL/SPSel.
pub fn compile(core: &Core, bus: &mut Bus, pc: u64, pa: u64, cells: &mut LinkCells) -> Compiled {
    let sp_index = if core.spsel { core.el as i32 } else { 0 };
    let mut t = Translator { e: Emitter::new(), cells, start: pc, exits: Vec::new(), sp_off: OFF_SP + 8 * sp_index, el: core.el, cached: Vec::new(), dirty: 0, flags_next: None, flags_now: None, fp_ok: false, cold: Vec::new(), acc_el: None, next_op: None, skip_next: false, words: Vec::new(), group: None };
    t.prologue();
    let page_left = ((0x1000 - (pc & 0xfff)) / 4) as usize;
    let max = MAX_BLOCK.min(page_left);
    t.words = (0..max).map(|k| bus.read(pa + 4 * k as u64, 4, core.id) as u32).collect();
    // Cache the guest registers the block names most often (a register
    // field counts once per instruction field naming it).
    if cache_enabled() {
        let mut uses = [0u32; 31];
        for k in 0..max {
            let op = bus.read(pa + 4 * k as u64, 4, core.id) as u32;
            for f in [op & 31, op >> 5 & 31, op >> 16 & 31, op >> 10 & 31] {
                if f < 31 {
                    uses[f as usize] += 1;
                }
            }
        }
        let mut order: Vec<u32> = (0..31).filter(|&g| uses[g as usize] >= 2).collect();
        order.sort_by_key(|&g| std::cmp::Reverse(uses[g as usize]));
        t.cached = order.into_iter().take(CACHE_REGS.len()).zip(CACHE_REGS).collect();
    }
    t.reload();
    t.load_tag();
    let mut n = 0u32;
    loop {
        let ipc = pc.wrapping_add(4 * n as u64);
        let op = bus.read(pa + 4 * n as u64, 4, core.id) as u32;
        t.next_op = if (n as usize + 1) < max { Some(bus.read(pa + 4 * (n as u64 + 1), 4, core.id) as u32) } else { None };
        let flow = t.insn(op, ipc, n);
        n += 1;
        if std::mem::take(&mut t.skip_next) {
            n += 1;
        }
        if flow == Flow::End {
            break;
        }
        if n as usize >= max {
            t.exit_to(pc.wrapping_add(4 * n as u64), n);
            break;
        }
    }
    Compiled { code: t.finish(), len: n }
}

/// Each element's sign bit, by element size (for unsigned compares).
const SIGN_BITS: [u64; 4] = [0x8080_8080_8080_8080, 0x8000_8000_8000_8000, 0x8000_0000_8000_0000, 0x8000_0000_0000_0000];

/// Vector compares of two registers: 0 CMGT, 1 CMGE, 2 CMHI, 3 CMHS,
/// 4 CMEQ, 5 CMTST.
fn cmp_kind(i: u32) -> Option<u32> {
    if i & 0x9f20_0400 != 0x0e20_0400 {
        return None;
    }
    Some(match (bit(i, 29), bits(i, 15, 11)) {
        (false, 0b00110) => 0,
        (false, 0b00111) => 1,
        (true, 0b00110) => 2,
        (true, 0b00111) => 3,
        (true, 0b10001) => 4,
        (false, 0b10001) => 5,
        _ => return None,
    })
}

/// Vector compares with zero: 0 CMGT, 1 CMGE, 2 CMEQ, 3 CMLE, 4 CMLT.
fn cmpz_kind(i: u32) -> Option<u32> {
    if i & 0x9f3e_0c00 != 0x0e20_0800 {
        return None;
    }
    Some(match (bit(i, 29), bits(i, 16, 12)) {
        (false, 0b01000) => 0,
        (true, 0b01000) => 1,
        (false, 0b01001) => 2,
        (true, 0b01001) => 3,
        (false, 0b01010) => 4,
        _ => return None,
    })
}

fn host_sse42() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("sse4.2"))
}

/// SL_JIT_SIMD=0 leaves all SIMD instructions to the interpreter.
fn simd_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_JIT_SIMD").map_or(true, |v| v != "0"))
}

fn host_sha() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("sha") && std::arch::is_x86_feature_detected!("ssse3"))
}

fn host_sse41() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("sse4.1"))
}

fn host_ssse3() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("ssse3"))
}

fn host_fma() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("fma") && std::arch::is_x86_feature_detected!("avx"))
}

fn host_lzcnt() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("lzcnt"))
}

fn host_aes() -> bool {
    static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("aes") && std::arch::is_x86_feature_detected!("sse2"))
}

/// SL_JIT_REGCACHE=1 keeps a block's three most used guest registers in
/// host registers. Off by default: with many interpreter fallbacks per
/// block the write-back/reload around each costs more than it saves
/// (boot to 5.5e9: 95 s -> 105 s with three registers).
fn cache_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_JIT_REGCACHE").is_ok_and(|v| v == "1"))
}

/// How the x86 flags relate to NZCV after a flag-setting instruction.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum FlagOp {
    /// SUBS / CMP / SBCS: C = !CF.
    Sub,
    /// ADDS / CMN / ADCS: C = CF.
    Add,
    /// ANDS / TST / BICS (test): C = V = 0 = CF = OF.
    Logic,
}

/// The x86 condition that is true exactly when ARM condition `cond` holds,
/// given flags of `op` (None when no single x86 condition matches).
fn fused_cc(op: FlagOp, cond: u32) -> Option<u8> {
    let sub_like = op != FlagOp::Add;
    Some(match cond {
        0 => cc::E,
        1 => cc::NE,
        2 if op == FlagOp::Sub => cc::AE, // HS: C = 1 = no borrow
        3 if op == FlagOp::Sub => cc::B,
        2 if op == FlagOp::Add => cc::B, // HS: carry
        3 if op == FlagOp::Add => cc::AE,
        4 => cc::S,
        5 => cc::NS,
        6 => cc::O,
        7 => cc::NO,
        8 if op == FlagOp::Sub => cc::A, // HI: C = 1 and Z = 0
        9 if op == FlagOp::Sub => cc::BE,
        10 => cc::GE,
        11 => cc::L,
        12 => cc::G,
        13 => cc::LE,
        _ => {
            let _ = sub_like;
            return None;
        }
    })
}

/// Offset of a block's chain entry: just past the prologue.
pub fn chain_offset() -> usize {
    let mut cells = LinkCells::new(0);
    let mut t = Translator { e: Emitter::new(), cells: &mut cells, start: 0, exits: Vec::new(), sp_off: 0, el: 0, cached: Vec::new(), dirty: 0, flags_next: None, flags_now: None, fp_ok: false, cold: Vec::new(), acc_el: None, next_op: None, skip_next: false, words: Vec::new(), group: None };
    t.prologue();
    t.e.code.len()
}
