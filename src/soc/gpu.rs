//! GM20B GPU (the Tegra X1's Maxwell GPU), register aperture BAR0 at
//! 0x57000000 (16 MiB).
//!
//! Horizon's GPU driver lives in nvservices (derived from NVIDIA's nvgpu).
//! Its first step is reading NV_PMC_BOOT_0 to identify the chip; with an
//! unknown id it gives up and tears its host1x state down again. This model
//! starts there: it identifies as GM20B, keeps what the driver writes and
//! logs the first access to each register (with the nvgpu unit it belongs
//! to), so the model can grow along the sequence the driver really runs.
//!
//! BAR1 (0x58000000, 16 MiB) is the CPU's window into GPU virtual memory:
//! an offset in it is translated by the GPU MMU (GMMU) page tables of the
//! BAR1 instance block, then by the SMMU (the GPU is an SMMU client), and
//! the access goes to that memory.

use super::stub::PollBreaker;
use super::{Clock, Ctx, Mmio, RegFile};
// Internal state: a fast hasher (SipHash showed in profiles).
type HashSet<K> = std::collections::HashSet<K, std::hash::BuildHasherDefault<super::FxHasher>>;
use std::sync::{Arc, Mutex};

/// NV_PMC_BOOT_0: architecture [28:20] (0x12b = GM20B), revision [7:0] (A1).
pub const NV_PMC_BOOT_0: u32 = 0x0000;
pub const GM20B_BOOT_0: u32 = 0x12b0_00a1;

/// GPC PLL (TRIM): GPCPLL_CFG [0] enable, [17] lock; the PLL locks as soon
/// as it is enabled.
const GPCPLL_CFG: u32 = 0x13_7000;
const GPCPLL_CFG_ENABLE: u32 = 1 << 0;
const GPCPLL_CFG_LOCK: u32 = 1 << 17;
/// GPCPLL_DVFS1 [30] start DFS calibration, [31] calibration done (the
/// hardware takes < 2 us).
const GPCPLL_DVFS1: u32 = 0x13_7014;
const DVFS1_EN_DFS_CAL: u32 = 1 << 30;
const DVFS1_DFS_CAL_DONE: u32 = 1 << 31;
/// Chip topology (read-only), from TOP and from the PRI ring master's
/// enumeration. The Tegra X1 has 1 GPC with 2 TPCs (2 SMs), 1 FBP and 1 LTC
/// with 2 slices; the PRI ring has started with connectivity passed.
const TOPOLOGY: &[(u32, u32)] = &[
    (0x12_0050, 1), // PRI_RINGMASTER_START_RESULTS: connectivity pass
    (0x12_006c, 1), // PRI_RINGMASTER_ENUM_LTC
    (0x12_0074, 1), // PRI_RINGMASTER_ENUM_FBP
    (0x12_0078, 1), // PRI_RINGMASTER_ENUM_GPC
    (0x2_2430, 1), // NUM_GPCS
    (0x2_2434, 2), // TPC_PER_GPC
    (0x2_2438, 1), // NUM_FBPS
    (0x2_2450, 1), // LTC_PER_FBP
    (0x2_2454, 1), // NUM_LTCS
    (0x2_245c, 2), // SLICES_PER_LTC
];

/// TOP_DEVICE_INFO (0x22700 + 4 * i, 64 entries): the engines, as chains
/// of entries ([31] chain, [1:0] kind: 2 = enum, 3 = engine type). Engine
/// type entry: type [30:2] (0 graphics, 3 copy2). Enum entry: engine [29:26],
/// runlist [24:21], interrupt bit [19:15], reset bit [13:9], valid flags
/// engine/runlist/intr/reset [5:2]. GM20B has one runlist with GR (MC
/// interrupt and reset bit 12) and the copy engine CE2 (interrupt bit 7,
/// reset bit 21).
const DEVICE_INFO: u32 = 0x2_2700;
const DEVICE_INFO_ENTRIES: u32 = 64;
const fn engine_type(ty: u32) -> u32 {
    (1 << 31) | (ty << 2) | 3
}
const fn engine_enum(engine: u32, runlist: u32, intr: u32, reset: u32) -> u32 {
    (engine << 26) | (runlist << 21) | (intr << 15) | (reset << 9) | (0b1111 << 2) | 2
}
const DEVICES: [u32; 4] = [engine_type(0), engine_enum(0, 0, 12, 12), engine_type(3), engine_enum(1, 0, 7, 21)];

/// PRI_RINGMASTER_COMMAND: [5:0] command, cleared once executed.
const PRI_RINGMASTER_COMMAND: u32 = 0x12_004c;

/// FIFO_PBDMA_MAP(i): the runlists PBDMA i serves. GM20B's single PBDMA
/// serves runlist 0.
const FIFO_PBDMA_MAP0: u32 = 0x2390;

/// FB_MMU_CTRL: [15] PRI FIFO empty, [23:16] PRI FIFO space. TLB
/// invalidates take effect at once, so the FIFO is always empty.
const FB_MMU_CTRL: u32 = 0x10_0c80;
const MMU_CTRL_FIFO_IDLE: u32 = (1 << 15) | (0x10 << 16);
const MMU_CTRL_FIFO_MASK: u32 = (1 << 15) | (0xff << 16);

/// FB flush and L2 invalidate / clean / flush-dirty triggers (0x70000..
/// 0x70010): [0] pending, [1] outstanding. Memory is always coherent in the
/// emulator, so every operation has completed by the next read.
const FLUSH_FIRST: u32 = 0x07_0000;
const FLUSH_LAST: u32 = 0x07_0010;
const FLUSH_BUSY: u32 = 0b11;

/// Falcon microcontrollers. Their firmware is not run; the model answers
/// the protocol nvgpu speaks with it instead.
/// CPUCTL: [1] start the CPU, [4] halted.
const FALCON_CPUCTL_START: u32 = 1 << 1;
const FALCON_CPUCTL_HALTED: u32 = 1 << 4;
/// PMU falcon: started to run the ACR secure-boot binary; it halts with
/// MAILBOX0 = 0 (no error) once done.
const PMU_CPUCTL: u32 = 0x10_a100;
/// FECS (graphics context switch) falcon: 16 mailboxes with set / clear
/// registers, the method interface (METHOD_DATA, then the method number
/// written to METHOD_PUSH) and the CPU start registers.
const FECS_CPUCTL: u32 = 0x40_9100;
const FECS_CPUCTL_ALIAS: u32 = 0x40_9130;
const FECS_METHOD_PUSH: u32 = 0x40_9504;
const FECS_MAILBOX: u32 = 0x40_9800;
const FECS_MAILBOX_CLEAR: u32 = 0x40_9840;
const FECS_MAILBOX_SET: u32 = 0x40_98c0;
/// Context image sizes the FECS firmware reports (discover_*_image_size):
/// generous enough for the context the driver allocates and patches.
const GOLDEN_IMAGE_SIZE: u32 = 0x2_0000;
const ZCULL_IMAGE_SIZE: u32 = 0x1000;
const PM_IMAGE_SIZE: u32 = 0x1000;
const REGLIST_IMAGE_SIZE: u32 = 0x1000;

/// FIFO_BAR1_BASE: [27:0] BAR1 offset >> 12 of the USERD area, [28] valid.
/// Each channel's USERD is 512 bytes there; the driver kicks a channel by
/// writing GP_PUT (word 35), and reads back how far the GPU got in GP_GET
/// (word 34).
const FIFO_BAR1_BASE: u32 = 0x2254;
const USERD_SIZE: u32 = 0x200;
const USERD_CHANNELS: u32 = 128;
const USERD_GP_GET: u32 = 34 * 4;
const USERD_GP_PUT: u32 = 35 * 4;
/// PCCSR channel instance: [27:0] instance block >> 12, [31] bound.
const CCSR_CHANNEL_INST: u32 = 0x80_0000;
/// Host (PFIFO) methods every subchannel accepts.
const HOST_SYNCPOINT_B: u32 = 0x1d;
const HOST_SEMAPHORE_A: u32 = 0x04;
const HOST_SEMAPHORE_D: u32 = 0x07;
/// Engine methods (Maxwell 3D / compute share these offsets).
const ENGINE_SYNCPT_ACTION: u32 = 0xb2;
const ENGINE_REPORT_SEMAPHORE_A: u32 = 0x6c0;
const ENGINE_REPORT_SEMAPHORE_D: u32 = 0x6c3;

/// Runlist submit trigger (PFIFO 0x2638): the runlist bits written are set
/// in FIFO_INTR_RUNLIST (0x2a00, write 1 to clear), which drives the
/// non-stall interrupt; nvservices waits for it after each runlist update.
/// Behaviour as in SciresM's tegra_qemu (hw/arm/tegra2/ahb/gpu/gpu.c).
const FIFO_RUNLIST_SUBMIT: u32 = 0x2638;
const FIFO_INTR_RUNLIST: u32 = 0x2a00;
/// Cleared on runlist submit (tegra_qemu does the same).
const RUNLIST_BUSY: u32 = 0x2_0290;
/// Tegra interrupt number of the GPU's non-stall interrupt.
pub const GPU_NONSTALL_IRQ: usize = 158;

/// BAR1 accesses arrive at offsets from 16 MiB up (BAR0 is 16 MiB).
pub const BAR1: u32 = 0x100_0000;

/// BUS_BAR1_BLOCK: [27:0] instance block address >> 12, [31] virtual mode.
const BUS_BAR1_BLOCK: u32 = 0x1704;

/// GMMU page directory / table walk (GM20B). The instance block's word 128
/// holds the page directory base ([31:12], high bits in word 129) and the
/// big page size ([11]: 64 KiB, else 128 KiB). A page directory entry
/// covers big page size * 1024 bytes and points to a big-page table (low
/// word) and a 4 KiB-page table (high word): aperture [1:0], address >> 12
/// in [31:4]. A page table entry: [0] valid, address >> 12 in [31:4].
pub fn gmmu_translate(ctx: &mut Ctx, inst_block: u64, va: u64) -> Option<u64> {
    static CACHE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    // SL_GMMU_CACHE=0 turns it off.
    let cache = *CACHE.get_or_init(|| !std::env::var("SL_GMMU_CACHE").is_ok_and(|v| v == "0"));
    let key = (inst_block, va >> 12);
    if cache {
        if let Some(&page) = ctx.mem.gmmu_cache.table().get(&key) {
            return Some(page | (va & 0xfff));
        }
    }
    let pa = gmmu_walk(ctx, inst_block, va)?;
    if cache {
        let t = ctx.mem.gmmu_cache.table();
        if t.len() >= 1 << 16 {
            t.clear();
        }
        t.insert(key, pa & !0xfff);
    }
    Some(pa)
}

/// Walk the GPU page tables of `inst_block` for `va`.
fn gmmu_walk(ctx: &mut Ctx, inst_block: u64, va: u64) -> Option<u64> {
    let rd32 = |ctx: &mut Ctx, a: u64| {
        let mut b = [0u8; 4];
        dma_read(ctx, a, &mut b);
        u32::from_le_bytes(b)
    };
    let rd64 = |ctx: &mut Ctx, a: u64| rd32(ctx, a) as u64 | (rd32(ctx, a + 4) as u64) << 32;
    let w128 = rd32(ctx, inst_block + 128 * 4);
    let pdb = (w128 & 0xffff_f000) as u64 | ((rd32(ctx, inst_block + 129 * 4) & 0xff) as u64) << 32;
    let big: u64 = if w128 & (1 << 11) != 0 { 64 << 10 } else { 128 << 10 };
    let pde_span = big << 10;
    let pde = rd64(ctx, pdb + (va / pde_span) * 8);
    let table = |w: u32| (((w >> 4) & 0x0fff_ffff) as u64) << 12;
    let within = va % pde_span;
    // Small pages below 16 GiB, big pages above (nvgpu's split), unless
    // only one of the tables is present.
    let small = (pde >> 32) & 3 != 0;
    let big_table = pde & 3 != 0;
    // Both tables can be in use: a page is mapped in one of them. Look in
    // the usual one first (small pages below 16 GiB, nvgpu's split), then
    // the other.
    let small_pte = (table((pde >> 32) as u32) + (within >> 12) * 8, 0x1000u64);
    let big_pte = (table(pde as u32) + (within / big) * 8, big);
    let order: [Option<(u64, u64)>; 2] = if small && !(big_table && va >= 16 << 30) {
        [Some(small_pte), big_table.then_some(big_pte)]
    } else {
        [big_table.then_some(big_pte), small.then_some(small_pte)]
    };
    for (pte_addr, page) in order.into_iter().flatten() {
        let pte = rd64(ctx, pte_addr);
        if pte & 1 != 0 {
            return Some(table(pte as u32) + va % page);
        }
    }
    None
}

/// The last GPU memory writes by copies, inline uploads and fills, as
/// (what, GPU VA, bytes) (diagnostics: who filled a buffer).
pub static RECENT_WRITES: std::sync::Mutex<std::collections::VecDeque<(&'static str, u64, u64)>> =
    std::sync::Mutex::new(std::collections::VecDeque::new());

fn note_write(a: &super::maxwell3d::Action) {
    let w = match a {
        super::maxwell3d::Action::Fill { va, size, pattern } if pattern.len() as u64 == *size => ("upload", *va, *size),
        super::maxwell3d::Action::Fill { va, size, .. } => ("fill", *va, *size),
        super::maxwell3d::Action::Copy(c) => {
            let len = c.len as u64 * c.remap.map_or(1, |m| m.dst_bpp() as u64);
            ("copy", c.dst.va, c.dst.span(len as u32, c.lines.max(1)))
        }
        _ => return,
    };
    let mut q = RECENT_WRITES.lock().unwrap_or_else(|e| e.into_inner());
    if q.len() >= 4096 {
        q.pop_front();
    }
    q.push_back(w);
}

/// TLB invalidates the driver issued (for diagnostics).
pub static GMMU_INVALIDATES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// GPU memory addresses have 34 bits; bit 34 set marks an SMMU address
/// (nvgpu's `gk20a_mm_smmu_vaddr_translate`), otherwise it is physical.
const SMMU_ADDRESS: u64 = 1 << 34;

/// Fill `size` bytes of GPU virtual memory at `va` with `pattern`.
fn gpu_fill(ctx: &mut Ctx, inst: u64, va: u64, size: u64, pattern: &[u8]) {
    let mut page = vec![0u8; 0x1000];
    for (i, b) in page.iter_mut().enumerate() {
        *b = pattern[i % pattern.len()];
    }
    let mut done = 0u64;
    while done < size {
        let a = va + done;
        let n = (0x1000 - (a & 0xfff)).min(size - done);
        // Patterns are 1/2/4/8/16 bytes and `a` stays aligned to them.
        if let Some(pa) = gmmu_translate(ctx, inst, a) {
            let o = (a & 0xfff) as usize;
            dma_write(ctx, pa, &page[o..o + n as usize]);
        }
        done += n;
    }
}

/// Write `data` to GPU virtual memory at `va` (unmapped pages: dropped).
pub fn gpu_write(ctx: &mut Ctx, inst: u64, va: u64, data: &[u8]) {
    let mut done = 0usize;
    while done < data.len() {
        let a = va + done as u64;
        let n = ((0x1000 - (a & 0xfff)) as usize).min(data.len() - done);
        if let Some(pa) = gmmu_translate(ctx, inst, a) {
            dma_write(ctx, pa, &data[done..done + n]);
        }
        done += n;
    }
}

/// Read `out.len()` bytes of GPU virtual memory at `va` (unmapped: zero).
#[track_caller]
pub fn gpu_read(ctx: &mut Ctx, inst: u64, va: u64, out: &mut [u8]) {
    let mut done = 0usize;
    while done < out.len() {
        let a = va + done as u64;
        let n = ((0x1000 - (a & 0xfff)) as usize).min(out.len() - done);
        match gmmu_translate(ctx, inst, a) {
            Some(pa) => {
                if fault_trace() {
                    trace_fault(ctx, inst, a, pa, out.len(), std::panic::Location::caller());
                }
                dma_read(ctx, pa, &mut out[done..done + n])
            }
            None => out[done..done + n].fill(0),
        }
        done += n;
    }
}

/// How many of the `len` bytes at `va` are backed by memory: up to the
/// first page the GPU's page tables or the SMMU do not map.
pub fn gpu_mapped_len(ctx: &mut Ctx, inst: u64, va: u64, len: usize) -> usize {
    let mut done = 0usize;
    while done < len {
        let a = va + done as u64;
        let Some(pa) = gmmu_translate(ctx, inst, a) else { break };
        if pa & SMMU_ADDRESS != 0 {
            let Some(pds) = ctx.iommu else { break };
            let iova = pa & (SMMU_ADDRESS - 1);
            if super::mc::smmu_translate(ctx.mem, pds[(iova >> 32) as usize & 3], iova & 0xffff_ffff).is_none() {
                break;
            }
        }
        done += ((0x1000 - (a & 0xfff)) as usize).min(len - done);
    }
    done
}

/// SL_FAULT_TRACE=1: show what the GPU was doing at its first SMMU faults.
fn fault_trace() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SL_FAULT_TRACE").is_ok_and(|v| v == "1"))
}

fn trace_fault(ctx: &mut Ctx, inst: u64, va: u64, pa: u64, len: usize, at: &std::panic::Location) {
    if pa & SMMU_ADDRESS == 0 {
        return;
    }
    let Some(pds) = ctx.iommu else { return };
    let iova = pa & (SMMU_ADDRESS - 1);
    if super::mc::smmu_translate(ctx.mem, pds[(iova >> 32) as usize & 3], iova & 0xffff_ffff).is_some() {
        return;
    }
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let k = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    // Count by the reading line; show each new line (and every 100000th).
    static SEEN: std::sync::Mutex<Option<std::collections::HashMap<String, u64>>> = std::sync::Mutex::new(None);
    let key = format!("{}:{}", at.file(), at.line());
    let mut g = SEEN.lock().unwrap_or_else(|e| e.into_inner());
    let n = g.get_or_insert_with(Default::default).entry(key.clone()).or_default();
    *n += 1;
    if *n == 1 || *n % 100_000 == 0 {
        crate::warn!(
            "GPU fault trace #{}: {} ({} faults there) read of {} bytes, instance {:#x} GPU VA {:#x} -> IOVA {:#x}",
            k, key, n, len, inst, va, iova
        );
    }
}

/// Run a copy engine transfer: line by line in pitch layout, through the
/// GOB layout in block-linear, read and written back whole.
/// A 2D engine blit, nearest texel. Surfaces of the same pixel size are
/// copied as raw bytes; others are not converted (logged once).
pub(crate) fn blit(ctx: &mut Ctx, inst: u64, b: &super::maxwell3d::Blit) {
    let (sbpp, dbpp) = (b.src.bytes_per_pixel() as usize, b.dst.bytes_per_pixel() as usize);
    if sbpp != dbpp {
        static WARNED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
        if !WARNED.swap(true, std::sync::atomic::Ordering::Relaxed) {
            crate::warn!("GPU: 2D blit between formats {:#x} and {:#x} not converted", b.src.format, b.dst.format);
        }
        return;
    }
    let (ssize, dsize) = (b.src.size(), b.dst.size());
    if b.src.va == 0 || b.dst.va == 0 || ssize > 64 << 20 || dsize > 64 << 20 {
        return;
    }
    let mut src = vec![0u8; ssize as usize];
    gpu_read(ctx, inst, b.src.va, &mut src);
    let mut dst = vec![0u8; dsize as usize];
    gpu_read(ctx, inst, b.dst.va, &mut dst);
    let (x0, y0, w, h) = b.dst_rect;
    let (sw, sh) = (b.src.pixels_wide() as i64, b.src.height as i64);
    let (dw, dh) = (b.dst.pixels_wide(), b.dst.height);
    for dy in 0..h {
        let y = y0 + dy;
        if y >= dh {
            break;
        }
        let sy = (b.src_origin.1 + dy as i64 * b.step.1) >> 32;
        if !(0..sh).contains(&sy) {
            continue;
        }
        for dx in 0..w {
            let x = x0 + dx;
            if x >= dw {
                break;
            }
            let sx = (b.src_origin.0 + dx as i64 * b.step.0) >> 32;
            if !(0..sw).contains(&sx) {
                continue;
            }
            let so = b.src.offset(sx as u32, sy as u32) as usize;
            let d = b.dst.offset(x, y) as usize;
            if let (Some(p), true) = (src.get(so..so + sbpp), d + dbpp <= dst.len()) {
                dst[d..d + dbpp].copy_from_slice(p);
            }
        }
    }
    gpu_write(ctx, inst, b.dst.va, &dst);
}

fn copy(ctx: &mut Ctx, inst: u64, c: &super::maxwell3d::Copy) {
    let lines = c.lines.max(1);
    // With remapping the line length counts elements.
    let (src_len, len) = match &c.remap {
        Some(m) => (c.len * m.src_bpp(), c.len * m.dst_bpp()),
        None => (c.len, c.len),
    };
    let mut src = vec![0u8; c.src.span(src_len, lines) as usize];
    let reads_src = c.remap.is_none_or(|m| m.dst[..m.dst_comps as usize].iter().any(|&d| d < 4));
    if reads_src {
        gpu_read(ctx, inst, c.src.va, &mut src);
    }
    let mut dst = vec![0u8; c.dst.span(len, lines) as usize];
    if c.dst.pitch.is_none() || c.dst.pitch.is_some_and(|p| p != len) || c.remap.is_some_and(|m| m.dst.contains(&6)) {
        // Bytes between the lines (or GOB) stay as they are.
        gpu_read(ctx, inst, c.dst.va, &mut dst);
    }
    if let Some(m) = c.remap.filter(|m| !m.is_identity()) {
        // Element by element, component by component.
        let (cs, sb, db) = (m.size, m.src_bpp(), m.dst_bpp());
        let consts = [m.consts[0].to_le_bytes(), m.consts[1].to_le_bytes()];
        for y in 0..lines {
            for e in 0..c.len {
                for i in 0..m.dst_comps {
                    let sel = m.dst[i as usize];
                    let d = c.dst.offset(e * db + i * cs, y) as usize;
                    let Some(out) = dst.get_mut(d..d + cs as usize) else { continue };
                    match sel {
                        0..=3 => {
                            let so = c.src.offset(e * sb + sel as u32 * cs, y) as usize;
                            if let Some(v) = src.get(so..so + cs as usize) {
                                out.copy_from_slice(v);
                            }
                        }
                        4 | 5 => out.copy_from_slice(&consts[sel as usize - 4][..cs as usize]),
                        _ => {}
                    }
                }
            }
        }
        gpu_write(ctx, inst, c.dst.va, &dst);
        release_copy_semaphore(ctx, inst, c);
        return;
    }
    for y in 0..lines {
        // 16-byte runs are contiguous in both layouts.
        let mut x = 0;
        while x < len {
            let n = (16 - (x % 16)).min(len - x) as usize;
            let (so, d) = (c.src.offset(x, y) as usize, c.dst.offset(x, y) as usize);
            if let (Some(s), Some(d)) = (src.get(so..so + n), dst.get_mut(d..d + n)) {
                d.copy_from_slice(s);
            }
            x += n as u32;
        }
    }
    gpu_write(ctx, inst, c.dst.va, &dst);
    release_copy_semaphore(ctx, inst, c);
}

/// GPU memory through this channel's page tables, for compute grids.
struct ChannelMem<'a, 'b> {
    ctx: &'a mut Ctx<'b>,
    inst: u64,
}

impl super::compute::GpuMem for ChannelMem<'_, '_> {
    fn read(&mut self, va: u64, out: &mut [u8]) {
        gpu_read(self.ctx, self.inst, va, out);
    }
    fn write(&mut self, va: u64, data: &[u8]) {
        gpu_write(self.ctx, self.inst, va, data);
    }
}

/// Run a compute launch (see `compute`).
fn compute(ctx: &mut Ctx, inst: u64, regs: &[u32]) {
    use super::compute::{self, Launch};
    let qmd_va = (regs[compute::LAUNCH_DESC_ADDRESS] as u64) << 8;
    let mut raw = [0u8; 256];
    gpu_read(ctx, inst, qmd_va, &mut raw);
    let qmd: [u32; 64] = std::array::from_fn(|k| u32::from_le_bytes(raw[4 * k..4 * k + 4].try_into().unwrap()));
    let launch = Launch::new(&qmd, regs);
    let mut mem = ChannelMem { ctx, inst };
    let code = compute::read_program(&mut mem, launch.program);
    let prog = super::shader::Program::new(code);
    static LOGGED: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let k = LOGGED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    if k < 16 || k.is_power_of_two() {
        let mut names: Vec<&str> = prog.insns().filter_map(|(_, n)| n).collect();
        names.sort_unstable();
        names.dedup();
        crate::info!(
            "GPU compute #{}: grid {:?} x block {:?}, program {:#x} ({} words: {}), shared {} bytes, cbufs {:x?}",
            k, launch.grid, launch.block, launch.program, prog.code.len(), names.join(" "), launch.shared_bytes, launch.cbufs
        );
    }
    compute::run(&mut mem, &launch, &prog);
}

fn release_copy_semaphore(ctx: &mut Ctx, inst: u64, c: &super::maxwell3d::Copy) {
    if let Some((va, payload, four)) = c.semaphore {
        let mut data = payload.to_le_bytes().to_vec();
        if four {
            data.extend_from_slice(&0u32.to_le_bytes());
            data.extend_from_slice(&(ctx.clock.us() * 1000).to_le_bytes());
        }
        gpu_write(ctx, inst, va, &data);
    }
}

/// Clear depth and/or stencil of a zeta buffer: one fill when every byte
/// of each pixel changes, otherwise read, change and write back (the
/// pixels' component layout does not depend on the tiling).
fn clear_zeta(ctx: &mut Ctx, inst: u64, rt: &super::maxwell3d::RenderTarget, depth: Option<f32>, stencil: Option<(u8, u8)>) {
    use super::zeta;
    let whole = depth.is_some() == zeta::has_depth(rt.format)
        && stencil.is_none_or(|(_, m)| m == 0xff)
        && stencil.is_some() == zeta::has_stencil(rt.format);
    let size = rt.size();
    if whole {
        let p = zeta::pattern(rt.format, depth.unwrap_or(0.0), stencil.map_or(0, |s| s.0));
        gpu_fill(ctx, inst, rt.va, size, &p);
        return;
    }
    let bpp = zeta::bytes_per_pixel(rt.format) as usize;
    let mut buf = vec![0u8; size as usize];
    gpu_read(ctx, inst, rt.va, &mut buf);
    for px in buf.chunks_exact_mut(bpp) {
        let s = stencil.map(|(v, m)| {
            let old = zeta::read(rt.format, px).1;
            (v & m) | (old & !m)
        });
        zeta::write(rt.format, px, depth, s);
    }
    gpu_write(ctx, inst, rt.va, &buf);
}

/// SL_GPU_KICK_LOG: log channel kicks, their entries, syncpoint increments
/// and semaphore releases.
fn kick_log() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SL_GPU_KICK_LOG").is_some())
}

impl GpuBack {
    fn run_actions(&mut self, inst: u64, ctx: &mut Ctx) {
        for a in std::mem::take(&mut self.engines.actions) {
            note_write(&a);
            // What the host GPU drew must be in memory before other engines
            // read or write it there.
            match &a {
                super::maxwell3d::Action::Fill { va, size, .. } => self.renderer.flush_resident(ctx, Some((*va, *size))),
                super::maxwell3d::Action::Copy(c) => {
                    let len = c.len as u64 * c.remap.map_or(1, |m| m.dst_bpp().max(m.src_bpp()) as u64);
                    self.renderer.flush_resident(ctx, Some((c.src.va, c.src.span(len as u32, c.lines.max(1)))));
                    self.renderer.flush_resident(ctx, Some((c.dst.va, c.dst.span(len as u32, c.lines.max(1)))));
                }
                super::maxwell3d::Action::Compute { .. } => self.renderer.flush_resident(ctx, None),
                super::maxwell3d::Action::ClearZeta { rt, .. } => self.renderer.flush_resident(ctx, Some((rt.va, rt.size()))),
                super::maxwell3d::Action::Blit(b) => {
                    self.renderer.flush_resident(ctx, Some((b.src.va, b.src.size())));
                    self.renderer.flush_resident(ctx, Some((b.dst.va, b.dst.size())));
                }
                _ => {}
            }
            let part = match &a {
                super::maxwell3d::Action::Fill { .. } => T_FILLS,
                super::maxwell3d::Action::Draw { .. } => T_DRAWS,
                super::maxwell3d::Action::Copy(_) => T_COPIES,
                super::maxwell3d::Action::Compute { .. } => T_COMPUTE,
                super::maxwell3d::Action::ClearZeta { .. } => T_ZETA,
                super::maxwell3d::Action::Blit(_) => T_BLITS,
            };
            let _time = TimeOn(part, std::time::Instant::now());
            match a {
                // A pattern as long as the fill is data (constant buffer
                // uploads): write it as is.
                super::maxwell3d::Action::Fill { va, size, pattern } if pattern.len() as u64 == size => gpu_write(ctx, inst, va, &pattern),
                super::maxwell3d::Action::Fill { va, size, pattern } => {
                    gpu_fill(ctx, inst, va, size, &pattern);
                    self.renderer.after_fill(ctx, va, size, &pattern);
                }
                super::maxwell3d::Action::Draw { regs, cbufs, instance } => self.renderer.draw(ctx, inst, &regs, &cbufs, instance),
                super::maxwell3d::Action::Copy(c) => copy(ctx, inst, &c),
                super::maxwell3d::Action::Compute { regs } => compute(ctx, inst, &regs),
                super::maxwell3d::Action::ClearZeta { rt, depth, stencil } => clear_zeta(ctx, inst, &rt, depth, stencil),
                super::maxwell3d::Action::Blit(b) => blit(ctx, inst, &b),
            }
        }
        if std::mem::take(&mut self.engines.overlay_drawn) {
            self.overlay_us = ctx.clock.us();
        }
    }

    /// The last render target, de-tiled to RGB (width, height, pixels).
    pub fn render_target_rgb(&self, ctx: &mut Ctx) -> Option<(u32, u32, Vec<u8>)> {
        let (rt, inst) = self.engines.last_rt?;
        Self::target_rgb(ctx, rt, inst)
    }

    /// The screen as last drawn, de-tiled to RGB: the last drawn layer,
    /// with the overlay layer (notifications) blended over it while it is
    /// being drawn. (On hardware the layers are composited by VIC, which
    /// is not emulated.)
    pub fn draw_target_rgb(&mut self, ctx: &mut Ctx) -> Option<(u32, u32, Vec<u8>)> {
        // A target whose address space is gone (its process exited) is
        // forgotten rather than read through stale page tables.
        let mapped = |ctx: &mut Ctx, t: Option<(super::maxwell3d::RenderTarget, u64)>| {
            t.filter(|(rt, inst)| gmmu_translate(ctx, *inst, rt.va).is_some())
        };
        self.engines.last_draw_rt = mapped(ctx, self.engines.last_draw_rt);
        self.engines.last_overlay_rt = mapped(ctx, self.engines.last_overlay_rt);
        let overlay = self.engines.last_overlay_rt.filter(|_| ctx.clock.us().saturating_sub(self.overlay_us) < 500_000);
        let Some((rt, inst)) = self.engines.last_draw_rt else {
            let (rt, inst) = overlay?;
            return Self::target_rgb(ctx, rt, inst);
        };
        let (w, h, mut rgb) = Self::target_rgb(ctx, rt, inst)?;
        if let Some((ort, oinst)) = overlay.filter(|(o, _)| o.pixels_wide() == w && o.height == h) {
            let mut raw = vec![0u8; ort.size() as usize];
            gpu_read(ctx, oinst, ort.va, &mut raw);
            let bpp = ort.bytes_per_pixel() as usize;
            for y in 0..h {
                for x in 0..w {
                    let o = ort.offset(x, y) as usize;
                    let Some(p) = raw.get(o..o + bpp) else { continue };
                    let a = super::maxwell3d::alpha(ort.format, p) as u32;
                    if a == 0 {
                        continue;
                    }
                    // Premultiplied alpha, as the layers are.
                    let c = super::maxwell3d::to_rgb(ort.format, p);
                    let d = ((y * w + x) * 3) as usize;
                    for k in 0..3 {
                        rgb[d + k] = (c[k] as u32 + rgb[d + k] as u32 * (255 - a) / 255).min(255) as u8;
                    }
                }
            }
        }
        Some((w, h, rgb))
    }

    fn target_rgb(ctx: &mut Ctx, rt: super::maxwell3d::RenderTarget, inst: u64) -> Option<(u32, u32, Vec<u8>)> {
        let mut raw = vec![0u8; rt.size() as usize];
        gpu_read(ctx, inst, rt.va, &mut raw);
        let (w, h, bpp) = (rt.pixels_wide(), rt.height, rt.bytes_per_pixel() as usize);
        let mut rgb = Vec::with_capacity((w * h * 3) as usize);
        for y in 0..h {
            for x in 0..w {
                let o = rt.offset(x, y) as usize;
                let p = raw.get(o..o + bpp).unwrap_or(&[0; 16][..bpp]);
                rgb.extend_from_slice(&super::maxwell3d::to_rgb(rt.format, p));
            }
        }
        Some((w, h, rgb))
    }
}

/// The physical address behind GPU virtual address `va` (GMMU, then the
/// SMMU for translated apertures).
pub fn gpu_phys(ctx: &mut Ctx, inst: u64, va: u64) -> Option<u64> {
    let a = gmmu_translate(ctx, inst, va)?;
    if a & SMMU_ADDRESS == 0 {
        return Some(a);
    }
    let a = a & (SMMU_ADDRESS - 1);
    match ctx.iommu {
        None => Some(a),
        Some(pds) => super::mc::smmu_translate(ctx.mem, pds[(a >> 32) as usize & 3], a & 0xffff_ffff),
    }
}

fn dma_read(ctx: &mut Ctx, addr: u64, out: &mut [u8]) {
    if addr & SMMU_ADDRESS != 0 {
        ctx.dma_read(addr & (SMMU_ADDRESS - 1), out);
    } else {
        ctx.mem.read_bytes(addr, out);
    }
}

fn dma_write(ctx: &mut Ctx, addr: u64, data: &[u8]) {
    if addr & SMMU_ADDRESS != 0 {
        ctx.dma_write(addr & (SMMU_ADDRESS - 1), data);
    } else {
        ctx.mem.write_bytes(addr, data);
    }
}

/// nvgpu unit names by register offset, for the access log.
const UNITS: &[(u32, u32, &str)] = &[
    (0x00_0000, 0x00_1000, "PMC"),
    (0x00_1000, 0x00_2000, "PBUS"),
    (0x00_2000, 0x00_4000, "PFIFO"),
    (0x00_9000, 0x00_a000, "PTIMER"),
    (0x02_0000, 0x02_1000, "THERM"),
    (0x02_1000, 0x02_2000, "FUSE"),
    (0x02_2000, 0x02_3000, "TOP"),
    (0x04_0000, 0x05_0000, "PBDMA"),
    (0x07_0000, 0x07_1000, "FLUSH"),
    (0x10_0c00, 0x10_0e00, "FB MMU"),
    (0x10_0000, 0x10_1000, "PFB"),
    (0x10_a000, 0x10_b000, "PMU falcon"),
    (0x12_0000, 0x12_3000, "PRI ring"),
    (0x13_7000, 0x13_8000, "TRIM"),
    (0x14_0000, 0x18_0000, "LTC"),
    (0x40_9000, 0x40_a000, "FECS falcon"),
    (0x41_a000, 0x41_b000, "GPCCS falcon"),
    (0x40_0000, 0x60_0000, "PGRAPH"),
    (0x70_0000, 0x80_0000, "PRAMIN"),
    (0x80_0000, 0x81_0000, "PCCSR"),
];

fn unit(off: u32) -> &'static str {
    UNITS.iter().find(|(lo, hi, _)| (*lo..*hi).contains(&off)).map(|u| u.2).unwrap_or("?")
}

pub struct Gpu {
    regs: RegFile,
    polls: PollBreaker,
    /// Registers accessed so far (each is logged on its first access).
    seen: HashSet<u32>,
    /// FECS methods seen so far (each is logged on its first use).
    fecs_methods: HashSet<u32>,
    /// Syncpoint increments for host1x (drained by the bus).
    pub syncpt_incrs: Vec<u32>,
    /// The command processor and renderer.
    back: Arc<Mutex<GpuBack>>,
    /// The thread running `back` (SL_GPU_THREAD=1), started on the first
    /// kick.
    worker: Option<Worker>,
    /// The last screen `draw_target_rgb` returned, shown again while the
    /// worker is busy.
    last_screen: Option<(u32, u32, Vec<u8>)>,
}

/// The GPU's command processing: pushbuffers, engines and the renderer.
/// With SL_GPU_THREAD=1 it runs on its own thread while the CPUs go on.
pub struct GpuBack {
    /// Syncpoint increments for host1x (moved to `Gpu::syncpt_incrs`).
    syncpt_incrs: Vec<u32>,
    /// Per channel: the last method arguments (method -> value).
    chan_state: super::FxMap<(u32, u32), u32>,
    /// Engine methods seen so far (logged once each).
    methods_seen: HashSet<(u32, u32, u32)>,
    /// Unmapped BAR1 pages warned about.
    bar1_seen: HashSet<u32>,
    /// Engines bound to the channels' subchannels (Maxwell 3D, ...).
    pub engines: super::maxwell3d::Engines,
    pub renderer: super::gpu3d::Renderer,
    /// When the overlay layer was last drawn (emulated µs).
    overlay_us: u64,
}

// SAFETY: the renderer holds compiled shader code (raw pointers to
// executable memory) that it owns; GpuBack is only ever used by one thread
// at a time, behind its mutex.
unsafe impl Send for GpuBack {}

/// The registers a kick needs, as they were when the driver kicked.
#[derive(Clone, Copy)]
struct KickRegs {
    /// PCCSR_CHANNEL_INST of the channel.
    ccsr: u32,
    bar1_base: u32,
    bar1_block: u32,
}

/// A kick for the worker thread.
struct Job {
    ch: u32,
    put: u32,
    regs: KickRegs,
    iommu: Option<[u64; 4]>,
    clock: Clock,
    mem: MemPtr,
}

/// Guest memory, shared with the worker thread. The CPU thread keeps
/// running while the worker reads and writes guest memory, as on hardware:
/// DRAM chunks are allocated atomically, the watched-page bitmaps are
/// atomic and each thread has its own GPU translation cache; everything
/// else the GPU touches is plain guest memory, whose concurrent use the
/// guest orders with syncpoints and semaphores.
struct MemPtr(*mut super::PhysMem);
// SAFETY: see above.
unsafe impl Send for MemPtr {}

struct Worker {
    /// None once stopped.
    tx: Option<std::sync::mpsc::Sender<Job>>,
    thread: Option<std::thread::JoinHandle<()>>,
    shared: Arc<WorkerShared>,
    /// `shared.done` when last polled.
    seen_done: u64,
}

/// Host time of the GPU's command processing by part (ns): see the T_*
/// indices. Parts nest in kicks (T_KICKS is the whole of each kick).
pub static THREAD_NS: [std::sync::atomic::AtomicU64; 9] = [const { std::sync::atomic::AtomicU64::new(0) }; 9];
pub const T_KICKS: usize = 0;
pub const T_MACROS: usize = 1;
pub const T_FILLS: usize = 2;
pub const T_DRAWS: usize = 3;
pub const T_COPIES: usize = 4;
pub const T_COMPUTE: usize = 5;
pub const T_ZETA: usize = 6;
pub const T_BLITS: usize = 7;
/// Collecting write-backs before a kick's syncpoints are reported.
pub const T_SYNC_WB: usize = 8;

/// Adds the time since `.1` to THREAD_NS[.0] when dropped.
pub struct TimeOn(pub usize, pub std::time::Instant);

impl Drop for TimeOn {
    fn drop(&mut self) {
        THREAD_NS[self.0].fetch_add(self.1.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Host time the CPU thread spent waiting for the worker (ns).
pub static WAIT_NS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

struct Defer<F: FnMut()>(F);
impl<F: FnMut()> Drop for Defer<F> {
    fn drop(&mut self) {
        (self.0)()
    }
}

#[derive(Default)]
struct WorkerShared {
    /// Kicks submitted and not yet done.
    pending: Mutex<usize>,
    idle: std::sync::Condvar,
    busy: std::sync::atomic::AtomicBool,
    /// Kicks finished so far.
    done: std::sync::atomic::AtomicU64,
    /// Syncpoint increments of finished kicks.
    incrs: Mutex<Vec<u32>>,
}

impl Worker {
    fn start(back: Arc<Mutex<GpuBack>>) -> Worker {
        let (tx, rx) = std::sync::mpsc::channel::<Job>();
        let shared = Arc::new(WorkerShared::default());
        let sh = shared.clone();
        let thread = std::thread::Builder::new()
            .name("gpu".into())
            .spawn(move || {
                super::ON_GPU_WORKER.with(|w| w.set(true));
                // What the last job ran against: when no job comes for a
                // while, the started write-backs are collected with it (so
                // the last frame reaches memory without another kick).
                let mut last: Option<(MemPtr, Clock, Option<[u64; 4]>)> = None;
                loop {
                    let job = match rx.recv_timeout(std::time::Duration::from_millis(2)) {
                        Ok(job) => job,
                        Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                            if let Some((mem, clock, iommu)) = &last {
                                let mut b = back.lock().unwrap();
                                // SAFETY: see MemPtr.
                                let mem = unsafe { &mut *mem.0 };
                                let mut sig = super::Signals::default();
                                let mut ctx = Ctx { mem, clock, sig: &mut sig, cpu: super::REQ_DMA, iommu: *iommu };
                                b.renderer.finish_pending_all(&mut ctx);
                            }
                            continue;
                        }
                        Err(_) => break,
                    };
                    last = Some((MemPtr(job.mem.0), job.clock.clone(), job.iommu));
                    let incrs = {
                        let mut b = back.lock().unwrap();
                        // SAFETY: see MemPtr.
                        let mem = unsafe { &mut *job.mem.0 };
                        let mut sig = super::Signals::default();
                        let mut ctx = Ctx { mem, clock: &job.clock, sig: &mut sig, cpu: super::REQ_DMA, iommu: job.iommu };
                        b.kick(job.ch, job.put, job.regs, &mut ctx);
                        let incrs = std::mem::take(&mut b.syncpt_incrs);
                        // A syncpoint tells the guest the kick's drawing is
                        // done (vi then scans the buffer out): its pixels
                        // must be in memory first, not just on their way
                        // back from the host GPU (else a frame shows the
                        // buffer as it was cleared: black flicker).
                        if !incrs.is_empty() && crate::log::flag("SL_GPU_SYNC_WB", true) {
                            let _time = TimeOn(T_SYNC_WB, std::time::Instant::now());
                            b.renderer.finish_pending_all(&mut ctx);
                        }
                        incrs
                    };
                    sh.incrs.lock().unwrap().extend(incrs);
                    sh.done.fetch_add(1, std::sync::atomic::Ordering::Release);
                    let mut p = sh.pending.lock().unwrap();
                    *p -= 1;
                    if *p == 0 {
                        sh.busy.store(false, std::sync::atomic::Ordering::Release);
                        sh.idle.notify_all();
                    }
                }
            })
            .expect("GPU worker thread");
        crate::info!("GPU: command processing runs on its own thread (SL_GPU_THREAD=1)");
        Worker { tx: Some(tx), thread: Some(thread), shared, seen_done: 0 }
    }

    fn submit(&self, job: Job) {
        *self.shared.pending.lock().unwrap() += 1;
        self.shared.busy.store(true, std::sync::atomic::Ordering::Release);
        self.tx.as_ref().expect("GPU worker stopped").send(job).expect("GPU worker gone");
    }

    /// Finish the queued kicks and end the thread (before the memory it
    /// works on goes away).
    fn stop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    fn wait_idle(&self) {
        let t = std::time::Instant::now();
        let _time = Defer(|| {
            WAIT_NS.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
        });
        let mut p = self.shared.pending.lock().unwrap();
        while *p != 0 {
            p = self.shared.idle.wait(p).unwrap();
        }
    }
}

impl Gpu {
    pub const BASE: u64 = 0x5700_0000;

    pub fn new() -> Gpu {
        Gpu {
            regs: RegFile::default(),
            polls: PollBreaker::default(),
            seen: HashSet::default(),
            fecs_methods: HashSet::default(),
            syncpt_incrs: Vec::new(),
            back: Arc::new(Mutex::new(GpuBack {
                syncpt_incrs: Vec::new(),
                chan_state: Default::default(),
                methods_seen: HashSet::default(),
                bar1_seen: HashSet::default(),
                engines: Default::default(),
                renderer: Default::default(),
                overlay_us: 0,
            })),
            worker: None,
            last_screen: None,
        }
    }

    /// The command processor and renderer (waits for the worker thread's
    /// current kick to finish).
    pub fn back(&self) -> std::sync::MutexGuard<'_, GpuBack> {
        self.back.lock().unwrap()
    }

    /// Is the worker thread still processing kicks?
    pub fn busy(&self) -> bool {
        self.worker.as_ref().is_some_and(|w| w.shared.busy.load(std::sync::atomic::Ordering::Acquire))
    }

    /// Stop the worker thread (machine teardown: guest memory is about to go).
    pub fn stop_worker(&mut self) {
        if let Some(w) = self.worker.as_mut() {
            w.stop();
        }
        self.worker = None;
    }

    /// Wait until the worker thread has processed every kick.
    pub fn wait_idle(&self) {
        if let Some(w) = &self.worker {
            w.wait_idle();
        }
    }

    /// Collect the syncpoint increments of the kicks the worker finished.
    pub fn poll(&mut self) {
        if let Some(w) = &self.worker {
            self.syncpt_incrs.append(&mut w.shared.incrs.lock().unwrap());
        }
    }

    /// Has the worker finished kicks since the last call? (Cheap; the
    /// machine checks it every slice and then has syncpoints updated.)
    pub fn finished_work(&mut self) -> bool {
        let Some(w) = &mut self.worker else { return false };
        let done = w.shared.done.load(std::sync::atomic::Ordering::Acquire);
        std::mem::replace(&mut w.seen_done, done) != done
    }

    /// The last render target, de-tiled to RGB (width, height, pixels).
    pub fn render_target_rgb(&self, ctx: &mut Ctx) -> Option<(u32, u32, Vec<u8>)> {
        self.back().render_target_rgb(ctx)
    }

    /// The screen as last drawn (see `GpuBack::draw_target_rgb`). While the
    /// worker thread is drawing, the previous screen.
    pub fn draw_target_rgb(&mut self, ctx: &mut Ctx) -> Option<(u32, u32, Vec<u8>)> {
        let Ok(mut b) = self.back.try_lock() else { return self.last_screen.clone() };
        let s = b.draw_target_rgb(ctx);
        drop(b);
        self.last_screen = s.clone();
        s
    }

    /// Level of the non-stall interrupt.
    pub fn nonstall_line(&self) -> bool {
        self.regs.get(FIFO_INTR_RUNLIST) != 0
    }

    fn note(&mut self, off: u32, what: &str, v: u32) {
        if self.seen.insert(off) {
            crate::debug!("GPU {} {:#08x} ({}) {:#x}", what, off, unit(off), v);
        } else {
            crate::trace!("GPU {} {:#08x} ({}) {:#x}", what, off, unit(off), v);
        }
    }
}

impl Default for Gpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Gpu {
    fn fecs_mailbox(&self, i: u32) -> u32 {
        self.regs.get(FECS_MAILBOX + 4 * i)
    }

    fn set_fecs_mailbox(&mut self, i: u32, v: u32) {
        self.regs.set(FECS_MAILBOX + 4 * i, v);
    }

    /// The FECS firmware's answer to a method (nvgpu's
    /// gr_gk20a_submit_fecs_method_op and the waits that follow it).
    fn fecs_method(&mut self, method: u32) {
        if self.fecs_methods.insert(method) {
            crate::debug!("GPU: FECS method {:#x} (data {:#x})", method, self.regs.get(FECS_METHOD_PUSH - 4));
        }
        match method {
            // discover golden / zcull / pm / reglist image size
            0x10 => self.set_fecs_mailbox(0, GOLDEN_IMAGE_SIZE),
            0x16 => self.set_fecs_mailbox(0, ZCULL_IMAGE_SIZE),
            0x25 => self.set_fecs_mailbox(0, PM_IMAGE_SIZE),
            0x30 => self.set_fecs_mailbox(0, REGLIST_IMAGE_SIZE),
            // set reglist bind instance / virtual address
            0x31 | 0x32 => self.set_fecs_mailbox(0, 1),
            // bind pointer: done
            0x03 => self.set_fecs_mailbox(0, self.fecs_mailbox(0) | 0x10),
            // golden context save / restore: pass
            0x09 | 0x15 => self.set_fecs_mailbox(0, self.fecs_mailbox(0) | 1),
            // stop / start context switching, halt pipeline: pass (mailbox 1)
            0x38 | 0x39 | 0x04 => self.set_fecs_mailbox(1, 1),
            // set watchdog timeout: no answer
            0x21 => {}
            _ => self.set_fecs_mailbox(0, 1),
        }
    }

    /// A BAR0 register write (no memory access needed).
    fn store(&mut self, off: u32, val: u32) {
        self.note(off, "w", val);
        self.polls.write();
        let read_only = off == NV_PMC_BOOT_0
            || off == FIFO_PBDMA_MAP0
            || (DEVICE_INFO..DEVICE_INFO + 4 * DEVICE_INFO_ENTRIES).contains(&off)
            || TOPOLOGY.iter().any(|t| t.0 == off);
        if !read_only && off != FIFO_INTR_RUNLIST {
            self.regs.set(off, val);
        }
        match off {
            FIFO_RUNLIST_SUBMIT => {
                self.regs.set(FIFO_INTR_RUNLIST, self.regs.get(FIFO_INTR_RUNLIST) | val);
                self.regs.set(RUNLIST_BUSY, 0);
            }
            FIFO_INTR_RUNLIST => self.regs.set(off, self.regs.get(off) & !val),
            FECS_CPUCTL | FECS_CPUCTL_ALIAS if val & FALCON_CPUCTL_START != 0 => {
                // The context switch firmware has initialised.
                crate::debug!("GPU: FECS started");
                self.set_fecs_mailbox(0, 1);
            }
            FECS_METHOD_PUSH => self.fecs_method(val & 0xfff),
            o if (FECS_MAILBOX_CLEAR..FECS_MAILBOX_CLEAR + 0x40).contains(&o) => {
                let i = (o - FECS_MAILBOX_CLEAR) / 4;
                self.set_fecs_mailbox(i, self.fecs_mailbox(i) & !val);
            }
            o if (FECS_MAILBOX_SET..FECS_MAILBOX_SET + 0x40).contains(&o) => {
                let i = (o - FECS_MAILBOX_SET) / 4;
                self.set_fecs_mailbox(i, self.fecs_mailbox(i) | val);
            }
            _ => {}
        }
    }

    /// The channel whose USERD GP_PUT is at BAR1 offset `off`, if it is one.
    fn userd_gp_put(&self, off: u32) -> Option<u32> {
        let base = self.regs.get(FIFO_BAR1_BASE);
        if base & (1 << 28) == 0 {
            return None;
        }
        let rel = off.checked_sub((base & 0x0fff_ffff) << 12)?;
        (rel < USERD_CHANNELS * USERD_SIZE && rel % USERD_SIZE == USERD_GP_PUT).then_some(rel / USERD_SIZE)
    }

    /// The driver added GPFIFO entries to channel `ch` (up to `put`): run
    /// them, here or on the worker thread.
    fn kick(&mut self, ch: u32, put: u32, ctx: &mut Ctx) {
        let regs = KickRegs {
            ccsr: self.regs.get(CCSR_CHANNEL_INST + 8 * ch),
            bar1_base: self.regs.get(FIFO_BAR1_BASE),
            bar1_block: self.regs.get(BUS_BAR1_BLOCK),
        };
        static THREAD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if self.worker.is_none() && *THREAD.get_or_init(|| crate::log::flag("SL_GPU_THREAD", !cfg!(test))) {
            self.worker = Some(Worker::start(self.back.clone()));
        }
        match &self.worker {
            Some(w) => w.submit(Job {
                ch,
                put,
                regs,
                iommu: ctx.iommu,
                clock: ctx.clock.clone(),
                mem: MemPtr(ctx.mem as *mut _),
            }),
            None => {
                let mut b = self.back.lock().unwrap();
                b.kick(ch, put, regs, ctx);
                self.syncpt_incrs.append(&mut b.syncpt_incrs);
            }
        }
    }
}

impl GpuBack {
    /// Run the GPFIFO entries the driver added to channel `ch` (up to
    /// `put`), then report them done in USERD GP_GET.
    fn kick(&mut self, ch: u32, put: u32, regs: KickRegs, ctx: &mut Ctx) {
        let _time = TimeOn(T_KICKS, std::time::Instant::now());
        let ccsr = regs.ccsr;
        if ccsr & (1 << 31) == 0 {
            crate::warn!("GPU: channel {} kicked but not bound", ch);
            return;
        }
        let inst = ((ccsr & 0x0fff_ffff) as u64) << 12;
        // The previous kick's started write-backs reach memory now.
        self.renderer.finish_pending_all(ctx);
        let rd32 = |ctx: &mut Ctx, a: u64| {
            let mut b = [0u8; 4];
            dma_read(ctx, a, &mut b);
            u32::from_le_bytes(b)
        };
        let (lo, hi) = (rd32(ctx, inst + 18 * 4), rd32(ctx, inst + 19 * 4));
        let gp_base = (lo & !7) as u64 | ((hi & 0xff) as u64) << 32;
        let entries = 1u32 << ((hi >> 16) & 0x1f);
        let userd = ((regs.bar1_base & 0x0fff_ffff) << 12) + ch * USERD_SIZE;
        let Some(get_addr) = bar1_address(regs.bar1_block, userd + USERD_GP_GET, ctx, &mut self.bar1_seen) else { return };
        let mut get = rd32(ctx, get_addr) % entries;
        let put = put % entries;
        if kick_log() {
            crate::info!("GPU kick: channel {} entries {}..{} of {}", ch, get, put, entries);
        }
        while get != put {
            let mut e = [0u8; 8];
            if let Some(a) = gmmu_translate(ctx, inst, gp_base + get as u64 * 8) {
                dma_read(ctx, a, &mut e);
            }
            let w0 = u32::from_le_bytes(e[0..4].try_into().unwrap());
            let w1 = u32::from_le_bytes(e[4..8].try_into().unwrap());
            let pb = (w0 & !3) as u64 | ((w1 & 0xff) as u64) << 32;
            let words = (w1 >> 10) & 0x1f_ffff;
            if kick_log() {
                crate::info!("GPU kick:   entry {:#x} {} words (flags {:#x})", pb, words, w1 & 0x8000_0300);
            }
            self.run_pushbuffer(ch, inst, pb, words, ctx);
            get = (get + 1) % entries;
        }
        // The kick's draws are in memory before anyone sees it complete.
        self.renderer.flush_resident(ctx, None);
        dma_write(ctx, get_addr, &get.to_le_bytes());
    }

    /// Decode a pushbuffer segment: method headers and their arguments.
    fn run_pushbuffer(&mut self, ch: u32, inst: u64, va: u64, words: u32, ctx: &mut Ctx) {
        let mut buf = vec![0u8; words as usize * 4];
        // Pages may map anywhere: translate page by page.
        let mut done = 0usize;
        while done < buf.len() {
            let a = va + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(buf.len() - done);
            match gmmu_translate(ctx, inst, a) {
                Some(pa) => dma_read(ctx, pa, &mut buf[done..done + n]),
                None => {
                    crate::warn!("GPU: channel {} pushbuffer at {:#x} not mapped", ch, a);
                    return;
                }
            }
            done += n;
        }
        let w: Vec<u32> = buf.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
        let mut i = 0;
        while i < w.len() {
            let h = w[i];
            i += 1;
            let method = h & 0xfff;
            let sub = (h >> 13) & 7;
            let count = ((h >> 16) & 0x1fff) as usize;
            match h >> 29 {
                // Incrementing, non-incrementing, increment once.
                1 | 3 | 5 => {
                    for k in 0..count.min(w.len() - i) {
                        let m = match h >> 29 {
                            1 => method + k as u32,
                            3 => method,
                            _ => method + (k > 0) as u32,
                        };
                        self.method(ch, inst, sub, m, w[i + k], ctx);
                    }
                    i += count;
                }
                // Immediate data in the header.
                4 => self.method(ch, inst, sub, method, count as u32, ctx),
                _ => {}
            }
        }
        // A macro call ends with its pushbuffer.
        self.engines.flush(ch, inst);
        self.run_actions(inst, ctx);
    }

    /// One method write to a subchannel.
    fn method(&mut self, ch: u32, inst: u64, sub: u32, m: u32, v: u32, ctx: &mut Ctx) {
        self.chan_state.insert((ch, m), v);
        if crate::log::enabled(crate::log::Level::Debug) && self.methods_seen.insert((ch, sub, m)) {
            crate::debug!("GPU: channel {} subchannel {} method {:#x} = {:#x}", ch, sub, m * 4, v);
        }
        let arg = |g: &Self, k: u32| g.chan_state.get(&(ch, k)).copied().unwrap_or(0);
        if m == 0 || m >= 0x40 {
            self.engines.method(ch, inst, sub, m, v);
            self.run_actions(inst, ctx);
        }
        match m {
            // SyncpointB: [0] increment, [15:8] syncpoint (A holds the payload).
            HOST_SYNCPOINT_B if v & 1 == 1 => self.syncpt_incrs.push((v >> 8) & 0xff),
            // Semaphore D: operation [1:0] (1 acquire, 2 release).
            HOST_SEMAPHORE_D if v & 3 == 2 => {
                let va = (arg(self, HOST_SEMAPHORE_A) as u64 & 0xff) << 32 | arg(self, HOST_SEMAPHORE_A + 1) as u64;
                let payload = arg(self, HOST_SEMAPHORE_A + 2);
                if let Some(a) = gmmu_translate(ctx, inst, va) {
                    dma_write(ctx, a, &payload.to_le_bytes());
                }
            }
            // SyncptAction: [11:0] syncpoint, [20] increment.
            ENGINE_SYNCPT_ACTION if v & (1 << 20) != 0 => {
                if kick_log() {
                    crate::info!("GPU kick:   channel {} syncpoint {} increment", ch, v & 0xfff);
                }
                self.syncpt_incrs.push(v & 0xfff)
            }
            // SetReportSemaphore D: [1:0] operation (0 release), [28] one word
            // (else four words: payload, 0, 64-bit timestamp).
            ENGINE_REPORT_SEMAPHORE_D if v & 3 == 0 => {
                let va = (arg(self, ENGINE_REPORT_SEMAPHORE_A) as u64 & 0xff) << 32
                    | arg(self, ENGINE_REPORT_SEMAPHORE_A + 1) as u64;
                let payload = arg(self, ENGINE_REPORT_SEMAPHORE_A + 2);
                let ns = ctx.clock.us() * 1000;
                let mut data = payload.to_le_bytes().to_vec();
                if v & (1 << 28) == 0 {
                    data.extend_from_slice(&0u32.to_le_bytes());
                    data.extend_from_slice(&ns.to_le_bytes());
                }
                let a = gmmu_translate(ctx, inst, va);
                if kick_log() {
                    crate::info!("GPU kick:   channel {} semaphore release {:#x} = {} (PA {:x?})", ch, va, payload, a);
                }
                if let Some(a) = a {
                    dma_write(ctx, a, &data);
                }
            }
            _ => {}
        }
    }

}

impl Gpu {
    /// The memory address behind BAR1 offset `off`, if mapped.
    fn bar1_address(&mut self, off: u32, ctx: &mut Ctx) -> Option<u64> {
        bar1_address(self.regs.get(BUS_BAR1_BLOCK), off, ctx, &mut self.seen)
    }
}

/// The memory address behind BAR1 offset `off` (BUS_BAR1_BLOCK = `block`),
/// if mapped; unmapped pages are warned about once (`seen`).
fn bar1_address(block: u32, off: u32, ctx: &mut Ctx, seen: &mut HashSet<u32>) -> Option<u64> {
    if block & (1 << 31) == 0 {
        return None;
    }
    let inst = ((block & 0x0fff_ffff) as u64) << 12;
    let a = gmmu_translate(ctx, inst, off as u64);
    if a.is_none() && seen.insert(off & !0xfff) {
        crate::warn!("GPU: BAR1 offset {:#x} is not mapped", off);
    }
    a
}

impl Mmio for Gpu {
    fn read(&mut self, off: u32, ctx: &mut Ctx) -> u32 {
        if off >= BAR1 {
            let mut b = [0u8; 4];
            if let Some(a) = self.bar1_address(off - BAR1, ctx) {
                dma_read(ctx, a, &mut b);
            }
            return u32::from_le_bytes(b);
        }
        let v = self.peek(off);
        self.note(off, "r", v);
        self.polls.read("GPU", Self::BASE, off, v)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        // FB_MMU_INVALIDATE_PDB / FB_MMU_INVALIDATE: the driver changed GPU
        // page tables.
        if off == 0x10_0cb8 || off == 0x10_0cbc {
            ctx.mem.gmmu_cache.invalidate();
            GMMU_INVALIDATES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        if off >= BAR1 {
            if let Some(a) = self.bar1_address(off - BAR1, ctx) {
                dma_write(ctx, a, &val.to_le_bytes());
            }
            if let Some(ch) = self.userd_gp_put(off - BAR1) {
                self.kick(ch, val, ctx);
            }
            return;
        }
        self.store(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            NV_PMC_BOOT_0 => GM20B_BOOT_0,
            // The ACR binary has run to completion as soon as it starts.
            PMU_CPUCTL => {
                let v = self.regs.get(off);
                if v & FALCON_CPUCTL_START != 0 { (v & !FALCON_CPUCTL_START) | FALCON_CPUCTL_HALTED } else { v }
            }
            GPCPLL_CFG => {
                let v = self.regs.get(off) & !GPCPLL_CFG_LOCK;
                if v & GPCPLL_CFG_ENABLE != 0 { v | GPCPLL_CFG_LOCK } else { v }
            }
            GPCPLL_DVFS1 => {
                let v = self.regs.get(off) & !DVFS1_DFS_CAL_DONE;
                if v & DVFS1_EN_DFS_CAL != 0 { v | DVFS1_DFS_CAL_DONE } else { v }
            }
            FIFO_PBDMA_MAP0 => 1,
            PRI_RINGMASTER_COMMAND => self.regs.get(off) & !0x3f,
            FB_MMU_CTRL => (self.regs.get(off) & !MMU_CTRL_FIFO_MASK) | MMU_CTRL_FIFO_IDLE,
            FLUSH_FIRST..=FLUSH_LAST => self.regs.get(off) & !FLUSH_BUSY,
            DEVICE_INFO..=0x2_27fc => DEVICES.get(((off - DEVICE_INFO) / 4) as usize).copied().unwrap_or(0),
            _ if TOPOLOGY.iter().any(|t| t.0 == off) => TOPOLOGY.iter().find(|t| t.0 == off).unwrap().1,
            _ => self.regs.get(off),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    #[test]
    fn bar1_goes_through_the_gmmu() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x10_0000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        };
        let (inst, pdb, pt, page) = (0x8001_0000u64, 0x8001_1000u64, 0x8001_2000u64, 0x8002_0000u64);
        let w32 = |mem: &mut PhysMem, a: u64, v: u32| assert!(mem.write_bytes(a, &v.to_le_bytes()));
        // Instance block: page directory base, 128 KiB big pages.
        w32(&mut mem, inst + 128 * 4, pdb as u32 | 2);
        // PDE 0: small-page table (aperture 2 = coherent system memory).
        w32(&mut mem, pdb + 4, ((pt >> 12) << 4) as u32 | 2);
        // PTE 3 (BAR1 offset 0x3000): valid, pointing at `page`.
        w32(&mut mem, pt + 3 * 8, ((page >> 12) << 4) as u32 | 1);
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        let mut g = Gpu::new();
        g.write(BUS_BAR1_BLOCK, (1 << 31) | (2 << 28) | (inst >> 12) as u32, &mut ctx);
        g.write(BAR1 + 0x3004, 0x33, &mut ctx);
        let mut b = [0u8; 4];
        ctx.mem.read_bytes(page + 4, &mut b);
        assert_eq!(u32::from_le_bytes(b), 0x33);
        ctx.mem.write_bytes(page + 4, &0x55u32.to_le_bytes());
        assert_eq!(g.read(BAR1 + 0x3004, &mut ctx), 0x55);
    }

    #[test]
    fn gpfifo_kick_runs_fences() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x10_0000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        };
        // One instance block for BAR1 and the channel; its small-page
        // table maps GPU VA page n to physical page 0x80020000 + n * 0x1000.
        let (inst, pdb, pt) = (0x8001_0000u64, 0x8001_1000u64, 0x8001_2000u64);
        let data = 0x8002_0000u64;
        let w32 = |mem: &mut PhysMem, a: u64, v: u32| assert!(mem.write_bytes(a, &v.to_le_bytes()));
        w32(&mut mem, inst + 128 * 4, pdb as u32 | 2);
        w32(&mut mem, pdb + 4, ((pt >> 12) << 4) as u32 | 2);
        for n in 0..8u64 {
            w32(&mut mem, pt + n * 8, (((data >> 12) + n) << 4) as u32 | 1);
        }
        // GPFIFO at VA 0x1000 (16 entries), pushbuffer at 0x2000, semaphore
        // at 0x3000, USERD area at BAR1 0x4000.
        w32(&mut mem, inst + 18 * 4, 0x1000);
        w32(&mut mem, inst + 19 * 4, 4 << 16);
        let pb = [
            0x2002_001c, 0, (7 << 8) | 1, // host SyncpointA/B: increment syncpoint 7
            0x2004_06c0, 0, 0x3000, 0x1234, 1 << 28, // report semaphore: one-word release
        ];
        for (i, v) in pb.iter().enumerate() {
            w32(&mut mem, data + 0x2000 + i as u64 * 4, *v);
        }
        w32(&mut mem, data + 0x1000, 0x2000);
        w32(&mut mem, data + 0x1004, (pb.len() as u32) << 10);
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 3, iommu: None };
        let mut g = Gpu::new();
        g.write(BUS_BAR1_BLOCK, (1 << 31) | (inst >> 12) as u32, &mut ctx);
        g.write(FIFO_BAR1_BASE, (1 << 28) | 0x4, &mut ctx);
        g.write(CCSR_CHANNEL_INST + 8 * 2, (1 << 31) | (inst >> 12) as u32, &mut ctx);
        // Kick channel 2: GP_PUT = 1.
        g.write(BAR1 + 0x4000 + 2 * USERD_SIZE + USERD_GP_PUT, 1, &mut ctx);
        assert_eq!(g.syncpt_incrs, vec![7]);
        let rd = |ctx: &mut Ctx, a: u64| {
            let mut b = [0u8; 4];
            ctx.mem.read_bytes(a, &mut b);
            u32::from_le_bytes(b)
        };
        assert_eq!(rd(&mut ctx, data + 0x3000), 0x1234);
        assert_eq!(rd(&mut ctx, data + 0x4000 + 2 * USERD_SIZE as u64 + USERD_GP_GET as u64), 1);
    }

    #[test]
    fn identifies_as_gm20b() {
        let g = Gpu::new();
        assert_eq!(g.peek(NV_PMC_BOOT_0), 0x12b0_00a1);
        assert_eq!(unit(0x40_9100), "FECS falcon");
        assert_eq!(unit(0x40_0100), "PGRAPH");
        assert_eq!(unit(0x10_0c80), "FB MMU");
    }

    #[test]
    fn gpc_pll_calibrates_and_locks() {
        let mut g = Gpu::new();
        g.regs.set(GPCPLL_DVFS1, 0x6000_0000);
        assert_ne!(g.peek(GPCPLL_DVFS1) & DVFS1_DFS_CAL_DONE, 0);
        g.regs.set(GPCPLL_CFG, 0x10);
        assert_eq!(g.peek(GPCPLL_CFG) & GPCPLL_CFG_LOCK, 0);
        g.regs.set(GPCPLL_CFG, 0x11);
        assert_ne!(g.peek(GPCPLL_CFG) & GPCPLL_CFG_LOCK, 0);
    }

    #[test]
    fn device_info_lists_gr_and_ce2() {
        let g = Gpu::new();
        // Parse the table the way nvgpu does.
        let (mut engines, mut ty) = (Vec::new(), None);
        let mut cur = (None, None, None, None);
        for i in 0..DEVICE_INFO_ENTRIES {
            let e = g.peek(DEVICE_INFO + 4 * i);
            match e & 3 {
                2 => cur = (Some(e >> 26 & 0xf), Some(e >> 21 & 0xf), Some(e >> 15 & 0x1f), Some(e >> 9 & 0x1f)),
                3 => ty = Some(e >> 2 & 0x1fff_ffff),
                _ => {}
            }
            if e >> 31 == 0 && e & 3 != 0 {
                engines.push((ty.take(), cur));
            }
        }
        assert_eq!(engines, vec![
            (Some(0), (Some(0), Some(0), Some(12), Some(12))),
            (Some(3), (Some(1), Some(0), Some(7), Some(21))),
        ]);
        assert_eq!(g.peek(0x2_2434), 2);
    }

    #[test]
    fn falcons_answer_the_driver() {
        let mut g = Gpu::new();
        // PMU: halts with mailbox 0 = 0 after being started.
        g.regs.set(PMU_CPUCTL, FALCON_CPUCTL_START);
        assert_eq!(g.peek(PMU_CPUCTL) & FALCON_CPUCTL_HALTED, FALCON_CPUCTL_HALTED);
        // FECS: ready after start, then answers a size query and a bind.
        let store = |g: &mut Gpu, off: u32, val: u32| g.store(off, val);
        store(&mut g, FECS_MAILBOX_CLEAR, !0);
        store(&mut g, FECS_CPUCTL_ALIAS, FALCON_CPUCTL_START);
        assert_eq!(g.fecs_mailbox(0), 1);
        store(&mut g, FECS_MAILBOX_CLEAR, !0);
        store(&mut g, FECS_METHOD_PUSH, 0x10);
        assert_eq!(g.fecs_mailbox(0), GOLDEN_IMAGE_SIZE);
        store(&mut g, FECS_MAILBOX_CLEAR, 0x30);
        store(&mut g, FECS_METHOD_PUSH, 0x03);
        assert_eq!(g.fecs_mailbox(0) & 0x30, 0x10);
    }

    #[test]
    fn flushes_complete_immediately() {
        let mut g = Gpu::new();
        g.regs.set(FLUSH_FIRST, 1);
        assert_eq!(g.peek(FLUSH_FIRST), 0);
    }

    #[test]
    fn runlist_submit_raises_nonstall() {
        let mut g = Gpu::new();
        g.store(FIFO_RUNLIST_SUBMIT, 1);
        assert!(g.nonstall_line());
        g.store(FIFO_INTR_RUNLIST, 1);
        assert!(!g.nonstall_line());
    }
}
