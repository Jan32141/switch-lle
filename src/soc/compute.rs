//! The compute engine (class B1C0): a launch runs a grid of thread blocks
//! through the shader interpreter.
//!
//! LAUNCH (0x2bc) starts the grid described by the launch descriptor
//! ("QMD", 256 bytes at LAUNCH_DESC_ADDRESS (0x2b4) << 8). The program is at
//! CODE_ADDRESS (0x1608) + the QMD's program start and has no program
//! header. Each block's threads run one after another up to a barrier
//! (BAR), then all of them continue, so shared memory between threads
//! behaves as on the GPU. Texture sampling (TEX/TEXS) reads the texture
//! pools the compute class registers name, as draws do; image loads and
//! stores (SULD/SUST) are not emulated yet.
//!
//! The QMD fields used (32-bit words, as yuzu's KeplerCompute::LaunchParams
//! lays them out): 8 program start; 12 grid x [30:0]; 13 grid y [15:0], z
//! [31:16]; 17 shared memory bytes [17:0]; 18 block x [31:16]; 19 block y
//! [15:0], z [31:16]; 20 constant buffer enable mask [7:0]; 29 + 2n / 30 +
//! 2n constant buffer n: address low, address high [7:0] and size [31:15];
//! 45 local memory bytes per thread [19:0].

use super::shader::{self, Cursor, Io, Program, Stop, Thread};

/// Method words of the compute class.
pub const LAUNCH_DESC_ADDRESS: usize = 0x2b4 / 4;
pub const LAUNCH: usize = 0x2bc / 4;
const CODE_ADDRESS: usize = 0x1608 / 4;

/// Instructions one thread may run before it is given up on.
const STEP_LIMIT: usize = 4_000_000;
/// The most program a launch reads (bytes).
const MAX_PROGRAM: usize = 256 << 10;

/// GPU memory as a compute grid sees it (virtual addresses).
pub trait GpuMem {
    fn read(&mut self, va: u64, out: &mut [u8]);
    fn write(&mut self, va: u64, data: &[u8]);
}

/// A decoded launch.
#[derive(Debug, Clone, PartialEq)]
pub struct Launch {
    pub program: u64,
    pub grid: [u32; 3],
    pub block: [u32; 3],
    pub shared_bytes: u32,
    pub local_bytes: u32,
    /// Enabled constant buffers: (slot, address, size).
    pub cbufs: Vec<(u32, u64, u32)>,
    /// Texture header pool, sampler pool and the constant buffer slot of
    /// texture handles.
    pub tex: (u64, u64, u32),
}

impl Launch {
    /// From the QMD words and the compute class registers.
    pub fn new(qmd: &[u32; 64], regs: &[u32]) -> Launch {
        let code = (regs[CODE_ADDRESS] as u64 & 0xff) << 32 | regs[CODE_ADDRESS + 1] as u64;
        let mask = qmd[20] & 0xff;
        let cbufs = (0..8u32)
            .filter(|n| mask & (1 << n) != 0)
            .map(|n| {
                let (lo, hi) = (qmd[29 + 2 * n as usize], qmd[30 + 2 * n as usize]);
                (n, (hi as u64 & 0xff) << 32 | lo as u64, hi >> 15)
            })
            .collect();
        Launch {
            program: code + qmd[8] as u64,
            grid: [qmd[12] & 0x7fff_ffff, qmd[13] & 0xffff, qmd[13] >> 16],
            block: [qmd[18] >> 16, qmd[19] & 0xffff, qmd[19] >> 16],
            shared_bytes: qmd[17] & 0x3ffff,
            local_bytes: qmd[45] & 0xfffff,
            cbufs,
            tex: super::gpu3d::texture_pools(regs),
        }
    }

    pub fn threads_per_block(&self) -> u32 {
        self.block.iter().map(|&d| d.max(1)).product()
    }
}

/// Read a compute program: words up to the unconditional EXIT that no
/// branch jumps past.
pub fn read_program(mem: &mut dyn GpuMem, va: u64) -> Vec<u64> {
    let mut code = Vec::new();
    let mut furthest = 0usize;
    let mut chunk = vec![0u8; 0x800];
    while code.len() * 8 < MAX_PROGRAM {
        mem.read(va + code.len() as u64 * 8, &mut chunk);
        for w in chunk.chunks_exact(8) {
            let i = u64::from_le_bytes(w.try_into().unwrap());
            let here = code.len();
            code.push(i);
            if here % 4 == 0 {
                continue; // scheduling word
            }
            let name = super::maxwell_ops::opcode(i);
            if matches!(name, Some("BRA") | Some("SSY") | Some("PBK")) {
                let off = ((((i >> 20) & 0xff_ffff) as u32) << 8) as i32 >> 8;
                let t = ((here as i64 + 1) * 8 + off as i64).max(0) as usize / 8;
                furthest = furthest.max(t);
            }
            // EXIT under PT (guard bits 19:16 = 7) that nothing jumps past.
            if name == Some("EXIT") && (i >> 16) & 0xf == 7 && here >= furthest {
                return code;
            }
            if i == 0 && here > furthest + 64 {
                // A run of zeros past every branch target: the end.
                return code;
            }
        }
    }
    code
}

/// Per-thread state while a grid runs.
struct Lane {
    t: Thread,
    cur: Cursor,
    done: bool,
    tid: [u32; 3],
    local: Vec<u8>,
}

/// What the interpreter sees of the machine while one thread runs.
struct ComputeIo<'a> {
    mem: &'a mut dyn GpuMem,
    cbufs: &'a mut [Option<Vec<u8>>; 18],
    launch: &'a Launch,
    shared: &'a mut Vec<u8>,
    local: &'a mut Vec<u8>,
    tid: [u32; 3],
    ctaid: [u32; 3],
    lane: u32,
    clock: u64,
    /// Textures used so far in this launch, by handle offset.
    textures: &'a mut std::collections::HashMap<u32, Option<std::sync::Arc<super::gpu3d::Texture>>>,
}

impl ComputeIo<'_> {
    fn cbuf_bytes(&mut self, slot: u32) -> Option<&Vec<u8>> {
        let slot = slot as usize;
        if slot >= self.cbufs.len() {
            return None;
        }
        if self.cbufs[slot].is_none() {
            let &(_, va, size) = self.launch.cbufs.iter().find(|c| c.0 as usize == slot)?;
            let mut v = vec![0u8; (size as usize).clamp(4, 64 << 10)];
            self.mem.read(va, &mut v);
            self.cbufs[slot] = Some(v);
        }
        self.cbufs[slot].as_ref()
    }
}

fn copy_in(src: &[u8], addr: u32, out: &mut [u8]) {
    for (k, b) in out.iter_mut().enumerate() {
        *b = src.get(addr as usize + k).copied().unwrap_or(0);
    }
}

fn copy_out(dst: &mut [u8], addr: u32, data: &[u8]) {
    for (k, &b) in data.iter().enumerate() {
        if let Some(d) = dst.get_mut(addr as usize + k) {
            *d = b;
        }
    }
}

impl Io for ComputeIo<'_> {
    fn attr(&mut self, _addr: u32) -> f32 {
        0.0
    }
    fn set_attr(&mut self, _addr: u32, _v: f32) {}
    fn ipa(&mut self, _addr: u32) -> f32 {
        0.0
    }
    fn cbuf(&mut self, slot: u32, offset: u32) -> u32 {
        self.cbuf_bytes(slot)
            .and_then(|b| b.get(offset as usize..offset as usize + 4))
            .map_or(0, |w| u32::from_le_bytes(w.try_into().unwrap()))
    }
    fn sample(&mut self, handle: u32, u: f32, v: f32) -> [f32; 4] {
        if !self.textures.contains_key(&handle) {
            let (tic, tsc, slot) = self.launch.tex;
            let raw = self.cbuf(slot, handle);
            let mem = &mut *self.mem;
            let t = super::gpu3d::texture_for(&mut |va, out| mem.read(va, out), tic, tsc, raw).map(std::sync::Arc::new);
            if t.is_none() {
                static WARNED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
                if !WARNED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    crate::warn!("GPU compute: texture handle {:#x} (slot {} offset {:#x}) not decodable; it reads zero", raw, slot, handle);
                }
            }
            self.textures.insert(handle, t);
        }
        self.textures[&handle].as_ref().map_or([0.0; 4], |t| t.sample(u, v))
    }
    fn global(&mut self, addr: u64, out: &mut [u8]) {
        self.mem.read(addr, out);
    }
    fn set_global(&mut self, addr: u64, data: &[u8]) {
        self.mem.write(addr, data);
    }
    fn sreg(&mut self, n: u32) -> u32 {
        let [x, y, z] = self.tid;
        let lane = self.lane;
        match n {
            0x00 => lane,                                   // LANEID
            0x20 => x | y << 16 | z << 26,                  // TID
            0x21 => x,
            0x22 => y,
            0x23 => z,
            0x25 => self.ctaid[0],
            0x26 => self.ctaid[1],
            0x27 => self.ctaid[2],
            0x28 => self.launch.block[0] | self.launch.block[1] << 16 | self.launch.block[2] << 26, // NTID
            0x32 => self.launch.shared_bytes,               // SMEMSZ
            0x38 => 1 << lane,                              // EQMASK
            0x39 => (1u32 << lane) - 1,                     // LTMASK
            0x3a => ((1u64 << (lane + 1)) - 1) as u32,      // LEMASK
            0x3b => !(((1u64 << (lane + 1)) - 1) as u32),   // GTMASK
            0x3c => !((1u32 << lane) - 1),                  // GEMASK
            0x50 | 0x52 => self.clock as u32,               // CLOCKLO, GLOBALTIMERLO
            0x51 | 0x53 => (self.clock >> 32) as u32,
            _ => 0,
        }
    }
    fn shared(&mut self, addr: u32, out: &mut [u8]) {
        copy_in(self.shared, addr, out);
    }
    fn set_shared(&mut self, addr: u32, data: &[u8]) {
        copy_out(self.shared, addr, data);
    }
    fn local(&mut self, addr: u32, out: &mut [u8]) {
        copy_in(self.local, addr, out);
    }
    fn set_local(&mut self, addr: u32, data: &[u8]) {
        if self.local.len() < addr as usize + data.len() && addr < 1 << 20 {
            self.local.resize(addr as usize + data.len(), 0);
        }
        copy_out(self.local, addr, data);
    }
}

/// Run a launch's whole grid. Returns the number of threads run.
pub fn run(mem: &mut dyn GpuMem, launch: &Launch, prog: &Program) -> u64 {
    let [gx, gy, gz] = launch.grid.map(|d| d.max(1));
    let [bx, by, bz] = launch.block.map(|d| d.max(1));
    let mut cbufs: [Option<Vec<u8>>; 18] = Default::default();
    let mut textures = std::collections::HashMap::new();
    let mut threads = 0u64;
    let mut clock = 0u64;
    for cz in 0..gz {
        for cy in 0..gy {
            for cx in 0..gx {
                let mut shared = vec![0u8; launch.shared_bytes as usize];
                let mut lanes: Vec<Lane> = (0..bz)
                    .flat_map(|z| (0..by).flat_map(move |y| (0..bx).map(move |x| [x, y, z])))
                    .map(|tid| Lane {
                        t: Thread::default(),
                        cur: Cursor::default(),
                        done: false,
                        tid,
                        local: vec![0u8; (launch.local_bytes as usize).min(1 << 20)],
                    })
                    .collect();
                // Rounds between barriers: every live thread runs to the
                // next barrier (or its end), then the next round starts.
                loop {
                    let mut live = false;
                    for (n, lane) in lanes.iter_mut().enumerate().filter(|(_, l)| !l.done) {
                        let mut io = ComputeIo {
                            mem: &mut *mem,
                            cbufs: &mut cbufs,
                            launch,
                            shared: &mut shared,
                            local: &mut lane.local,
                            tid: lane.tid,
                            ctaid: [cx, cy, cz],
                            lane: n as u32 % 32,
                            clock,
                            textures: &mut textures,
                        };
                        match shader::run_to_barrier(&mut lane.t, prog, &mut io, &mut lane.cur, STEP_LIMIT) {
                            Stop::Barrier => live = true,
                            Stop::Exit => lane.done = true,
                            Stop::Limit => {
                                crate::warn!("GPU compute: a thread ran {} instructions; stopped", STEP_LIMIT);
                                lane.done = true;
                            }
                        }
                        clock += 64;
                    }
                    if !live {
                        break;
                    }
                }
                threads += lanes.len() as u64;
            }
        }
    }
    threads
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[derive(Default)]
    struct Mem(HashMap<u64, u8>);

    impl GpuMem for Mem {
        fn read(&mut self, va: u64, out: &mut [u8]) {
            for (k, b) in out.iter_mut().enumerate() {
                *b = self.0.get(&(va + k as u64)).copied().unwrap_or(0);
            }
        }
        fn write(&mut self, va: u64, data: &[u8]) {
            for (k, &b) in data.iter().enumerate() {
                self.0.insert(va + k as u64, b);
            }
        }
    }

    impl Mem {
        fn w32(&mut self, va: u64, v: u32) {
            self.write(va, &v.to_le_bytes());
        }
        fn r32(&mut self, va: u64) -> u32 {
            let mut b = [0u8; 4];
            self.read(va, &mut b);
            u32::from_le_bytes(b)
        }
    }

    /// Guard PT (bits 19:16 = 7) on an instruction.
    fn pt(i: u64) -> u64 {
        i | 7 << 16
    }

    // Hand-encoded instructions (field layouts as the interpreter decodes them).
    fn s2r(rd: u64, sr: u64) -> u64 {
        pt(0xf0c8 << 48 | sr << 20 | rd)
    }
    fn mov_cbuf(rd: u64, slot: u64, offset: u64) -> u64 {
        pt(0x4c98 << 48 | 0xf << 39 | slot << 34 | (offset / 4) << 20 | rd)
    }
    fn iscadd(rd: u64, ra: u64, rb: u64, shift: u64) -> u64 {
        pt(0x5c18 << 48 | shift << 39 | rb << 20 | ra << 8 | rd)
    }
    fn stg(rd: u64, ra: u64) -> u64 {
        pt(0xeed8 << 48 | 4 << 48 | ra << 8 | rd)
    }
    fn sts(rd: u64, ra: u64) -> u64 {
        pt(0xef58 << 48 | 4 << 48 | ra << 8 | rd)
    }
    fn lds(rd: u64, ra: u64, off: u64) -> u64 {
        pt(0xef48 << 48 | 4 << 48 | off << 20 | ra << 8 | rd)
    }
    fn bar() -> u64 {
        pt(0xf0a8 << 48)
    }
    fn exit() -> u64 {
        pt(0xe300 << 48 | 0xf)
    }

    /// Lay out instructions with a scheduling word before every three.
    fn program(insns: &[u64]) -> Program {
        let mut code = Vec::new();
        for (k, &i) in insns.iter().enumerate() {
            if k % 3 == 0 {
                code.push(0x001f_8000_fc00_07e0); // a scheduling word
            }
            code.push(i);
        }
        Program::new(code)
    }

    fn launch(block: u32, shared: u32, out: u64) -> (Launch, Mem) {
        let mut mem = Mem::default();
        // Constant buffer 0 at 0x10000: c[0][0] = output address.
        mem.w32(0x10000, out as u32);
        let mut qmd = [0u32; 64];
        qmd[12] = 1;
        qmd[13] = 1 | 1 << 16;
        qmd[17] = shared;
        qmd[18] = block << 16;
        qmd[19] = 1 | 1 << 16;
        qmd[20] = 1;
        qmd[29] = 0x10000;
        qmd[30] = 0x100 << 15;
        (Launch::new(&qmd, &[0u32; 0x1000]), mem)
    }

    #[test]
    fn launch_descriptor_fields() {
        let mut qmd = [0u32; 64];
        qmd[8] = 0x80;
        qmd[12] = 3;
        qmd[13] = 2 | 1 << 16;
        qmd[17] = 0x400;
        qmd[18] = 64 << 16;
        qmd[19] = 1 | 1 << 16;
        qmd[20] = 0b101;
        qmd[29] = 0x1234_0000;
        qmd[30] = 0x05 | 0x100 << 15;
        qmd[33] = 0x5678_0000;
        qmd[34] = 0x200 << 15;
        let mut regs = vec![0u32; 0x1000];
        regs[CODE_ADDRESS] = 4;
        let l = Launch::new(&qmd, &regs);
        assert_eq!(l.program, 0x4_0000_0080);
        assert_eq!((l.grid, l.block, l.shared_bytes), ([3, 2, 1], [64, 1, 1], 0x400));
        assert_eq!(l.cbufs, vec![(0, 0x5_1234_0000, 0x100), (2, 0x5678_0000, 0x200)]);
    }

    #[test]
    fn each_thread_stores_its_id() {
        // out[tid.x] = tid.x
        let (l, mut mem) = launch(8, 0, 0x2000);
        let prog = program(&[s2r(0, 0x21), mov_cbuf(1, 0, 0), iscadd(2, 0, 1, 2), stg(0, 2), exit()]);
        assert_eq!(run(&mut mem, &l, &prog), 8);
        for k in 0..8 {
            assert_eq!(mem.r32(0x2000 + 4 * k), k as u32);
        }
    }

    #[test]
    fn barrier_orders_shared_memory() {
        // shared[tid] = tid; BAR; out[tid] = shared[(tid + 1) % 4] (read
        // with offset 4: the next thread's slot, the last reads past 3).
        let (l, mut mem) = launch(4, 64, 0x3000);
        let prog = program(&[
            s2r(0, 0x21),
            iscadd(3, 0, 255, 2), // r3 = tid * 4 (RZ = 0)
            sts(0, 3),
            bar(),
            lds(4, 3, 4),
            mov_cbuf(1, 0, 0),
            iscadd(2, 0, 1, 2),
            stg(4, 2),
            exit(),
        ]);
        run(&mut mem, &l, &prog);
        // Thread 3 read shared[4], never written: 0.
        assert_eq!((0..4).map(|k| mem.r32(0x3000 + 4 * k)).collect::<Vec<_>>(), vec![1, 2, 3, 0]);
    }

    #[test]
    fn program_ends_at_exit() {
        let mut mem = Mem::default();
        let prog = [0x001f_8000_fc00_07e0u64, s2r(0, 0x21), exit(), 0];
        for (k, w) in prog.iter().enumerate() {
            mem.write(0x500 + 8 * k as u64, &w.to_le_bytes());
        }
        assert_eq!(read_program(&mut mem, 0x500).len(), 3);
    }
}
