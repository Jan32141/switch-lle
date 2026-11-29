//! Branches, exception generation and the system instruction space.

use super::*;

impl Core {
    pub(super) fn exec_branch_sys(&mut self, bus: &mut Bus, i: u32) -> Exec {
        if i & 0xff00_0010 == 0x5400_0000 {
            // B.cond
            if self.condition(bits(i, 3, 0)) {
                let off = sext((bits(i, 23, 5) as u64) << 2, 21);
                self.pc = self.cur_pc.wrapping_add(off);
            }
            return Ok(());
        }
        if i & 0x7c00_0000 == 0x1400_0000 {
            // B / BL
            let off = sext((bits(i, 25, 0) as u64) << 2, 28);
            if bit(i, 31) {
                self.x[30] = self.cur_pc.wrapping_add(4);
            }
            self.pc = self.cur_pc.wrapping_add(off);
            return Ok(());
        }
        if i & 0x7e00_0000 == 0x3400_0000 {
            // CBZ / CBNZ
            let sf = bit(i, 31);
            let v = self.xr(bits(i, 4, 0));
            let v = if sf { v } else { v & 0xffff_ffff };
            if (v == 0) != bit(i, 24) {
                self.pc = self.cur_pc.wrapping_add(sext((bits(i, 23, 5) as u64) << 2, 21));
            }
            return Ok(());
        }
        if i & 0x7e00_0000 == 0x3600_0000 {
            // TBZ / TBNZ
            let b = (bits(i, 31, 31) << 5) | bits(i, 23, 19);
            let set = (self.xr(bits(i, 4, 0)) >> b) & 1 != 0;
            if set == bit(i, 24) {
                self.pc = self.cur_pc.wrapping_add(sext((bits(i, 18, 5) as u64) << 2, 16));
            }
            return Ok(());
        }
        if i & 0xfe00_0000 == 0xd600_0000 {
            return self.branch_reg(bus, i);
        }
        if i & 0xff00_0000 == 0xd400_0000 {
            return self.exception_gen(bus, i);
        }
        if i & 0xffc0_0000 == 0xd500_0000 {
            return self.exec_system(bus, i);
        }
        Err(self.undefined())
    }

    fn branch_reg(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let opc = bits(i, 24, 21);
        let op2 = bits(i, 20, 16);
        let op3 = bits(i, 15, 10);
        let rn = bits(i, 9, 5);
        let op4 = bits(i, 4, 0);
        if op2 != 0x1f {
            return Err(self.undefined());
        }
        match (opc, op3, op4) {
            (0, 0, 0) => self.pc = self.xr(rn),
            (1, 0, 0) => {
                let t = self.xr(rn);
                self.x[30] = self.cur_pc.wrapping_add(4);
                self.pc = t;
            }
            (2, 0, 0) => self.pc = self.xr(rn),
            (4, 0, 0) if rn == 0x1f => return self.eret(bus),
            (5, 0, 0) if rn == 0x1f => return Err(self.undefined()), // DRPS
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    fn exception_gen(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let opc = bits(i, 23, 21);
        let ll = bits(i, 1, 0);
        let imm = bits(i, 20, 5);
        let next = self.cur_pc.wrapping_add(4);
        match (opc, ll) {
            (0, 1) => {
                // SVC
                if self.stop_on_fatal && self.el == 0 && imm == 0x21 {
                    let b = self.read_el0_bytes(bus, self.tpidrro_el0, 16);
                    if b.len() == 16 && &b[8..14] == b"fatal:" {
                        crate::info!(
                            "core{}: asid {:#x} requests fatal:u at pc {:#x}; stopping",
                            self.id,
                            self.ttbr0[1] >> 48,
                            self.cur_pc
                        );
                        self.stopped = true;
                    }
                }
                // A process breaking (crashing on purpose): always worth a
                // line, with its reason and info (often a result code).
                if self.el == 0 && imm == 0x26 {
                    let asid = self.ttbr0[1] >> 48;
                    let info = self.read_el0_bytes(bus, self.x[1], (self.x[2] as usize).min(0x40));
                    let hex: Vec<String> = info.chunks(4).map(|w| {
                        let mut b = [0u8; 4];
                        b[..w.len()].copy_from_slice(w);
                        format!("{:08x}", u32::from_le_bytes(b))
                    }).collect();
                    crate::warn!(
                        "svcBreak: core{} asid {:#x} {} pc {:#x} lr {:#x} reason {:#x} info[{}] {}",
                        self.id,
                        asid,
                        super::svcstate::name_of(asid),
                        self.cur_pc,
                        self.x[30],
                        self.x[0],
                        self.x[2],
                        hex.join(" ")
                    );
                    // Where it broke from: the info pointer, the frame
                    // record chain (as offsets into the module, which a
                    // disassembly of the program can be matched against),
                    // and the callee-saved registers, which often hold the
                    // result code that was checked.
                    let base = self.module_base(bus, self.cur_pc);
                    let rel = |a: u64| match base {
                        Some(b) if a >= b && a - b < 0x400_0000 => format!("{:#x}(+{:#x})", a, a - b),
                        _ => format!("{:#x}", a),
                    };
                    let mut chain = vec![rel(self.x[30])];
                    let mut fp = self.x[29];
                    for _ in 0..16 {
                        let f = self.read_el0_bytes(bus, fp, 16);
                        if fp == 0 || f.len() < 16 {
                            break;
                        }
                        let lr = u64::from_le_bytes(f[8..16].try_into().unwrap());
                        if lr == 0 {
                            break;
                        }
                        chain.push(rel(lr));
                        fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                    }
                    crate::warn!(
                        "  info at {:#x}, module base {}, pc {}, callers {}",
                        self.x[1],
                        base.map_or("?".into(), |b| format!("{:#x}", b)),
                        rel(self.cur_pc),
                        chain.join(" ")
                    );
                    let regs: Vec<String> = (19..29).map(|r| format!("x{}={:#x}", r, self.x[r])).collect();
                    crate::warn!("  {}", regs.join(" "));
                    // Text the saved registers and the stack point at: an
                    // assertion's expression, function and file name.
                    let sp = self.sp();
                    let stack = self.read_el0_bytes(bus, sp, 0x200);
                    let mut cands: Vec<(String, u64)> = (19..29).map(|r| (format!("x{}", r), self.x[r])).collect();
                    for (i, w) in stack.chunks_exact(8).enumerate() {
                        cands.push((format!("sp+{:#x}", i * 8), u64::from_le_bytes(w.try_into().unwrap())));
                    }
                    let mut seen = std::collections::HashSet::new();
                    for (who, p) in cands {
                        if p < 0x1000 || !seen.insert(p) {
                            continue;
                        }
                        let b = self.read_el0_bytes(bus, p, 160);
                        let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
                        if n >= 4 && b[..n].iter().all(|&c| (0x20..0x7f).contains(&c) || c == b'\n' || c == b'\t') {
                            crate::warn!("  {} -> \"{}\"", who, String::from_utf8_lossy(&b[..n]));
                        }
                    }
                    // SL_BREAK_DUMP=1: write the breaking program's module
                    // (from its base up to the first unmapped page) to
                    // break_<name>_<base>.bin for disassembly.
                    if let (Some(b), true) = (base, std::env::var("SL_BREAK_DUMP").is_ok_and(|v| v != "0")) {
                        let mut img = Vec::new();
                        while img.len() < 0x400_0000 {
                            let page = self.read_el0_bytes(bus, b + img.len() as u64, 0x1000);
                            if page.len() < 0x1000 {
                                break;
                            }
                            img.extend_from_slice(&page);
                        }
                        let name = format!("break_{}_{:x}.bin", super::svcstate::name_of(asid), b);
                        match std::fs::write(&name, &img) {
                            Ok(()) => crate::warn!("  wrote {} ({} KiB)", name, img.len() / 1024),
                            Err(e) => crate::warn!("  could not write {}: {}", name, e),
                        }
                    }
                    for m in super::svcstate::debug_strings(asid) {
                        crate::warn!("  its last debug output: {}", m);
                    }
                }
                // OutputDebugString(ptr, len), printed live with SL_DEBUG_OUT.
                if imm == 0x27 && self.el == 0 && super::ipcnames::debug_out() {
                    let b = self.read_el0_bytes(bus, self.x[0], (self.x[1] as usize).min(4096));
                    let asid = self.ttbr0[1] >> 48;
                    let name = super::svcstate::name_of(asid);
                    let who = if name.trim().is_empty() { format!("asid {:#x}", asid) } else { name.trim().to_string() };
                    for line in String::from_utf8_lossy(&b).lines().map(str::trim_end).filter(|l| !l.is_empty()) {
                        crate::info!("[dbg] {}: {}", who, line);
                    }
                }
                // SendSyncRequest (message in TLS) and
                // SendSyncRequestWithUserBuffer (message in x0, handle x2).
                if (imm == 0x21 || imm == 0x22) && self.el == 0 && super::ipcnames::err_watch() {
                    let (msg, handle) = if imm == 0x22 { (self.x[0], self.x[2]) } else { (self.tpidrro_el0, self.x[0]) };
                    let full = self.read_el0_bytes(bus, msg, 0x80);
                    let asid = self.ttbr0[1] >> 48;
                    super::ipcnames::err_watch_message_at(asid, self.tpidrro_el0, msg);
                    // Learn the service names (sm's replies) here too when no
                    // SVC trace or SL_SVC_STATE does it below: SL_QUEST_FLAG
                    // and the labels need them.
                    if !super::svcstate::enabled() && !self.trace_svc {
                        super::ipcnames::request(asid, self.id, handle as u32, &full);
                    }
                    let bufs: Vec<(u64, u64)> = super::ipcnames::err_watch_request(asid, self.tpidrro_el0, handle as u32, &full).into_iter().filter(|&(a, n)| {
                        if a >> 63 == 0 {
                            return true;
                        }
                        // A log packet for lm: print it.
                        let p = self.read_el0_bytes(bus, a & !(1 << 63), n.min(0x1000) as usize);
                        if let Some(t) = super::ipcnames::lm_packet(asid, &p) {
                            crate::info!("[lm] {}: {}", super::svcstate::name_of(asid).trim(), t);
                        }
                        false
                    }).collect();
                    // SL_PROGRAM_ARGS: give the loader these arguments instead.
                    if imm == 0x21 && !super::ipcnames::program_args().is_empty() {
                        let label = super::ipcnames::pending_label(asid, self.tpidrro_el0).unwrap_or_default();
                        if let Some((desc, id, args)) = super::ipcnames::program_args_rewrite(&label, &full) {
                            let old = u32::from_le_bytes(full[desc * 4 + 8..desc * 4 + 12].try_into().unwrap());
                            let mut text = args.as_bytes().to_vec();
                            text.push(0);
                            // Below the sender's stack pointer: free while it waits.
                            let at = (self.sp_el[0] - 0x400 - text.len() as u64) & !0xf;
                            let d = super::ipcnames::a_descriptor(at, text.len() as u64, old);
                            let patch = [(at, text), (msg + desc as u64 * 4, d.iter().flat_map(|v| v.to_le_bytes()).collect())];
                            let mut ok = true;
                            for (a, bytes) in &patch {
                                for (i, &byte) in bytes.iter().enumerate() {
                                    match self.translate_raw(bus, a + i as u64, super::mmu::Access::Write, 0) {
                                        Ok(pa) => ok &= bus.mem.write_bytes(pa, &[byte]),
                                        Err(_) => ok = false,
                                    }
                                }
                            }
                            crate::info!(
                                "SL_PROGRAM_ARGS: {} gives the loader {:?} for program {:016x}{}",
                                super::svcstate::name_of(asid).trim(),
                                args,
                                id,
                                if ok { "" } else { " (FAILED to write the message)" }
                            );
                        }
                    }
                    let mut texts = Vec::new();
                    for (a, n) in bufs {
                        // A file system request's path or a setting's name,
                        // when the in buffer holds text.
                        let b = self.read_el0_bytes(bus, a, n.min(0x301) as usize);
                        let text: Vec<u8> = b.iter().take_while(|&&c| c != 0).copied().collect();
                        if !text.is_empty() && text.iter().all(|&c| (0x20..0x7f).contains(&c)) {
                            let t = String::from_utf8_lossy(&text).into_owned();
                            super::ipcnames::err_watch_annotate(asid, self.tpidrro_el0, &t);
                            texts.push(t);
                        }
                    }
                    // SL_SETTING: GetSettingsItemValue(name, key) to answer.
                    if texts.len() == 2
                        && !super::ipcnames::setting_overrides().is_empty()
                        && super::ipcnames::pending_label(asid, self.tpidrro_el0).is_some_and(|l| l.starts_with("set:sys#38 "))
                    {
                        super::ipcnames::setting_request(asid, self.tpidrro_el0, &full, &texts[0], &texts[1]);
                    }
                }
                // SL_TRACE_SVC=<process name or asid>:<svc>[:<count>[:calls]]: from
                // that call on, trace this core's next instructions (the
                // kernel's handling of it too), 20000 by default, once.
                if self.el == 0 && !self.trace {
                    if let Some((who, svc, count, calls)) = trace_svc_trigger() {
                        let asid = self.ttbr0[1] >> 48;
                        let hit = svc == imm as u64
                            && (who == super::svcstate::name_of(asid) || u64::from_str_radix(who.trim_start_matches("0x"), 16).is_ok_and(|a| a == asid));
                        static DONE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
                        if hit && !DONE.swap(true, std::sync::atomic::Ordering::Relaxed) {
                            crate::info!(
                                "core{}: SL_TRACE_SVC: asid {:#x} svc {:#x} at {:#x} at {} ms: tracing {} instructions",
                                self.id,
                                asid,
                                imm,
                                self.cur_pc,
                                bus.clock.us() / 1000,
                                count
                            );
                            self.trace = true;
                            self.trace_left = count;
                            self.trace_calls = calls;
                        }
                    }
                }
                let traced = self.trace_svc && self.el == 0 && self.trace_svc_asid.is_none_or(|a| a == self.ttbr0[1] >> 48);
                let remember = self.el == 0 && super::svcstate::enabled();
                if traced || remember {
                    let asid = self.ttbr0[1] >> 48;
                    // SL_LOG_MOD: place the process's module tracepoints.
                    if remember {
                        let name = super::svcstate::name_of(asid);
                        if super::svcstate::mod_tracepoint_pending(name.trim()) {
                            if let Some(base) = self.module_base(bus, self.cur_pc) {
                                super::svcstate::resolve_mod_tracepoints(name.trim(), base);
                            }
                        }
                    }
                    let mut extra = String::new();
                    if imm == 0x27 {
                        // OutputDebugString(ptr, len)
                        let n = (self.x[1] as usize).min(512);
                        let b = self.read_el0_bytes(bus, self.x[0], n);
                        extra = format!(" \"{}\"", String::from_utf8_lossy(&b).trim_end());
                        if remember {
                            super::svcstate::debug_string(asid, String::from_utf8_lossy(&b).trim_end());
                        }
                    } else if imm == 0x1f || imm == 0x71 {
                        // ConnectToNamedPort(_, name) / ManageNamedPort(_, name, ..)
                        let b = self.read_el0_bytes(bus, self.x[1], 12);
                        let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
                        extra = format!(" \"{}\"", String::from_utf8_lossy(&b[..end]));
                    } else if imm == 0x79 {
                        // CreateProcess(_, params, ..): name[12] and program id.
                        let b = self.read_el0_bytes(bus, self.x[1], 0x20);
                        if b.len() == 0x20 {
                            let end = b[..12].iter().position(|&c| c == 0).unwrap_or(12);
                            let tid = u64::from_le_bytes(b[0x10..0x18].try_into().unwrap());
                            extra = format!(" \"{}\" program {:016x}", String::from_utf8_lossy(&b[..end]), tid);
                            if remember {
                                super::svcstate::created(&String::from_utf8_lossy(&b[..end]));
                            }
                        }
                    } else if (imm == 0x1c || imm == 0x18 && self.x[2] == 0) && self.x[3] == u64::MAX {
                        // A wait without timeout: who waits (frame chain).
                        extra = format!(" lr {:#x} bt", self.x[30]);
                        let mut fp = self.x[29];
                        for _ in 0..12 {
                            let f = self.read_el0_bytes(bus, fp, 16);
                            if f.len() < 16 || fp == 0 {
                                break;
                            }
                            extra += &format!(" {:#x}", u64::from_le_bytes(f[8..16].try_into().unwrap()));
                            fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                        }
                    } else if imm == 0x18 || imm == 0x43 {
                        // Wait handle lists: (handles, count).
                        let (ptr, n) = if imm == 0x18 { (self.x[1], self.x[2]) } else { (self.x[1], self.x[2]) };
                        let b = self.read_el0_bytes(bus, ptr, (n.min(16) * 4) as usize);
                        extra = String::from(" handles");
                        for w in b.chunks_exact(4) {
                            let h = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                            extra += &format!(" {:x}", h);
                            if let Some(n) = super::ipcnames::name_of(asid, h) {
                                extra += &format!("({})", n);
                            }
                        }
                        if imm == 0x18 && self.x[3] == u64::MAX {
                            // Waits for good: who waits (frame chain).
                            extra += &format!(" lr {:#x} bt", self.x[30]);
                            let mut fp = self.x[29];
                            for _ in 0..12 {
                                let f = self.read_el0_bytes(bus, fp, 16);
                                if f.len() < 16 || fp == 0 {
                                    break;
                                }
                                extra += &format!(" {:#x}", u64::from_le_bytes(f[8..16].try_into().unwrap()));
                                fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                            }
                        }
                        if imm == 0x43 {
                            let t = self.read_el0_bytes(bus, self.tpidrro_el0, 0x40);
                            extra += " tls";
                            for w in t.chunks_exact(4) {
                                extra += &format!(" {:08x}", u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
                            }
                        }
                    } else if imm == 0x21 || imm == 0x22 {
                        // IPC: the message header and CMIF magic/command in TLS
                        // (SendSyncRequestWithUserBuffer: in the buffer at x0,
                        // handle in x2).
                        let (msg, handle) = if imm == 0x22 { (self.x[0], self.x[2]) } else { (self.tpidrro_el0, self.x[0]) };
                        let b = self.read_el0_bytes(bus, msg, 0x40);
                        // Domain requests carry the command further in.
                        let full = self.read_el0_bytes(bus, msg, 0x80);
                        extra = super::ipcnames::request(asid, self.id, handle as u32, &full);
                        for (a, n) in super::ipcnames::fatal_context(asid, handle as u32, &full) {
                            // x0..x28, fp, lr, sp, pc
                            let d = self.read_el0_bytes(bus, a, n.min(0x400) as usize);
                            extra += &format!(" context[{}] {}", n, super::ipcnames::hex_words(&d));
                        }
                        for (a, n) in super::ipcnames::nvdrv_ioctl(asid, self.id, handle as u32, &full) {
                            let d = self.read_el0_bytes(bus, a, n.min(0x200) as usize);
                            extra += &format!(" in[{}] {}", n, super::ipcnames::hex_words(&d));
                            if n > 0x200 {
                                // Large structs keep results (fences) at the end.
                                let t = self.read_el0_bytes(bus, a + n - 0x40, 0x40);
                                extra += &format!(" .. {}", super::ipcnames::hex_words(&t));
                            }
                        }
                        extra += " tls";
                        for w in b.chunks_exact(4) {
                            extra += &format!(" {:08x}", u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
                        }
                        // SL_TRACE_BT=1: the caller chain of every request
                        // (x30, then the saved frame records).
                        if imm == 0x21 && crate::log::flag("SL_TRACE_BT", false) {
                            extra += &format!(" bt {:#x}", self.x[30]);
                            let mut fp = self.x[29];
                            for _ in 0..8 {
                                let f = self.read_el0_bytes(bus, fp, 16);
                                if f.len() < 16 || fp == 0 {
                                    break;
                                }
                                extra += &format!(" {:#x}", u64::from_le_bytes(f[8..16].try_into().unwrap()));
                                fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                            }
                        }
                        // A process asking sm for "fatal:u" is about to
                        // report an error: show where it came from.
                        if b.len() >= 16 && &b[8..14] == b"fatal:" {
                            extra += &format!("\n  fatal request: x19..x28 {:x?}\n  backtrace", &self.x[19..29]);
                            for r in 19..29 {
                                let t = self.read_el0_bytes(bus, self.x[r], 48);
                                if t.len() >= 4 && t[..4].iter().all(|c| c.is_ascii_graphic() || *c == b' ') {
                                    let end = t.iter().position(|&c| c == 0).unwrap_or(t.len());
                                    extra += &format!(" x{}=\"{}\"", r, String::from_utf8_lossy(&t[..end]));
                                }
                            }
                            let mut fp = self.x[29];
                            for _ in 0..16 {
                                let f = self.read_el0_bytes(bus, fp, 16);
                                if f.len() < 16 || fp == 0 {
                                    break;
                                }
                                let lr = u64::from_le_bytes(f[8..16].try_into().unwrap());
                                extra += &format!(" {:#x}", lr);
                                fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                            }
                        }
                    }
                    if remember {
                        if imm == 0x21 {
                            let tls = self.read_el0_bytes(bus, self.tpidrro_el0, 16);
                            super::svcstate::note_request(asid, &tls);
                        }
                        let short = extra.split(" tls ").next().unwrap_or("").to_string();
                        let line = format!(
                            "pc {:#x} svc {:#04x} x0={:#x} x1={:#x} x2={:#x} x3={:#x}{}",
                            self.cur_pc, imm, self.x[0], self.x[1], self.x[2], self.x[3], short
                        );
                        super::svcstate::record(asid, self.tpidrro_el0, bus.clock.us(), self.ttbr0[1], self.cur_pc, line);
                    }
                    if traced {
                        crate::info!(
                            "SVC core{} asid {:#x} t{:x} pc {:#x} svc {:#04x} x0={:#x} x1={:#x} x2={:#x} x3={:#x}{}",
                            self.id,
                            asid,
                            self.tpidrro_el0 & 0xffff_ffff,
                            self.cur_pc,
                            imm,
                            self.x[0],
                            self.x[1],
                            self.x[2],
                            self.x[3],
                            extra
                        );
                        let pend = (asid, imm, self.cur_pc);
                        if self.pending_svc.len() >= 256 {
                            self.pending_svc.remove(0);
                        }
                        self.pending_svc.push(pend);
                    }
                }
                let target = if self.el == 0 { self.default_sync_target() } else { self.el };
                let esr = ((ec::SVC64 as u64) << 26) | (1 << 25) | imm as u64;
                self.take_exception(target, ExcKind::Sync, esr, None, next);
            }
            (0, 2) => {
                // HVC
                if self.el == 0 || self.scr_el3 & (1 << 8) == 0 || (self.el == 1 && !self.el2_enabled()) {
                    return Err(self.undefined());
                }
                let target = if self.el == 3 { 3 } else { 2 };
                let esr = ((ec::HVC64 as u64) << 26) | (1 << 25) | imm as u64;
                self.take_exception(target, ExcKind::Sync, esr, None, next);
            }
            (0, 3) => {
                // SMC
                if self.el == 0 {
                    return Err(self.undefined());
                }
                if self.trace_svc && self.el == 1 {
                    crate::info!(
                        "SMC core{} EL1 pc {:#x} #{} x0={:#x} x1={:#x} x2={:#x} x3={:#x}",
                        self.id,
                        self.cur_pc,
                        imm,
                        self.x[0],
                        self.x[1],
                        self.x[2],
                        self.x[3]
                    );
                    self.pending_smc = Some((self.x[0], self.cur_pc));
                }
                if self.el == 1 && self.el2_enabled() && self.hcr_el2 & (1 << 19) != 0 {
                    // HCR_EL2.TSC: trap to EL2, return to the SMC itself
                    let esr = ((ec::SMC64 as u64) << 26) | (1 << 25) | imm as u64;
                    self.take_exception(2, ExcKind::Sync, esr, None, self.cur_pc);
                    return Err(Abort);
                }
                if self.scr_el3 & (1 << 7) != 0 {
                    return Err(self.undefined()); // SCR_EL3.SMD
                }
                let esr = ((ec::SMC64 as u64) << 26) | (1 << 25) | imm as u64;
                self.take_exception(3, ExcKind::Sync, esr, None, next);
            }
            (1, 0) => {
                // BRK
                let target = self.default_sync_target();
                let esr = ((ec::BRK64 as u64) << 26) | (1 << 25) | imm as u64;
                crate::debug!("core{}: BRK #{:#x} at {:#x}", self.id, imm, self.cur_pc);
                self.take_exception(target, ExcKind::Sync, esr, None, self.cur_pc);
            }
            (2, 0) => {
                // HLT: semihosting-style halt; stop this core.
                crate::info!("core{}: HLT #{:#x} at {:#x}", self.id, imm, self.cur_pc);
                self.stopped = true;
                self.pc = self.cur_pc;
            }
            _ => return Err(self.undefined()),
        }
        Err(Abort)
    }
}

/// SL_TRACE_SVC=<name or asid>:<svc>[:<count>[:calls]], parsed once.
fn trace_svc_trigger() -> Option<(&'static str, u64, u64, bool)> {
    static T: std::sync::OnceLock<Option<(String, u64, u64, bool)>> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        let v = std::env::var("SL_TRACE_SVC").ok()?;
        let mut it = v.split(':');
        let who = it.next()?.to_string();
        let svc = u64::from_str_radix(it.next()?.trim_start_matches("0x"), 16).ok()?;
        let count = it.next().and_then(|c| c.parse().ok()).unwrap_or(20000);
        let calls = it.next() == Some("calls");
        Some((who, svc, count, calls))
    })
    .as_ref()
    .map(|(w, s, c, k)| (w.as_str(), *s, *c, *k))
}
