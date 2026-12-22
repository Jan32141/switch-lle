//! Command line front end.

use std::path::PathBuf;
use std::process::ExitCode;
use switch_lle::loader::{self, BootMode, Config};
use switch_lle::log::{self, Level};
use switch_lle::machine::StopReason;
use switch_lle::soc::display;
use switch_lle::soc::touch::TouchState;

const USAGE: &str = "\
switch-lle - low-level Nintendo Switch (Tegra X1) emulator

USAGE:
    switch-lle rcm <payload.bin> [options]       run an RCM payload on the BPMP
    switch-lle bootrom <bootrom.bin> [options]   cold boot from a BootROM dump
    switch-lle bootrom builtin [options]         cold boot with switch-lle's own BootROM
                                                 (fw/bootrom: BCT and bootloader from BOOT0)
    switch-lle a64 <image> [options]             run an AArch64 image on core 0 (EL3)

STORAGE / CONSOLE DATA (all are your own dumps):
    --boot0 <file>  --boot1 <file>  --rawnand <file>   eMMC partitions; a split dump
                                   (hekate's rawnand.bin.00, .01, ...) is joined when
                                   given its first part, its name without the number
                                   or the folder holding the parts
    --nand <dir>                   build the eMMC user area from a folder instead of a
                                   rawnand dump: standard partition table, partitions
                                   from files named like them (PRODINFO, SYSTEM, ...),
                                   'package2' goes into the BCPKG2 partitions;
                                   SAFE/SYSTEM/USER may be folders (FAT32 + BIS
                                   encryption with --keys) or are made empty
    --firmware <dir>               system update .nca files for the virtual SYSTEM
    --sd <file>                    raw SD card image
    --gamecard <file.xci>          a game card in the slot (game card ASIC on SDMMC2;
                                   the ASIC handshake is not emulated yet)
    --writable                     let the guest write to the images
    --sd-writable                  let the guest write to the SD card image only (the
                                   eMMC images stay untouched)
    --fresh                        start without the console's saved writes and do not
                                   save them (--nand <dir>: <dir>/saved_writes.bin;
                                   --rawnand <file>: <file>.saved_writes.bin next to it)
    --fuses <file>                 fuse cache dump (0x7000F900.., 0x300 bytes)
    --dev                          a development unit (dev kit): fuses read as
                                   development, for dev keys and a dev NAND
                                   (without --fuses)
    --config-id <name>             board name (PRODINFO ConfigurationId1) for this
                                   run, e.g. to run an SDEV NAND without its PCIe
                                   host bridge: --config-id EDEV_00_01_00_00
    --keyslot <n>=<hex>            preload an SE AES key slot
    --keys <prod.keys>             console keys (Lockpick_RCM format) for secrets the
                                   emulator cannot derive: secure_boot_key, tsec_key,
                                   tsec_root_key_02 (stand-in for the TSEC keygen run)
    --fuse <off>=<val>             set one fuse cache word (offset from 0x7000F800)
    --package1-dec <file>          a legitimately obtained, already-decrypted
                                   package1 (pk11) blob, spliced in for the SE
                                   pk11 decrypt when a unit's package1 key is
                                   not in the keyfile (prototype/dev units)
    --straps <val>                 APB_MISC_PP_STRAPPING_OPT_A (boot strap pins)
    --rcm-bootrom <file>           also map a BootROM in RCM mode
    --load <file>@<addr>           place a blob in physical memory
    --mariko                       emulate T210B01 instead of T210

AARCH64 MODE:
    --addr <addr>                  load address (default 0x80000000)
    --entry <addr>                 entry point (default = load address)

EXECUTION:
    --max-instr <n>                stop after n instructions (all CPUs)
    --ticks-per-us <n>             instructions per emulated microsecond (default 408,
                                   the BPMP clock in MHz)
    --slice <n>                    scheduler slice length (default 1024)
    --mmio-latency <ticks>         extra ticks per BPMP register access (default 40)
    --no-jit                       interpret BPMP code instead of translating it
    --no-timer-skip                emulate busy-waits on the microsecond timer cycle by cycle
    --no-realtime                  with --window: do not hold emulated time back to the
                                   real clock (waits and idle time pass at once)
    --dram <MiB>                   DRAM size (default 4096)
    --break-bpmp <addr>            stop when the BPMP reaches addr
    --break-a64 <addr>             stop when any CCPLEX core reaches addr
    --stop-on-undef                stop at the first undefined A64 instruction
    --log-a64 <addr>               log the registers whenever a CCPLEX core reaches addr
                                   (and keep running); slow: interpreter only
    --dump-a64 <pc>:<va>:<len>     hex-dump EL0 memory whenever a core reaches pc
    --watch-a64 <va>[-<end>]       log every CPU write into a virtual address range
                                   (8 bytes when no end is given); slow: interpreter only

DISPLAY:
    --window                       show the emulated screen in a window (X11/XWayland);
                                   the left mouse button is your finger on the
                                   touchscreen; closing the window stops the emulator.
                                   The SETTINGS menu on top attaches / detaches the left
                                   and right Joy-Con. Keys press Joy-Con
                                   buttons: arrows = D-pad, Enter/A = A, Backspace/B = B,
                                   X, Y, Q/E = L/R, Z/C = ZL/ZR, =/- = +/-, H = HOME
    --tap <x>,<y>@<ms>[+<dur>]     touch the screen at (x, y) (1280x720 landscape) at
                                   <ms> of emulated time for <dur> ms (default 100)

ENVIRONMENT (on by default; set to 0 to turn off):
    SL_HOST_GPU                    draw on the host graphics card (falls back to software)
    SL_GPU_THREAD                  GPU command processing on its own thread
    SL_ADSP_THREAD                 the audio DSP on its own thread
    SL_ADSP_JIT                    translate the audio DSP's code
    SL_SHADER_JIT                  compile shaders to host code
    SL_JOYCON                      Joy-Con attached at boot (also L or R: only that one)
    Build with `--features nolog` for no log output at all.

DEBUG OUTPUT:
    --log <error|warn|info|debug|trace>
    --trace-bpmp  --trace-a64  --trace-mmio
    --trace-adsp                   log every audio DSP (Cortex-A9) instruction
    --dump-emmc <file>             after the run, save the eMMC user area
                                   (sparse file)
    --trace-svc                    log Horizon system calls (SVC from EL0)
    --trace-svc-asid <asid>        ... of one address space only
    --stop-on-fatal                stop when a process asks sm for fatal:u
    --trace-el0 <asid>:<lo>-<hi>   log every EL0 instruction of one address
                                   space in [lo, hi) (virtual addresses)
    --trace-from <n>               start tracing (and --trace-svc, and --log
                                   levels above warn) after n instructions
    --trace-el0-at <pc>            start the --trace-el0 trace when a core reaches pc
    --trace-range <lo>-<hi>        only trace MMIO in [lo, hi)
    --fb-dump <file.png|.ppm>      write the display framebuffer on exit (and on Ctrl+C)
    --rt-dump <file.png>           write the GPU's last render target on exit
    --profile                      print a PC histogram of the BPMP / core 0
    --fb-raw                       dump the portrait scan-out without rotating
    --fb-every <ms>                also save <file>-NNNN.ppm every ms of emulated time
    --dump-iram <file>             write IRAM contents on exit
    --dump-mem <addr>+<len>=<file> write a physical memory range on exit
    --quiet-uart                   do not echo UART output
    --serial                       UART-A is this terminal: keys typed go to it, its
                                   output appears as is (for a shell on the serial
                                   console; Ctrl+C stops the emulator)
    --kbd                          with --window: the keyboard types on UART-A (a
                                   serial keyboard, e.g. for lleix) instead of
                                   pressing Joy-Con buttons (layout: SL_KBD=us|de,
                                   else from LANG)
";

fn parse_num(s: &str) -> Result<u64, String> {
    let s = s.replace('_', "");
    let r = if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(h, 16)
    } else {
        s.parse()
    };
    r.map_err(|_| format!("invalid number '{}'", s))
}

fn parse_hex(s: &str) -> Result<Vec<u8>, String> {
    if !s.len().is_multiple_of(2) {
        return Err(format!("odd-length hex string '{}'", s));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| format!("invalid hex '{}'", s)))
        .collect()
}

struct Options {
    mode: BootMode,
    cfg: Config,
    max_instr: Option<u64>,
    slice: u64,
    trace_bpmp: bool,
    trace_adsp: bool,
    trace_a64: bool,
    trace_mmio: bool,
    trace_from: u64,
    trace_el0_at: Option<u64>,
    trace_range: Option<(u64, u64)>,
    fb_dump: Option<PathBuf>,
    rt_dump: Option<PathBuf>,
    fb_every_ms: u64,
    profile: bool,
    fb_raw: bool,
    window: bool,
    no_realtime: bool,
    no_timer_skip: bool,
    no_jit: bool,
    trace_svc: bool,
    trace_svc_asid: Option<u64>,
    log_level: Level,
    stop_on_fatal: bool,
    trace_el0: Option<(u64, u64, u64)>,
    mmio_latency: u64,
    jit_verify: bool,
    /// Scripted taps: (x, y, at ms of emulated time, duration ms)
    taps: Vec<(u32, u32, u64, u64)>,
    dump_iram: Option<PathBuf>,
    dump_emmc: Option<PathBuf>,
    dump_mem: Vec<(u64, usize, PathBuf)>,
    quiet_uart: bool,
    serial: bool,
    kbd: bool,
    break_bpmp: Vec<u32>,
    break_a64: Vec<u64>,
    watch_a64: Vec<(u64, u64)>,
    log_a64: Vec<u64>,
    dump_a64: Vec<(u64, u64, usize)>,
    stop_on_undef: bool,
}

fn parse_args(args: Vec<String>) -> Result<Options, String> {
    let mut it = args.into_iter();
    let cmd = it.next().ok_or("missing command")?;
    let file = PathBuf::from(it.next().ok_or("missing image file")?);
    let mut cfg = Config::default();
    let mut o = Options {
        mode: BootMode::Rcm(file.clone()),
        cfg: Config::default(),
        max_instr: None,
        slice: 1024,
        trace_bpmp: false,
        trace_adsp: false,
        trace_a64: false,
        trace_mmio: false,
        trace_from: 0,
        trace_el0_at: None,
        trace_range: None,
        fb_dump: None,
        rt_dump: None,
        fb_every_ms: 0,
        profile: false,
        fb_raw: false,
        window: false,
        no_realtime: false,
        no_timer_skip: false,
        no_jit: false,
        trace_svc: false,
        trace_svc_asid: None,
        log_level: Level::Info,
        stop_on_fatal: false,
        trace_el0: None,
        mmio_latency: switch_lle::bus::DEFAULT_MMIO_LATENCY,
        jit_verify: false,
        taps: vec![],
        dump_iram: None,
        dump_emmc: None,
        dump_mem: vec![],
        quiet_uart: false,
        serial: false,
        kbd: false,
        break_bpmp: vec![],
        break_a64: vec![],
        watch_a64: vec![],
        log_a64: vec![],
        dump_a64: vec![],
        stop_on_undef: false,
    };
    let mut addr = 0x8000_0000u64;
    let mut entry = None;
    let next = |it: &mut std::vec::IntoIter<String>, flag: &str| it.next().ok_or(format!("{} needs a value", flag));
    while let Some(a) = it.next() {
        match a.as_str() {
            "--boot0" => cfg.boot0 = Some(next(&mut it, &a)?.into()),
            "--boot1" => cfg.boot1 = Some(next(&mut it, &a)?.into()),
            "--rawnand" => cfg.rawnand = Some(next(&mut it, &a)?.into()),
            "--sd" => cfg.sd = Some(next(&mut it, &a)?.into()),
            "--gamecard" => cfg.gamecard = Some(next(&mut it, &a)?.into()),
            "--writable" => cfg.writable_storage = true,
            "--sd-writable" => cfg.writable_sd = true,
            "--fresh" => cfg.fresh_nand = true,
            "--fuses" => cfg.fuses = Some(next(&mut it, &a)?.into()),
            "--dev" => cfg.dev_unit = true,
            "--config-id" => cfg.config_id = Some(next(&mut it, &a)?),
            "--rcm-bootrom" => cfg.bootrom_for_rcm = Some(next(&mut it, &a)?.into()),
            "--mariko" => cfg.mariko = true,
            "--fuse" => {
                let v = next(&mut it, &a)?;
                let (o, x) = v.split_once('=').ok_or("--fuse expects <off>=<val>")?;
                cfg.fuse_overrides.push((parse_num(o)? as u32, parse_num(x)? as u32));
            }
            "--nand" => cfg.nand = Some(next(&mut it, &a)?.into()),
            "--firmware" => cfg.firmware = Some(next(&mut it, &a)?.into()),
            "--keys" => cfg.keys = Some(next(&mut it, &a)?.into()),
            "--package1-dec" => cfg.package1_dec = Some(next(&mut it, &a)?.into()),
            "--straps" => cfg.straps = Some(parse_num(&next(&mut it, &a)?)? as u32),
            "--keyslot" => {
                let v = next(&mut it, &a)?;
                let (n, k) = v.split_once('=').ok_or("--keyslot expects <n>=<hex>")?;
                let slot = parse_num(n)? as usize;
                if slot > 15 {
                    return Err("key slot must be 0..15".into());
                }
                cfg.keyslots.push((slot, parse_hex(k)?));
            }
            "--load" => {
                let v = next(&mut it, &a)?;
                let (f, at) = v.rsplit_once('@').ok_or("--load expects <file>@<addr>")?;
                cfg.loads.push((f.into(), parse_num(at)?));
            }
            "--addr" => addr = parse_num(&next(&mut it, &a)?)?,
            "--entry" => entry = Some(parse_num(&next(&mut it, &a)?)?),
            "--max-instr" => o.max_instr = Some(parse_num(&next(&mut it, &a)?)?),
            "--ticks-per-us" => cfg.ticks_per_us = parse_num(&next(&mut it, &a)?)?.max(1),
            "--slice" => o.slice = parse_num(&next(&mut it, &a)?)?.max(1),
            "--dram" => cfg.dram_size = parse_num(&next(&mut it, &a)?)? << 20,
            "--break-bpmp" => o.break_bpmp.push(parse_num(&next(&mut it, &a)?)? as u32),
            "--break-a64" => o.break_a64.push(parse_num(&next(&mut it, &a)?)?),
            "--log-a64" => o.log_a64.push(parse_num(&next(&mut it, &a)?)?),
            "--dump-a64" => {
                let v = next(&mut it, &a)?;
                let p: Vec<&str> = v.split(':').collect();
                if p.len() != 3 {
                    return Err("--dump-a64 expects <pc>:<va>:<len>".into());
                }
                o.dump_a64.push((parse_num(p[0])?, parse_num(p[1])?, parse_num(p[2])? as usize));
            }
            "--watch-a64" => {
                let v = next(&mut it, &a)?;
                let range = match v.split_once('-') {
                    Some((lo, hi)) => (parse_num(lo)?, parse_num(hi)?),
                    None => (parse_num(&v)?, parse_num(&v)? + 8),
                };
                o.watch_a64.push(range);
            }
            "--stop-on-undef" => o.stop_on_undef = true,
            "--trace-bpmp" => o.trace_bpmp = true,
            "--trace-adsp" => o.trace_adsp = true,
            "--trace-a64" => o.trace_a64 = true,
            "--trace-mmio" => o.trace_mmio = true,
            "--trace-range" => {
                let v = next(&mut it, &a)?;
                let (lo, hi) = v.split_once('-').ok_or("--trace-range expects <lo>-<hi>")?;
                o.trace_range = Some((parse_num(lo)?, parse_num(hi)?));
            }
            "--trace-from" => o.trace_from = parse_num(&next(&mut it, &a)?)?,
            "--fb-dump" => o.fb_dump = Some(next(&mut it, &a)?.into()),
            "--rt-dump" => o.rt_dump = Some(next(&mut it, &a)?.into()),
            "--profile" => o.profile = true,
            "--fb-raw" => o.fb_raw = true,
            "--window" => o.window = true,
            "--no-realtime" => o.no_realtime = true,
            "--no-timer-skip" => o.no_timer_skip = true,
            "--no-jit" => o.no_jit = true,
            "--trace-svc" => o.trace_svc = true,
            "--trace-svc-asid" => {
                o.trace_svc = true;
                o.trace_svc_asid = Some(parse_num(&next(&mut it, &a)?)?);
            }
            "--stop-on-fatal" => o.stop_on_fatal = true,
            "--trace-el0" => {
                let v = next(&mut it, &a)?;
                let err = "--trace-el0 expects <asid>:<lo>-<hi>";
                let (asid, range) = v.split_once(':').ok_or(err)?;
                let (lo, hi) = range.split_once('-').ok_or(err)?;
                o.trace_el0 = Some((parse_num(asid)?, parse_num(lo)?, parse_num(hi)?));
            }
            "--trace-el0-at" => o.trace_el0_at = Some(parse_num(&next(&mut it, &a)?)?),
            "--mmio-latency" => o.mmio_latency = parse_num(&next(&mut it, &a)?)?,
            "--jit-verify" => o.jit_verify = true,
            "--tap" => {
                // x,y@ms[+duration]
                let v = next(&mut it, &a)?;
                let bad = || format!("--tap expects x,y@ms[+duration], got '{}'", v);
                let (pos, when) = v.split_once('@').ok_or_else(bad)?;
                let (x, y) = pos.split_once(',').ok_or_else(bad)?;
                let (at, dur) = when.split_once('+').unwrap_or((when, "100"));
                o.taps.push((parse_num(x)? as u32, parse_num(y)? as u32, parse_num(at)?, parse_num(dur)?));
            }
            "--fb-every" => o.fb_every_ms = parse_num(&next(&mut it, &a)?)?,
            "--dump-mem" => {
                let v = next(&mut it, &a)?;
                let (range, f) = v.split_once('=').ok_or("--dump-mem expects <addr>+<len>=<file>")?;
                let (addr, len) = range.split_once('+').ok_or("--dump-mem expects <addr>+<len>=<file>")?;
                o.dump_mem.push((parse_num(addr)?, parse_num(len)? as usize, f.into()));
            }
            "--dump-iram" => o.dump_iram = Some(next(&mut it, &a)?.into()),
            "--dump-emmc" => o.dump_emmc = Some(next(&mut it, &a)?.into()),
            "--quiet-uart" => o.quiet_uart = true,
            "--serial" => o.serial = true,
            "--kbd" => o.kbd = true,
            "--log" => {
                let l = match next(&mut it, &a)?.as_str() {
                    "error" => Level::Error,
                    "warn" => Level::Warn,
                    "info" => Level::Info,
                    "debug" => Level::Debug,
                    "trace" => Level::Trace,
                    other => return Err(format!("unknown log level '{}'", other)),
                };
                o.log_level = l;
                log::set_level(l);
            }
            other => return Err(format!("unknown option '{}'", other)),
        }
    }
    o.mode = match cmd.as_str() {
        "rcm" => BootMode::Rcm(file),
        "bootrom" => BootMode::BootRom(file),
        "a64" => BootMode::Aarch64 { image: file, addr, entry: entry.unwrap_or(addr) },
        other => return Err(format!("unknown command '{}'", other)),
    };
    o.cfg = cfg;
    Ok(o)
}

/// The picture for the window: what the display controllers scan out once
/// Horizon's compositor drives them; before that, the GPU's last drawn
/// frame when there is one.
fn shown_frame(m: &mut switch_lle::machine::Machine) -> Option<(u32, u32, Vec<u8>)> {
    if m.bus.dev.display.iter().any(|d| d.composited()) {
        if let Some(s) = screen_rgb(m, false) {
            return Some(s);
        }
    }
    let b = &mut m.bus;
    b.dev.gpu_draw_target(&mut b.mem, &b.clock, &mut b.sig).or_else(|| screen_rgb(m, false))
}

/// Write the current scan-out framebuffer as PPM. Returns its size.
fn dump_framebuffer(m: &switch_lle::machine::Machine, path: &std::path::Path, raw: bool) -> Option<(u32, u32)> {
    let (w, h, rgb) = screen_rgb(m, raw)?;
    let img = if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("ppm")) {
        let mut img = format!("P6\n{} {}\n255\n", w, h).into_bytes();
        img.extend_from_slice(&rgb);
        img
    } else {
        switch_lle::png::encode_rgb(w, h, &rgb)
    };
    if let Err(e) = std::fs::write(path, img) {
        eprintln!("     cannot write {}: {}", path.display(), e);
        return None;
    }
    Some((w, h))
}

/// The picture on the emulated screen as (width, height, RGB).
fn screen_rgb(m: &switch_lle::machine::Machine, raw: bool) -> Option<(u32, u32, Vec<u8>)> {
    // The display controllers are SMMU clients (swgroups DC and DCB).
    let read = |d: usize| {
        let pds = m.bus.dev.mc.smmu_client_pd([0x240, 0x244][d]);
        move |a: u64, out: &mut [u8]| {
            let Some(pds) = pds else { return m.bus.read_bytes(a, out) };
            let mut done = 0;
            while done < out.len() {
                let va = a + done as u64;
                let n = ((0x1000 - (va & 0xfff)) as usize).min(out.len() - done);
                match switch_lle::soc::mc::smmu_translate(&m.bus.mem, pds[(va >> 32) as usize & 3], va & 0xffff_ffff) {
                    Some(pa) => m.bus.read_bytes(pa, &mut out[done..done + n]),
                    None => out[done..done + n].fill(0),
                }
                done += n;
            }
        }
    };
    let (w, h, rgb) = m.bus.dev.display[0].composite(read(0)).or_else(|| m.bus.dev.display[1].composite(read(1)))?;
    // The panel is mounted rotated: show portrait scan-out as the landscape
    // picture the user sees (portrait row 1279-x, column y = screen (x, y)).
    let (w, h, rgb) = if raw || w >= h {
        (w, h, rgb)
    } else {
        let mut out = vec![0u8; rgb.len()];
        for y in 0..w {
            for x in 0..h {
                let s = (((h - 1 - x) * w + y) * 3) as usize;
                let d = ((y * h + x) * 3) as usize;
                out[d..d + 3].copy_from_slice(&rgb[s..s + 3]);
            }
        }
        (h, w, out)
    };
    Some((w, h, rgb))
}

/// Run while sampling the BPMP / core 0 PC every 997 instructions; prints
/// the hottest 256-byte code regions at the end.
fn run_with_profile(m: &mut switch_lle::machine::Machine, o: &Options) -> StopReason {
    use std::collections::HashMap;
    let mut hist: HashMap<(String, u64), u64> = HashMap::new();
    // SL_PROFILE_DUMP=<dir>: save each hot region's code there.
    let dump_dir = std::env::var("SL_PROFILE_DUMP").ok();
    let mut code: HashMap<(String, u64), Vec<u8>> = HashMap::new();
    // SL_PROFILE_FROM=<n>: run the first n instructions unsampled (to
    // profile a later phase, such as the HOME menu).
    if let Some(from) = std::env::var("SL_PROFILE_FROM").ok().and_then(|v| v.parse::<f64>().ok()) {
        eprintln!("[prof ] running {:.2}e9 instructions before sampling", from / 1e9);
        let r = m.run(Some(from as u64));
        switch_lle::log::flush();
        if r != StopReason::InstructionLimit {
            return r;
        }
    }
    let mut last_note = std::time::Instant::now();
    let r = loop {
        // Profiling prints no progress lines of its own: show that it runs.
        if last_note.elapsed().as_secs() >= 5 {
            last_note = std::time::Instant::now();
            eprintln!("[prof ] {:.2}e9 instr, emulated {} ms", m.total_instructions() as f64 / 1e9, m.bus.clock.us() / 1000);
            switch_lle::log::flush();
        }
        let limit = m.total_instructions() + 9973;
        let limit = o.max_instr.map_or(limit, |max| limit.min(max));
        let r = m.run(Some(limit));
        if !m.bpmp.halted {
            *hist.entry(("B".into(), m.bpmp.pc() as u64 & !0xff)).or_default() += 1;
        }
        if m.adsp_running && !m.adsp.halted && !m.adsp.waiting {
            *hist.entry(("ADSP".into(), m.adsp.r[15] as u64 & !0x3f)).or_default() += 1;
        }
        for i in 0..m.cores.len() {
            let c = &mut m.cores[i];
            if !c.halted && !c.waiting {
                let who = if c.el == 0 { format!("{}/EL0 {:#x}", i, c.ttbr0[1] >> 48) } else { format!("{}/EL{}", i, c.el) };
                let key = (who, c.pc & !0xff);
                // The region's code, read while the core is in its address
                // space (written out at the end with SL_PROFILE_DUMP).
                if dump_dir.is_some() && !code.contains_key(&key) {
                    let (el, va) = (c.el, key.1);
                    if let Ok(pa) = c.translate_raw(&mut m.bus, va, switch_lle::cpu::a64::mmu::Access::Exec, el) {
                        let mut b = vec![0u8; 0x100];
                        m.bus.read_bytes(pa, &mut b);
                        code.insert(key.clone(), b);
                    }
                }
                *hist.entry(key).or_default() += 1;
            }
        }
        if r != StopReason::InstructionLimit || o.max_instr.is_some_and(|max| m.total_instructions() >= max) {
            break r;
        }
    };
    let total: u64 = hist.values().sum();
    let mut v: Vec<_> = hist.into_iter().collect();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    eprintln!("---- profile ({} samples, B = BPMP, n/ELx = CCPLEX core n)", total);
    for ((cpu, pc), n) in v.iter().take(30) {
        eprintln!("     {:6} {:#018x}  {:5.1}%", cpu, pc, *n as f64 * 100.0 / total.max(1) as f64);
    }
    // Totals per processor / exception level / address space.
    let mut per: HashMap<&str, u64> = HashMap::new();
    for ((cpu, _), n) in &v {
        *per.entry(cpu.as_str()).or_default() += n;
    }
    let mut per: Vec<_> = per.into_iter().collect();
    per.sort_by(|a, b| b.1.cmp(&a.1));
    eprintln!("---- by processor (n/EL0 <asid> = a process)");
    for (cpu, n) in per.iter().take(16) {
        eprintln!("     {:12} {:5.1}%", cpu, *n as f64 * 100.0 / total.max(1) as f64);
    }
    if let Some(dir) = &dump_dir {
        let _ = std::fs::create_dir_all(dir);
        for (key, _) in v.iter().take(30) {
            if let Some(b) = code.get(key) {
                let name: String = key.0.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
                let _ = std::fs::write(format!("{}/{}_{:x}.bin", dir, name, key.1), b);
            }
        }
    }
    r
}

/// Save what the console wrote to a generated NAND (see
/// `sdmmc::Journal`), so the next run starts where this one left off.
fn save_storage(m: &mut switch_lle::machine::Machine) {
    if let Some(card) = m.bus.dev.sdmmc[3].card.as_mut() {
        card.save_journal();
    }
}

/// The Joy-Con button an X11 key code stands for, as (right, shared,
/// left) report bits: arrows = D-pad, Enter / A = A, Backspace / B = B,
/// X, Y, Q / E = L / R, Z / C = ZL / ZR, + / - (= and - keys), H or Home =
/// HOME, F12 = Capture.
fn key_button(keycode: u8) -> Option<(u8, u8, u8)> {
    Some(match keycode {
        111 => (0, 0, 0x02),       // Up
        116 => (0, 0, 0x01),       // Down
        113 => (0, 0, 0x08),       // Left
        114 => (0, 0, 0x04),       // Right
        36 | 104 | 38 => (0x08, 0, 0), // Enter, keypad Enter, A
        22 | 56 => (0x04, 0, 0),   // Backspace, B
        53 => (0x02, 0, 0),        // X
        29 => (0x01, 0, 0),        // Y
        24 => (0, 0, 0x40),        // Q = L
        26 => (0x40, 0, 0),        // E = R
        52 => (0, 0, 0x80),        // Z = ZL
        54 => (0x80, 0, 0),        // C = ZR
        21 | 86 => (0, 0x02, 0),   // = / keypad + : PLUS
        20 | 82 => (0, 0x01, 0),   // - / keypad - : MINUS
        43 | 110 => (0, 0x10, 0),  // H, Home: HOME
        96 => (0, 0x20, 0),        // F12: Capture
        _ => return None,
    })
}

/// Apply the command-line settings to a freshly built machine.
fn configure(m: &mut switch_lle::machine::Machine, o: &Options) {
    let tracing_deferred = o.trace_from > 0;
    m.bpmp.trace = o.trace_bpmp && !tracing_deferred;
    m.adsp.trace = o.trace_adsp && !tracing_deferred;
    // SL_ADSP_WATCH=addr,addr,...: log when the ADSP executes these.
    if let Ok(v) = std::env::var("SL_ADSP_WATCH") {
        m.adsp.watch = v
            .split(',')
            .filter_map(|a| u32::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok())
            .map(|a| (a & !1, 0))
            .collect();
    }
    m.bpmp.breakpoints = o.break_bpmp.clone();
    m.bus.trace_mmio = o.trace_mmio && !tracing_deferred;
    m.bus.trace_range = o.trace_range;
    m.bus.skip_timer_polls = !o.no_timer_skip;
    m.bus.mmio_latency = o.mmio_latency;
    if !o.no_jit {
        m.enable_jit();
    }
    for c in m.cores.iter_mut() {
        c.trace = o.trace_a64 && !tracing_deferred;
        c.breakpoints = o.break_a64.clone();
        c.watch = o.watch_a64.clone();
        c.tracepoints = o.log_a64.clone();
        c.dumps = o.dump_a64.clone();
        c.stop_on_undef = o.stop_on_undef;
        c.trace_svc = o.trace_svc && !tracing_deferred;
        c.trace_svc_asid = o.trace_svc_asid;
        c.stop_on_fatal = o.stop_on_fatal;
        c.trace_el0 = if tracing_deferred || o.trace_el0_at.is_some() { None } else { o.trace_el0 };
        c.trace_el0_at = o.trace_el0_at.zip(o.trace_el0);
    }
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = !o.quiet_uart;
    }
    switch_lle::soc::uart::net::start();
    if o.serial && m.serial_in.is_none() {
        m.bus.dev.uart[0].raw = true;
        m.serial_in = Some(serial_input());
    }

}

/// --serial: read the terminal key by key (no line editing or local
/// echo; the guest echoes) on a thread, handing what arrives to the machine.
fn serial_input() -> std::sync::mpsc::Receiver<Vec<u8>> {
    terminal_raw(true);
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        use std::io::Read;
        let mut buf = [0u8; 256];
        let mut stdin = std::io::stdin();
        loop {
            match stdin.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => {
                    if tx.send(buf[..n].to_vec()).is_err() {
                        break;
                    }
                }
            }
        }
    });
    rx
}

/// Switch the terminal to key-by-key input without local echo (on) or back.
#[cfg(unix)]
fn terminal_raw(on: bool) {
    use std::process::{Command, Stdio};
    static SAVED: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);
    let mut saved = SAVED.lock().unwrap_or_else(|e| e.into_inner());
    if on {
        let g = Command::new("stty").arg("-g").stdin(Stdio::inherit()).output();
        if let Some(g) = g.ok().filter(|g| g.status.success()) {
            *saved = Some(String::from_utf8_lossy(&g.stdout).trim().to_string());
            let _ = Command::new("stty").args(["-icanon", "-echo", "min", "1"]).stdin(Stdio::inherit()).status();
        }
    } else if let Some(g) = saved.take() {
        let _ = Command::new("stty").arg(g).stdin(Stdio::inherit()).status();
    }
}

#[cfg(windows)]
fn terminal_raw(on: bool) {
    extern "system" {
        fn GetStdHandle(n: u32) -> isize;
        fn GetConsoleMode(h: isize, mode: *mut u32) -> i32;
        fn SetConsoleMode(h: isize, mode: u32) -> i32;
    }
    const STD_INPUT_HANDLE: u32 = -10i32 as u32;
    const ENABLE_LINE_INPUT: u32 = 0x2;
    const ENABLE_ECHO_INPUT: u32 = 0x4;
    static SAVED: std::sync::Mutex<Option<u32>> = std::sync::Mutex::new(None);
    let mut saved = SAVED.lock().unwrap_or_else(|e| e.into_inner());
    // SAFETY: plain console API calls on this process's own input handle.
    unsafe {
        let h = GetStdHandle(STD_INPUT_HANDLE);
        let mut mode = 0;
        if on {
            if GetConsoleMode(h, &mut mode) != 0 {
                *saved = Some(mode);
                SetConsoleMode(h, mode & !(ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT));
            }
        } else if let Some(m) = saved.take() {
            SetConsoleMode(h, m);
        }
    }
}

#[cfg(not(any(unix, windows)))]
fn terminal_raw(_on: bool) {}

/// The console rebooted: start again from the RCM payload with a fresh
/// machine, keeping the SD card and eMMC contents (as with a modchip or an
/// auto-injector re-sending the payload).
fn reboot(m: &mut switch_lle::machine::Machine, o: &Options) -> Result<(), String> {
    // A watchdog reset keeps the always-on PMC domain (scratch registers) and
    // reports the watchdog reset reason in RST_STATUS, so a multi-phase
    // bootloader (e.g. this prototype's package1ldr, which arms a watchdog in
    // its cold-boot phase and resumes in the next) can tell it apart from a
    // cold boot. Capture the PMC scratch state before the machine is rebuilt.
    let watchdog = m.bus.sig.watchdog_reset;
    // A warm reset where the Secure Monitor left a warmboot vector in SCRATCH1
    // and ran the SC7 setup (SEC_DISABLE). On the hardware this reset keeps
    // DRAM (self-refresh) and IRAM (on-chip SRAM) alive; only a cold boot
    // clears them. The emulator must preserve them too, or the payload the SM
    // staged for the resume is lost and the next boot runs cold into garbage.
    let warm = watchdog && m.bus.dev.pmc.reg(0x54) != 0;
    // Capture the memory a warm reset keeps: all of IRAM and the low DRAM the
    // SM staged the warmboot payload into.
    let preserved_mem: Vec<(u64, Vec<u8>)> = if warm {
        [(0x4000_0000u64, 0x4_0000usize), (0x8000_0000u64, 0x400_0000usize)]
            .iter()
            .map(|&(base, len)| {
                let mut buf = vec![0u8; len];
                m.bus.read_bytes(base, &mut buf);
                (base, buf)
            })
            .collect()
    } else {
        Vec::new()
    };
    let pmc_saved: Vec<(u32, u32)> = if watchdog {
        let scratch = (0x50u32..0x400).chain(0x600..0xb00);
        scratch.step_by(4).map(|off| (off, m.bus.dev.pmc.reg(off))).collect()
    } else {
        Vec::new()
    };
    save_storage(m);
    let cards: Vec<_> = m.bus.dev.sdmmc.iter_mut().map(|s| s.card.take()).collect();
    let mut n = loader::build(&o.mode, &o.cfg)?;
    if watchdog {
        for (off, v) in pmc_saved {
            n.bus.dev.pmc.set_reg(off, v);
        }
        // PMC_RST_STATUS = 1 (watchdog). RST_SOURCE_WATCHDOG.
        n.bus.dev.pmc.set_reg(0x1b4, 1);
        eprintln!("[info ] reboot: watchdog reset (PMC scratch preserved, RST_STATUS = watchdog)");
    }
    if warm {
        for (base, buf) in &preserved_mem {
            n.bus.load(*base, buf);
        }
        let kib: usize = preserved_mem.iter().map(|(_, b)| b.len()).sum::<usize>() >> 10;
        eprintln!("[info ] reboot: warmboot resume — preserved IRAM + low DRAM ({} KiB)", kib);
        // NOTE: resuming the Secure Monitor on the warm boot is a dead end on
        // this prototype and is intentionally NOT done here. Traced in detail:
        // the SM's cold path does its secure setup and then runs a deliberate
        // finalize-and-warm-reset routine (it wipes its working buffers, sets
        // status flags, arms the reset-watchdog with WDT_CONFIG bit15/SYS_RST_EN
        // and no INT_EN, and spins `b .`). Re-entering the SM at 0x40014020 after
        // the reset just repeats that: it re-reads its phase marker in PMC
        // scratch 0x7000ec40 (0xf0000001, which it never advances), finalizes,
        // and resets again -- an endless warm-reset loop that never loads
        // package2 or launches a kernel. So the continuation is not a simple SM
        // re-entry; the memory is preserved here as groundwork, but what drives
        // the boot forward past this point is still unresolved.
    }
    n.slice = o.slice;
    configure(&mut n, o);
    let cards = if std::env::var_os("SL_REBOOT_FRESH").is_some() { vec![] } else { cards };
    for (s, card) in n.bus.dev.sdmmc.iter_mut().zip(cards) {
        if let Some(c) = card {
            s.attach(c.power_cycled());
        }
    }
    *m = n;
    eprintln!("[info ] reboot: starting the RCM payload again");
    Ok(())
}

/// What the window shows next: the display layers (composed on the
/// presenter thread) or a finished picture.
enum Pic {
    Layers(Vec<(switch_lle::soc::display::FbInfo, Vec<u8>)>),
    Rgb(Option<(u32, u32, Vec<u8>)>),
}

struct Shot {
    pic: Pic,
    menu_open: bool,
    /// Menu rows: label, switch state (None: an action), key hint.
    items: Vec<(&'static str, Option<bool>, Option<&'static str>)>,
    /// Shown at the right of the bar.
    status: String,
}

/// Draws the window on its own thread: composing Horizon's layers, the
/// menu bar and the X11 upload took 10-30% of the emulation thread.
struct Presenter {
    win: std::sync::Arc<std::sync::Mutex<switch_lle::window::Window>>,
    tx: Option<std::sync::mpsc::SyncSender<Shot>>,
    failed: std::sync::Arc<std::sync::atomic::AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Presenter {
    fn start(w: switch_lle::window::Window) -> Presenter {
        use switch_lle::menubar::{self, Item};
        let win = std::sync::Arc::new(std::sync::Mutex::new(w));
        let failed = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (tx, rx) = std::sync::mpsc::sync_channel::<Shot>(1);
        let (w2, f2) = (win.clone(), failed.clone());
        let thread = std::thread::Builder::new()
            .name("window".into())
            .spawn(move || {
                for shot in rx {
                    let mut frame = vec![0u8; 1280 * (720 + menubar::HEIGHT) * 3];
                    let rgb = match shot.pic {
                        Pic::Layers(l) => Some(switch_lle::soc::display::Display::compose_layers(&l)),
                        Pic::Rgb(r) => r,
                    };
                    // No picture yet (or not landscape) leaves the screen black.
                    match rgb {
                        Some((1280, 720, rgb)) => frame[1280 * menubar::HEIGHT * 3..].copy_from_slice(&rgb),
                        // Another size (landscape): scaled to the window.
                        Some((w, h, rgb)) if w >= h && w > 0 && h > 0 => {
                            let out = &mut frame[1280 * menubar::HEIGHT * 3..];
                            for y in 0..720usize {
                                let sy = y * h as usize / 720;
                                for x in 0..1280usize {
                                    let s = (sy * w as usize + x * w as usize / 1280) * 3;
                                    out[(y * 1280 + x) * 3..][..3].copy_from_slice(&rgb[s..s + 3]);
                                }
                            }
                        }
                        _ => {}
                    }
                    let items: Vec<Item> = shot.items.iter().map(|&(label, switch, hint)| Item { label, switch, hint }).collect();
                    menubar::draw(&mut frame, 1280, shot.menu_open, &items, &shot.status);
                    if let Err(e) = w2.lock().unwrap().present(&frame) {
                        eprintln!("[warn ] window: {}", e);
                        f2.store(true, std::sync::atomic::Ordering::Relaxed);
                        return;
                    }
                }
            })
            .expect("window thread");
        Presenter { win, tx: Some(tx), failed, thread: Some(thread) }
    }
}

impl Drop for Presenter {
    fn drop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Horizon's display layers, copied out of guest memory (see
/// `Display::capture_layers`), when its compositor drives the screen.
fn capture_screen(m: &switch_lle::machine::Machine) -> Option<Vec<(switch_lle::soc::display::FbInfo, Vec<u8>)>> {
    if !m.bus.dev.display.iter().any(|d| d.composited()) {
        return None;
    }
    let unmapped = std::cell::Cell::new(0u32);
    let read = |d: usize| {
        let pds = m.bus.dev.mc.smmu_client_pd([0x240, 0x244][d]);
        let unmapped = &unmapped;
        move |a: u64, out: &mut [u8]| {
            let Some(pds) = pds else { return m.bus.read_bytes(a, out) };
            let mut done = 0;
            while done < out.len() {
                let va = a + done as u64;
                let n = ((0x1000 - (va & 0xfff)) as usize).min(out.len() - done);
                match switch_lle::soc::mc::smmu_translate(&m.bus.mem, pds[(va >> 32) as usize & 3], va & 0xffff_ffff) {
                    Some(pa) => m.bus.read_bytes(pa, &mut out[done..done + n]),
                    None => {
                        unmapped.set(unmapped.get() + 1);
                        out[done..done + n].fill(0)
                    }
                }
                done += n;
            }
        }
    };
    let layers = m.bus.dev.display[0].capture_layers(read(0)).or_else(|| m.bus.dev.display[1].capture_layers(read(1)));
    // SL_DC_FLIP_LOG=1: every shown frame's layers: address, how much of
    // the buffer is non-black, pages the display could not translate
    // (the first 400 frames).
    if let (true, Some(l)) = (switch_lle::log::flag("SL_DC_FLIP_LOG", false), layers.as_ref()) {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 400 {
            let d: Vec<String> = l
                .iter()
                .map(|(f, px)| {
                    let lit = px.chunks(4).step_by(97).filter(|p| p.iter().take(3).any(|&b| b != 0)).count();
                    let total = px.chunks(4).step_by(97).count().max(1);
                    format!("{:#x} depth {} {}% lit", f.addr, f.layer_depth, lit * 100 / total)
                })
                .collect();
            eprintln!("[info ] frame {:.3} s: {} ({} unmapped pages)", m.bus.clock.us() as f64 / 1e6, d.join(", "), unmapped.get());
        }
    }
    layers
}

/// The settings menu's rows: label, switch state (None: an action), key.
/// The order is what the click handling in `run_with_snapshots` expects.
fn menu_items(m: &switch_lle::machine::Machine, paused: bool, show_speed: bool) -> Vec<(&'static str, Option<bool>, Option<&'static str>)> {
    use switch_lle::loader::joycon_attached;
    vec![
        ("Left Joy-Con", Some(joycon_attached(m, false)), None),
        ("Right Joy-Con", Some(joycon_attached(m, true)), None),
        ("Game card", Some(switch_lle::loader::gamecard_inserted(m)), None),
        ("USB cable to PC", Some(m.bus.dev.xudc.cable), None),
        ("Show speed", Some(show_speed), None),
        ("Pause", Some(paused), Some("P")),
        ("Screenshot", None, Some("F11")),
        ("Press HOME", None, Some("H")),
        ("Restart console", None, None),
    ]
}

/// The menu's game card switch: eject the card, or open a file dialog for
/// an .xci file. The dialog runs on its own thread so the console keeps
/// running; its answer arrives through `picker` (see `gamecard_picked`).
fn toggle_gamecard(m: &mut switch_lle::machine::Machine, picker: &mut Option<std::sync::mpsc::Receiver<Pick>>, last: Option<&std::path::Path>) {
    use switch_lle::loader::{gamecard_inserted, insert_gamecard};
    if gamecard_inserted(m) {
        let _ = insert_gamecard(m, None);
        return;
    }
    if picker.is_some() {
        return; // a dialog is already open
    }
    let (tx, rx) = std::sync::mpsc::channel();
    let last = last.map(|p| p.to_path_buf());
    std::thread::spawn(move || {
        let _ = tx.send(pick_xci(last.as_deref()));
    });
    *picker = Some(rx);
}

/// The file dialog's answer, once there is one: insert the chosen card
/// (with no dialog program, the --gamecard image).
fn gamecard_picked(
    m: &mut switch_lle::machine::Machine,
    picker: &mut Option<std::sync::mpsc::Receiver<Pick>>,
    path: &mut Option<std::path::PathBuf>,
) -> bool {
    let Some(answer) = picker.as_ref().and_then(|r| r.try_recv().ok()) else { return false };
    *picker = None;
    match answer {
        Pick::Chosen(p) => *path = Some(p),
        Pick::Cancelled => return false,
        Pick::NoDialog => {}
    }
    let Some(p) = path.clone() else {
        eprintln!("[warn ] game card: no file dialog (install zenity or kdialog) and no --gamecard <file.xci>");
        return false;
    };
    if let Err(e) = switch_lle::loader::insert_gamecard(m, Some(&p)) {
        eprintln!("[warn ] game card: {}", e);
    }
    true
}

enum Pick {
    Chosen(std::path::PathBuf),
    Cancelled,
    NoDialog,
}

/// Ask for an .xci file with zenity or kdialog, whichever is installed,
/// starting where the last one was.
fn pick_xci(last: Option<&std::path::Path>) -> Pick {
    let start = last.map(|p| p.display().to_string()).unwrap_or_else(|| "./".into());
    let zenity = ["--file-selection".to_string(), "--title=Insert game card".into(), format!("--filename={}", start),
        "--file-filter=Game card (XCI) | *.xci *.XCI".into(), "--file-filter=All files | *".into()];
    let kdialog = ["--title".to_string(), "Insert game card".into(), "--getopenfilename".into(), start.clone(),
        "*.xci *.XCI|Game card (XCI)".into()];
    for (cmd, args) in [("zenity", &zenity[..]), ("kdialog", &kdialog[..])] {
        if let Ok(out) = std::process::Command::new(cmd).args(args).output() {
            let p = String::from_utf8_lossy(&out.stdout).trim().to_string();
            return if out.status.success() && !p.is_empty() { Pick::Chosen(p.into()) } else { Pick::Cancelled };
        }
    }
    Pick::NoDialog
}

/// Save the emulated screen as screenshots/switch-<unix time>.png.
fn save_screenshot(m: &mut switch_lle::machine::Machine) {
    let rgb = match capture_screen(m) {
        Some(layers) => Some(switch_lle::soc::display::Display::compose_layers(&layers)),
        None => shown_frame(m),
    };
    let Some((w, h, rgb)) = rgb else {
        eprintln!("[warn ] screenshot: nothing on the screen yet");
        return;
    };
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_millis());
    let _ = std::fs::create_dir_all("screenshots");
    let path = format!("screenshots/switch-{}.png", secs);
    match std::fs::write(&path, switch_lle::png::encode_rgb(w, h, &rgb)) {
        Ok(()) => eprintln!("[info ] screenshot saved to {}", path),
        Err(e) => eprintln!("[warn ] screenshot: cannot write {}: {}", path, e),
    }
}

/// Press HOME briefly (as the H key does).
fn press_home(m: &mut switch_lle::machine::Machine) {
    let tap = switch_lle::soc::joycon::Buttons { right: 0, shared: 0x10, left: 0 };
    for u in [1, 2] {
        if let Some(jc) = m.bus.dev.uart[u].joycon.as_mut() {
            jc.hold(tap, 100_000);
        }
    }
}

/// Host time spent drawing the window (shown in the progress line).
static WINDOW_NS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Runs a closure when dropped.
struct Defer<F: FnMut()>(F);

impl<F: FnMut()> Drop for Defer<F> {
    fn drop(&mut self) {
        (self.0)();
    }
}

/// Run, saving a numbered framebuffer snapshot every `fb_every_ms` of
/// emulated time (`<fb-dump stem>-NNNN.ppm`).
fn run_with_snapshots(m: &mut switch_lle::machine::Machine, o: &Options) -> StopReason {
    let mut window = None;
    if o.window {
        match switch_lle::window::Window::open("switch-lle", 1280, 720 + switch_lle::menubar::HEIGHT as u32) {
            Ok(w) => window = Some(Presenter::start(w)),
            Err(e) => eprintln!("[warn ] cannot open a window ({}); continuing without one", e),
        }
    }
    let mut last_present = std::time::Instant::now() - std::time::Duration::from_secs(1);
    // Settings menu state: emulation paused, speed shown in the bar (and
    // the last speed sample: host time, emulated µs, display frames).
    let mut paused = false;
    // With a window, emulated time does not run ahead of the real clock:
    // waits (boot splash, timers, idle frames) take as long as on the
    // console. (real start, emulated µs then); re-based when the emulator
    // falls far behind, so it does not race to catch up afterwards.
    let realtime = window.is_some() && !o.no_realtime;
    let mut pace = (std::time::Instant::now(), m.bus.clock.us());
    let mut show_speed = false;
    let mut speed_sample = (std::time::Instant::now(), 0u64, 0u64);
    let mut speed_text = String::new();
    // Display frames shown so far, and when a newer one appeared.
    let mut shown_flips = 0u64;
    let mut shown_black = false;
    let mut new_frame_at: Option<std::time::Instant> = None;
    // A menu bar change to show at once.
    let mut menu_dirty = false;
    let mut menu_open = false;
    // The game card image the menu inserts (from --gamecard or chosen).
    let mut gamecard_path = o.cfg.gamecard.clone();
    let mut gamecard_picker = None;
    let mut lan_plug = switch_lle::soc::i2c::LanPlug::new();
    let mut usb_script: Vec<(u64, bool)> = std::env::var("SL_USB_AT")
        .map(|v| {
            v.split(',')
                .filter_map(|e| e.split_once(':'))
                .filter_map(|(t, p)| Some((t.trim().parse().ok()?, p.trim() == "1")))
                .collect()
        })
        .unwrap_or_default();
    // SL_GAMECARD_AT="40000:game.xci,90000:-": insert that image (or eject
    // with -) at those emulated milliseconds.
    let mut gamecard_script: Vec<(u64, String)> = std::env::var("SL_GAMECARD_AT")
        .map(|v| {
            v.split(',')
                .filter_map(|e| e.split_once(':'))
                .filter_map(|(t, f)| Some((t.trim().parse().ok()?, f.trim().to_string())))
                .collect()
        })
        .unwrap_or_default();
    // Joy-Con buttons held on the keyboard.
    let mut keys = switch_lle::soc::joycon::Buttons::default();
    let mut kbd = switch_lle::window::keymap::Keyboard::new();
    let mut last_save = std::time::Instant::now();
    let mut joycon_script: Vec<(u64, bool, bool)> = std::env::var("SL_JOYCON_AT")
        .unwrap_or_default()
        .split(',')
        .filter_map(|e| {
            let (at, what) = e.trim().split_once(':')?;
            let right = match what.get(..1)? {
                "L" | "l" => false,
                "R" | "r" => true,
                _ => return None,
            };
            Some((at.parse().ok()?, right, what.ends_with('+')))
        })
        .collect();
    joycon_script.sort_by_key(|e| e.0);
    let base = o.fb_dump.clone().unwrap_or_else(|| PathBuf::from("fb.png"));
    let ext = base.extension().map(|e| e.to_string_lossy().into_owned()).unwrap_or_else(|| "png".into());
    let stem = base.with_extension("");
    let mut next_us = o.fb_every_ms * 1000;
    let mut n = 0;
    // Progress every 5 s of host time: instructions, speed, emulated time.
    let t0 = std::time::Instant::now();
    let mut last = (std::time::Instant::now(), m.total_instructions(), m.adsp.instructions, m.adsp_ns);
    let gpu_stats = |m: &switch_lle::machine::Machine| {
        let b = m.bus.dev.gpu.back();
        let r = &b.renderer;
        (r.draws, r.pixels, r.draw_ns, r.memo_hits, r.stage_ns, r.setup_ns, r.res_stats)
    };
    let mut last_gpu = gpu_stats(&m);
    loop {
        // Keep the console's storage writes even if the run is killed.
        if last_save.elapsed() >= std::time::Duration::from_secs(30) {
            last_save = std::time::Instant::now();
            save_storage(m);
        }
        // Progress every 5 s (none in a `nolog` build).
        if !cfg!(feature = "nolog") && last.0.elapsed() >= std::time::Duration::from_secs(5) {
            let (now, total, adsp) = (std::time::Instant::now(), m.total_instructions(), m.adsp.instructions);
            let dt = now.duration_since(last.0).as_secs_f64();
            let g = gpu_stats(&m);
            let pct = |a: u64, b: u64| (a - b) as f64 / 1e9 / dt * 100.0;
            eprintln!(
                "[gpu  ] {} draws ({} reused), {:.1}M pixels, {:.0}% of host time drawing (setup {:.0} [programs {:.0}, vertices {:.0}, inputs {:.0}, rest {:.0}], target read {:.0}, memo key {:.0}, reuse {:.0}, shading {:.0}), {} GPU TLB invalidates, {:.0}% waiting for the GPU thread",
                g.0 - last_gpu.0,
                g.3 - last_gpu.3,
                (g.1 - last_gpu.1) as f64 / 1e6,
                pct(g.2, last_gpu.2),
                pct(g.4[0], last_gpu.4[0]),
                pct(g.5[0], last_gpu.5[0]),
                pct(g.5[1], last_gpu.5[1]),
                pct(g.5[2], last_gpu.5[2]),
                pct(g.5[3], last_gpu.5[3]),
                pct(g.4[1], last_gpu.4[1]),
                pct(g.4[2], last_gpu.4[2]),
                pct(g.4[3], last_gpu.4[3]),
                pct(g.4[4], last_gpu.4[4]),
                switch_lle::soc::gpu::GMMU_INVALIDATES.load(std::sync::atomic::Ordering::Relaxed),
                switch_lle::soc::gpu::WAIT_NS.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / 1e9 / dt * 100.0
            );
            let rs = (0..8).map(|k| g.6[k] - last_gpu.6[k]).collect::<Vec<_>>();
            if rs[0] + rs[1] + rs[4] + rs[5] + rs[6] > 0 {
                eprintln!(
                    "[gpu  ] on the graphics card: {} draws ({:.0}% of host time in GL draw calls), {} uploads ({:.0}%), write-backs {} for textures + {} for CPU draws + {} at kicks ({:.0}%)",
                    rs[0], rs[3] as f64 / 1e9 / dt * 100.0, rs[1], rs[2] as f64 / 1e9 / dt * 100.0, rs[4], rs[5], rs[6], rs[7] as f64 / 1e9 / dt * 100.0
                );
                let wb: Vec<f64> = switch_lle::soc::gpu3d::WRITE_BACK_NS.iter().map(|a| a.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / 1e9 / dt * 100.0).collect();
                eprintln!(
                    "[gpu  ] write-back time: reading from the graphics card {:.1}%, arranging {:.1}%, writing memory {:.1}%, page tracking {:.1}% of host time",
                    wb[0], wb[1], wb[2], wb[3]
                );
            }
            {
                use switch_lle::soc::gpu::{THREAD_NS, T_BLITS, T_COMPUTE, T_COPIES, T_DRAWS, T_FILLS, T_KICKS, T_MACROS, T_SYNC_WB, T_ZETA};
                let sw: Vec<u64> = switch_lle::soc::gpu3d::SW_DRAWS.iter().map(|a| a.swap(0, std::sync::atomic::Ordering::Relaxed)).collect();
                if sw.iter().any(|&n| n > 0) {
                    eprintln!(
                        "[gpu  ] drawn in software instead of on the graphics card: {} (pixel shader not translated {}, render target format {}, host GPU path off {}, other {})",
                        sw.iter().sum::<u64>(), sw[0], sw[1], sw[2], sw[3]
                    );
                }
                let t: Vec<f64> = THREAD_NS.iter().map(|a| a.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / 1e9 / dt * 100.0).collect();
                if t[T_KICKS] > 0.0 {
                    eprintln!(
                        "[gpu  ] GPU commands {:.0}% of host time: macros {:.0}, draws {:.0}, fills {:.0}, copies {:.0}, 2D blits {:.0}, compute {:.0}, depth clears {:.0}, rest (command decoding) {:.0}; collecting write-backs for syncpoints {:.0}%",
                        t[T_KICKS],
                        t[T_MACROS],
                        t[T_DRAWS],
                        t[T_FILLS],
                        t[T_COPIES],
                        t[T_BLITS],
                        t[T_COMPUTE],
                        t[T_ZETA],
                        (t[T_KICKS] - t[T_MACROS] - t[T_DRAWS] - t[T_FILLS] - t[T_COPIES] - t[T_BLITS] - t[T_COMPUTE] - t[T_ZETA]).max(0.0),
                        t[T_SYNC_WB]
                    );
                }
            }
            last_gpu = g;
            // Buffered [info] lines would otherwise lag behind this line.
            switch_lle::log::flush();
            eprintln!(
                "[prog ] {:.0}s: {:.2}e9 instr{}, {:.1} MIPS (adsp {:.1}, {:.0}% of host time), emulated {} ms{}",
                t0.elapsed().as_secs_f64(),
                total as f64 / 1e9,
                o.max_instr.map_or(String::new(), |m| format!(" of {:.1}e9", m as f64 / 1e9)),
                (total - last.1) as f64 / dt / 1e6,
                (adsp - last.2) as f64 / dt / 1e6,
                (m.adsp_ns - last.3) as f64 / 1e9 / dt * 100.0,
                m.bus.clock.us() / 1000,
                {
                    let w = WINDOW_NS.swap(0, std::sync::atomic::Ordering::Relaxed);
                    if w == 0 { String::new() } else { format!(", window {:.0}% of host time", w as f64 / 1e9 / dt * 100.0) }
                }
            );
            last = (now, total, adsp, m.adsp_ns);
        }
        // With a window, shorter steps (about 7 ms in the HOME menu) so a new
        // frame and input are noticed in time for 60 Hz.
        let step = if window.is_some() { 500_000 } else { 1_000_000 };
        let limit = m.total_instructions() + step;
        let limit = o.max_instr.map_or(limit, |max| limit.min(max));
        let ahead_us = if realtime && !paused {
            let real = pace.0.elapsed().as_micros() as i64;
            let emu = m.bus.clock.us() as i64 - pace.1 as i64;
            if real - emu > 250_000 {
                pace = (std::time::Instant::now(), m.bus.clock.us());
            }
            emu - real
        } else {
            0
        };
        let r = if paused || ahead_us > 2_000 {
            // Paused from the menu, or ahead of the real clock: wait a
            // little; the window stays responsive.
            let ms = if paused { 10 } else { (ahead_us / 1000).clamp(1, 10) as u64 };
            std::thread::sleep(std::time::Duration::from_millis(ms));
            if paused {
                pace = (std::time::Instant::now(), m.bus.clock.us());
            }
            StopReason::InstructionLimit
        } else {
            m.run(Some(limit))
        };
        // SL_REBOOT_AT=<ms>: request a reboot at that emulated time (once).
        static REBOOT_AT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        static REBOOT_INIT: std::sync::Once = std::sync::Once::new();
        REBOOT_INIT.call_once(|| {
            let at = std::env::var("SL_REBOOT_AT").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
            REBOOT_AT.store(at, std::sync::atomic::Ordering::Relaxed);
        });
        let at = REBOOT_AT.load(std::sync::atomic::Ordering::Relaxed);
        if at > 0 && m.bus.clock.us() / 1000 >= at {
            REBOOT_AT.store(0, std::sync::atomic::Ordering::Relaxed);
            m.bus.sig.reboot_requested = true;
        }
        // Scripted taps
        let now_ms = m.bus.clock.us() / 1000;
        for &(x, y, at, dur) in &o.taps {
            if now_ms >= at && now_ms < at + dur {
                *m.bus.dev.touch.borrow_mut() = TouchState { down: true, x, y };
            } else if now_ms >= at + dur && now_ms < at + dur + 50 && m.bus.dev.touch.borrow().down {
                m.bus.dev.touch.borrow_mut().down = false;
            }
        }
        // SL_JOYCON_AT="80000:L-,95000:R+": detach (-) or attach (+) the
        // left / right Joy-Con at those emulated milliseconds.
        while let Some(&(at, right, attached)) = joycon_script.first() {
            if now_ms < at {
                break;
            }
            switch_lle::loader::attach_joycon(m, right, attached);
            joycon_script.remove(0);
            menu_dirty = true;
        }
        if gamecard_picked(m, &mut gamecard_picker, &mut gamecard_path) {
            menu_dirty = true;
        }
        // SL_USB_AT="40000:1,60000:0": plug a USB-C cable to a PC in (1)
        // or out (0) at those emulated milliseconds.
        while let Some(&(at, plugged)) = usb_script.first() {
            if now_ms < at {
                break;
            }
            switch_lle::loader::plug_usb(m, plugged);
            usb_script.remove(0);
        }
        // SL_USB_LAN_AT=<ms>: plug the LAN adapter in then (a plug event).
        if lan_plug.due(now_ms) {
            switch_lle::loader::plug_lan_adapter(m, true);
        }
        m.bus.usb_poll();
        while let Some((at, file)) = gamecard_script.first().cloned() {
            if now_ms < at {
                break;
            }
            let image = (file != "-").then(|| std::path::PathBuf::from(&file));
            if let Err(e) = switch_lle::loader::insert_gamecard(m, image.as_deref()) {
                eprintln!("[warn ] game card: {}", e);
            }
            gamecard_script.remove(0);
            menu_dirty = true;
        }
        if window.as_ref().is_some_and(|p| p.failed.load(std::sync::atomic::Ordering::Relaxed)) {
            eprintln!("[warn ] window: drawing failed; closing it");
            window = None;
        }
        if let Some(pres) = window.as_mut() {
            use switch_lle::loader::{attach_joycon, joycon_attached};
            use switch_lle::menubar::{self, Hit, Item};
            use switch_lle::window::Event;
            // The settings menu (see `menu_items`).
            let rows = |m: &switch_lle::machine::Machine, paused: bool, show_speed: bool| menu_items(m, paused, show_speed);
            let as_items = |r: &[(&'static str, Option<bool>, Option<&'static str>)]| -> Vec<Item<'static>> {
                r.iter().map(|&(label, switch, hint)| Item { label, switch, hint }).collect()
            };
            let bar = menubar::HEIGHT as i32;
            // (While the presenter thread draws, events wait for the next look.)
            let events = pres.win.try_lock().map(|mut w| w.poll_events()).unwrap_or_default();
            for ev in events {
                match ev {
                    Event::Close => return StopReason::Interrupted,
                    // While the menu is open, clicks go to it (any click
                    // outside closes it).
                    Event::Button { x, y, button: 1, pressed: true } if y < bar || menu_open => {
                        match menubar::hit(&as_items(&rows(m, paused, show_speed)), menu_open, x, y) {
                            Hit::Settings => menu_open = !menu_open,
                            Hit::Item(i) => match i {
                                0 | 1 => {
                                    let right = i == 1;
                                    attach_joycon(m, right, !joycon_attached(m, right));
                                }
                                2 => {
                                    toggle_gamecard(m, &mut gamecard_picker, gamecard_path.as_deref());
                                    menu_open = false;
                                }
                                3 => {
                                    let plugged = !m.bus.dev.xudc.cable;
                                    switch_lle::loader::plug_usb(m, plugged);
                                }
                                4 => show_speed = !show_speed,
                                5 => paused = !paused,
                                6 => save_screenshot(m),
                                7 => press_home(m),
                                _ => {
                                    eprintln!("[info ] restarting the console (menu)");
                                    m.bus.sig.reboot_requested = true;
                                    paused = false;
                                    menu_open = false;
                                }
                            },
                            Hit::Outside => menu_open = false,
                        }
                        menu_dirty = true;
                    }
                    Event::Button { button: 1, pressed: false, .. } | Event::Motion { .. } if menu_open => {}
                    // --kbd: the keyboard is a serial keyboard on UART-A.
                    Event::Key { keycode, pressed } if o.kbd => {
                        if let Some(bytes) = kbd.key(keycode, pressed) {
                            m.bus.dev.uart[0].feed(&bytes);
                        }
                    }
                    Event::Char(c) if o.kbd => {
                        let mut b = [0u8; 4];
                        let s = c.encode_utf8(&mut b);
                        let bytes: Vec<u8> = if c == '\u{8}' { vec![0x7f] } else { s.as_bytes().to_vec() };
                        m.bus.dev.uart[0].feed(&bytes);
                    }
                    // Keyboard keys held as Joy-Con buttons (see `key_button`).
                    // P: pause / resume; F11: screenshot.
                    Event::Key { keycode: 33, pressed: true } => {
                        paused = !paused;
                        menu_dirty = true;
                    }
                    Event::Key { keycode: 95, pressed: true } => save_screenshot(m),
                    Event::Key { keycode, pressed } => {
                        if switch_lle::log::flag("SL_KEY_LOG", false) {
                            let t = m.bus.dev.uart[1].joycon.as_ref().map_or(0, |j| j.now_us / 1000);
                            eprintln!("[info ] key {} {} at {} ms", keycode, if pressed { "down" } else { "up" }, t);
                        }
                        if let Some((r, s, l)) = key_button(keycode) {
                            // A repeated press of a key already held (auto-repeat
                            // the window could not filter) must not queue more taps.
                            let held = keys.right & r == r && keys.shared & s == s && keys.left & l == l;
                            let pressed_now = pressed && !held;
                            let set = |v: &mut u8, bits: u8| if pressed { *v |= bits } else { *v &= !bits };
                            set(&mut keys.right, r);
                            set(&mut keys.shared, s);
                            set(&mut keys.left, l);
                            let tap = switch_lle::soc::joycon::Buttons { right: r, shared: s, left: l };
                            for u in [1, 2] {
                                if let Some(jc) = m.bus.dev.uart[u].joycon.as_mut() {
                                    jc.buttons = keys;
                                    // However short the tap, the console sees it.
                                    if pressed_now {
                                        jc.hold(tap, 50_000);
                                    }
                                }
                            }
                        }
                    }
                    // Left mouse button = finger on the touchscreen.
                    Event::Button { x, y, button: 1, pressed } => {
                        *m.bus.dev.touch.borrow_mut() =
                            TouchState { down: pressed, x: x.clamp(0, 1279) as u32, y: (y - bar).clamp(0, 719) as u32 };
                    }
                    Event::Motion { x, y, buttons } if buttons & 0x100 != 0 && y >= bar => {
                        *m.bus.dev.touch.borrow_mut() =
                            TouchState { down: true, x: x.clamp(0, 1279) as u32, y: (y - bar).clamp(0, 719) as u32 };
                    }
                    _ => {}
                }
            }
            // Once Horizon's compositor drives the display, each frame it
            // hands over is shown once, a few ms later (the GPU thread is
            // still writing it back to memory); before that, 30 times a
            // second. At least every 250 ms either way.
            let composited = m.bus.dev.display.iter().any(|d| d.composited());
            let flips: u64 = m.bus.dev.display.iter().map(|d| d.flips).sum();
            if flips != shown_flips && new_frame_at.is_none() {
                new_frame_at = Some(std::time::Instant::now());
            }
            let due = if composited {
                new_frame_at.is_some_and(|t| t.elapsed() >= std::time::Duration::from_millis(4))
            } else {
                last_present.elapsed() >= std::time::Duration::from_millis(33)
            };
            if menu_dirty || due || last_present.elapsed() >= std::time::Duration::from_millis(250) {
                menu_dirty = false;
                last_present = std::time::Instant::now();
                let _time = Defer(|| {
                    WINDOW_NS.fetch_add(last_present.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
                });
                // Here only the layers are copied out of guest memory; the
                // presenter thread composes and draws them.
                let pic = match capture_screen(m) {
                    Some(layers) => {
                        // Log when the picture turns black and back (a
                        // black buffer, as opposed to windows switched off,
                        // which the DC logs itself).
                        let black = layers.iter().all(|(_, px)| px.chunks_exact(4).step_by(1021).all(|p| p[0] | p[1] | p[2] == 0));
                        if black != shown_black {
                            shown_black = black;
                            let what: Vec<String> = layers.iter().map(|(f, _)| format!("{:#x} {}x{} depth {}", f.addr, f.width, f.height, f.layer_depth)).collect();
                            eprintln!("[info ] screen: {} at {:.3} s (layers: {})", if black { "black" } else { "picture again" }, m.bus.clock.us() as f64 / 1e6, what.join(", "));
                        }
                        Pic::Layers(layers)
                    }
                    None => Pic::Rgb(shown_frame(m)),
                };
                // Speed: emulated time and display frames per host second,
                // over the last half second or more.
                let el = speed_sample.0.elapsed().as_secs_f64();
                if el >= 0.5 {
                    let (us, f) = (m.bus.clock.us(), flips);
                    speed_text = format!(
                        "Speed {:.0}%  ·  {:.0} FPS",
                        (us - speed_sample.1) as f64 / 1e6 / el * 100.0,
                        (f - speed_sample.2) as f64 / el
                    );
                    speed_sample = (std::time::Instant::now(), us, f);
                }
                let status = if paused {
                    "Paused".to_string()
                } else if show_speed {
                    speed_text.clone()
                } else {
                    String::new()
                };
                let shot = Shot { pic, menu_open, items: rows(m, paused, show_speed), status };
                if pres.tx.as_ref().is_some_and(|tx| tx.try_send(shot).is_err()) {
                    // Still drawing the last one: try again next time.
                    menu_dirty = true;
                } else {
                    shown_flips = flips;
                    new_frame_at = None;
                }
            }
        }
        if o.fb_every_ms > 0 && m.bus.clock.us() >= next_us {
            n += 1;
            let path = PathBuf::from(format!("{}-{:04}.{}", stem.display(), n, ext));
            let shot = if std::env::var_os("SL_NO_FB_SNAP").is_none() { dump_framebuffer(m, &path, o.fb_raw) } else { None };
            // SL_CORES=1: what each A57 core is doing (EL, ASID, PC, WFI).
            if std::env::var_os("SL_CORES").is_some() {
                let cores: Vec<String> = m
                    .cores
                    .iter()
                    .map(|c| format!("EL{} asid {:#x} pc {:#x}{}", c.el, c.cur_asid(), c.pc, if c.halted { " (wfi)" } else { "" }))
                    .collect();
                eprintln!("[cores] {}", cores.join(" | "));
            }
            eprintln!(
                "[snap ] t={} ms (host {:.3} s) bpmp pc {:#010x} -> {}",
                m.bus.clock.us() / 1000,
                t0.elapsed().as_secs_f64(),
                m.bpmp.pc(),
                if shot.is_some() {
                    std::fs::canonicalize(&path).unwrap_or(path.clone()).display().to_string()
                } else {
                    "no framebuffer yet".into()
                }
            );
            // The frame --window would show (same code path), for checking.
            if std::env::var_os("SL_NO_WIN_SNAP").is_none() {
                if let Some((w, h, rgb)) = shown_frame(m) {
                    let path = format!("{}-win-{:04}.png", stem.display(), n);
                    let _ = std::fs::write(&path, switch_lle::png::encode_rgb(w, h, &rgb));
                }
            }
            if let Some(rt) = &o.rt_dump {
                let b = &mut m.bus;
                if let Some((w, h, rgb)) = b.dev.gpu_render_target(&mut b.mem, &b.clock, &mut b.sig) {
                    let path = format!("{}-{:04}.png", rt.with_extension("").display(), n);
                    let _ = std::fs::write(&path, switch_lle::png::encode_rgb(w, h, &rgb));
                    eprintln!("[snap ] render target {}x{} -> {}", w, h, path);
                }
            }
            next_us += o.fb_every_ms * 1000;
        }
        if r == StopReason::Reboot {
            if let Err(e) = reboot(m, o) {
                eprintln!("[warn ] reboot failed: {}", e);
                return r;
            }
            next_us = o.fb_every_ms * 1000;
            menu_dirty = true;
            // The new machine's counters start from zero.
            last = (std::time::Instant::now(), m.total_instructions(), m.adsp.instructions, m.adsp_ns);
            last_gpu = gpu_stats(m);
            continue;
        }
        if r != StopReason::InstructionLimit || o.max_instr.is_some_and(|max| m.total_instructions() >= max) {
            return r;
        }
    }
}

/// Ctrl+C: ask the machine to stop so the final screenshot still gets
/// written. A second Ctrl+C exits immediately.
/// Debug aid: run the interpreter and the JIT side by side and report the
/// first slice after which the BPMP state differs.
fn jit_verify(mut a: switch_lle::machine::Machine, o: &Options) -> ExitCode {
    let mut b = match loader::build(&o.mode, &o.cfg) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error: {}", e);
            return ExitCode::from(1);
        }
    };
    b.slice = o.slice;
    b.enable_jit();
    for m in [&mut a, &mut b] {
        m.bus.skip_timer_polls = !o.no_timer_skip;
        m.bus.mmio_latency = o.mmio_latency;
        for u in m.bus.dev.uart.iter_mut() {
            u.echo = false;
        }
    }
    let max = o.max_instr.unwrap_or(u64::MAX);
    let mut target = 0u64;
    while target < max {
        target = (target + o.slice).min(max);
        let ra = a.run(Some(target));
        let rb = b.run(Some(target));
        let same = a.bpmp.r == b.bpmp.r
            && a.bpmp.cpsr == b.bpmp.cpsr
            && a.bus.clock.ticks == b.bus.clock.ticks
            && a.total_instructions() == b.total_instructions()
            && ra == rb;
        if !same {
            eprintln!("JIT diverged by instruction {} (previous check at {})", target, target - o.slice);
            eprintln!("  interp: {:?} ticks {} {}", ra, a.bus.clock.ticks, a.bpmp.reg_summary());
            eprintln!("  jit:    {:?} ticks {} {}", rb, b.bus.clock.ticks, b.bpmp.reg_summary());
            return ExitCode::from(1);
        }
        if ra != StopReason::InstructionLimit {
            break;
        }
    }
    let mut ia = vec![0u8; 0x40000];
    let mut ib = vec![0u8; 0x40000];
    a.bus.read_bytes(0x4000_0000, &mut ia);
    b.bus.read_bytes(0x4000_0000, &mut ib);
    if let Some(i) = (0..ia.len()).find(|&i| ia[i] != ib[i]) {
        eprintln!("IRAM differs at {:#x}: interp {:#x} jit {:#x}", 0x4000_0000 + i, ia[i], ib[i]);
        return ExitCode::from(1);
    }
    eprintln!("JIT matched the interpreter for {} instructions", a.total_instructions());
    ExitCode::SUCCESS
}

fn install_sigint_handler() {
    extern "C" fn on_sigint(_: i32) {
        use std::sync::atomic::Ordering;
        if switch_lle::machine::STOP_REQUESTED.swap(true, Ordering::Relaxed) {
            std::process::exit(130);
        }
    }
    extern "C" {
        fn signal(signum: i32, handler: extern "C" fn(i32)) -> usize;
    }
    // SAFETY: the handler only touches an atomic and may call exit().
    unsafe {
        signal(2, on_sigint);
    }
}

/// Laptop GPU drivers read these from the executable (exported through
/// windows-gpu.def): 1 = run on the dedicated GPU.
#[cfg(windows)]
#[no_mangle]
#[used]
pub static NvOptimusEnablement: u32 = 1;
#[cfg(windows)]
#[no_mangle]
#[used]
pub static AmdPowerXpressRequestHighPerformance: u32 = 1;

fn main() -> ExitCode {
    // Windows gives the main thread 1 MiB of stack (Linux 8 MiB): run the
    // emulator on a thread with Linux's amount everywhere.
    std::thread::Builder::new()
        .name("main".into())
        .stack_size(8 << 20)
        .spawn(real_main)
        .expect("main thread")
        .join()
        .unwrap_or(ExitCode::FAILURE)
}

fn real_main() -> ExitCode {
    run_with_args(std::env::args().skip(1).collect())
}

/// The emulator with these command line arguments (the Android app calls
/// this with the arguments from its settings file).
pub fn run_with_args(args: Vec<String>) -> ExitCode {
    // NAME=value arguments (SL_OLD=all, ...) are environment settings, for
    // where there is no shell to set them (the Android app's options).
    let (env, args): (Vec<String>, Vec<String>) = args.into_iter().partition(|a| {
        a.split_once('=').is_some_and(|(k, _)| k.starts_with("SL_") && k.bytes().all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_'))
    });
    for e in env {
        let (k, v) = e.split_once('=').unwrap_or_default();
        std::env::set_var(k, v);
    }
    install_sigint_handler();
    switch_lle::hostprof::start();
    let default_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        switch_lle::log::flush();
        default_hook(info);
    }));
    if args.is_empty() || args[0] == "-h" || args[0] == "--help" {
        print!("{}", USAGE);
        return ExitCode::SUCCESS;
    }
    let o = match parse_args(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("error: {}\n\n{}", e, USAGE);
            return ExitCode::from(2);
        }
    };
    let mut m = match loader::build(&o.mode, &o.cfg) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error: {}", e);
            return ExitCode::from(1);
        }
    };
    m.slice = o.slice;
    if o.jit_verify {
        return jit_verify(m, &o);
    }
    let tracing_deferred = o.trace_from > 0;
    configure(&mut m, &o);

    let t0 = std::time::Instant::now();
    let mut reason = None;
    if tracing_deferred {
        // Quiet until then: debug logging costs as much as tracing.
        log::set_level(o.log_level.min(Level::Warn));
        let r = m.run(Some(o.trace_from));
        if r != StopReason::InstructionLimit || o.max_instr.is_some_and(|max| max <= o.trace_from) {
            reason = Some(r);
        }
        m.bpmp.trace = o.trace_bpmp;
        m.adsp.trace = o.trace_adsp;
        m.bus.trace_mmio = o.trace_mmio;
        log::set_level(o.log_level);
        for c in m.cores.iter_mut() {
            c.trace_svc = o.trace_svc;
            c.trace = o.trace_a64;
            c.trace_el0 = o.trace_el0;
        }
    }
    let reason = match reason {
        Some(r) => r,
        None if o.profile => run_with_profile(&mut m, &o),
        None if o.fb_every_ms > 0 || o.window || !o.taps.is_empty() => run_with_snapshots(&mut m, &o),
        None => {
            let mut r = m.run(o.max_instr);
            let mut reboots = 0;
            while r == StopReason::Reboot && reboots < 8 {
                reboots += 1;
                if let Err(e) = reboot(&mut m, &o) {
                    eprintln!("[warn ] reboot failed: {}", e);
                    break;
                }
                r = m.run(o.max_instr);
            }
            r
        }
    };
    if o.serial {
        terminal_raw(false);
        println!();
    }
    save_storage(&mut m);
    switch_lle::hostprof::finish();
    let elapsed = t0.elapsed();
    m.flush_uarts();
    switch_lle::log::flush();

    let total = m.total_instructions();
    eprintln!("---- stopped: {:?}", reason);
    report_ams_fatal(&m);
    eprintln!(
        "     {} instructions in {:.2}s ({:.1} MIPS), emulated time {:.3} ms",
        total,
        elapsed.as_secs_f64(),
        total as f64 / elapsed.as_secs_f64().max(1e-9) / 1e6,
        m.bus.clock.us() as f64 / 1000.0
    );
    eprintln!("     BPMP pc {:#010x} cpsr {:#010x}", m.bpmp.pc(), m.bpmp.cpsr);
    // Physical addresses behind register values (for breakpoint debugging).
    let mut reg_pa: Vec<Vec<Option<u64>>> = Vec::new();
    if matches!(reason, StopReason::Breakpoint(_)) {
        for i in 0..m.cores.len() {
            let (el, xs) = (m.cores[i].el, m.cores[i].x);
            let pas = xs
                .iter()
                .map(|&v| m.cores[i].translate_raw(&mut m.bus, v, switch_lle::cpu::a64::mmu::Access::Read, el).ok())
                .collect();
            reg_pa.push(pas);
        }
    }
    // SL_DUMP_PC: each running core's registers and the code around its
    // pc, to see where software spins (match the words against a binary).
    if std::env::var_os("SL_DUMP_PC").is_some() {
        for i in 0..m.cores.len() {
            if m.cores[i].halted && m.cores[i].instructions == 0 {
                continue;
            }
            let (pc, el, x) = (m.cores[i].pc, m.cores[i].el, m.cores[i].x);
            eprintln!("     core{} registers:", i);
            for (k, row) in x.chunks(4).enumerate() {
                let line: Vec<String> = row.iter().enumerate().map(|(j, v)| format!("x{:<2}={:016x}", k * 4 + j, v)).collect();
                eprintln!("       {}", line.join(" "));
            }
            let mut words = Vec::new();
            for k in 0..48u64 {
                let va = (pc & !3).wrapping_sub(96).wrapping_add(k * 4);
                let w = m.cores[i]
                    .translate_raw(&mut m.bus, va, switch_lle::cpu::a64::mmu::Access::Read, el)
                    .ok()
                    .map(|pa| {
                        let mut b = [0u8; 4];
                        m.bus.mem.read_bytes(pa, &mut b);
                        u32::from_le_bytes(b)
                    });
                words.push(match w {
                    Some(w) => format!("{:08x}", w),
                    None => "--------".into(),
                });
            }
            eprintln!("     core{} code from {:#x}: {}", i, (pc & !3).wrapping_sub(96), words.join(" "));
            // The caller chain from the frame records (x29), for user code.
            if el == 0 {
                let mut chain = vec![format!("{:#x}", x[30])];
                let mut fp = x[29];
                for _ in 0..16 {
                    let Ok(pa) = m.cores[i].translate_raw(&mut m.bus, fp, switch_lle::cpu::a64::mmu::Access::Read, 0) else { break };
                    let mut f = [0u8; 16];
                    m.bus.mem.read_bytes(pa, &mut f);
                    let lr = u64::from_le_bytes(f[8..16].try_into().unwrap());
                    if fp == 0 || lr == 0 {
                        break;
                    }
                    chain.push(format!("{:#x}", lr));
                    fp = u64::from_le_bytes(f[0..8].try_into().unwrap());
                }
                eprintln!("     core{} callers: {}", i, chain.join(" "));
            }
            // Which program user code belongs to: module path strings
            // ("....nss") in the mapped memory around it.
            let user_pc = if el == 0 { Some(pc) } else if m.cores[i].spsr[1] & 0xf == 0 { Some(m.cores[i].elr[1]) } else { None };
            if let Some(upc) = user_pc {
                let mut read_page = |va: u64| -> Option<Vec<u8>> {
                    let pa = m.cores[i].translate_raw(&mut m.bus, va, switch_lle::cpu::a64::mmu::Access::Read, 0).ok()?;
                    let mut b = vec![0u8; 0x1000];
                    m.bus.mem.read_bytes(pa, &mut b);
                    Some(b)
                };
                let start = upc & !0xfff;
                let mut lo = start;
                while lo > start.saturating_sub(64 << 20) && read_page(lo - 0x1000).is_some() {
                    lo -= 0x1000;
                }
                // Text in the module (its read-only data follows the code):
                // service names, messages and paths tell which program it is.
                let mut names: Vec<String> = Vec::new();
                let mut va = lo;
                let mut run: Vec<u8> = Vec::new();
                while va < lo + (16 << 20) && names.len() < 60 {
                    let Some(page) = read_page(va) else { break };
                    for &c in &page {
                        if (0x20..0x7f).contains(&c) {
                            run.push(c);
                        } else {
                            if run.len() >= 8 && run.iter().filter(|c| c.is_ascii_alphabetic()).count() * 2 > run.len() {
                                let t = String::from_utf8_lossy(&run).into_owned();
                                if !names.contains(&t) && names.len() < 60 {
                                    names.push(t);
                                }
                            }
                            run.clear();
                        }
                    }
                    va += 0x1000;
                }
                eprintln!("     core{} user code at {:#x} in mapping from {:#x}; text in the module:", i, upc, lo);
                for t in &names {
                    eprintln!("       {:?}", t);
                }
                // SL_DUMP_MODULE=<dir>: save the whole mapping (code and
                // read-only data) for disassembly, as core<n>_<va>.bin.
                if let Ok(dir) = std::env::var("SL_DUMP_MODULE") {
                    let mut img = Vec::new();
                    let mut va = lo;
                    while va < lo + (32 << 20) {
                        let Some(page) = read_page(va) else { break };
                        img.extend_from_slice(&page);
                        va += 0x1000;
                    }
                    let _ = std::fs::create_dir_all(&dir);
                    let path = format!("{}/core{}_{:x}.bin", dir, i, lo);
                    match std::fs::write(&path, &img) {
                        Ok(()) => eprintln!("     core{} module saved to {} ({} KiB)", i, path, img.len() >> 10),
                        Err(e) => eprintln!("     core{} module not saved: {}", i, e),
                    }
                }
            }
            // In the kernel on behalf of user code: where that code was
            // (ELR_EL1 with SPSR_EL1 saying EL0) and its address space.
            let (elr, spsr, asid) = (m.cores[i].elr[1], m.cores[i].spsr[1], m.cores[i].ttbr0[1] >> 48);
            eprintln!("     core{} ELR_EL1 {:#x} SPSR_EL1 {:#x} ESR_EL1 {:#x} ASID {:#x}", i, elr, spsr, m.cores[i].esr[1], asid);
            if el == 1 && spsr & 0xf == 0 {
                let mut words = Vec::new();
                for k in 0..32u64 {
                    let va = (elr & !3).wrapping_sub(64).wrapping_add(k * 4);
                    let w = m.cores[i]
                        .translate_raw(&mut m.bus, va, switch_lle::cpu::a64::mmu::Access::Read, 0)
                        .ok()
                        .map(|pa| {
                            let mut b = [0u8; 4];
                            m.bus.mem.read_bytes(pa, &mut b);
                            u32::from_le_bytes(b)
                        });
                    words.push(match w {
                        Some(w) => format!("{:08x}", w),
                        None => "--------".into(),
                    });
                }
                eprintln!("     core{} user code from {:#x}: {}", i, (elr & !3).wrapping_sub(64), words.join(" "));
            }
        }
    }
    for c in &m.cores {
        if c.instructions > 0 || !c.halted {
            eprintln!(
                "     core{} pc {:#018x} EL{} {}{} instr {} (EL0 {} EL1 {} EL3 {}) tlb flushes {} misses {}",
                c.id,
                c.pc,
                c.el,
                if c.halted { "halted " } else { "" },
                if c.waiting { "wfi" } else { "" },
                c.instructions,
                c.el_instructions[0],
                c.el_instructions[1],
                c.el_instructions[3],
                c.tlb.gen,
                c.tlb.misses
            );
            // The generic timers that are on: when they fire (a core that
            // sleeps past one that is due did not get its interrupt).
            let now = m.bus.clock.cntpct();
            let mut timers = Vec::new();
            for (name, t, off) in [("phys", &c.cntp, 0), ("virt", &c.cntv, c.cntvoff_el2), ("hyp", &c.cnthp, 0), ("sec", &c.cntps, 0)] {
                if t.ctl & 1 != 0 {
                    let ms = (t.cval as i128 - now.wrapping_sub(off) as i128) / 19200;
                    timers.push(format!(
                        "{} {} {}{}",
                        name,
                        if ms >= 0 { "in" } else { "due" },
                        if ms >= 0 { format!("{} ms", ms) } else { format!("{} ms ago", -ms) },
                        if t.ctl & 2 != 0 { " (masked)" } else { "" }
                    ));
                }
            }
            eprintln!(
                "       timers: {}; DAIF {:#x}, IRQ line {}",
                if timers.is_empty() { "none on".to_string() } else { timers.join(", ") },
                c.daif >> 6,
                c.irq_line
            );
            if matches!(reason, StopReason::Breakpoint(_)) {
                for row in c.x.chunks(4).enumerate() {
                    let line: Vec<String> =
                        row.1.iter().enumerate().map(|(i, v)| format!("x{:<2}={:016x}", row.0 * 4 + i, v)).collect();
                    eprintln!("       {}", line.join(" "));
                }
                for (i, pa) in reg_pa.get(c.id).into_iter().flatten().enumerate() {
                    if let Some(pa) = pa {
                        if *pa != c.x[i] {
                            eprintln!("       x{} -> PA {:#x}", i, pa);
                        }
                    }
                }
            }
            if c.el == 0 && switch_lle::cpu::a64::svcstate::enabled() {
                let asid = c.ttbr0[1] >> 48;
                eprintln!("       runs asid {:#x} {}", asid, switch_lle::cpu::a64::svcstate::name_of(asid));
            }
        }
    }
    if switch_lle::cpu::a64::svcstate::enabled() {
        switch_lle::cpu::a64::svcstate::report(m.bus.clock.us());
    }
    // SL_DUMP_ASID=<asid>[,<asid>..] with SL_DUMP_MODULE=<dir> and
    // SL_SVC_STATE=1: save the module of those processes (the one holding
    // the code of their last system call), whatever the cores run now.
    if let (Ok(list), Ok(dir)) = (std::env::var("SL_DUMP_ASID"), std::env::var("SL_DUMP_MODULE")) {
        for a in list.split(',').filter_map(|a| u64::from_str_radix(a.trim().trim_start_matches("0x"), 16).ok()) {
            match switch_lle::cpu::a64::svcstate::space(a) {
                Some((ttbr0, pc)) => dump_module(&mut m, ttbr0, pc, &format!("{}/asid{:x}", dir, a)),
                None => eprintln!("     asid {:#x}: no system call seen (needs SL_SVC_STATE=1)", a),
            }
        }
    }
    if m.adsp_running {
        let a = &m.adsp;
        eprintln!(
            "     ADSP pc {:#010x} cpsr {:#010x}{} instr {}",
            a.r[15],
            a.cpsr,
            if a.waiting { " wfi" } else { "" },
            a.instructions
        );
        // The ADSP OS's log buffer in the memory it shares with the host.
        let log = m.bus.adsp_dump(0x8030_2000, 0x1000);
        let text: String = log.iter().map(|&b| b as char).filter(|c| *c == '\n' || (' '..='~').contains(c)).collect();
        for line in text.lines().filter(|l| l.trim().len() > 2) {
            eprintln!("     [adsp] {}", line.trim());
        }
        // SL_ADSP_DUMP=addr,len: the nonzero words of an ADSP memory range.
        if let Some((addr, len)) = std::env::var("SL_ADSP_DUMP").ok().and_then(|v| {
            let (a, l) = v.split_once(',')?;
            let p = |s: &str| u32::from_str_radix(s.trim_start_matches("0x"), 16).ok();
            Some((p(a)?, p(l)?))
        }) {
            for (i, w) in m.bus.adsp_dump(addr, len).chunks(4).enumerate() {
                let v = u32::from_le_bytes(w.try_into().unwrap_or([0; 4]));
                if v != 0 {
                    eprintln!("     ADSP {:#010x}: {:#010x}", addr + i as u32 * 4, v);
                }
            }
        }
    }
    // The busiest interrupts (an interrupt storm shows here).
    let busy = m.bus.dev.gic.busiest(6);
    if !busy.is_empty() {
        let list: Vec<String> = busy
            .iter()
            .map(|(id, c)| if *id >= 32 { format!("SPI {} ({}): {}", id - 32, id, c) } else { format!("{}: {}", id, c) })
            .collect();
        eprintln!("     interrupts acknowledged most: {}", list.join(", "));
    }
    eprintln!("     SE operations: {}, MMIO accesses: {}", m.bus.dev.se.ops, m.bus.mmio_accesses);
    #[cfg(target_arch = "x86_64")]
    if let Some(j) = &m.a9_jit {
        eprintln!(
            "     ADSP JIT: {} blocks, {} instructions translated, {} interpreted",
            j.blocks_compiled, j.jit_instructions, j.interp_instructions
        );
    }
    if !m.bus.unmapped_report().is_empty() {
        eprintln!("     unmapped pages touched: {}", m.bus.unmapped_report().len());
    }

    for d in 0..2 {
        for w in 0..display::NUM_WINDOWS {
            if let Some(fb) = m.bus.dev.display[d].framebuffer(w) {
                eprintln!(
                    "     DC{} window {}{}: {}x{} @ {:#x} stride {} depth {}, block height {:?}, source {}x{}{}",
                    ['A', 'B'][d],
                    ['A', 'B', 'C', 'D'][w],
                    if m.bus.dev.display[d].window_enabled(w) { "" } else { " (disabled)" },
                    fb.width,
                    fb.height,
                    fb.addr,
                    fb.stride,
                    fb.depth,
                    fb.block_height,
                    fb.src_w,
                    fb.src_h,
                    if fb.scan_column { ", by column" } else { "" }
                );
                if m.bus.dev.display[d].window_enabled(w) {
                    // What the window shows: is anything in its buffer?
                    let pds = m.bus.dev.mc.smmu_client_pd([0x240, 0x244][d]);
                    let mut buf = vec![0u8; fb.source_size().min(64 << 20) as usize];
                    let mut phys = None;
                    for (k, chunk) in buf.chunks_mut(0x1000).enumerate() {
                        let va = fb.addr + k as u64 * 0x1000;
                        let pa = match pds {
                            Some(pds) => switch_lle::soc::mc::smmu_translate(&m.bus.mem, pds[(va >> 32) as usize & 3], va & 0xffff_ffff),
                            None => Some(va),
                        };
                        phys = phys.or(pa);
                        if let Some(pa) = pa {
                            m.bus.read_bytes(pa, chunk);
                        }
                    }
                    let nonzero = buf.iter().filter(|&&b| b != 0).count();
                    let mut counts: std::collections::HashMap<u16, usize> = Default::default();
                    for c in buf.chunks_exact(2) {
                        *counts.entry(u16::from_le_bytes([c[0], c[1]])).or_default() += 1;
                    }
                    let mut top: Vec<(u16, usize)> = counts.into_iter().collect();
                    top.sort_by_key(|&(_, n)| std::cmp::Reverse(n));
                    let top: Vec<String> = top.iter().take(6).map(|(v, n)| format!("{:04x}x{}", v, n)).collect();
                    eprintln!(
                        "       contents: {} of {} bytes non-zero, first page at PA {:x?}, position {}x{}, most common 16-bit words {}",
                        nonzero,
                        buf.len(),
                        phys,
                        fb.pos_x,
                        fb.pos_y,
                        top.join(" ")
                    );
                }
                if std::env::var_os("SL_DC_DUMP").is_some() {
                    let r: Vec<String> = m.bus.dev.display[d].window_regs(w).iter().map(|(i, v)| format!("{:#x}={:#x}", i, v)).collect();
                    eprintln!("       registers: {}", r.join(" "));
                }
            }
        }
    }
    #[cfg(target_arch = "x86_64")]
    if std::env::var_os("SL_JIT_STATS").is_some() {
        eprint!("{}", switch_lle::jit::a64::fill_report());
        let total = m.total_instructions();
        let m = switch_lle::jit::fast_miss_report();
        eprintln!(
            "     A64 dispatcher lookups {} ({:.1} instructions each; block exits: linkable {} [budget {}, unlinked {}, stale {}], not linkable {} [jump-table misses {}]); fast-table misses: other pc {}, mode/ASID {}, ASID invalidated {}, TLB generation {}, JIT epoch {}",
            m[5],
            total as f64 / m[5].max(1) as f64,
            m[6],
            m[8],
            m[9],
            m[10],
            m[7],
            m[11],
            m[0],
            m[1],
            m[2],
            m[3],
            m[4]
        );
    }
    let hist = switch_lle::soc::shader::hist_report();
    if !hist.is_empty() {
        let top: Vec<String> = hist.iter().take(25).map(|(op, n)| format!("{} {}", op, n)).collect();
        eprintln!("     shader instructions interpreted: {}", top.join(", "));
    }
    if std::env::var_os("SL_DC_DUMP").is_some() {
        let mc = &m.bus.dev.mc;
        eprintln!("     MC SMMU DC ASID {:#x}, DCB ASID {:#x}", switch_lle::soc::Mmio::peek(mc, 0x240), switch_lle::soc::Mmio::peek(mc, 0x244));
    }
    if let Some(path) = &o.fb_dump {
        match dump_framebuffer(&m, path, o.fb_raw) {
            Some((w, h)) => eprintln!(
                "     framebuffer {}x{} written to {}",
                w,
                h,
                std::fs::canonicalize(path).unwrap_or(path.clone()).display()
            ),
            None => eprintln!("     no framebuffer configured by the guest"),
        }
    }
    #[cfg(target_arch = "x86_64")]
    eprint!("{}", switch_lle::jit::a64::hist_report());
    if m.adsp.hist.is_some() {
        eprint!("{}", m.adsp.hist_report());
    }
    if let Some(path) = &o.rt_dump {
        let b = &mut m.bus;
        match b.dev.gpu_render_target(&mut b.mem, &b.clock, &mut b.sig) {
            Some((w, h, rgb)) => match std::fs::write(path, switch_lle::png::encode_rgb(w, h, &rgb)) {
                Ok(()) => eprintln!("     render target {}x{} written to {}", w, h, path.display()),
                Err(e) => eprintln!("     cannot write {}: {}", path.display(), e),
            },
            None => eprintln!("     no GPU render target used yet"),
        }
    }
    for (addr, len, path) in &o.dump_mem {
        let mut buf = vec![0u8; *len];
        m.bus.read_bytes(*addr, &mut buf);
        if let Err(e) = std::fs::write(path, &buf) {
            eprintln!("     cannot write {}: {}", path.display(), e);
        }
    }
    if let Some(path) = &o.dump_emmc {
        let user = m.bus.dev.sdmmc[3].card.as_mut().and_then(|c| c.parts.first_mut());
        match user.map(|u| u.save(path)) {
            Some(Ok(())) => {}
            Some(Err(e)) => eprintln!("     cannot write {}: {}", path.display(), e),
            None => eprintln!("     --dump-emmc: no eMMC attached"),
        }
    }
    if let Some(path) = &o.dump_iram {
        if let Err(e) = std::fs::write(path, &m.bus.mem.iram.data) {
            eprintln!("     cannot write {}: {}", path.display(), e);
        }
    }

    match reason {
        StopReason::PowerOff | StopReason::Idle | StopReason::InstructionLimit | StopReason::Reboot => {
            ExitCode::SUCCESS
        }
        _ => ExitCode::from(3),
    }
}

/// Atmosphère leaves a fatal error report ("AFE2"/"AFE1") in IRAM or TZRAM
/// before it reboots to show it: print the first one found.
/// Save the user module that holds `pc` in the address space `ttbr0`
/// (read through core 0 with its TTBR0_EL1 switched for the walk).
fn dump_module(m: &mut switch_lle::machine::Machine, ttbr0: u64, pc: u64, stem: &str) {
    use switch_lle::cpu::a64::mmu::Access;
    let c = 0;
    let saved = m.cores[c].ttbr0[1];
    m.cores[c].ttbr0[1] = ttbr0;
    let read_page = |m: &mut switch_lle::machine::Machine, va: u64| -> Option<Vec<u8>> {
        let pa = m.cores[c].translate_raw(&mut m.bus, va, Access::Read, 0).ok()?;
        let mut b = vec![0u8; 0x1000];
        m.bus.mem.read_bytes(pa, &mut b);
        Some(b)
    };
    let start = pc & !0xfff;
    let mut lo = start;
    while lo > start.saturating_sub(64 << 20) && read_page(m, lo - 0x1000).is_some() {
        lo -= 0x1000;
    }
    let mut img = Vec::new();
    let mut va = lo;
    while va < lo + (32 << 20) {
        let Some(p) = read_page(m, va) else { break };
        img.extend_from_slice(&p);
        va += 0x1000;
    }
    m.cores[c].ttbr0[1] = saved;
    if let Some(d) = std::path::Path::new(stem).parent() {
        let _ = std::fs::create_dir_all(d);
    }
    let path = format!("{}_{:x}.bin", stem, lo);
    match std::fs::write(&path, &img) {
        Ok(()) => eprintln!("     module at {:#x} saved to {} ({} KiB)", lo, path, img.len() >> 10),
        Err(e) => eprintln!("     module at {:#x} not saved: {}", lo, e),
    }
}

fn report_ams_fatal(m: &switch_lle::machine::Machine) {
    for (base, ram) in [(0x4000_0000u64, &m.bus.mem.iram.data), (0x7c01_0000, &m.bus.mem.tzram.data)] {
        let w32 = |o: usize| ram.get(o..o + 4).map_or(0, |b| u32::from_le_bytes(b.try_into().unwrap()));
        let w64 = |o: usize| ram.get(o..o + 8).map_or(0, |b| u64::from_le_bytes(b.try_into().unwrap()));
        // The magic, then a program id of Nintendo's or Atmosphère's ranges
        // (0x01...): the four bytes alone also occur in other data.
        let Some(o) = (0..ram.len().saturating_sub(0x200))
            .step_by(4)
            .find(|&o| matches!(&ram[o..o + 4], b"AFE2" | b"AFE1") && w64(o + 8) >> 56 == 0x01)
        else {
            continue;
        };
        eprintln!(
            "     Atmosphère fatal report at {:#x}: error {:#x}, program {:016x}",
            base + o as u64,
            w32(o + 4),
            w64(o + 8)
        );
        let gpr = |i: usize| w64(o + 0x10 + 8 * i);
        for r in (0..32).step_by(4) {
            eprintln!("       x{:<2} {:016x} {:016x} {:016x} {:016x}", r, gpr(r), gpr(r + 1), gpr(r + 2), gpr(r + 3));
        }
        let t = o + 0x10 + 8 * 32;
        eprintln!(
            "       pc {:016x} module base {:016x} pstate {:#x} esr {:#x} far {:#x}",
            w64(t),
            w64(t + 8),
            w32(t + 16),
            w32(t + 28),
            w64(t + 32)
        );
        let frames = w64(t + 48).min(0x20) as usize;
        let trace: Vec<String> = (0..frames).map(|i| format!("{:x}", w64(t + 64 + 8 * i))).collect();
        eprintln!("       stack trace: {}", trace.join(" "));
        return;
    }
}
