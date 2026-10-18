//! Command line front end.

use std::path::PathBuf;
use std::process::ExitCode;
use switch_lle::loader::{self, BootMode, Config};
use switch_lle::log::{self, Level};
use switch_lle::machine::StopReason;
use switch_lle::soc::display;

const USAGE: &str = "\
switch-lle - low-level Nintendo Switch (Tegra X1) emulator

USAGE:
    switch-lle rcm <payload.bin> [options]       run an RCM payload on the BPMP
    switch-lle bootrom <bootrom.bin> [options]   cold boot from a BootROM dump
    switch-lle a64 <image> [options]             run an AArch64 image on core 0 (EL3)

STORAGE / CONSOLE DATA (all are your own dumps):
    --boot0 <file>  --boot1 <file>  --rawnand <file>   eMMC partitions
    --sd <file>                    raw SD card image
    --writable                     let the guest write to the images
    --fuses <file>                 fuse cache dump (0x7000F900.., 0x300 bytes)
    --keyslot <n>=<hex>            preload an SE AES key slot
    --rcm-bootrom <file>           also map a BootROM in RCM mode
    --load <file>@<addr>           place a blob in physical memory
    --mariko                       emulate T210B01 instead of T210

AARCH64 MODE:
    --addr <addr>                  load address (default 0x80000000)
    --entry <addr>                 entry point (default = load address)

EXECUTION:
    --max-instr <n>                stop after n instructions (all CPUs)
    --ticks-per-us <n>             instructions per emulated microsecond (default 100)
    --slice <n>                    scheduler slice length (default 256)
    --dram <MiB>                   DRAM size (default 4096)
    --break-bpmp <addr>            stop when the BPMP reaches addr
    --break-a64 <addr>             stop when any CCPLEX core reaches addr
    --stop-on-undef                stop at the first undefined A64 instruction

DEBUG OUTPUT:
    --log <error|warn|info|debug|trace>
    --trace-bpmp  --trace-a64  --trace-mmio
    --trace-from <n>               start tracing after n instructions
    --fb-dump <file.ppm>           write the display framebuffer on exit
    --fb-every <ms>                also save <file>-NNNN.ppm every ms of emulated time
    --dump-iram <file>             write IRAM contents on exit
    --quiet-uart                   do not echo UART output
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
    trace_a64: bool,
    trace_mmio: bool,
    trace_from: u64,
    fb_dump: Option<PathBuf>,
    fb_every_ms: u64,
    dump_iram: Option<PathBuf>,
    quiet_uart: bool,
    break_bpmp: Vec<u32>,
    break_a64: Vec<u64>,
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
        slice: 256,
        trace_bpmp: false,
        trace_a64: false,
        trace_mmio: false,
        trace_from: 0,
        fb_dump: None,
        fb_every_ms: 0,
        dump_iram: None,
        quiet_uart: false,
        break_bpmp: vec![],
        break_a64: vec![],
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
            "--writable" => cfg.writable_storage = true,
            "--fuses" => cfg.fuses = Some(next(&mut it, &a)?.into()),
            "--rcm-bootrom" => cfg.bootrom_for_rcm = Some(next(&mut it, &a)?.into()),
            "--mariko" => cfg.mariko = true,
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
            "--stop-on-undef" => o.stop_on_undef = true,
            "--trace-bpmp" => o.trace_bpmp = true,
            "--trace-a64" => o.trace_a64 = true,
            "--trace-mmio" => o.trace_mmio = true,
            "--trace-from" => o.trace_from = parse_num(&next(&mut it, &a)?)?,
            "--fb-dump" => o.fb_dump = Some(next(&mut it, &a)?.into()),
            "--fb-every" => o.fb_every_ms = parse_num(&next(&mut it, &a)?)?,
            "--dump-iram" => o.dump_iram = Some(next(&mut it, &a)?.into()),
            "--quiet-uart" => o.quiet_uart = true,
            "--log" => {
                let l = match next(&mut it, &a)?.as_str() {
                    "error" => Level::Error,
                    "warn" => Level::Warn,
                    "info" => Level::Info,
                    "debug" => Level::Debug,
                    "trace" => Level::Trace,
                    other => return Err(format!("unknown log level '{}'", other)),
                };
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

/// Write the current scan-out framebuffer as PPM. Returns its size.
fn dump_framebuffer(m: &switch_lle::machine::Machine, path: &std::path::Path) -> Option<(u32, u32)> {
    let fb = m.bus.dev.display[0].framebuffer(0).or_else(|| m.bus.dev.display[1].framebuffer(0))?;
    let img = display::framebuffer_to_ppm(&fb, |a, out| m.bus.read_bytes(a, out));
    std::fs::write(path, img).ok()?;
    Some((fb.width, fb.height))
}

/// Run, saving a numbered framebuffer snapshot every `fb_every_ms` of
/// emulated time (`<fb-dump stem>-NNNN.ppm`).
fn run_with_snapshots(m: &mut switch_lle::machine::Machine, o: &Options) -> StopReason {
    let base = o.fb_dump.clone().unwrap_or_else(|| PathBuf::from("fb.ppm"));
    let stem = base.with_extension("");
    let mut next_us = o.fb_every_ms * 1000;
    let mut n = 0;
    loop {
        let limit = m.total_instructions() + 1_000_000;
        let limit = o.max_instr.map_or(limit, |max| limit.min(max));
        let r = m.run(Some(limit));
        if m.bus.clock.us() >= next_us {
            n += 1;
            let path = PathBuf::from(format!("{}-{:04}.ppm", stem.display(), n));
            let shot = dump_framebuffer(m, &path);
            eprintln!(
                "[snap ] t={} ms bpmp pc {:#010x} -> {}",
                m.bus.clock.us() / 1000,
                m.bpmp.pc(),
                if shot.is_some() { path.display().to_string() } else { "no framebuffer".into() }
            );
            next_us += o.fb_every_ms * 1000;
        }
        if r != StopReason::InstructionLimit || o.max_instr.is_some_and(|max| m.total_instructions() >= max) {
            return r;
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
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
    let tracing_deferred = o.trace_from > 0;
    m.bpmp.trace = o.trace_bpmp && !tracing_deferred;
    m.bpmp.breakpoints = o.break_bpmp.clone();
    m.bus.trace_mmio = o.trace_mmio && !tracing_deferred;
    for c in m.cores.iter_mut() {
        c.trace = o.trace_a64 && !tracing_deferred;
        c.breakpoints = o.break_a64.clone();
        c.stop_on_undef = o.stop_on_undef;
    }
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = !o.quiet_uart;
    }

    let t0 = std::time::Instant::now();
    let mut reason = None;
    if tracing_deferred {
        let r = m.run(Some(o.trace_from));
        if r != StopReason::InstructionLimit || o.max_instr.is_some_and(|max| max <= o.trace_from) {
            reason = Some(r);
        }
        m.bpmp.trace = o.trace_bpmp;
        m.bus.trace_mmio = o.trace_mmio;
        for c in m.cores.iter_mut() {
            c.trace = o.trace_a64;
        }
    }
    let reason = match reason {
        Some(r) => r,
        None if o.fb_every_ms > 0 => run_with_snapshots(&mut m, &o),
        None => m.run(o.max_instr),
    };
    let elapsed = t0.elapsed();
    m.flush_uarts();

    let total = m.total_instructions();
    eprintln!("---- stopped: {:?}", reason);
    eprintln!(
        "     {} instructions in {:.2}s ({:.1} MIPS), emulated time {:.3} ms",
        total,
        elapsed.as_secs_f64(),
        total as f64 / elapsed.as_secs_f64().max(1e-9) / 1e6,
        m.bus.clock.us() as f64 / 1000.0
    );
    eprintln!("     BPMP pc {:#010x} cpsr {:#010x}", m.bpmp.pc(), m.bpmp.cpsr);
    for c in &m.cores {
        if c.instructions > 0 || !c.halted {
            eprintln!(
                "     core{} pc {:#018x} EL{} {}{} instr {}",
                c.id,
                c.pc,
                c.el,
                if c.halted { "halted " } else { "" },
                if c.waiting { "wfi" } else { "" },
                c.instructions
            );
        }
    }
    eprintln!("     SE operations: {}, MMIO accesses: {}", m.bus.dev.se.ops, m.bus.mmio_accesses);
    if !m.bus.unmapped_report().is_empty() {
        eprintln!("     unmapped pages touched: {}", m.bus.unmapped_report().len());
    }

    if let Some(path) = &o.fb_dump {
        let fb = m.bus.dev.display[0].framebuffer(0).or_else(|| m.bus.dev.display[1].framebuffer(0));
        match fb {
            Some(fb) => {
                let img = display::framebuffer_to_ppm(&fb, |a, out| m.bus.read_bytes(a, out));
                match std::fs::write(path, img) {
                    Ok(()) => eprintln!("     framebuffer {}x{} written to {}", fb.width, fb.height, path.display()),
                    Err(e) => eprintln!("     cannot write {}: {}", path.display(), e),
                }
            }
            None => eprintln!("     no framebuffer configured by the guest"),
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
