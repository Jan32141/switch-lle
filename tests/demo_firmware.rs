//! End-to-end test: build the demo firmware in `fw/` (BPMP payload + A57
//! image) with clang and boot it in RCM mode, exactly like
//! `switch-lle rcm fw/build/demo.bin`.

use std::path::Path;
use std::process::Command;
use switch_lle::loader::{self, BootMode, Config};
use switch_lle::machine::StopReason;

/// Build once even though tests run in parallel.
fn build_demo() -> Option<std::path::PathBuf> {
    static BUILT: std::sync::OnceLock<Option<std::path::PathBuf>> = std::sync::OnceLock::new();
    BUILT
        .get_or_init(|| {
            let fw = Path::new(env!("CARGO_MANIFEST_DIR")).join("fw");
            let ok = Command::new("make").arg("-C").arg(&fw).arg("-s").status().map(|s| s.success()).unwrap_or(false);
            if !ok {
                eprintln!("skipping: could not build fw/ (needs make, clang, ld.lld, llvm-objcopy)");
                return None;
            }
            Some(fw.join("build/demo.bin"))
        })
        .clone()
}

#[test]
fn demo_payload_boots_all_cores_and_powers_off() {
    let Some(payload) = build_demo() else { return };
    let mut m = loader::build(&BootMode::Rcm(payload), &Config::default()).expect("machine");
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    let reason = m.run(Some(20_000_000));
    let out = m.uart_output(0);
    println!("{}", out);
    assert_eq!(reason, StopReason::PowerOff);
    for line in [
        "[bpmp] chip id 21 rev 1 (T210/Erista)",
        "[bpmp] MAX77620 PMIC CID1 = 35",
        "SE SHA-256(\"abc\") = ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        "SE AES-128(FIPS-197) = 69c4e0d86a7b0430d8cdb78070b4c55a",
        "[a57] core 0 at EL3, MIDR 411fd071",
        "[a57] core 1 online at EL3",
        "[a57] core 2 online at EL3",
        "[a57] core 3 online at EL3",
        "[a57] all 4 cores online",
        "[a57] MMU on, memcpy ok",
    ] {
        assert!(out.contains(line), "missing UART line: {}", line);
    }
    // Three 1 ms timer periods at 19.2 MHz.
    let ticks: u64 = out
        .lines()
        .find_map(|l| {
            l.strip_prefix("\r[a57] 3 timer interrupts in ").or_else(|| l.strip_prefix("[a57] 3 timer interrupts in "))
        })
        .and_then(|r| r.split_whitespace().next())
        .and_then(|n| n.parse().ok())
        .expect("timer line");
    assert!((57_600..60_000).contains(&ticks), "unexpected timer duration {}", ticks);
}

#[test]
fn demo_reads_emmc_boot0() {
    let Some(payload) = build_demo() else { return };
    let dir = std::env::temp_dir().join(format!("switch-lle-boot0-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let boot0 = dir.join("BOOT0");
    let mut img = vec![0u8; 4 << 20];
    img[..16].copy_from_slice(b"BCT-SIGNATURE!!!");
    std::fs::write(&boot0, &img).unwrap();
    let cfg = Config { boot0: Some(boot0), ..Config::default() };
    let mut m = loader::build(&BootMode::Rcm(payload), &cfg).expect("machine");
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    assert_eq!(m.run(Some(20_000_000)), StopReason::PowerOff);
    let hex: String = b"BCT-SIGNATURE!!!".iter().map(|b| format!("{:02x}", b)).collect();
    assert!(m.uart_output(0).contains(&format!("eMMC BOOT0 LBA0: {}", hex)));
}
