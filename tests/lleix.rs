//! End-to-end test of lleix (os/): build it, boot it in RCM mode, type
//! commands on the serial console and check what the shell answers.

use std::path::Path;
use std::process::Command;
use switch_lle::loader::{self, BootMode, Config};
use switch_lle::machine::StopReason;

fn build_lleix() -> Option<std::path::PathBuf> {
    let os = Path::new(env!("CARGO_MANIFEST_DIR")).join("os");
    let ok = Command::new("make").arg("-C").arg(&os).arg("-s").status().map(|s| s.success()).unwrap_or(false);
    if !ok {
        eprintln!("skipping: could not build os/ (needs make, clang, ld.lld, llvm-objcopy, python3)");
        return None;
    }
    Some(os.join("build/lleix.bin"))
}

#[test]
fn lleix_boots_to_a_shell_and_runs_commands() {
    let Some(payload) = build_lleix() else { return };
    let mut m = loader::build(&BootMode::Rcm(payload), &Config::default()).expect("machine");
    for u in m.bus.dev.uart.iter_mut() {
        u.echo = false;
    }
    let script = "echo hello lleix | wc\n\
                  echo saved > /tmp/f\n\
                  echo more >> /tmp/f\n\
                  cat /tmp/f\n\
                  cd /tmp\n\
                  pwd\n\
                  sleep 1 &\n\
                  ps\n\
                  nosuch\n\
                  poweroff\n";
    m.bus.dev.uart[0].feed(script.as_bytes());
    let reason = m.run(Some(500_000_000));
    let out = m.uart_output(0).replace('\r', "");
    println!("{}", out);
    assert_eq!(reason, StopReason::PowerOff);
    for expect in [
        "lleix 0.1 (Tegra X1, AArch64)",
        "Welcome to lleix!",
        "      1       2      12",
        "saved\nmore\n",
        "lleix:/tmp$ /tmp\n",
        "    1     0 sleep",
        " sleep\n",
        "sh: nosuch: command not found",
        "lleix: powering off",
    ] {
        assert!(out.contains(expect), "missing {:?}", expect);
    }
}
