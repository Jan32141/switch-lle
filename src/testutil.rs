//! Helpers for tests: assemble snippets with the host's clang/lld.

use std::path::PathBuf;
use std::process::Command;

pub fn have_toolchain() -> bool {
    Command::new("clang").arg("--version").output().is_ok()
        && Command::new("llvm-objcopy").arg("--version").output().is_ok()
}

fn tmpdir() -> PathBuf {
    let d = std::env::temp_dir().join(format!("switch-lle-test-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Assemble `src` for `target` ("armv4t-none-eabi" or "aarch64-none-elf"),
/// link at `base` and return the flat binary.
pub fn assemble(target: &str, src: &str, base: u64) -> Vec<u8> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static N: AtomicUsize = AtomicUsize::new(0);
    let id = N.fetch_add(1, Ordering::Relaxed);
    let dir = tmpdir();
    let s = dir.join(format!("t{}.S", id));
    let o = dir.join(format!("t{}.o", id));
    let elf = dir.join(format!("t{}.elf", id));
    let bin = dir.join(format!("t{}.bin", id));
    std::fs::write(&s, src).unwrap();
    let mut cc = Command::new("clang");
    cc.arg(format!("--target={}", target)).args(["-c", "-o"]).arg(&o).arg(&s);
    if target.starts_with("aarch64") {
        cc.arg("-march=armv8-a+crypto");
    }
    let out = cc.output().unwrap();
    assert!(out.status.success(), "assembly failed:\n{}", String::from_utf8_lossy(&out.stderr));
    let out = Command::new("ld.lld")
        .args(["-o"])
        .arg(&elf)
        .arg(&o)
        .arg(format!("-Ttext={:#x}", base))
        .arg("--no-relax")
        .output()
        .unwrap();
    assert!(out.status.success(), "link failed:\n{}", String::from_utf8_lossy(&out.stderr));
    let out = Command::new("llvm-objcopy").args(["-O", "binary"]).arg(&elf).arg(&bin).output().unwrap();
    assert!(out.status.success());
    std::fs::read(&bin).unwrap()
}
