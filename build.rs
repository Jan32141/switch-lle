//! Windows: export NvOptimusEnablement / AmdPowerXpressRequestHighPerformance
//! from the emulator binary (defined in src/main.rs), which laptop GPU
//! drivers read to pick the dedicated GPU over the integrated one.

fn main() {
    println!("cargo:rerun-if-changed=windows-gpu.def");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    let def = std::path::Path::new(&std::env::var("CARGO_MANIFEST_DIR").unwrap()).join("windows-gpu.def");
    let def = def.display();
    match std::env::var("CARGO_CFG_TARGET_ENV").as_deref() {
        Ok("msvc") => println!("cargo:rustc-link-arg-bin=switch-lle=/DEF:{}", def),
        // MinGW's gcc / ld take a .def file as an input.
        _ => println!("cargo:rustc-link-arg-bin=switch-lle={}", def),
    }
}
