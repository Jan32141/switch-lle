//! switch-lle: a low-level emulator for the Nintendo Switch's Tegra X1 SoC.
//!
//! The emulator models the hardware – the BPMP (ARM7TDMI) boot processor,
//! the four Cortex-A57 (AArch64) application cores and the SoC peripherals –
//! and runs unmodified boot code on it: the BootROM, RCM payloads,
//! package1/Exosphère/Horizon.

#[macro_use]
pub mod dl;
pub mod log;
pub mod adsp_worker;
pub mod audio_out;
pub mod bus;
pub mod cpu;
pub mod crypto;
pub mod fat;
pub mod hostgl;
pub mod hostprof;
pub mod jit;
pub mod loader;
pub mod machine;
pub mod memory;
pub mod nand;
pub mod nca;
pub mod ncmdb;
pub mod png;
pub mod prodinfo;
pub mod save;
pub mod soc;
pub mod menubar;
pub mod launcher;
pub mod touchui;
pub mod window;

#[cfg(test)]
pub mod testutil;
