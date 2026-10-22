//! Tegra X1 physical memory map (as documented in the TRM and on switchbrew).

pub const IROM_BASE: u64 = 0x0010_0000;
pub const IROM_SIZE: u64 = 0x0001_8000; // 96 KiB BootROM
pub const IRAM_BASE: u64 = 0x4000_0000;
pub const IRAM_SIZE: u64 = 0x0004_0000; // IRAM A..D, 256 KiB
pub const DRAM_BASE: u64 = 0x8000_0000;
/// TrustZone secure SRAM (64 KiB), used by the Secure Monitor.
pub const TZRAM_BASE: u64 = 0x7c01_0000;
pub const TZRAM_SIZE: u64 = 0x0001_0000;

/// Where the BootROM's RCM handler places a received payload and jumps to.
pub const RCM_PAYLOAD_ADDR: u64 = 0x4001_0000;

pub const HOST1X_BASE: u64 = 0x5000_0000;
pub const BPMP_CACHE_BASE: u64 = 0x5004_0000;
pub const GICD_BASE: u64 = 0x5004_1000;
pub const GICC_BASE: u64 = 0x5004_2000;
pub const DISPLAY_A_BASE: u64 = 0x5420_0000;
pub const DISPLAY_B_BASE: u64 = 0x5424_0000;

pub const ICTLR_BASE: u64 = 0x6000_4000;
pub const TMR_BASE: u64 = 0x6000_5000;
pub const CAR_BASE: u64 = 0x6000_6000;
pub const FLOW_BASE: u64 = 0x6000_7000;
pub const SYSREG_BASE: u64 = 0x6000_C000; // AHB arbitration + secure boot (SB)
pub const GPIO_BASE: u64 = 0x6000_D000;
pub const EVP_BASE: u64 = 0x6000_F000;

pub const APB_MISC_BASE: u64 = 0x7000_0000;
pub const UART_BASE: u64 = 0x7000_6000;
pub const I2C1_BASE: u64 = 0x7000_C000;
pub const I2C2_BASE: u64 = 0x7000_C400;
pub const I2C3_BASE: u64 = 0x7000_C500;
pub const I2C4_BASE: u64 = 0x7000_C700;
pub const I2C5_BASE: u64 = 0x7000_D000;
pub const I2C6_BASE: u64 = 0x7000_D100;
pub const RTC_BASE: u64 = 0x7000_E000;
pub const PMC_BASE: u64 = 0x7000_E400;
pub const FUSE_BASE: u64 = 0x7000_F800;
pub const SE_BASE: u64 = 0x7001_2000;
pub const MC_BASE: u64 = 0x7001_9000;
pub const EMC_BASE: u64 = 0x7001_B000;
pub const SDMMC1_BASE: u64 = 0x700B_0000;
pub const SDMMC2_BASE: u64 = 0x700B_0200;
pub const SDMMC3_BASE: u64 = 0x700B_0400;
pub const SDMMC4_BASE: u64 = 0x700B_0600;
pub const SYSCTR0_BASE: u64 = 0x700F_0000;
pub const SE2_BASE: u64 = 0x7041_2000; // T210B01 only

/// UART register blocks (A..E).
pub const UART_OFFSETS: [u64; 5] = [0x000, 0x040, 0x200, 0x300, 0x400];
pub const XUSB_PADCTL_BASE: u64 = 0x7009_f000;
pub const CL_DVFS_BASE: u64 = 0x7011_0000;
