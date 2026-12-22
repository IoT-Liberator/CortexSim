//! Realtek RTL8762C, described as the RTL8762CMF: 512 KiB of flash inside
//! the package.
//!
//! All addresses, interrupt numbers and sizes of the chip live in this file
//! so that a measurement on a part can correct them in one place. Marks:
//!
//! - VENDOR-PUBLIC: a public Realtek document says it of this chip. UG is
//!   the "RTL8762C SDK User Guide" v1.1, FAQ the "RTL8762C FAQ", WEB the
//!   RTL8762C series product page.
//! - PUBLIC: another public source says it of this chip.
//! - SIBLING: true of the RTL8752H, unconfirmed here.
//! - USER: the project owner; the variant from a package marking, the sizes
//!   as stated.
//! - FW: seen in how one application of this chip uses it, reported as facts
//!   by a separate reading side; no code of it was seen or used here.
//! - UNKNOWN: nobody public says; the emulator stops instead of guessing.
//!
//! New code of this repository. No Realtek SDK, header or firmware was used.

use super::*;
use crate::rtl8762c::{Kind, NO_IRQ};

/// Highest CPU clock. VENDOR-PUBLIC (WEB). The clock an application starts
/// with is UNKNOWN; see `rtl8762c::image::StartState`.
pub const MAX_HZ: u32 = 40_000_000;

pub(super) static REGIONS: &[Region] = &[
    // VENDOR-PUBLIC: UG 6.1, 6.2.
    Region { name: "ROM", base: 0x0000_0000, size: 0x6_0000, kind: RegionKind::MissingRom },
    // VENDOR-PUBLIC: UG 6.3, 6.4 (cache memory usable as data RAM).
    Region { name: "CACHE_RAM", base: 0x0021_C000, size: 0x4000, kind: RegionKind::OptionalRam },
    // VENDOR-PUBLIC: UG 6.3.
    Region { name: "BUFFER_RAM", base: 0x0028_0000, size: 0x8000, kind: RegionKind::Ram },
    // VENDOR-PUBLIC: FAQ 7.2.1.5, 7.2.1.7 (uncached window, 8 MiB). Only
    // the fitted flash is mapped; what lies above it is UNKNOWN.
    Region { name: "FLASH_UNCACHED", base: 0x0180_0000, size: 0x8_0000, kind: RegionKind::FlashMirror },
];

const fn r(name: &'static str, k: Kind, base: u32, size: u32, irqs: &'static [u16]) -> PeriphDesc {
    p(name, Model::Rtl(k), base, size, irqs)
}

/// Interrupts: VENDOR-PUBLIC (UG 7.2). Bases: PUBLIC where one published
/// firmware analysis of an RTL8762C names them (GPIO, TIM, SPI0), else
/// SIBLING. Windows cover the registers of the DesignWare blocks only.
static PERIPHS: &[PeriphDesc] = &[
    // PUBLIC. The six lines a pin can use; see `gpio::irq_of`.
    r("GPIO", Kind::Gpio, 0x4000_1000, 0x80, &[30, 29, 27, 26, 9, 10]),
    // PUBLIC. Lines of timers 0 to 7; those of 0 and 1 are UNKNOWN.
    r("TIM", Kind::Timers, 0x4000_2000, 0xD0, &[NO_IRQ, NO_IRQ, 4, 3, 8, 8, 8, 8]),
    r("SPI0", Kind::Spi { index: 0 }, 0x4001_3000, 0x100, &[14]), // PUBLIC
    r("SPI1", Kind::Spi { index: 1 }, 0x4001_3400, 0x100, &[15]), // SIBLING
    r("I2C0", Kind::I2c { index: 0 }, 0x4001_5000, 0x100, &[16]), // SIBLING
    r("I2C1", Kind::I2c { index: 1 }, 0x4001_5400, 0x100, &[17]), // SIBLING
    // FW: UART0 with its line, gates, settings, seed word.
    r("UART0", Kind::Uart, 0x4001_2000, 0x100, &[12]),
    r("GATES", Kind::Gates, 0x4000_0200, 0x200, &[]),
    r("SETTINGS", Kind::Settings, 0x4000_6000, 0x100, &[]),
    r("SEED", Kind::SeedWord, 0x4005_817C, 4, &[]),
    // FW. Six channels: VENDOR-PUBLIC (UG 7.2).
    r("GDMA", Kind::Gdma, 0x4002_7000, 0x400, &[20, 21, 22, 23, 24, 25]),
];

/// Variant: USER, package marking. RAM: USER gives 160 KiB in all; UG 6.1-6.4
/// split it into 112 KiB data RAM (`ram_size`), 32 KiB buffer RAM and 16 KiB
/// cache memory (`REGIONS`). Package pins are not modelled.
pub static RTL8762CMF: ChipDesc = ChipDesc {
    name: "RTL8762CMF",
    // VENDOR-PUBLIC (WEB).
    core: CoreKind::M4F,
    family: Family::Rtl8762c,
    // Window VENDOR-PUBLIC (UG 6.1, FAQ 7.2.1.5). Size, and that the flash
    // is integrated: WEB and USER.
    flash_base: 0x0080_0000,
    flash_size: 512 * 1024,
    // VENDOR-PUBLIC (UG 6.3).
    ram_base: 0x0020_0000,
    ram_size: 0x1_C000,
    sysmem_base: 0,
    sysmem_size: 0,
    id_words: &[],
    // VENDOR-PUBLIC (UG 7.1): 32 lines, eight programmable priorities.
    irq_count: 32,
    prio_bits: 3,
    // No debug ID register is known; 0xE0042000 is refused.
    idcode: 0,
    // Cortex-M4 r0p1: PUBLIC, read over SWD by a third party.
    cpuid: 0x410F_C241,
    ccr_reset: 0x200,
    reset_clocks: Clocks { sysclk: MAX_HZ, hclk: MAX_HZ, pclk1: MAX_HZ, pclk2: MAX_HZ, tim1: MAX_HZ, tim2: MAX_HZ },
    // UART0 checks its own gate (`rtl8762c::sysctl`).
    gates: &[],
    exti_vectors: &[],
    periphs: PERIPHS,
    timer_pins: &[],
};
