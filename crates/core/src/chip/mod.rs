//! Chip descriptions: what makes one MCU different from another, as data.
//!
//! A [`ChipDesc`] names the core, the memory map, the interrupt count, the
//! identification registers and the peripheral table (model, base address,
//! window size, interrupt lines). [`crate::peripherals::Peripherals::from_chip`]
//! builds the bus from it; anything the table does not cover is unmapped and
//! reported in strict mode. Adding a chip of a modelled family is adding a
//! table; a new family adds the models its table names.
//!
//! New code of this repository.

mod gd32f303rc;
mod stm32f412;
pub use gd32f303rc::{GD32F303RC, GD32F303RE};
pub use stm32f412::STM32F412RE;
mod stm32f030;
pub use stm32f030::STM32F030C8;
mod rtl8762c;
pub use rtl8762c::RTL8762CMF;

use crate::f4::Clocks;

/// The CPU core of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoreKind {
    /// Cortex-M0 (ARMv6-M).
    M0,
    /// Cortex-M3 (ARMv7-M, no DSP, no FPU).
    M3,
    /// Cortex-M4 with FPv4-SP (ARMv7E-M, DSP, single-precision FPU).
    M4F,
}

/// Register-layout family of the peripherals (which model variants apply).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// STM32F4 (RM0090/RM0402): GPIO v2, RCC/FLASH of the F4, USART/I2C v1.
    Stm32F4,
    /// GigaDevice GD32F30x: the STM32F1 layout with GD32 RCU/FMC deltas.
    Gd32F30x,
    /// STM32F0 (RM0360): GPIO v2, USART/I2C v2, F0 RCC.
    Stm32F0,
    /// Realtek RTL8762C: Synopsys DesignWare blocks on a Cortex-M4F.
    Rtl8762c,
}

/// Which model serves a peripheral window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    F4Rcc,
    F4Flash,
    /// GPIO with MODER/OTYPER/OSPEEDR/PUPDR/IDR/ODR/BSRR/LCKR/AFR; port index.
    GpioV2 { port: u8 },
    F4Syscfg,
    Exti { lines: u8 },
    /// USART with SR/DR/BRR/CR1-3/GTPR (STM32F1/F2/F4 layout).
    UsartV1 { index: u8 },
    /// I2C with CR1/CR2/OAR1/OAR2/DR/SR1/SR2/CCR/TRISE(/FLTR).
    I2cV1 { index: u8, fltr: bool },
    /// SPI with CR1/CR2/SR/DR/CRCPR/RXCRCR/TXCRCR(/I2SCFGR/I2SPR).
    SpiV1 { index: u8 },
    /// General-purpose or advanced timer; counter width in bits, channels.
    Tim { index: u8, bits: u8, channels: u8, advanced: bool },
    Iwdg,
    F4Pwr,
    /// RTC with calendar, alarms, wake-up timer and backup registers.
    F4Rtc,
    /// DMA controller with eight streams; controller number.
    F4Dma { index: u8 },
    F4Dbgmcu,
    /// ADC1 with its common registers (F4 layout).
    F4Adc,
    F4Crc,
    F4Wwdg,
    /// Random number generator (deterministic).
    F4Rng,
    /// A peripheral of the STM32F0 family.
    F0(crate::f0::Kind),
    /// A block of the GD32F30x family with a model of its own.
    Gd32F30x(crate::gd32f30x::Block),
    /// A block of the RTL8762C.
    Rtl(crate::rtl8762c::Kind),
}

impl Model {
    /// Order of a system reset: timers first, so their pins stop before the
    /// GPIO ports return to inputs; the clock controller last, so the other
    /// models see the reset clock tree only after their own reset.
    pub fn reset_order(&self) -> u8 {
        match self {
            Model::Tim { .. } => 0,
            Model::GpioV2 { .. } => 2,
            Model::F4Rcc => 3,
            Model::F0(k) => k.reset_order(),
            Model::Gd32F30x(b) => b.reset_order(),
            _ => 1,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PeriphDesc {
    pub name: &'static str,
    pub model: Model,
    pub base: u32,
    pub size: u32,
    /// Interrupt lines, in the order the model defines (e.g. TIM: update,
    /// capture/compare; I2C: event, error).
    pub irqs: &'static [u16],
}

/// A read-only identification word in system memory (unique ID, flash size).
#[derive(Clone, Copy, Debug)]
pub struct IdWord {
    pub addr: u32,
    pub value: u32,
}

/// Where the RCC holds a peripheral's reset and enable bits: `reg` is the
/// register index of the family's RCC model (the same for xxxRSTR and
/// xxxENR), `bit` the bit in both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    pub name: &'static str,
    pub reg: u8,
    pub bit: u8,
}

/// What a memory region besides the main flash and RAM is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegionKind {
    Ram,
    /// RAM only when the emulator's user selects it (`Mcu::map_region`).
    OptionalRam,
    /// Mask ROM whose content is not available: entering or reading it stops.
    MissingRom,
    /// A second window onto the main flash.
    FlashMirror,
}

/// A memory region besides the main flash and RAM.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    pub name: &'static str,
    pub base: u32,
    pub size: u32,
    pub kind: RegionKind,
}

#[derive(Debug)]
pub struct ChipDesc {
    pub name: &'static str,
    pub core: CoreKind,
    pub family: Family,
    pub flash_base: u32,
    pub flash_size: u32,
    /// Main SRAM (contiguous on the chips modelled so far).
    pub ram_base: u32,
    pub ram_size: u32,
    /// System memory window holding the identification words (read-only).
    pub sysmem_base: u32,
    pub sysmem_size: u32,
    pub id_words: &'static [IdWord],
    /// External interrupt lines of the NVIC.
    pub irq_count: u16,
    /// Implemented priority bits (4 on STM32F4/GD32F30x, 2 on Cortex-M0).
    pub prio_bits: u8,
    /// DBGMCU IDCODE (DEV_ID | REV_ID << 16).
    pub idcode: u32,
    /// SCB CPUID.
    pub cpuid: u32,
    /// CCR reset value (STKALIGN on Cortex-M4).
    pub ccr_reset: u32,
    /// Bus clocks out of reset.
    pub reset_clocks: Clocks,
    /// Reset and enable bits of the peripherals in the RCC.
    pub gates: &'static [Gate],
    /// EXTI vectors: (first line, last line, interrupt). A line in no entry
    /// has no vector.
    pub exti_vectors: &'static [(u8, u8, u16)],
    pub periphs: &'static [PeriphDesc],
    /// Timer channel outputs reachable through the GPIO alternate
    /// functions (datasheet pin tables).
    pub timer_pins: &'static [TimPin],
}

/// A timer channel output on a pin: `port`/`pin` with alternate function
/// `af` carries channel `channel` (0-based) of timer `timer`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimPin {
    pub port: u8,
    pub pin: u8,
    pub af: u8,
    pub timer: u8,
    pub channel: u8,
}

pub(crate) const fn tp(port: u8, pin: u8, af: u8, timer: u8, channel: u8) -> TimPin {
    TimPin { port, pin, af, timer, channel }
}

pub(crate) const fn p(name: &'static str, model: Model, base: u32, size: u32, irqs: &'static [u16]) -> PeriphDesc {
    PeriphDesc { name, model, base, size, irqs }
}

pub(crate) const fn g(name: &'static str, reg: u8, bit: u8) -> Gate {
    Gate { name, reg, bit }
}

impl ChipDesc {
    /// Memory regions besides the main flash and RAM (by family, so chips
    /// without any need not say so).
    pub fn regions(&self) -> &'static [Region] {
        if self.family == Family::Rtl8762c { rtl8762c::REGIONS } else { &[] }
    }

    pub fn gate_of(&self, name: &str) -> Option<&Gate> {
        self.gates.iter().find(|g| g.name == name)
    }

    /// The interrupt of an EXTI line (0xFFFF: none).
    pub fn exti_irq(&self, line: u8) -> u16 {
        self.exti_vectors
            .iter()
            .find(|(a, b, _)| (*a..=*b).contains(&line))
            .map_or(0xFFFF, |v| v.2)
    }

    /// Names of the DMA controllers and of the flash controller.
    pub fn dma_names(&self) -> [&'static str; 2] {
        match self.family {
            Family::Gd32F30x => ["DMA0", "DMA1"],
            Family::Rtl8762c => ["GDMA", ""],
            _ => ["DMA1", "DMA2"],
        }
    }
    pub fn flash_name(&self) -> &'static str {
        if self.family == Family::Gd32F30x { "FMC" } else { "FLASH" }
    }

    pub fn find(&self, name: &str) -> Option<&PeriphDesc> {
        self.periphs.iter().find(|p| p.name == name)
    }
}
