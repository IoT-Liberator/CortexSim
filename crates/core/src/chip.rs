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
    F4Dbgmcu,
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
    pub periphs: &'static [PeriphDesc],
}

const fn p(name: &'static str, model: Model, base: u32, size: u32, irqs: &'static [u16]) -> PeriphDesc {
    PeriphDesc { name, model, base, size, irqs }
}

/// STM32F412RE: Cortex-M4F, 512 KiB flash, 256 KiB SRAM (RM0402, DS11139).
/// The table lists the peripherals the purifier firmware uses; any other
/// address is unmapped and reported.
pub static STM32F412RE: ChipDesc = ChipDesc {
    name: "STM32F412RE",
    core: CoreKind::M4F,
    family: Family::Stm32F4,
    flash_base: 0x0800_0000,
    flash_size: 512 * 1024,
    ram_base: 0x2000_0000,
    ram_size: 256 * 1024,
    sysmem_base: 0x1FFF_7A00,
    sysmem_size: 0x100,
    id_words: &[
        // 96-bit unique ID (synthetic: no real device identifier).
        IdWord { addr: 0x1FFF_7A10, value: 0x0032_0045 },
        IdWord { addr: 0x1FFF_7A14, value: 0x3437_5104 },
        IdWord { addr: 0x1FFF_7A18, value: 0x3138_3036 },
        // F_SIZE: flash size in KiB (low halfword).
        IdWord { addr: 0x1FFF_7A20, value: 0x0200_0000 },
    ],
    irq_count: 97,
    prio_bits: 4,
    // DEV_ID 0x441 (STM32F412), REV_ID 0x1000 [INFERRED: RM0402 §37.6.1].
    idcode: 0x1000_6441,
    // Cortex-M4 r0p1.
    cpuid: 0x410F_C241,
    ccr_reset: 0x0000_0200,
    periphs: &[
        // APB1
        p("TIM2", Model::Tim { index: 2, bits: 32, channels: 4, advanced: false }, 0x4000_0000, 0x400, &[28]),
        p("TIM3", Model::Tim { index: 3, bits: 16, channels: 4, advanced: false }, 0x4000_0400, 0x400, &[29]),
        p("TIM4", Model::Tim { index: 4, bits: 16, channels: 4, advanced: false }, 0x4000_0800, 0x400, &[30]),
        p("TIM5", Model::Tim { index: 5, bits: 32, channels: 4, advanced: false }, 0x4000_0C00, 0x400, &[50]),
        p("TIM13", Model::Tim { index: 13, bits: 16, channels: 1, advanced: false }, 0x4000_1C00, 0x400, &[44]),
        p("TIM14", Model::Tim { index: 14, bits: 16, channels: 1, advanced: false }, 0x4000_2000, 0x400, &[45]),
        p("IWDG", Model::Iwdg, 0x4000_3000, 0x400, &[]),
        p("SPI2", Model::SpiV1 { index: 2 }, 0x4000_3800, 0x400, &[36]),
        p("USART2", Model::UsartV1 { index: 2 }, 0x4000_4400, 0x400, &[38]),
        p("I2C1", Model::I2cV1 { index: 1, fltr: true }, 0x4000_5400, 0x400, &[31, 32]),
        p("I2C3", Model::I2cV1 { index: 3, fltr: true }, 0x4000_5C00, 0x400, &[72, 73]),
        p("PWR", Model::F4Pwr, 0x4000_7000, 0x400, &[]),
        // APB2
        p("TIM8", Model::Tim { index: 8, bits: 16, channels: 4, advanced: true }, 0x4001_0400, 0x400, &[44, 46]),
        p("USART1", Model::UsartV1 { index: 1 }, 0x4001_1000, 0x400, &[37]),
        p("USART6", Model::UsartV1 { index: 6 }, 0x4001_1400, 0x400, &[71]),
        p("SYSCFG", Model::F4Syscfg, 0x4001_3800, 0x400, &[]),
        p("EXTI", Model::Exti { lines: 23 }, 0x4001_3C00, 0x400, &[6, 7, 8, 9, 10, 23, 40]),
        // AHB1
        p("GPIOA", Model::GpioV2 { port: 0 }, 0x4002_0000, 0x400, &[]),
        p("GPIOB", Model::GpioV2 { port: 1 }, 0x4002_0400, 0x400, &[]),
        p("GPIOC", Model::GpioV2 { port: 2 }, 0x4002_0800, 0x400, &[]),
        p("GPIOD", Model::GpioV2 { port: 3 }, 0x4002_0C00, 0x400, &[]),
        p("GPIOH", Model::GpioV2 { port: 7 }, 0x4002_1C00, 0x400, &[]),
        p("RCC", Model::F4Rcc, 0x4002_3800, 0x400, &[5]),
        p("FLASH", Model::F4Flash, 0x4002_3C00, 0x400, &[4]),
        // Cortex-M debug
        p("DBGMCU", Model::F4Dbgmcu, 0xE004_2000, 0x400, &[]),
    ],
};

impl ChipDesc {
    pub fn find(&self, name: &str) -> Option<&PeriphDesc> {
        self.periphs.iter().find(|p| p.name == name)
    }
}
