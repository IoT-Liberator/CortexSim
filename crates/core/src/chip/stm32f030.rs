//! STM32F030C8 (RM0360, DS9773): Cortex-M0, 64 KiB flash, 8 KiB SRAM.
//!
//! New code of this repository.

use super::*;
use crate::f0::{rcc, Kind, BKIN, CHN};

const AHB: u8 = rcc::AHB as u8;
const APB1: u8 = rcc::APB1 as u8;
const APB2: u8 = rcc::APB2 as u8;

/// Clock enable bits (RM0360 7.4.6-7.4.8); the reset registers use the same
/// positions, AHB for the GPIO ports only.
static GATES: &[Gate] = &[
    g("DMA1", AHB, 0), g("FLASH", AHB, 4), g("CRC", AHB, 6),
    g("GPIOA", AHB, 17), g("GPIOB", AHB, 18), g("GPIOC", AHB, 19), g("GPIOD", AHB, 20), g("GPIOF", AHB, 22),
    g("SYSCFG", APB2, 0), g("ADC", APB2, 9), g("TIM1", APB2, 11), g("SPI1", APB2, 12), g("USART1", APB2, 14),
    g("TIM15", APB2, 16), g("TIM16", APB2, 17), g("TIM17", APB2, 18), g("DBGMCU", APB2, 22),
    g("TIM3", APB1, 1), g("TIM6", APB1, 4), g("TIM14", APB1, 8), g("WWDG", APB1, 11), g("SPI2", APB1, 14),
    g("USART2", APB1, 17), g("I2C1", APB1, 21), g("I2C2", APB1, 22), g("PWR", APB1, 28),
];

/// Timer pins of the LQFP48 package (DS9773 alternate function tables, as
/// listed by stm32-metapac: INFERRED).
static TIMER_PINS: &[TimPin] = &[
    tp(0, 8, 2, 1, 0), tp(0, 9, 2, 1, 1), tp(0, 10, 2, 1, 2), tp(0, 11, 2, 1, 3),
    tp(0, 7, 2, 1, CHN), tp(1, 0, 2, 1, CHN + 1), tp(1, 1, 2, 1, CHN + 2),
    tp(1, 13, 2, 1, CHN), tp(1, 14, 2, 1, CHN + 1), tp(1, 15, 2, 1, CHN + 2),
    tp(0, 6, 2, 1, BKIN), tp(1, 12, 2, 1, BKIN),
    tp(0, 6, 1, 3, 0), tp(0, 7, 1, 3, 1), tp(1, 0, 1, 3, 2), tp(1, 1, 1, 3, 3), tp(1, 4, 1, 3, 0), tp(1, 5, 1, 3, 1),
    tp(0, 4, 4, 14, 0), tp(0, 7, 4, 14, 0), tp(1, 1, 0, 14, 0),
    tp(0, 2, 0, 15, 0), tp(0, 3, 0, 15, 1), tp(1, 14, 1, 15, 0), tp(1, 15, 1, 15, 1), tp(1, 15, 3, 15, CHN),
    tp(0, 6, 5, 16, 0), tp(1, 8, 2, 16, 0), tp(1, 6, 2, 16, CHN),
    tp(0, 7, 5, 17, 0), tp(1, 9, 2, 17, 0), tp(1, 7, 2, 17, CHN),
];

const fn f(name: &'static str, k: Kind, base: u32, size: u32, irqs: &'static [u16]) -> PeriphDesc {
    p(name, Model::F0(k), base, size, irqs)
}

pub static STM32F030C8: ChipDesc = ChipDesc {
    name: "STM32F030C8",
    core: CoreKind::M0,
    family: Family::Stm32F0,
    flash_base: 0x0800_0000,
    flash_size: 64 * 1024,
    ram_base: 0x2000_0000,
    ram_size: 8 * 1024,
    // Of the system memory only the flash size word is mapped: the boot
    // loader's content is unknown and reading it is reported. RM0360 has
    // no unique ID register for this part.
    sysmem_base: 0x1FFF_F7CC,
    sysmem_size: 4,
    id_words: &[IdWord { addr: 0x1FFF_F7CC, value: 0xFFFF_0040 }],
    irq_count: 32,
    prio_bits: 2,
    // DEV_ID 0x440, REV_ID 0x1001 (RM0360 26.4.4).
    idcode: 0x1001_0440,
    cpuid: 0x410C_C200,
    ccr_reset: 0x208,
    reset_clocks: rcc::RESET_CLOCKS.rates(),
    gates: GATES,
    exti_vectors: &[(0, 1, 5), (2, 3, 6), (4, 15, 7), (17, 17, 2), (19, 19, 2)],
    periphs: &[
        f("TIM3", Kind::Tim { index: 3 }, 0x4000_0400, 0x400, &[16]),
        f("TIM6", Kind::Tim { index: 6 }, 0x4000_1000, 0x400, &[17]),
        f("TIM14", Kind::Tim { index: 14 }, 0x4000_2000, 0x400, &[19]),
        f("RTC", Kind::Rtc, 0x4000_2800, 0x400, &[2]),
        f("WWDG", Kind::Wwdg, 0x4000_2C00, 0x400, &[0]),
        f("IWDG", Kind::Iwdg, 0x4000_3000, 0x400, &[]),
        f("SPI2", Kind::Spi { index: 2 }, 0x4000_3800, 0x400, &[26]),
        f("USART2", Kind::Usart { index: 2 }, 0x4000_4400, 0x400, &[28]),
        f("I2C1", Kind::I2c { index: 1 }, 0x4000_5400, 0x400, &[23]),
        f("I2C2", Kind::I2c { index: 2 }, 0x4000_5800, 0x400, &[24]),
        f("PWR", Kind::Pwr, 0x4000_7000, 0x400, &[]),
        f("SYSCFG", Kind::Syscfg, 0x4001_0000, 0x400, &[]),
        f("EXTI", Kind::Exti, 0x4001_0400, 0x400, &[]),
        f("ADC", Kind::Adc, 0x4001_2400, 0x400, &[12]),
        f("TIM1", Kind::Tim { index: 1 }, 0x4001_2C00, 0x400, &[13, 14]),
        f("SPI1", Kind::Spi { index: 1 }, 0x4001_3000, 0x400, &[25]),
        f("USART1", Kind::Usart { index: 1 }, 0x4001_3800, 0x400, &[27]),
        f("TIM15", Kind::Tim { index: 15 }, 0x4001_4000, 0x400, &[20]),
        f("TIM16", Kind::Tim { index: 16 }, 0x4001_4400, 0x400, &[21]),
        f("TIM17", Kind::Tim { index: 17 }, 0x4001_4800, 0x400, &[22]),
        f("DBGMCU", Kind::Dbgmcu, 0x4001_5800, 0x400, &[]),
        f("DMA1", Kind::Dma, 0x4002_0000, 0x400, &[9, 10, 10, 11, 11]),
        f("RCC", Kind::Rcc, 0x4002_1000, 0x400, &[4]),
        f("FLASH", Kind::Flash, 0x4002_2000, 0x400, &[3]),
        f("CRC", Kind::Crc, 0x4002_3000, 0x400, &[]),
        f("GPIOA", Kind::Gpio { port: 0 }, 0x4800_0000, 0x400, &[]),
        f("GPIOB", Kind::Gpio { port: 1 }, 0x4800_0400, 0x400, &[]),
        f("GPIOC", Kind::Gpio { port: 2 }, 0x4800_0800, 0x400, &[]),
        f("GPIOD", Kind::Gpio { port: 3 }, 0x4800_0C00, 0x400, &[]),
        f("GPIOF", Kind::Gpio { port: 5 }, 0x4800_1400, 0x400, &[]),
    ],
    timer_pins: TIMER_PINS,
};
