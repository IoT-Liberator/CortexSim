//! STM32F412 (RM0402, DS11139).
//!
//! New code of this repository.

use super::*;
use crate::f4::Block as F4;
use crate::st::Block as St;

const AHB1: u8 = crate::f4::rcc::AHB1 as u8;
const AHB2: u8 = crate::f4::rcc::AHB2 as u8;
const APB1: u8 = crate::f4::rcc::APB1 as u8;
const APB2: u8 = crate::f4::rcc::APB2 as u8;

/// Reset and enable bits (RM0402 6.3.5-6.3.14).
static GATES: &[Gate] = &[
    g("GPIOA", AHB1, 0), g("GPIOB", AHB1, 1), g("GPIOC", AHB1, 2), g("GPIOD", AHB1, 3),
    g("GPIOE", AHB1, 4), g("GPIOF", AHB1, 5), g("GPIOG", AHB1, 6), g("GPIOH", AHB1, 7),
    g("CRC", AHB1, 12), g("DMA1", AHB1, 21), g("DMA2", AHB1, 22), g("TIM2", APB1, 0),
    g("TIM3", APB1, 1), g("TIM4", APB1, 2), g("TIM5", APB1, 3), g("TIM6", APB1, 4),
    g("TIM7", APB1, 5), g("TIM12", APB1, 6), g("TIM13", APB1, 7), g("TIM14", APB1, 8),
    g("WWDG", APB1, 11), g("SPI2", APB1, 14), g("SPI3", APB1, 15), g("USART2", APB1, 17),
    g("USART3", APB1, 18), g("I2C1", APB1, 21), g("I2C2", APB1, 22), g("I2C3", APB1, 23),
    g("PWR", APB1, 28), g("TIM1", APB2, 0), g("TIM8", APB2, 1), g("USART1", APB2, 4),
    g("USART6", APB2, 5), g("ADC1", APB2, 8), g("SPI1", APB2, 12), g("SYSCFG", APB2, 14),
    g("TIM9", APB2, 16), g("TIM10", APB2, 17), g("TIM11", APB2, 18),
    g("SPI4", APB2, 13), g("SPI5", APB2, 20), g("RNG", AHB2, 6), g("RTC", APB1, 10),
];

/// STM32F412 LQFP64 timer pins (DS11139 alternate function table): CH1-CH4
/// as signals 0-3, CH1N-CH3N as 4-6, ETR as 8, BKIN as 9.
pub static F412_TIMER_PINS: &[TimPin] = &[
    tp(0, 8, 1, 1, 0), tp(0, 9, 1, 1, 1), tp(0, 10, 1, 1, 2), tp(0, 11, 1, 1, 3),
    tp(0, 0, 1, 2, 0), tp(0, 1, 1, 2, 1), tp(0, 2, 1, 2, 2), tp(0, 3, 1, 2, 3),
    tp(0, 5, 1, 2, 0), tp(0, 15, 1, 2, 0), tp(1, 3, 1, 2, 1), tp(1, 10, 1, 2, 2),
    tp(0, 6, 2, 3, 0), tp(0, 7, 2, 3, 1), tp(1, 0, 2, 3, 2), tp(1, 1, 2, 3, 3),
    tp(1, 4, 2, 3, 0), tp(1, 5, 2, 3, 1), tp(2, 6, 2, 3, 0), tp(2, 7, 2, 3, 1),
    tp(2, 8, 2, 3, 2), tp(2, 9, 2, 3, 3),
    tp(1, 6, 2, 4, 0), tp(1, 7, 2, 4, 1), tp(1, 8, 2, 4, 2), tp(1, 9, 2, 4, 3),
    tp(0, 0, 2, 5, 0), tp(0, 1, 2, 5, 1), tp(0, 2, 2, 5, 2), tp(0, 3, 2, 5, 3),
    tp(2, 6, 3, 8, 0), tp(2, 7, 3, 8, 1), tp(2, 8, 3, 8, 2), tp(2, 9, 3, 8, 3),
    tp(0, 2, 3, 9, 0), tp(0, 3, 3, 9, 1), tp(1, 8, 3, 10, 0), tp(1, 9, 3, 11, 0),
    tp(0, 7, 1, 1, 4), tp(1, 13, 1, 1, 4), tp(1, 0, 1, 1, 5), tp(1, 14, 1, 1, 5),
    tp(1, 1, 1, 1, 6), tp(1, 15, 1, 1, 6), tp(0, 12, 1, 1, 8), tp(0, 6, 1, 1, 9), tp(1, 12, 1, 1, 9),
    tp(0, 5, 3, 8, 4), tp(0, 7, 3, 8, 4), tp(1, 0, 3, 8, 5), tp(1, 14, 3, 8, 5), tp(1, 1, 3, 8, 6),
    tp(1, 15, 3, 8, 6), tp(0, 0, 3, 8, 8), tp(0, 6, 3, 8, 9), tp(3, 2, 2, 3, 8),
    tp(1, 14, 9, 12, 0), tp(1, 15, 9, 12, 1), tp(0, 6, 9, 13, 0), tp(0, 7, 9, 14, 0),
];

/// STM32F412RE: Cortex-M4F, 512 KiB flash, 256 KiB SRAM (RM0402, DS11139).
/// Left unmapped and reported: bxCAN1/2, SDIO, OTG FS, QUADSPI, FSMC,
/// DFSDM1 and I2CFMP1; the I2S mode of the SPIs is reported by the model.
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
        // VREFINT_CAL (high halfword) and TS_CAL1/TS_CAL2 (DS11139): what
        // the ADC model reads at 3.3 V for VREFINT and the sensor at 30
        // and 110 deg C (0.7725 V, 0.9725 V).
        IdWord { addr: 0x1FFF_7A28, value: 0x05DD_0000 },
        IdWord { addr: 0x1FFF_7A2C, value: 0x04B7_03BE },
    ],
    irq_count: 97,
    prio_bits: 4,
    // DEV_ID 0x441 (STM32F412), REV_ID 0x1000 (RM0402 §30.6.1).
    idcode: 0x1000_6441,
    // Cortex-M4 r0p1.
    cpuid: 0x410F_C241,
    ccr_reset: 0x0000_0200,
    reset_clocks: Rates::all(16_000_000),
    gates: GATES,
    // Lines 16 PVD, 17 RTC alarm, 18 OTG FS wake-up, 21 tamper and time
    // stamp, 22 RTC wake-up.
    exti_vectors: &[
        (0, 0, 6), (1, 1, 7), (2, 2, 8), (3, 3, 9), (4, 4, 10), (5, 9, 23), (10, 15, 40),
        (16, 16, 1), (17, 17, 41), (18, 18, 42), (21, 21, 2), (22, 22, 3),
    ],
    periphs: &[
        // APB1
        p("TIM2", Model::St(St::Tim { index: 2, bits: 32, channels: 4, advanced: false }), 0x4000_0000, 0x400, &[28]),
        p("TIM3", Model::St(St::Tim { index: 3, bits: 16, channels: 4, advanced: false }), 0x4000_0400, 0x400, &[29]),
        p("TIM4", Model::St(St::Tim { index: 4, bits: 16, channels: 4, advanced: false }), 0x4000_0800, 0x400, &[30]),
        p("TIM5", Model::St(St::Tim { index: 5, bits: 32, channels: 4, advanced: false }), 0x4000_0C00, 0x400, &[50]),
        p("TIM6", Model::St(St::Tim { index: 6, bits: 16, channels: 0, advanced: false }), 0x4000_1000, 0x400, &[54]),
        p("TIM7", Model::St(St::Tim { index: 7, bits: 16, channels: 0, advanced: false }), 0x4000_1400, 0x400, &[55]),
        p("TIM12", Model::St(St::Tim { index: 12, bits: 16, channels: 2, advanced: false }), 0x4000_1800, 0x400, &[43]),
        p("TIM13", Model::St(St::Tim { index: 13, bits: 16, channels: 1, advanced: false }), 0x4000_1C00, 0x400, &[44]),
        p("TIM14", Model::St(St::Tim { index: 14, bits: 16, channels: 1, advanced: false }), 0x4000_2000, 0x400, &[45]),
        p("RTC", Model::St(St::Rtc), 0x4000_2800, 0x400, &[3, 41]),
        p("WWDG", Model::F4(F4::Wwdg), 0x4000_2C00, 0x400, &[0]),
        p("IWDG", Model::F4(F4::Iwdg), 0x4000_3000, 0x400, &[]),
        p("SPI2", Model::F4(F4::Spi { index: 2 }), 0x4000_3800, 0x400, &[36]),
        p("SPI3", Model::F4(F4::Spi { index: 3 }), 0x4000_3C00, 0x400, &[51]),
        p("USART2", Model::St(St::Usart { index: 2 }), 0x4000_4400, 0x400, &[38]),
        // On LQFP64 only PB10/PC10 (TX) and PC5/PC11 (RX) are bonded.
        p("USART3", Model::St(St::Usart { index: 3 }), 0x4000_4800, 0x400, &[39]),
        p("I2C1", Model::F4(F4::I2c { index: 1, fltr: true }), 0x4000_5400, 0x400, &[31, 32]),
        p("I2C2", Model::F4(F4::I2c { index: 2, fltr: true }), 0x4000_5800, 0x400, &[33, 34]),
        p("I2C3", Model::F4(F4::I2c { index: 3, fltr: true }), 0x4000_5C00, 0x400, &[72, 73]),
        p("PWR", Model::F4(F4::Pwr), 0x4000_7000, 0x400, &[]),
        // APB2 (advanced timers: update, compare, break, trigger/commutation)
        p("TIM1", Model::St(St::Tim { index: 1, bits: 16, channels: 4, advanced: true }), 0x4001_0000, 0x400, &[25, 27, 24, 26]),
        p("TIM8", Model::St(St::Tim { index: 8, bits: 16, channels: 4, advanced: true }), 0x4001_0400, 0x400, &[44, 46, 43, 45]),
        p("USART1", Model::St(St::Usart { index: 1 }), 0x4001_1000, 0x400, &[37]),
        p("USART6", Model::St(St::Usart { index: 6 }), 0x4001_1400, 0x400, &[71]),
        p("ADC1", Model::F4(F4::Adc), 0x4001_2000, 0x400, &[18]),
        p("SPI1", Model::F4(F4::Spi { index: 1 }), 0x4001_3000, 0x400, &[35]),
        p("SPI4", Model::F4(F4::Spi { index: 4 }), 0x4001_3400, 0x400, &[84]),
        p("SYSCFG", Model::F4(F4::Syscfg), 0x4001_3800, 0x400, &[]),
        p("EXTI", Model::St(St::Exti { lines: 23 }), 0x4001_3C00, 0x400, &[]),
        p("TIM9", Model::St(St::Tim { index: 9, bits: 16, channels: 2, advanced: false }), 0x4001_4000, 0x400, &[24]),
        p("TIM10", Model::St(St::Tim { index: 10, bits: 16, channels: 1, advanced: false }), 0x4001_4400, 0x400, &[25]),
        p("TIM11", Model::St(St::Tim { index: 11, bits: 16, channels: 1, advanced: false }), 0x4001_4800, 0x400, &[26]),
        p("SPI5", Model::F4(F4::Spi { index: 5 }), 0x4001_5000, 0x400, &[85]),
        // AHB1
        p("GPIOA", Model::St(St::Gpio { port: 0 }), 0x4002_0000, 0x400, &[]),
        p("GPIOB", Model::St(St::Gpio { port: 1 }), 0x4002_0400, 0x400, &[]),
        p("GPIOC", Model::St(St::Gpio { port: 2 }), 0x4002_0800, 0x400, &[]),
        p("GPIOD", Model::St(St::Gpio { port: 3 }), 0x4002_0C00, 0x400, &[]),
        p("GPIOH", Model::St(St::Gpio { port: 7 }), 0x4002_1C00, 0x400, &[]),
        p("CRC", Model::F4(F4::Crc), 0x4002_3000, 0x400, &[]),
        p("RCC", Model::F4(F4::Rcc), 0x4002_3800, 0x400, &[5]),
        p("FLASH", Model::F4(F4::Flash), 0x4002_3C00, 0x400, &[4]),
        p("DMA1", Model::F4(F4::Dma { index: 1 }), 0x4002_6000, 0x400, &[11, 12, 13, 14, 15, 16, 17, 47]),
        p("DMA2", Model::F4(F4::Dma { index: 2 }), 0x4002_6400, 0x400, &[56, 57, 58, 59, 60, 68, 69, 70]),
        // AHB2
        p("RNG", Model::F4(F4::Rng), 0x5006_0800, 0x400, &[80]),
        // Cortex-M debug
        p("DBGMCU", Model::St(St::Dbgmcu), 0xE004_2000, 0x400, &[]),
    ],
    timer_pins: F412_TIMER_PINS,
};
