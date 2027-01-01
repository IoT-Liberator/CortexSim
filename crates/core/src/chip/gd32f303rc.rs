//! GigaDevice GD32F303RC and GD32F303RE (GD32F303xx datasheet Rev 1.5,
//! GD32F30x User Manual): Cortex-M4F, high-density line, LQFP64. The RC has
//! 256 KiB flash and 48 KiB SRAM, the RE 512 KiB and 64 KiB; nothing else
//! differs in what is modelled.
//!
//! New code of this repository.

use crate::st::Clocks;
use super::*;
use crate::st::Block as St;
use crate::gd32f30x::{rcu, Block};

const AHB: u8 = rcu::AHB as u8;
const APB1: u8 = rcu::APB1 as u8;
const APB2: u8 = rcu::APB2 as u8;

/// Reset and enable bits (UM 5.3.4-5.3.8). The timers carry the numbers of
/// the shared timer model: TIMER0 is 1, TIMER7 is 8. The RTC registers are
/// reached through the backup interface (UM 15.3.1).
static GATES: &[Gate] = &[
    g("DMA0", AHB, 0), g("DMA1", AHB, 1), g("CRC", AHB, 6),
    g("TIMER1", APB1, 0), g("TIMER2", APB1, 1), g("TIMER3", APB1, 2), g("TIMER4", APB1, 3),
    g("TIMER5", APB1, 4), g("TIMER6", APB1, 5), g("WWDGT", APB1, 11), g("SPI1", APB1, 14),
    g("SPI2", APB1, 15), g("USART1", APB1, 17), g("USART2", APB1, 18), g("UART3", APB1, 19),
    g("UART4", APB1, 20), g("I2C0", APB1, 21), g("I2C1", APB1, 22), g("BKP", APB1, 27),
    g("RTC", APB1, 27), g("PMU", APB1, 28),
    g("AFIO", APB2, 0), g("GPIOA", APB2, 2), g("GPIOB", APB2, 3), g("GPIOC", APB2, 4),
    g("GPIOD", APB2, 5), g("GPIOE", APB2, 6), g("GPIOF", APB2, 7), g("GPIOG", APB2, 8),
    g("ADC0", APB2, 9), g("ADC1", APB2, 10), g("TIMER0", APB2, 11), g("SPI0", APB2, 12),
    g("TIMER7", APB2, 13), g("USART0", APB2, 14),
];

/// LQFP64 timer channel pins (datasheet pin definitions, UM 8.4.3). The
/// `af` field is a mask of the AFIO remap values under which the channel is
/// on the pin (see `gd32f30x::gpio`).
static TIMER_PINS: &[TimPin] = &[
    // TIMER0: remap 00 and 01.
    tp(0, 8, 0x3, 1, 0), tp(0, 9, 0x3, 1, 1), tp(0, 10, 0x3, 1, 2), tp(0, 11, 0x3, 1, 3),
    // TIMER1.
    tp(0, 0, 0x5, 2, 0), tp(0, 1, 0x5, 2, 1), tp(0, 2, 0x3, 2, 2), tp(0, 3, 0x3, 2, 3),
    tp(0, 15, 0xA, 2, 0), tp(1, 3, 0xA, 2, 1), tp(1, 10, 0xC, 2, 2), tp(1, 11, 0xC, 2, 3),
    // TIMER2.
    tp(0, 6, 0x1, 3, 0), tp(0, 7, 0x1, 3, 1), tp(1, 0, 0x5, 3, 2), tp(1, 1, 0x5, 3, 3),
    tp(1, 4, 0x4, 3, 0), tp(1, 5, 0x4, 3, 1),
    tp(2, 6, 0x8, 3, 0), tp(2, 7, 0x8, 3, 1), tp(2, 8, 0x8, 3, 2), tp(2, 9, 0x8, 3, 3),
    // TIMER3 (its remap goes to PD12-15, not bonded).
    tp(1, 6, 0x1, 4, 0), tp(1, 7, 0x1, 4, 1), tp(1, 8, 0x1, 4, 2), tp(1, 9, 0x1, 4, 3),
    // TIMER4, TIMER7: no output remap.
    tp(0, 0, 0xF, 5, 0), tp(0, 1, 0xF, 5, 1), tp(0, 2, 0xF, 5, 2), tp(0, 3, 0xF, 5, 3),
    tp(2, 6, 0xF, 8, 0), tp(2, 7, 0xF, 8, 1), tp(2, 8, 0xF, 8, 2), tp(2, 9, 0xF, 8, 3),
];

const fn timer(index: u8) -> Model {
    let advanced = index == 1 || index == 8;
    let channels = if index == 6 || index == 7 { 0 } else { 4 };
    Model::St(St::Tim { index, bits: 16, channels, advanced })
}
const fn gd(b: Block) -> Model {
    Model::Gd32F30x(b)
}

/// Memory density (UM 1.5.1: SRAM KiB << 16 | flash KiB), then what all
/// parts share: a synthetic 96-bit unique ID (UM 1.5.2) and the option
/// bytes, unprotected (UM table 2-4).
const fn ids(density: u32) -> [IdWord; 8] {
    [
        IdWord { addr: 0x1FFF_F7E0, value: density },
        IdWord { addr: 0x1FFF_F7E8, value: 0x0047_0021 },
        IdWord { addr: 0x1FFF_F7EC, value: 0x3530_5107 },
        IdWord { addr: 0x1FFF_F7F0, value: 0x2036_3148 },
        IdWord { addr: 0x1FFF_F800, value: 0x00FF_5AA5 },
        IdWord { addr: 0x1FFF_F804, value: 0x00FF_00FF },
        IdWord { addr: 0x1FFF_F808, value: 0x00FF_00FF },
        IdWord { addr: 0x1FFF_F80C, value: 0x00FF_00FF },
    ]
}
static RC_IDS: [IdWord; 8] = ids(0x0030_0100);
static RE_IDS: [IdWord; 8] = ids(0x0040_0200);

static PERIPHS: &[PeriphDesc] = &[
    // APB1
    p("TIMER1", timer(2), 0x4000_0000, 0x400, &[28]),
    p("TIMER2", timer(3), 0x4000_0400, 0x400, &[29]),
    p("TIMER3", timer(4), 0x4000_0800, 0x400, &[30]),
    p("TIMER4", timer(5), 0x4000_0C00, 0x400, &[50]),
    p("TIMER5", timer(6), 0x4000_1000, 0x400, &[54]),
    p("TIMER6", timer(7), 0x4000_1400, 0x400, &[55]),
    p("RTC", gd(Block::Rtc), 0x4000_2800, 0x400, &[3]),
    p("WWDGT", gd(Block::Wwdgt), 0x4000_2C00, 0x400, &[0]),
    p("FWDGT", gd(Block::Fwdgt), 0x4000_3000, 0x400, &[]),
    p("SPI1", gd(Block::Spi { index: 2 }), 0x4000_3800, 0x400, &[36]),
    p("SPI2", gd(Block::Spi { index: 3 }), 0x4000_3C00, 0x400, &[51]),
    p("USART1", Model::St(St::Usart { index: 2 }), 0x4000_4400, 0x400, &[38]),
    p("USART2", Model::St(St::Usart { index: 3 }), 0x4000_4800, 0x400, &[39]),
    p("UART3", Model::St(St::Usart { index: 4 }), 0x4000_4C00, 0x400, &[52]),
    p("UART4", Model::St(St::Usart { index: 5 }), 0x4000_5000, 0x400, &[53]),
    p("I2C0", gd(Block::I2c { index: 1 }), 0x4000_5400, 0x400, &[31, 32]),
    p("I2C1", gd(Block::I2c { index: 2 }), 0x4000_5800, 0x400, &[33, 34]),
    p("BKP", gd(Block::Bkp), 0x4000_6C00, 0x400, &[]),
    p("PMU", gd(Block::Pmu), 0x4000_7000, 0x400, &[]),
    // APB2
    p("AFIO", gd(Block::Afio), 0x4001_0000, 0x400, &[]),
    p("EXTI", Model::St(St::Exti { lines: 19 }), 0x4001_0400, 0x400, &[]),
    p("GPIOA", gd(Block::Gpio { port: 0 }), 0x4001_0800, 0x400, &[]),
    p("GPIOB", gd(Block::Gpio { port: 1 }), 0x4001_0C00, 0x400, &[]),
    p("GPIOC", gd(Block::Gpio { port: 2 }), 0x4001_1000, 0x400, &[]),
    p("GPIOD", gd(Block::Gpio { port: 3 }), 0x4001_1400, 0x400, &[]),
    p("GPIOE", gd(Block::Gpio { port: 4 }), 0x4001_1800, 0x400, &[]),
    p("GPIOF", gd(Block::Gpio { port: 5 }), 0x4001_1C00, 0x400, &[]),
    p("GPIOG", gd(Block::Gpio { port: 6 }), 0x4001_2000, 0x400, &[]),
    p("ADC0", gd(Block::Adc { index: 0 }), 0x4001_2400, 0x400, &[18]),
    p("ADC1", gd(Block::Adc { index: 1 }), 0x4001_2800, 0x400, &[18]),
    p("TIMER0", timer(1), 0x4001_2C00, 0x400, &[25, 27]),
    p("SPI0", gd(Block::Spi { index: 1 }), 0x4001_3000, 0x400, &[35]),
    p("TIMER7", timer(8), 0x4001_3400, 0x400, &[44, 46]),
    p("USART0", Model::St(St::Usart { index: 1 }), 0x4001_3800, 0x400, &[37]),
    // AHB
    p("DMA0", gd(Block::Dma { index: 0 }), 0x4002_0000, 0x400, &[11, 12, 13, 14, 15, 16, 17]),
    p("DMA1", gd(Block::Dma { index: 1 }), 0x4002_0400, 0x400, &[56, 57, 58, 59, 59]),
    p("RCU", gd(Block::Rcu), 0x4002_1000, 0x400, &[5]),
    p("FMC", gd(Block::Fmc), 0x4002_2000, 0x400, &[4]),
    p("CRC", gd(Block::Crc), 0x4002_3000, 0x400, &[]),
    // Cortex-M debug
    p("DBG", gd(Block::Dbg), 0xE004_2000, 0x400, &[]),
];

/// A high-density part of `flash_kib` flash and `ram_kib` SRAM.
const fn hd(name: &'static str, flash_kib: u32, ram_kib: u32, id_words: &'static [IdWord]) -> ChipDesc {
    ChipDesc {
        name,
        core: CoreKind::M4F,
        family: Family::Gd32F30x,
        flash_base: 0x0800_0000,
        flash_size: flash_kib * 1024,
        ram_base: 0x2000_0000,
        ram_size: ram_kib * 1024,
        // Memory density, unique ID and option bytes. The boot loader at
        // 0x1FFFF000 is not present: reads there are unmapped.
        sysmem_base: 0x1FFF_F7E0,
        sysmem_size: 0x30,
        id_words,
        irq_count: 60,
        prio_bits: 4,
        // DBG_ID: the manual gives no value. 0x414 is the high-density code of
        // the F10x parts [INFERRED]; the revision half is synthetic.
        idcode: 0x0000_0414,
        // Cortex-M4 r0p1.
        cpuid: 0x410F_C241,
        ccr_reset: 0x0000_0200,
        reset_clocks: Clocks {
            sysclk: rcu::IRC8M_HZ,
            hclk: rcu::IRC8M_HZ,
            pclk1: rcu::IRC8M_HZ,
            pclk2: rcu::IRC8M_HZ,
            tim1: rcu::IRC8M_HZ,
            tim2: rcu::IRC8M_HZ,
        }
        .rates(),
        gates: GATES,
        // Lines 16 LVD, 17 RTC alarm, 18 USB wake-up.
        exti_vectors: &[
            (0, 0, 6), (1, 1, 7), (2, 2, 8), (3, 3, 9), (4, 4, 10), (5, 9, 23), (10, 15, 40),
            (16, 16, 1), (17, 17, 41), (18, 18, 42),
        ],
        periphs: PERIPHS,
        timer_pins: TIMER_PINS,
    }
}

pub static GD32F303RC: ChipDesc = hd("GD32F303RC", 256, 48, &RC_IDS);
/// The part assumed on the Smartmi board. Its marking and SRAM size are not
/// known; the firmware builds for an STM32F103RE, which has these sizes.
pub static GD32F303RE: ChipDesc = hd("GD32F303RE", 512, 64, &RE_IDS);
