//! Where the probe leaves its measurements: words from REPORT on. Shared
//! with the test that reads them.

pub const REPORT: u32 = 0x2000_1800;
pub const WORDS: u32 = 64;

/// Set at the start, kept over the watchdog reset.
pub const MAGIC: u32 = 0;
/// 1 while running, 2 after the watchdog reset, 3 when none came.
pub const DONE: u32 = 1;
/// The last step that began.
pub const STEP: u32 = 2;
/// Number of waits that ran out of time.
pub const TIMEOUTS: u32 = 3;

pub const CPUID: u32 = 4;
pub const IDCODE: u32 = 5;
pub const FLASH_KB: u32 = 6;
pub const CFGR_RESET: u32 = 7;
pub const CFGR_PLL: u32 = 8;
pub const CSR_BOOT: u32 = 9;
pub const CSR_AFTER: u32 = 10;

pub const HARDFAULTS: u32 = 11;
pub const SVCS: u32 = 12;
pub const PENDSVS: u32 = 13;
pub const PENDSV_LATE: u32 = 14;
pub const REMAP_VECTOR: u32 = 15;

pub const GPIO_SET: u32 = 16;
pub const GPIO_CLEARED: u32 = 17;
pub const GPIO_LOCKED: u32 = 18;
pub const MODER_AFTER_LOCK: u32 = 19;

/// Microseconds (TIM14) that 5 SysTick periods of 1 ms took.
pub const SYSTICK_US: u32 = 20;
/// Timer 6 updates in 2 ms at 5 kHz.
pub const TIM6_UPDATES: u32 = 21;
/// Input capture of TIM3 channel 2 on the PWM of channel 1.
pub const TIM3_CNT_CC: u32 = 22;
pub const TIM1_BDTR: u32 = 23;

pub const UART_TX_US: u32 = 24;
pub const UART_ISR_IDLE: u32 = 25;
pub const UART_RX_IRQ: u32 = 26;
pub const UART_RX_DMA: u32 = 27;
pub const UART_DMA_LEFT: u32 = 28;

pub const I2C_READ: u32 = 29;
pub const I2C_ISR: u32 = 30;
pub const I2C_NACK: u32 = 31;

pub const SPI_PACKED: u32 = 32;
pub const SPI_WORD: u32 = 33;
pub const SPI_DMA: u32 = 34;
pub const SPI_SR_END: u32 = 35;

pub const ADC_CAL_US: u32 = 36;
pub const ADC_SCAN: u32 = 37;
pub const ADC_ISR: u32 = 38;

pub const CRC: u32 = 39;

pub const FLASH_LOCKED_CR: u32 = 40;
pub const FLASH_ERASE_US: u32 = 41;
pub const FLASH_ERASED: u32 = 42;
pub const FLASH_WORD: u32 = 43;
pub const FLASH_SR_OK: u32 = 44;
pub const FLASH_SR_BAD: u32 = 45;

pub const DMA_COPY: u32 = 46;
pub const DMA_ISR: u32 = 47;
