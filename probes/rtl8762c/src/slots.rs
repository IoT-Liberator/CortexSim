//! Where the probe leaves its measurements, and what it agrees on with the
//! test that reads them.

pub const REPORT: u32 = 0x0021_B000;

/// Where the image lies in flash (link.x).
pub const IMAGE: u32 = 0x0081_0000;
/// A place in the ROM the test serves. Chosen freely: not an address of
/// anything in the real ROM.
pub const ROM_FN: u32 = 0x0001_2344;
/// GDMA handshake numbers of SPI0. Chosen freely: the real ones are not
/// known.
pub const HS_TX: u32 = 3;
pub const HS_RX: u32 = 9;
/// The test connects this output to the two inputs.
pub const PIN_OUT: u32 = 8;
pub const PIN_OWN_LINE: u32 = 4;
pub const PIN_GROUP: u32 = 14;

/// 1 while running, 2 at the end.
pub const DONE: u32 = 0;
/// The last step that began.
pub const STEP: u32 = 1;
/// Number of waits that ran out of time.
pub const TIMEOUTS: u32 = 2;

pub const CPUID: u32 = 3;
pub const VTOR: u32 = 4;
pub const FPU: u32 = 5;
pub const IPR: u32 = 6;
pub const UNCACHED: u32 = 7;
pub const ROM_RESULT: u32 = 8;
pub const SYSTICK_TICKS: u32 = 9;

pub const PIN_EDGES_4: u32 = 10;
pub const PIN_EDGES_14: u32 = 11;
pub const PIN_RAW_END: u32 = 12;

pub const TIM2_TICKS: u32 = 13;
pub const TIM4_IRQS: u32 = 14;
pub const TIM5_IRQS: u32 = 15;

pub const I2C_READ: u32 = 16;
pub const I2C_RAW: u32 = 17;
pub const I2C_TICKS: u32 = 18;
pub const I2C_ABORT: u32 = 19;

pub const SPI_ID: u32 = 20;
pub const SPI_TICKS: u32 = 21;
pub const SPI_SR_END: u32 = 22;

pub const DMA_COPY: u32 = 23;
pub const DMA_IRQS: u32 = 24;
pub const DMA_SPI: u32 = 25;
pub const DMA_RAW: u32 = 26;
