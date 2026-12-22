//! Probe firmware for the STM32F030C8: drives each peripheral the way a
//! driver would, straight from the register descriptions of RM0360, and
//! leaves what it measured in SRAM (`slots.rs`). It judges nothing; the
//! expectations are in crates/core/tests/stm32f030_probe.rs.
//!
//! Every wait is bounded, so the probe also ends on an emulator that lacks
//! a peripheral.
#![no_std]
#![no_main]

mod slots;
use slots::*;

use core::arch::{asm, global_asm};
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

const RCC: u32 = 0x4002_1000;
const FLASH: u32 = 0x4002_2000;
const CRC_: u32 = 0x4002_3000;
const DMA: u32 = 0x4002_0000;
const GPIOA: u32 = 0x4800_0000;
const GPIOB: u32 = 0x4800_0400;
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const TIM6: u32 = 0x4000_1000;
const TIM14: u32 = 0x4000_2000;
const USART1: u32 = 0x4001_3800;
const I2C1: u32 = 0x4000_5400;
const SPI1: u32 = 0x4001_3000;
const ADC: u32 = 0x4001_2400;
const IWDG: u32 = 0x4000_3000;
const SYSCFG: u32 = 0x4001_0000;
const SYSTICK: u32 = 0xE000_E010;
const NVIC_ISER: u32 = 0xE000_E100;
const ICSR: u32 = 0xE000_ED04;
const SHPR3: u32 = 0xE000_ED20;

fn rd(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}
fn wr(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn rd16(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u16) as u32 }
}
fn wr16(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u16, v as u16) }
}
fn put(slot: u32, v: u32) {
    wr(REPORT + 4 * slot, v)
}
fn get(slot: u32) -> u32 {
    rd(REPORT + 4 * slot)
}
fn bump(slot: u32) {
    put(slot, get(slot) + 1)
}

/// Wait until `(rd(a) & mask) == want`, for a bounded number of polls.
fn wait(a: u32, mask: u32, want: u32) -> bool {
    for _ in 0..400_000u32 {
        if rd(a) & mask == want {
            return true;
        }
    }
    bump(TIMEOUTS);
    false
}
/// TIM14 runs at 1 MHz from the clock step on.
fn us() -> u32 {
    rd(TIM14 + 0x24)
}
fn since(t: u32) -> u32 {
    us().wrapping_sub(t) & 0xFFFF
}

// ---- interrupt handlers ----------------------------------------------------

static TICKS: AtomicU32 = AtomicU32::new(0);
static T6: AtomicU32 = AtomicU32::new(0);
static TX: AtomicU32 = AtomicU32::new(0);
static RX: AtomicU32 = AtomicU32::new(0);
const HELLO: &[u8; 8] = b"F030 ok\n";

fn inc(c: &AtomicU32) {
    c.store(c.load(Relaxed) + 1, Relaxed);
}

extern "C" fn systick() {
    inc(&TICKS);
}
extern "C" fn systick_ram() {
    put(REMAP_VECTOR, 1);
}
extern "C" fn svc() {
    bump(SVCS);
    wr(ICSR, 1 << 28); // PENDSVSET, lower priority: runs after this
    put(PENDSV_LATE, get(PENDSVS));
}
extern "C" fn pendsv() {
    bump(PENDSVS);
}
extern "C" fn tim6() {
    wr(TIM6 + 0x10, 0);
    inc(&T6);
}
extern "C" fn usart1() {
    let isr = rd(USART1 + 0x1C);
    if isr & 1 << 5 != 0 {
        RX.store(RX.load(Relaxed) << 8 | rd(USART1 + 0x24), Relaxed);
    }
    if isr & 1 << 7 != 0 && rd(USART1) & 1 << 7 != 0 {
        let n = TX.load(Relaxed);
        if let Some(b) = HELLO.get(n as usize) {
            wr(USART1 + 0x28, *b as u32);
            TX.store(n + 1, Relaxed);
        } else {
            wr(USART1, rd(USART1) & !(1 << 7));
        }
    }
}
extern "C" fn unexpected() {
    put(STEP, 0xBAD);
    loop {}
}

// Skips the faulting 16-bit instruction and counts.
global_asm!(
    ".global hardfault",
    ".thumb_func",
    "hardfault:",
    "mrs r0, msp",
    "ldr r1, [r0, #24]",
    "adds r1, #2",
    "str r1, [r0, #24]",
    "ldr r2, ={slot}",
    "ldr r1, [r2]",
    "adds r1, #1",
    "str r1, [r2]",
    "bx lr",
    slot = const REPORT + 4 * HARDFAULTS,
);
extern "C" {
    fn hardfault();
}

type Handler = unsafe extern "C" fn();
/// The vector table after the initial stack pointer.
#[repr(C)]
pub struct Table {
    reset: extern "C" fn() -> !,
    rest: [Handler; 46],
}
#[link_section = ".vectors"]
#[no_mangle]
pub static VECTORS: Table = {
    let mut v: [Handler; 46] = [unexpected; 46];
    // Index = exception number - 2.
    v[1] = hardfault;
    v[9] = svc;
    v[12] = pendsv;
    v[13] = systick;
    v[14 + 17] = tim6;
    v[14 + 27] = usart1;
    Table { reset, rest: v }
};

// ---- steps -----------------------------------------------------------------

fn clocks() {
    put(CPUID, rd(0xE000_ED00));
    wr(RCC + 0x18, 1 << 22); // DBGMCU has a clock enable on this family
    put(IDCODE, rd(0x4001_5800));
    put(FLASH_KB, rd16(0x1FFF_F7CC));
    put(CFGR_RESET, rd(RCC + 4));
    // HSI/2 x 12 = 48 MHz, one wait state.
    wr(FLASH, 0x11);
    wr(RCC + 4, 10 << 18);
    wr(RCC, rd(RCC) | 1 << 24);
    wait(RCC, 1 << 25, 1 << 25);
    wr(RCC + 4, rd(RCC + 4) | 2);
    wait(RCC + 4, 0xC, 0x8);
    put(CFGR_PLL, rd(RCC + 4));
    // DMA, CRC, GPIOA, GPIOB; SYSCFG, ADC, TIM1, SPI1, USART1; TIM3, TIM6,
    // TIM14, I2C1. The SRAM and FLITF bits stay set.
    wr(RCC + 0x14, 1 << 18 | 1 << 17 | 1 << 6 | 1 << 4 | 1 << 2 | 1);
    wr(RCC + 0x18, 1 << 14 | 1 << 12 | 1 << 11 | 1 << 9 | 1);
    wr(RCC + 0x1C, 1 << 21 | 1 << 8 | 1 << 4 | 1 << 1);
    // TIM14: free running microseconds.
    wr(TIM14 + 0x28, 47);
    wr(TIM14 + 0x14, 1);
    wr(TIM14, 1);
}

fn core_exceptions() {
    // An unaligned load and an undefined encoding (IT EQ) fault here.
    unsafe {
        asm!("ldr {0}, [{1}]", ".inst.n 0xBF08", out(reg) _, in(reg) 0x2000_0002u32, options(nostack));
        wr(SHPR3, 0xC0 << 16);
        asm!("svc 0", options(nostack));
    }
}

fn gpio() {
    wr(GPIOA, rd(GPIOA) & !(3 << 10) | 1 << 10); // PA5 output
    wr(GPIOA + 0x18, 1 << 5);
    put(GPIO_SET, rd(GPIOA + 0x10) >> 5 & 1);
    wr(GPIOA + 0x28, 1 << 5);
    put(GPIO_CLEARED, rd(GPIOA + 0x10) >> 5 & 1);
    let key = 1 << 16;
    wr(GPIOA + 0x1C, key | 1 << 5);
    wr(GPIOA + 0x1C, 1 << 5);
    wr(GPIOA + 0x1C, key | 1 << 5);
    rd(GPIOA + 0x1C);
    put(GPIO_LOCKED, rd(GPIOA + 0x1C));
    wr(GPIOA, rd(GPIOA) & !(3 << 10));
    put(MODER_AFTER_LOCK, rd(GPIOA) >> 10 & 3);
}

fn timers() {
    // SysTick at 1 ms on the core clock.
    wr(SYSTICK + 4, 47_999);
    wr(SYSTICK + 8, 0);
    wr(SYSTICK, 7);
    let first = TICKS.load(Relaxed);
    let mut n = 0u32;
    while TICKS.load(Relaxed) == first && n < 100_000 {
        n += 1;
    }
    let t = us();
    while TICKS.load(Relaxed) < first + 6 && n < 500_000 {
        n += 1;
    }
    put(SYSTICK_US, since(t));
    wr(SYSTICK, 0);
    // TIM6 updates every 200 us.
    wr(TIM6 + 0x28, 47);
    wr(TIM6 + 0x2C, 199);
    wr(TIM6 + 0x14, 1);
    wr(TIM6 + 0x10, 0);
    wr(TIM6 + 0xC, 1);
    wr(NVIC_ISER, 1 << 17);
    let t = us();
    wr(TIM6, 1);
    while since(t) < 2_050 {}
    wr(TIM6, 0);
    put(TIM6_UPDATES, T6.load(Relaxed));
    // TIM3 CH1 on PA6 (AF1): 48 kHz, 25 %; CH3 compares without output.
    wr(GPIOA, rd(GPIOA) & !(3 << 12) | 2 << 12);
    wr(GPIOA + 0x20, 1 << 24);
    wr(TIM3 + 0x2C, 999);
    wr(TIM3 + 0x34, 250);
    wr(TIM3 + 0x3C, 500);
    wr(TIM3 + 0x18, 6 << 4 | 1 << 3);
    wr(TIM3 + 0x20, 1);
    wr(TIM3 + 0x14, 1);
    wr(TIM3 + 0x10, 0);
    wr(TIM3, 1 << 7 | 1);
    wait(TIM3 + 0x10, 1 << 3, 1 << 3);
    put(TIM3_CNT_CC, rd(TIM3 + 0x24));
    // TIM1 CH1/CH1N on PA8/PA7 (AF2): 20 kHz, 50 %, dead time 48 ticks.
    wr(GPIOA, rd(GPIOA) & !(3 << 14 | 3 << 16) | 2 << 14 | 2 << 16);
    wr(GPIOA + 0x20, rd(GPIOA + 0x20) | 2 << 28);
    wr(GPIOA + 0x24, 2);
    wr(TIM1 + 0x2C, 2399);
    wr(TIM1 + 0x34, 1200);
    wr(TIM1 + 0x18, 6 << 4 | 1 << 3);
    wr(TIM1 + 0x20, 1 | 1 << 2);
    wr(TIM1 + 0x14, 1);
    wr(TIM1 + 0x44, 1 << 15 | 48);
    wr(TIM1, 1);
    put(TIM1_BDTR, rd(TIM1 + 0x44));
}

fn usart() {
    // PA9, PA10 (AF1), 115200 8N1 at 48 MHz.
    wr(GPIOA, rd(GPIOA) & !(0xF << 18) | 0xA << 18);
    wr(GPIOA + 0x24, rd(GPIOA + 0x24) | 0x11 << 4);
    wr(USART1 + 0xC, 417);
    wr(NVIC_ISER, 1 << 27);
    let t = us();
    wr(USART1, 1 << 7 | 1 << 5 | 1 << 3 | 1 << 2 | 1);
    wait(USART1, 1 << 7, 0); // the handler is done
    wait(USART1 + 0x1C, 1 << 6, 1 << 6);
    put(UART_TX_US, since(t));
    // The other side answers the text with four bytes.
    wait(USART1 + 0x1C, 1 << 4, 1 << 4);
    put(UART_ISR_IDLE, rd(USART1 + 0x1C));
    put(UART_RX_IRQ, RX.load(Relaxed));
    wr(USART1 + 0x20, 1 << 4);
    // Again through DMA: channel 3 receives, channel 2 sends.
    wr(USART1, 0);
    wr(USART1 + 8, 1 << 7 | 1 << 6);
    let buf = BUF.as_ptr() as u32;
    wr(DMA + 0x30 + 4, 8);
    wr(DMA + 0x30 + 8, USART1 + 0x24);
    wr(DMA + 0x30 + 12, buf);
    wr(DMA + 0x30, 1 << 7 | 1);
    wr(DMA + 0x1C + 4, HELLO.len() as u32);
    wr(DMA + 0x1C + 8, USART1 + 0x28);
    wr(DMA + 0x1C + 12, HELLO.as_ptr() as u32);
    wr(DMA + 0x1C, 1 << 7 | 1 << 4 | 1);
    wr(USART1 + 0x20, 1 << 6);
    wr(USART1, 1 << 3 | 1 << 2 | 1);
    wait(DMA, 1 << 5, 1 << 5);
    wait(USART1 + 0x1C, 1 << 6, 1 << 6);
    wait(USART1 + 0x1C, 1 << 4, 1 << 4);
    put(UART_DMA_LEFT, rd(DMA + 0x30 + 4));
    put(UART_RX_DMA, BUF[0].load(Relaxed));
    wr(USART1, 0);
    wr(DMA + 0x30, 0);
    wr(DMA + 0x1C, 0);
    wr(DMA + 4, 0xFFF_FFFF);
}

static BUF: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];

fn i2c() {
    // PB6, PB7: AF1, open drain, pull-up. 100 kHz from HSI (8 MHz).
    wr(GPIOB, rd(GPIOB) & !(0xF << 12) | 0xA << 12);
    wr(GPIOB + 4, 3 << 6);
    wr(GPIOB + 0xC, 5 << 12);
    wr(GPIOB + 0x20, 0x11 << 24);
    wr(I2C1 + 0x10, 0x1042_0F13);
    wr(I2C1, 1);
    // Register 0x10 of device 0x50, then two bytes back.
    wr(I2C1 + 4, 0x50 << 1 | 1 << 16 | 1 << 13);
    if wait(I2C1 + 0x18, 2, 2) {
        wr(I2C1 + 0x28, 0x10);
    }
    wait(I2C1 + 0x18, 1 << 6, 1 << 6);
    wr(I2C1 + 4, 0x50 << 1 | 1 << 10 | 2 << 16 | 1 << 25 | 1 << 13);
    let mut v = 0;
    for _ in 0..2 {
        wait(I2C1 + 0x18, 4, 4);
        v = v << 8 | rd(I2C1 + 0x24);
    }
    wait(I2C1 + 0x18, 1 << 5, 1 << 5);
    put(I2C_READ, v);
    put(I2C_ISR, rd(I2C1 + 0x18));
    wr(I2C1 + 0x1C, 0x30);
    // Nobody at 0x22.
    wr(I2C1 + 4, 0x22 << 1 | 1 << 16 | 1 << 25 | 1 << 13);
    wait(I2C1 + 0x18, 1 << 5, 1 << 5);
    put(I2C_NACK, rd(I2C1 + 0x18));
    wr(I2C1, 0);
}

fn spi() {
    // SCK/8, software NSS, 8-bit frames: a halfword write sends two bytes.
    const ON: u32 = 1 << 9 | 1 << 8 | 1 << 6 | 2 << 3 | 1 << 2;
    wr(SPI1 + 4, 7 << 8);
    wr(SPI1, ON);
    wr16(SPI1 + 0xC, 0x2211);
    wait(SPI1 + 8, 1, 1);
    put(SPI_PACKED, rd16(SPI1 + 0xC));
    wait(SPI1 + 8, 1 << 7, 0);
    // One 16-bit frame.
    wr(SPI1, ON & !(1 << 6));
    wr(SPI1 + 4, 15 << 8);
    wr(SPI1, ON);
    wr16(SPI1 + 0xC, 0x3344);
    wait(SPI1 + 8, 1, 1);
    put(SPI_WORD, rd16(SPI1 + 0xC));
    wait(SPI1 + 8, 1 << 7, 0);
    // Four bytes through channels 2 (receive) and 3 (transmit).
    wr(SPI1, ON & !(1 << 6));
    wr(SPI1 + 4, 1 << 12 | 7 << 8 | 1);
    BUF[1].store(0x0807_0605, Relaxed);
    for (ch, mem, ccr) in [(1, 2, 1 << 7), (2, 1, 1 << 7 | 1 << 4)] {
        let c = DMA + 8 + 20 * ch;
        wr(c + 4, 4);
        wr(c + 8, SPI1 + 0xC);
        wr(c + 12, BUF[mem].as_ptr() as u32);
        wr(c, ccr | 1);
    }
    wr(SPI1, ON);
    wr(SPI1 + 4, 1 << 12 | 7 << 8 | 3);
    wait(DMA, 1 << 5, 1 << 5);
    put(SPI_DMA, BUF[2].load(Relaxed));
    wait(SPI1 + 8, 1 << 7, 0);
    put(SPI_SR_END, rd(SPI1 + 8));
    wr(SPI1, 0);
    wr(DMA + 0x1C, 0);
    wr(DMA + 0x30, 0);
    wr(DMA + 4, 0xFFF_FFFF);
}

fn adc() {
    // PCLK/4 = 12 MHz, 28.5 cycles, channels 0 and 1 through DMA.
    wr(ADC + 0x10, 2 << 30);
    let t = us();
    wr(ADC + 8, 1 << 31);
    wait(ADC + 8, 1 << 31, 0);
    put(ADC_CAL_US, since(t));
    wr(ADC + 8, 1);
    wait(ADC, 1, 1);
    wr(ADC + 0x14, 3);
    wr(ADC + 0x28, 3);
    wr(ADC + 0xC, 1);
    wr(DMA + 0xC, 2);
    wr(DMA + 0x10, ADC + 0x40);
    wr(DMA + 0x14, BUF[3].as_ptr() as u32);
    wr(DMA + 8, 1 << 10 | 1 << 8 | 1 << 7 | 1);
    wr(ADC + 8, 1 | 4);
    wait(DMA, 2, 2);
    put(ADC_SCAN, BUF[3].load(Relaxed));
    put(ADC_ISR, rd(ADC));
    wr(DMA + 8, 0);
    wr(DMA + 4, 0xFFF_FFFF);
}

fn crc_and_copy() {
    wr(CRC_ + 8, 1);
    wr(CRC_, 0x3132_3334);
    wr(CRC_, 0x3536_3738);
    put(CRC, rd(CRC_));
    // Memory to memory on channel 5: eight bytes into halfwords.
    static OUT: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
    wr(DMA + 0x5C, 8);
    wr(DMA + 0x60, HELLO.as_ptr() as u32);
    wr(DMA + 0x64, OUT.as_ptr() as u32);
    wr(DMA + 0x58, 1 << 14 | 1 << 10 | 1 << 7 | 1 << 6 | 1);
    wait(DMA, 1 << 17, 1 << 17);
    put(DMA_COPY, OUT[3].load(Relaxed));
    put(DMA_ISR, rd(DMA));
}

fn flash() {
    const PAGE: u32 = 0x0800_FC00;
    put(FLASH_LOCKED_CR, rd(FLASH + 0x10));
    wr(FLASH + 4, 0x4567_0123);
    wr(FLASH + 4, 0xCDEF_89AB);
    wr(FLASH + 0x10, 2);
    wr(FLASH + 0x14, PAGE);
    let t = us();
    wr(FLASH + 0x10, 2 | 1 << 6);
    wait(FLASH + 0xC, 1, 0);
    put(FLASH_ERASE_US, since(t));
    put(FLASH_ERASED, rd(PAGE));
    wr(FLASH + 0xC, 0x34);
    wr(FLASH + 0x10, 1);
    wr16(PAGE, 0xBEEF);
    wait(FLASH + 0xC, 1, 0);
    wr16(PAGE + 2, 0x1234);
    wait(FLASH + 0xC, 1, 0);
    put(FLASH_SR_OK, rd(FLASH + 0xC));
    wr(FLASH + 0xC, 0x34);
    wr16(PAGE, 0x0001);
    put(FLASH_SR_BAD, rd(FLASH + 0xC));
    wr(FLASH + 0xC, 0x34);
    put(FLASH_WORD, rd(PAGE));
    wr(FLASH + 0x10, 1 << 7);
}

fn remap() {
    // Vectors into SRAM, SRAM to address 0, SysTick through the new table.
    for i in 0..48 {
        wr(0x2000_0000 + 4 * i, rd(0x0800_0000 + 4 * i));
    }
    wr(0x2000_0000 + 4 * 15, systick_ram as extern "C" fn() as usize as u32);
    wr(SYSCFG, 3);
    wr(ICSR, 1 << 26);
    unsafe { asm!("dsb", "isb", options(nostack)) };
    wr(SYSCFG, 0);
}

extern "C" fn reset() -> ! {
    if get(MAGIC) == 0xF030_0C8A && get(DONE) == 1 && get(STEP) == 12 {
        put(CSR_AFTER, rd(RCC + 0x24));
        put(DONE, 2);
        loop {}
    }
    for s in 0..WORDS {
        put(s, 0);
    }
    // The whole .bss: everything between the RAM table and the stack.
    for a in (0x2000_00C0..0x2000_0400).step_by(4) {
        wr(a, 0);
    }
    put(MAGIC, 0xF030_0C8A);
    put(DONE, 1);
    put(CSR_BOOT, rd(RCC + 0x24));
    wr(RCC + 0x24, 1 << 24); // RMVF
    let steps: [fn(); 11] = [clocks, core_exceptions, gpio, timers, usart, i2c, spi, adc, crc_and_copy, flash, remap];
    for (i, s) in steps.iter().enumerate() {
        put(STEP, i as u32 + 1);
        s();
    }
    // IWDG: 4 x 100 / 40 kHz = 10 ms.
    put(STEP, 12);
    wr(IWDG, 0xCCCC);
    wr(IWDG, 0x5555);
    wr(IWDG + 4, 0);
    wr(IWDG + 8, 99);
    let t = us();
    while since(t) < 60_000 {}
    put(DONE, 3);
    loop {}
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    put(STEP, 0xDEAD);
    loop {}
}
