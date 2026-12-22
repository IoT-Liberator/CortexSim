//! Probe firmware for the STM32F412RE. It drives the peripherals as RM0402
//! describes and leaves what it observes in `R`, at the start of SRAM; the
//! test on the host holds the expected values.
//!
//! It runs in phases counted in RTC backup register 0, each ended by a
//! reset: 0 everything else, then the window watchdog; 1 the independent
//! watchdog; 2 standby, woken by the RTC; 3 the flags standby leaves.
//! `R[0]` is the progress marker, `R[1]` the waits that timed out.
#![no_std]
#![no_main]

use core::arch::asm;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

#[link_section = ".results"]
#[used]
static mut R: [u32; 96] = [0; 96];

const RCC: u32 = 0x4002_3800;
const FLASH: u32 = 0x4002_3C00;
const PWR: u32 = 0x4000_7000;
const RTC: u32 = 0x4000_2800;
const EXTI: u32 = 0x4001_3C00;
const GPIOA: u32 = 0x4002_0000;
const GPIOB: u32 = 0x4002_0400;
const TIM1: u32 = 0x4001_0000;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const TIM4: u32 = 0x4000_0800;
const TIM6: u32 = 0x4000_1000;
const USART1: u32 = 0x4001_1000;
const USART2: u32 = 0x4000_4400;
const I2C1: u32 = 0x4000_5400;
const SPI1: u32 = 0x4001_3000;
const ADC1: u32 = 0x4001_2000;
const DMA1: u32 = 0x4002_6000;
const DMA2: u32 = 0x4002_6400;
const CRC: u32 = 0x4002_3000;
const RNG: u32 = 0x5006_0800;
const IWDG: u32 = 0x4000_3000;
const WWDG: u32 = 0x4000_2C00;
/// Sector 3.
const SECTOR: u32 = 0x0800_C000;

fn w(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn r(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}
fn w16(a: u32, v: u16) {
    unsafe { write_volatile(a as *mut u16, v) }
}
fn set(a: u32, bits: u32) {
    w(a, r(a) | bits)
}
fn clear(a: u32, bits: u32) {
    w(a, r(a) & !bits)
}
fn put(i: usize, v: u32) {
    unsafe { write_volatile(addr_of_mut!(R).cast::<u32>().add(i), v) }
}
fn get(i: usize) -> u32 {
    unsafe { read_volatile(addr_of!(R).cast::<u32>().add(i)) }
}
fn at<T>(p: *const T) -> u32 {
    p as u32
}
/// Wait until `a & mask == want`; a wait that never ends sets bit `n` of
/// the timeout word.
fn wait(n: u32, a: u32, mask: u32, want: u32) {
    for _ in 0..8_000_000 {
        if r(a) & mask == want {
            return;
        }
    }
    put(1, get(1) | 1 << n);
}
fn wait_result(n: u32, i: usize, want: u32) {
    wait(n, at(unsafe { addr_of!(R).cast::<u32>().add(i) }), u32::MAX, want)
}
fn irq_on(n: u32) {
    w(0xE000_E100 + 4 * (n / 32), 1 << (n % 32));
}
fn sync() {
    unsafe { asm!("dsb", "isb") }
}
fn systick() -> u32 {
    r(0xE000_E018)
}
fn elapsed(from: u32) -> u32 {
    from.wrapping_sub(systick()) & 0xFF_FFFF
}
/// Pin to alternate function `af`.
fn alt(port: u32, pin: u32, af: u32) {
    let (a, s) = (port + 0x20 + 4 * (pin / 8), 4 * (pin % 8));
    w(a, r(a) & !(0xF << s) | af << s);
    w(port, r(port) & !(3 << (2 * pin)) | 2 << (2 * pin));
}
/// Set up and enable DMA stream `n` of controller `d`.
fn stream(d: u32, n: u32, par: u32, mem: u32, items: u32, cr: u32) {
    let s = d + 0x10 + 0x18 * n;
    w(s, 0);
    w(s + 4, items);
    w(s + 8, par);
    w(s + 0x0C, mem);
    w(s, cr);
    w(s, cr | 1);
}
const MINC: u32 = 1 << 10;
const TO_PERIPH: u32 = 1 << 6;

// ---- interrupt handlers ----

extern "C" fn tim6() {
    w(TIM6 + 0x10, 0);
    let n = get(9) + 1;
    put(9, n);
    if n == 5 {
        w(TIM6, 0);
    }
    r(TIM6 + 0x10);
}
extern "C" fn usart1() {
    let sr = r(USART1);
    if sr & 1 << 5 != 0 {
        put(14, get(14) << 8 | r(USART1 + 4) & 0xFF);
    }
}
extern "C" fn rtc_wkup() {
    w(RTC + 0x0C, !(1 << 10 | 1 << 7));
    w(EXTI + 0x14, 1 << 22);
    put(33, get(33) + 1);
    r(EXTI + 0x14);
}
extern "C" fn wwdg() {
    put(36, r(WWDG) & 0x7F);
    w(WWDG + 8, 0);
    put(0, 0x600D_0001);
}
extern "C" fn tim1_brk() {
    w(TIM1 + 0x10, 0);
    put(40, get(40) + 1);
    r(TIM1 + 0x10);
}
extern "C" fn other() -> ! {
    let ipsr: u32;
    unsafe { asm!("mrs {}, ipsr", out(reg) ipsr) }
    put(2, 0xBAD0_0000 | ipsr);
    loop {}
}

// ---- the parts ----

/// HSE 8 MHz, PLL M 8, N 384, P 4, Q 8: 96 MHz and 48 MHz; APB1 at half.
fn clocks() {
    set(RCC, 1 << 16);
    wait(0, RCC, 1 << 17, 1 << 17);
    w(RCC + 4, 8 | 384 << 6 | 1 << 16 | 1 << 22 | 8 << 24 | 2 << 28);
    set(RCC, 1 << 24);
    wait(1, RCC, 1 << 25, 1 << 25);
    w(FLASH, 3 | 7 << 8);
    w(RCC + 8, 4 << 10);
    w(RCC + 8, 4 << 10 | 2);
    wait(2, RCC + 8, 0xC, 8);
}

fn gpio() {
    // PB0 output, open pins with pulls: PB1 up, PB2 down.
    w(GPIOB + 0x0C, r(GPIOB + 0x0C) | 1 << 2 | 2 << 4);
    set(GPIOB, 1);
    w(GPIOB + 0x18, 1);
    let a = r(GPIOB + 0x10) & 7;
    // Reset PB0 by a halfword store to the upper half of BSRR.
    w16(GPIOB + 0x1A, 1);
    put(6, a << 4 | r(GPIOB + 0x10) & 7);
    // One LCKR write does not lock, the key sequence does.
    let l = GPIOB + 0x1C;
    w(l, 1 << 16 | 1);
    let before = r(l) >> 16;
    w(l, 1);
    w(l, 1 << 16 | 1);
    w(l, 1);
    w(l, 1 << 16 | 1);
    r(l);
    clear(GPIOB, 3);
    put(7, before << 8 | (r(l) >> 16) << 4 | r(GPIOB) & 3);
}

fn timers() {
    // TIM2 at 96 MHz for 1 ms against SysTick at HCLK.
    w(0xE000_E014, 0xFF_FFFF);
    w(0xE000_E018, 0);
    w(0xE000_E010, 5);
    w(TIM2 + 0x2C, 95_999);
    w(TIM2 + 0x14, 1);
    w(TIM2 + 0x10, 0);
    w(TIM2, 1);
    let t = systick();
    wait(3, TIM2 + 0x10, 1, 1);
    put(5, elapsed(t));
    w(0xE000_E010, 0);
    // TIM3 1 kHz, PWM 25 % on PA6; its update clocks TIM4 (ITR2).
    w(TIM3 + 0x28, 95);
    w(TIM3 + 0x2C, 999);
    w(TIM3 + 0x34, 250);
    w(TIM3 + 0x18, 6 << 4 | 1 << 3);
    w(TIM3 + 0x20, 1);
    w(TIM3 + 4, 2 << 4);
    w(TIM3 + 0x14, 1);
    alt(GPIOA, 6, 2);
    w(TIM4 + 8, 2 << 4 | 7);
    w(TIM4, 1);
    w(TIM3, 1);
    wait(4, TIM4 + 0x24, !0, 3);
    put(8, r(TIM3 + 0x24));
    // TIM6: five updates by interrupt.
    w(TIM6 + 0x2C, 959);
    w(TIM6 + 0x0C, 1);
    irq_on(54);
    w(TIM6, 1);
    wait_result(5, 9, 5);
    // TIM1: 20 kHz, CH1/CH1N on PA8/PB13 with 1 us dead time, break
    // interrupt by software (BG).
    alt(GPIOA, 8, 1);
    alt(GPIOB, 13, 1);
    w(TIM1 + 0x2C, 4799);
    w(TIM1 + 0x34, 1200);
    w(TIM1 + 0x18, 6 << 4 | 1 << 3);
    w(TIM1 + 0x20, 1 | 1 << 2);
    w(TIM1 + 0x0C, 1 << 7);
    irq_on(24);
    w(TIM1 + 0x44, 96 | 1 << 15);
    w(TIM1 + 0x14, 1 << 7);
    wait_result(6, 40, 1);
    put(41, r(TIM1 + 0x44) >> 15 & 1);
    w(TIM1 + 0x44, 96 | 1 << 15);
    w(TIM1 + 0x14, 1);
    w(TIM1, 1);
}

static SRC: [u32; 4] = [0x0403_0201, 0x0807_0605, 0x0C0B_0A09, 0x100F_0E0D];

fn sums() {
    w(CRC + 8, 1);
    w(CRC, 0x1234_5678);
    w(CRC, 0x9ABC_DEF0);
    put(10, r(CRC));
    w(RNG, 1 << 2);
    wait(7, RNG + 4, 1, 1);
    let a = r(RNG + 8);
    wait(8, RNG + 4, 1, 1);
    put(11, u32::from(a != r(RNG + 8)) | r(RNG + 4) & 0x66);
    // DMA2 stream 1, memory to memory, bytes in and words out through the
    // FIFO.
    let mut dst = [0u32; 4];
    w(DMA2 + 0x10 + 0x18 + 0x14, 1 << 2 | 3);
    stream(DMA2, 1, at(SRC.as_ptr()), at(dst.as_mut_ptr()), 16, 2 << 6 | 1 << 9 | MINC | 2 << 13);
    wait(9, DMA2, 1 << 11, 1 << 11);
    let v = unsafe { read_volatile(&dst) };
    put(12, v[0]);
    put(13, v[3]);
}

fn uarts() {
    // USART1 at PCLK2 = 96 MHz, 115200 Bd: interrupt reception.
    alt(GPIOA, 9, 7);
    alt(GPIOA, 10, 7);
    w(USART1 + 8, 833);
    w(USART1 + 0x0C, 1 << 13 | 1 << 5 | 3 << 2);
    irq_on(37);
    for b in b"F412 probe\r\n" {
        wait(10, USART1, 1 << 7, 1 << 7);
        w(USART1 + 4, *b as u32);
    }
    wait(11, USART1, 1 << 6, 1 << 6);
    wait_result(12, 14, u32::from_be_bytes(*b"ping"));
    // USART2 at PCLK1 = 48 MHz: DMA1 stream 5 channel 4 until IDLE.
    alt(GPIOA, 2, 7);
    alt(GPIOA, 3, 7);
    stream(DMA1, 5, USART2 + 4, at(unsafe { addr_of!(R).cast::<u32>().add(15) }), 8, 4 << 25 | MINC);
    w(USART2 + 8, 417);
    w(USART2 + 0x14, 1 << 6);
    w(USART2 + 0x0C, 1 << 13 | 3 << 2);
    wait(13, USART2, 1 << 4, 1 << 4);
    put(17, r(DMA1 + 0x10 + 5 * 0x18 + 4));
}

fn i2c_start(n: u32, addr: u32) {
    set(I2C1, 1 << 8);
    wait(n, I2C1 + 0x14, 1, 1);
    w(I2C1 + 0x10, addr);
}
/// Set the register pointer of the target and address it for reading,
/// leaving ADDR set.
fn i2c_read_from(reg: u32) {
    set(I2C1, 1 << 10);
    i2c_start(14, 0xA0);
    wait(14, I2C1 + 0x14, 2, 2);
    r(I2C1 + 0x18);
    w(I2C1 + 0x10, reg);
    wait(14, I2C1 + 0x14, 1 << 2, 1 << 2);
    i2c_start(14, 0xA1);
    wait(14, I2C1 + 0x14, 2, 2);
}
fn i2c() {
    // 400 kHz from 48 MHz, duty 2:1 (CCR = 48 MHz / 3 / 400 kHz).
    alt(GPIOB, 8, 4);
    alt(GPIOB, 9, 4);
    w(I2C1 + 4, 48);
    w(I2C1 + 0x1C, 1 << 15 | 40);
    w(I2C1 + 0x20, 15);
    w(I2C1, 1);
    // Write two bytes at 4.
    i2c_start(15, 0xA0);
    wait(15, I2C1 + 0x14, 2, 2);
    r(I2C1 + 0x18);
    for b in [4, 0xC1, 0xC2] {
        w(I2C1 + 0x10, b);
        wait(15, I2C1 + 0x14, 1 << 7, 1 << 7);
    }
    wait(15, I2C1 + 0x14, 1 << 2, 1 << 2);
    set(I2C1, 1 << 9);
    wait(15, I2C1 + 0x18, 2, 0);
    // One byte: ACK off before ADDR is cleared.
    i2c_read_from(5);
    clear(I2C1, 1 << 10);
    r(I2C1 + 0x18);
    set(I2C1, 1 << 9);
    wait(16, I2C1 + 0x14, 1 << 6, 1 << 6);
    put(18, r(I2C1 + 0x10));
    wait(16, I2C1 + 0x18, 2, 0);
    // Two bytes with POS.
    i2c_read_from(4);
    clear(I2C1, 1 << 10);
    set(I2C1, 1 << 11);
    r(I2C1 + 0x18);
    wait(17, I2C1 + 0x14, 1 << 2, 1 << 2);
    set(I2C1, 1 << 9);
    let a = r(I2C1 + 0x10);
    put(19, a << 8 | r(I2C1 + 0x10));
    clear(I2C1, 1 << 11);
    wait(17, I2C1 + 0x18, 2, 0);
    // Four by DMA with LAST: DMA1 stream 0 channel 1.
    stream(DMA1, 0, I2C1 + 0x10, at(unsafe { addr_of!(R).cast::<u32>().add(20) }), 4, 1 << 25 | MINC);
    set(I2C1 + 4, 3 << 11);
    i2c_read_from(3);
    r(I2C1 + 0x18);
    wait(18, DMA1, 1 << 5, 1 << 5);
    set(I2C1, 1 << 9);
    wait(18, I2C1 + 0x18, 2, 0);
    clear(I2C1 + 4, 3 << 11);
    // Nobody at 0x33: AF.
    i2c_start(19, 0x66);
    wait(19, I2C1 + 0x14, 1 << 10, 1 << 10);
    put(21, r(I2C1 + 0x14));
    w(I2C1 + 0x14, !(1 << 10));
    set(I2C1, 1 << 9);
}

fn spi() {
    for p in [3, 4, 5] {
        alt(GPIOB, p, 5);
    }
    let on = 1 << 2 | 3 << 8 | 1 << 3; // MSTR, SSM+SSI, PCLK/4
    w(SPI1, on);
    w(SPI1, on | 1 << 6);
    let xfer = |v: u32| {
        w(SPI1 + 0x0C, v);
        wait(20, SPI1 + 8, 1, 1);
        r(SPI1 + 0x0C)
    };
    let v = xfer(0xA5) << 8 | xfer(0x3C);
    wait(20, SPI1 + 8, 1 << 7, 0);
    put(22, v << 8 | r(SPI1 + 8));
    w(SPI1, on);
    w(SPI1, on | 1 << 11 | 1 << 6);
    put(23, xfer(0x1234));
    wait(20, SPI1 + 8, 1 << 7, 0);
    w(SPI1, on);
    // 16 bytes by DMA2: receive stream 0, transmit stream 3, channel 3.
    stream(DMA2, 0, SPI1 + 0x0C, at(unsafe { addr_of!(R).cast::<u32>().add(24) }), 16, 3 << 25 | MINC);
    stream(DMA2, 3, SPI1 + 0x0C, at(SRC.as_ptr()), 16, 3 << 25 | MINC | TO_PERIPH);
    w(SPI1 + 4, 3);
    w(SPI1, on | 1 << 6);
    wait(21, DMA2, 1 << 5, 1 << 5);
    w(SPI1 + 4, 0);
}

fn flash() {
    // Locked: CR keeps nothing.
    w(FLASH + 0x10, 1);
    put(28, r(FLASH + 0x10));
    w(FLASH + 4, 0x4567_0123);
    w(FLASH + 4, 0xCDEF_89AB);
    w(FLASH + 0x10, 2 | 3 << 3 | 2 << 8);
    set(FLASH + 0x10, 1 << 16);
    wait(22, FLASH + 0x0C, 1 << 16, 0);
    put(29, r(SECTOR));
    w(FLASH + 0x10, 1 | 2 << 8);
    w(SECTOR, 0xCAFE_F00D);
    wait(22, FLASH + 0x0C, 1 << 16, 0);
    // A halfword store with PSIZE = x32.
    w16(SECTOR + 4, 0x1234);
    sync();
    put(30, r(FLASH + 0x0C) & 0x1F2);
    put(31, r(SECTOR) ^ !r(SECTOR + 4));
    w(FLASH + 0x0C, 0x1F3);
    w(FLASH + 0x10, 1 << 31);
}

fn adc() {
    // PA0, PA1 analog; scan IN0, IN1, VREFINT by DMA2 stream 4 channel 0.
    set(GPIOA, 0xF);
    w(ADC1 + 0x304, 1 << 23 | 1 << 16);
    w(ADC1 + 0x0C, 7 << 21);
    w(ADC1 + 0x10, 2 | 2 << 3);
    w(ADC1 + 0x2C, 2 << 20);
    w(ADC1 + 0x34, 1 << 5 | 17 << 10);
    w(ADC1 + 4, 1 << 8);
    w(ADC1 + 8, 1 | 1 << 8);
    let mut v = [0u32; 2];
    stream(DMA2, 4, ADC1 + 0x4C, at(v.as_mut_ptr()), 3, 1 << 11 | 1 << 13 | MINC);
    set(ADC1 + 8, 1 << 30);
    wait(23, DMA2 + 4, 1 << 5, 1 << 5);
    let v = unsafe { read_volatile(&v) };
    put(34, v[0]);
    put(35, v[1]);
    // One injected conversion of IN1 with an offset.
    w(ADC1, 0);
    w(ADC1 + 4, 0);
    w(ADC1 + 0x14, 100);
    w(ADC1 + 0x38, 1 << 15);
    set(ADC1 + 8, 1 << 22);
    wait(24, ADC1, 1 << 2, 1 << 2);
    put(37, r(ADC1 + 0x3C));
}

/// RTC on the LSI, wake-up timer after `ticks` / 2 kHz on EXTI 22.
fn wake_up_after(ticks: u32) {
    set(PWR, 1 << 8);
    set(RCC + 0x74, 1);
    wait(25, RCC + 0x74, 2, 2);
    set(RCC + 0x70, 2 << 8 | 1 << 15);
    w(RTC + 0x24, 0xCA);
    w(RTC + 0x24, 0x53);
    w(RTC + 8, 0);
    wait(26, RTC + 0x0C, 1 << 2, 1 << 2);
    w(RTC + 0x0C, !(1 << 10 | 1 << 7));
    w(RTC + 0x14, ticks - 1);
    set(EXTI, 1 << 22);
    set(EXTI + 8, 1 << 22);
    w(RTC + 8, 1 << 10 | 1 << 14);
}

fn stop() {
    irq_on(3);
    wake_up_after(20);
    w(TIM2 + 0x2C, !0);
    let c = r(TIM2 + 0x24);
    set(0xE000_ED10, 4);
    sync();
    unsafe { asm!("wfi") }
    // Awake on the HSI: SWS 0, HSE and PLL off.
    put(32, (r(RCC + 8) & 0xC) << 4 | (r(RCC) >> 16 & 1) << 1 | r(RCC) >> 24 & 1);
    put(38, r(TIM2 + 0x24).wrapping_sub(c));
    clear(0xE000_ED10, 4);
    w(RTC + 8, 0);
    clocks();
}

fn start(phase: u32) {
    unsafe {
        for i in 0..96 {
            put(i, 0);
        }
        extern "C" {
            static mut _sbss: u32;
            static mut _ebss: u32;
        }
        let mut p = addr_of_mut!(_sbss);
        while p < addr_of_mut!(_ebss) {
            write_volatile(p, 0);
            p = p.add(1);
        }
    }
    put(4, r(RCC + 0x74) >> 24);
    put(3, r(PWR + 4) & 3);
    set(RCC + 0x74, 1 << 24); // RMVF
    put(39, phase);
}

#[no_mangle]
pub unsafe extern "C" fn Reset() -> ! {
    set(RCC + 0x40, 1 << 28 | 1 << 10);
    set(PWR, 1 << 8);
    let phase = r(RTC + 0x50);
    let phase = if phase >> 8 == 0x41_32F4 { phase & 0xFF } else { 0 };
    start(phase);
    w(RTC + 0x50, 0x41_32F4 << 8 | (phase + 1));
    if phase > 0 {
        put(0, 0x600D_0001 + phase);
    }
    match phase {
        0 => {}
        1 => {
            // 40 counts of LSI/4: 5 ms.
            w(IWDG, 0xCCCC);
            w(IWDG, 0x5555);
            w(IWDG + 4, 0);
            w(IWDG + 8, 39);
            w(IWDG, 0xAAAA);
            loop {}
        }
        2 => {
            w(PWR, 1 << 8 | 3 << 2); // CWUF, CSBF
            wake_up_after(40);
            w(PWR, 1 << 8 | 1 << 1);
            set(0xE000_ED10, 4);
            sync();
            loop {
                asm!("wfi")
            }
        }
        _ => loop {},
    }
    set(RCC + 0x30, 3 | 3 << 21 | 1 << 12);
    set(RCC + 0x34, 1 << 6);
    set(RCC + 0x40, 0x1F | 1 << 11 | 1 << 17 | 1 << 21);
    set(RCC + 0x44, 1 | 1 << 4 | 1 << 8 | 1 << 12 | 1 << 14);
    clocks();
    put(2, r(RCC + 8));
    put(0, 1);
    gpio();
    put(0, 2);
    timers();
    put(0, 3);
    sums();
    put(0, 4);
    uarts();
    put(0, 5);
    i2c();
    put(0, 6);
    spi();
    put(0, 7);
    flash();
    put(0, 8);
    adc();
    put(0, 9);
    stop();
    put(0, 10);
    // The window watchdog: 0x7F down to 0x40 at 48 MHz / 4096 / 8, then
    // its reset.
    w(WWDG + 4, 0x7F | 3 << 7 | 1 << 9);
    irq_on(0);
    w(WWDG, 0xFF);
    loop {}
}

// ---- vectors ----

#[repr(C)]
union Vector {
    f: unsafe extern "C" fn() -> !,
    h: extern "C" fn(),
    a: *const u32,
}
unsafe impl Sync for Vector {}
extern "C" {
    static _stack_top: u32;
}
#[link_section = ".vectors"]
#[used]
static VECTORS: [Vector; 113] = {
    const O: Vector = Vector { f: other_unsafe };
    let mut v = [O; 113];
    v[0] = Vector { a: addr_of!(_stack_top) };
    v[1] = Vector { f: Reset };
    v[16] = Vector { h: wwdg };
    v[16 + 3] = Vector { h: rtc_wkup };
    v[16 + 24] = Vector { h: tim1_brk };
    v[16 + 37] = Vector { h: usart1 };
    v[16 + 54] = Vector { h: tim6 };
    v
};
unsafe extern "C" fn other_unsafe() -> ! {
    other()
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    put(2, 0xBAD1_0000);
    loop {}
}
