//! Probe firmware for the GD32F303RC. It drives the peripherals as the
//! GD32F30x User Manual describes and leaves what it observes in `R`, at
//! the start of SRAM; the test on the host holds the expected values.
//!
//! `R[0]` is the progress marker, `R[1]` the bit set of waits that timed
//! out, the rest is listed in `id`.
#![no_std]
#![no_main]

use core::arch::{asm, global_asm};
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

#[link_section = ".results"]
#[used]
static mut R: [u32; 128] = [0; 128];

#[cfg_attr(feature = "shared", allow(dead_code))]
mod id {
    pub const MARK: usize = 0;
    pub const TIMEOUT: usize = 1;
    pub const SYSTICK: usize = 5;
    pub const GPIO_OUT: usize = 6;
    pub const GPIO_PULL: usize = 7;
    pub const NEST_LOG: usize = 8;
    pub const NEST_IPSR: usize = 9;
    pub const PRIO: usize = 10;
    pub const BASEPRI: usize = 11;
    pub const TIMER_IRQS: usize = 12;
    pub const M2M: usize = 13;
    pub const CRC: usize = 14;
    pub const UART_RX: usize = 15;
    pub const UART_DMA_IRQ: usize = 16;
    pub const FLASH_LOCKED: usize = 17;
    pub const FLASH_ERASED: usize = 18;
    pub const FLASH_WORD: usize = 19;
    pub const FLASH_HALF: usize = 20;
    pub const FLASH_STAT: usize = 21;
    pub const FLASH_PGERR: usize = 22;
    pub const FLASH_ERASE_CYCLES: usize = 23;
    pub const FLASH_WORD_CYCLES: usize = 24;
    pub const SPI: usize = 25;
    pub const FAULT: usize = 26;
}
#[cfg(not(feature = "shared"))]
mod gid {
    pub const CLOCK: usize = 2;
    pub const DENSITY: usize = 3;
    pub const RESET_CAUSE: usize = 4;
    pub const FPU_BAD: usize = 32;
    pub const FPU_FPSCR: usize = 33;
    pub const FPU_LR: usize = 34;
    pub const FPU_LSPACT: usize = 35;
    pub const FPU_AFTER: usize = 36;
    pub const FPU_SUM: usize = 37;
    pub const UART2_DMA: usize = 40; // 2 words
    pub const UART2_LEFT: usize = 42;
    pub const I2C_ONE: usize = 43;
    pub const I2C_TWO: usize = 44;
    pub const I2C_DMA: usize = 45; // 2 words
    pub const I2C_AERR: usize = 47;
    pub const SPI_DMA: usize = 48; // 4 words
    pub const SPI16: usize = 52;
    pub const ADC: usize = 53; // 2 words
    pub const ADC_CALIB: usize = 55;
    pub const RTC_CNT: usize = 56;
    pub const RTC_ALARMS: usize = 57;
    pub const BKP: usize = 58;
    pub const WWDGT_EWI: usize = 59;
    pub const CLOCK2: usize = 60;
    pub const BITBAND: usize = 61;
}

const RCU: u32 = 0x4002_1000;
const FMC: u32 = 0x4002_2000;
const CRC: u32 = 0x4002_3000;
const DMA0: u32 = 0x4002_0000;
const AFIO: u32 = 0x4001_0000;
const EXTI: u32 = 0x4001_0400;
const GPIOA: u32 = 0x4001_0800;
const GPIOB: u32 = 0x4001_0C00;
const GPIOC: u32 = 0x4001_1000;
const USART0: u32 = 0x4001_3800;
const TIMER2: u32 = 0x4000_0400;
const SPI1: u32 = 0x4000_3800;
/// Page the probe erases: the last of 64 KiB, so that it exists on the
/// smaller part of the comparison too.
const PAGE: u32 = 0x0800_F800;

fn w(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn r(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}
fn w16(a: u32, v: u16) {
    unsafe { write_volatile(a as *mut u16, v) }
}
#[cfg(not(feature = "shared"))]
fn set(a: u32, bits: u32) {
    w(a, r(a) | bits)
}
fn put(i: usize, v: u32) {
    unsafe { write_volatile(addr_of_mut!(R).cast::<u32>().add(i), v) }
}
fn get(i: usize) -> u32 {
    unsafe { read_volatile(addr_of!(R).cast::<u32>().add(i)) }
}
/// Address of a static buffer.
fn at<T>(p: *const T) -> u32 {
    p as u32
}

/// Wait until `a & mask == want`; a wait that never ends sets bit `n` of
/// the timeout word.
fn wait(n: u32, a: u32, mask: u32, want: u32) {
    for _ in 0..4_000_000 {
        if r(a) & mask == want {
            return;
        }
    }
    put(id::TIMEOUT, get(id::TIMEOUT) | 1 << n);
}
fn wait_result(n: u32, i: usize, want: u32) {
    wait(n, at(unsafe { addr_of!(R).cast::<u32>().add(i) }), u32::MAX, want)
}
fn irq_on(n: u32) {
    w(0xE000_E100 + 4 * (n / 32), 1 << (n % 32));
}
fn irq_prio(n: u32, p: u8) {
    unsafe { write_volatile((0xE000_E400 + n) as *mut u8, p) }
}
fn sync() {
    unsafe { asm!("dsb", "isb") }
}
fn systick() -> u32 {
    r(0xE000_E018)
}
/// Cycles since `from` (SysTick counts down, 24 bits).
fn elapsed(from: u32) -> u32 {
    from.wrapping_sub(systick()) & 0xFF_FFFF
}

// ---- interrupt handlers ---------------------------------------------------

fn log(d: u32) {
    put(id::NEST_LOG, get(id::NEST_LOG) << 4 | d);
}
/// Outer handler, priority 0x80: raises a more and a less urgent one.
extern "C" fn exti0() {
    w(EXTI + 0x14, 1);
    log(1);
    w(EXTI + 0x10, 1 << 1 | 1 << 3);
    sync();
    log(3);
}
/// Priority 0x40: preempts exti0.
extern "C" fn exti1() {
    w(EXTI + 0x14, 1 << 1);
    log(2);
    let ipsr: u32;
    unsafe { asm!("mrs {}, ipsr", out(reg) ipsr) }
    // ICSR.RETTOBASE is 0 while exti0 is still active.
    put(id::NEST_IPSR, ipsr | r(0xE000_ED04) & 1 << 11);
}
/// Priority 0xC0: runs after exti0 (tail-chained).
extern "C" fn exti3() {
    w(EXTI + 0x14, 1 << 3);
    log(4);
}
extern "C" fn timer2() {
    w(TIMER2 + 0x10, !1);
    put(id::TIMER_IRQS, get(id::TIMER_IRQS) + 1);
}
extern "C" fn usart0() {
    if r(USART0) & 1 << 5 != 0 {
        put(id::UART_RX, get(id::UART_RX) << 8 | r(USART0 + 4) & 0xFF);
    }
}
/// DMA0 channel 3: end of the USART0 transmission.
extern "C" fn dma0_ch3() {
    put(id::UART_DMA_IRQ, r(DMA0) >> 12 & 0xF);
    w(DMA0 + 4, 0xF << 12);
}
extern "C" fn fault() -> ! {
    let ipsr: u32;
    unsafe { asm!("mrs {}, ipsr", out(reg) ipsr) }
    put(id::MARK, 0xDEAD_0000 | ipsr);
    put(id::FAULT, r(0xE000_ED28));
    loop {}
}

// ---- shared with the STM32F103 --------------------------------------------

fn gpio() {
    // PC1 push-pull output, then input with pull-up and pull-down.
    w(GPIOC, 0x4444_4434);
    w(GPIOC + 0x10, 1 << 1);
    let hi = r(GPIOC + 8) >> 1 & 1;
    w(GPIOC + 0x14, 1 << 1);
    let lo = r(GPIOC + 8) >> 1 & 1;
    put(id::GPIO_OUT, hi << 4 | lo);
    w(GPIOC, 0x4444_4484);
    w(GPIOC + 0x10, 1 << 1);
    let up = r(GPIOC + 8) >> 1 & 1;
    w(GPIOC + 0x10, 1 << 17);
    let down = r(GPIOC + 8) >> 1 & 1;
    put(id::GPIO_PULL, up << 4 | down);
}

fn nested_interrupts() {
    irq_prio(6, 0xFF);
    put(id::PRIO, r(0xE000_E404) >> 16 & 0xFF);
    irq_prio(6, 0x80);
    irq_prio(7, 0x40);
    irq_prio(9, 0xC0);
    irq_on(6);
    irq_on(7);
    irq_on(9);
    // Line 0 from PB0, rising: the output pin itself makes the edge.
    w(AFIO + 8, 1);
    w(EXTI, 1 << 0 | 1 << 1 | 1 << 3);
    w(EXTI + 8, 1);
    w(GPIOB, 0x4444_4443);
    // Held off by BASEPRI = 0x80 first.
    unsafe { asm!("msr basepri, {}", in(reg) 0x80u32) }
    w(GPIOB + 0x10, 1);
    sync();
    put(id::BASEPRI, get(id::NEST_LOG) << 8 | r(0xE000_E200) >> 6 & 1);
    unsafe { asm!("msr basepri, {}", in(reg) 0u32) }
    sync();
    w(EXTI + 8, 0);
}

fn timer_interrupts() {
    // 1000 updates of 10 us each would take too long on 8 MHz: 5 of 100
    // timer clocks.
    w(TIMER2 + 0x28, 0);
    w(TIMER2 + 0x2C, 99);
    w(TIMER2 + 0x0C, 1);
    irq_on(29);
    w(TIMER2, 1);
    wait_result(0, id::TIMER_IRQS, 5);
    w(TIMER2, 0);
    w(TIMER2 + 0x0C, 0);
}

static mut COPY: [u32; 4] = [0; 4];
static SOURCE: [u16; 4] = [0x1111, 0x2222, 0x3333, 0x4444];

fn dma_copy() {
    // Channel 0: 16-bit source, 32-bit destination, memory to memory.
    let c = DMA0 + 8;
    w(c + 4, 4);
    w(c + 8, at(addr_of!(SOURCE)));
    w(c + 12, at(addr_of!(COPY)));
    w(c, 1 << 14 | 2 << 10 | 1 << 8 | 1 << 7 | 1 << 6 | 1);
    wait(1, DMA0, 2, 2);
    let d = at(addr_of!(COPY));
    put(id::M2M, (0..4).fold(0, |a, i| a.wrapping_mul(3).wrapping_add(r(d + 4 * i))));
    w(c, 0);
    w(DMA0 + 4, 0xF);
}

fn crc() {
    w(CRC + 8, 1);
    w(CRC, 0x1234_5678);
    w(CRC, 0x9ABC_DEF0);
    put(id::CRC, r(CRC));
}

static HELLO: [u8; 12] = *b"GD32 probe\r\n";

/// USART0: transmit by DMA0 channel 3, receive four bytes by interrupt.
fn usart(baud: u32) {
    w(GPIOA + 4, 0x4444_44B4 | 4 << 8);
    w(USART0 + 8, baud);
    w(USART0 + 0x14, 1 << 7);
    irq_on(37);
    irq_on(14);
    w(USART0 + 0x0C, 1 << 13 | 1 << 5 | 1 << 3 | 1 << 2);
    let c = DMA0 + 8 + 20 * 3;
    w(c + 4, HELLO.len() as u32);
    w(c + 8, USART0 + 4);
    w(c + 12, at(addr_of!(HELLO)));
    w(c, 1 << 7 | 1 << 4 | 1 << 1 | 1);
    wait(2, c + 4, 0xFFFF, 0);
    wait(3, USART0, 1 << 6, 1 << 6);
    wait_result(4, id::UART_RX, u32::from_be_bytes(*b"ping"));
    w(c, 0);
    w(USART0 + 0x14, 0);
}

fn flash() {
    // Locked: CTL does not take the bits.
    w(FMC + 0x10, 2);
    put(id::FLASH_LOCKED, r(FMC + 0x10));
    w(FMC + 4, 0x4567_0123);
    w(FMC + 4, 0xCDEF_89AB);
    let t = systick();
    w(FMC + 0x10, 2);
    w(FMC + 0x14, PAGE);
    w(FMC + 0x10, 2 | 1 << 6);
    wait(5, FMC + 0x0C, 1, 0);
    put(id::FLASH_ERASE_CYCLES, elapsed(t));
    put(id::FLASH_ERASED, r(PAGE) & r(PAGE + 0x7FC));
    w(FMC + 0x0C, 1 << 5);
    // Halfwords, the width both families have.
    w(FMC + 0x10, 1);
    let t = systick();
    w16(PAGE, 0x5678);
    wait(6, FMC + 0x0C, 1, 0);
    put(id::FLASH_WORD_CYCLES, elapsed(t));
    w16(PAGE + 2, 0x1234);
    wait(6, FMC + 0x0C, 1, 0);
    put(id::FLASH_HALF, r(PAGE));
    put(id::FLASH_STAT, r(FMC + 0x0C));
    w(FMC + 0x0C, 1 << 5);
    // Over data: refused.
    w16(PAGE, 0x0001);
    wait(6, FMC + 0x0C, 1, 0);
    put(id::FLASH_PGERR, r(FMC + 0x0C) << 16 | r(PAGE) & 0xFFFF);
    w(FMC + 0x0C, 0x34);
    #[cfg(not(feature = "shared"))]
    {
        // Word programming.
        w(PAGE + 4, 0xCAFE_F00D);
        wait(6, FMC + 0x0C, 1, 0);
        put(id::FLASH_WORD, r(PAGE + 4));
        w(FMC + 0x0C, 1 << 5);
    }
    w(FMC + 0x10, 1 << 7);
}

/// SPI1 master, two polled bytes.
fn spi() {
    w(GPIOB + 4, 0xB4B3_4444);
    w(GPIOB + 0x14, 1 << 12);
    w(SPI1, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2 | 1 << 3);
    let mut got = 0;
    for b in [0xA5u32, 0x3C] {
        wait(7, SPI1 + 8, 2, 2);
        w(SPI1 + 0x0C, b);
        wait(7, SPI1 + 8, 1, 1);
        got = got << 8 | r(SPI1 + 0x0C) & 0xFF;
    }
    wait(7, SPI1 + 8, 1 << 7, 0);
    put(id::SPI, got << 8 | r(SPI1 + 8));
}

// ---- GD32F303 only ---------------------------------------------------------

#[cfg(not(feature = "shared"))]
mod gd32 {
    use super::*;

    const ADC0: u32 = 0x4001_2400;
    const TIMER0: u32 = 0x4001_2C00;
    const TIMER5: u32 = 0x4000_1000;
    const USART2: u32 = 0x4000_4800;
    const I2C0: u32 = 0x4000_5400;
    const PMU: u32 = 0x4000_7000;
    const BKP: u32 = 0x4000_6C00;
    const RTC: u32 = 0x4000_2800;
    const FWDGT: u32 = 0x4000_3000;
    const WWDGT: u32 = 0x4000_2C00;

    /// 120 MHz: HXTAL 8 MHz / 2 x 30; APB1 60 MHz, ADC 20 MHz.
    pub fn clocks() {
        put(gid::DENSITY, r(0x1FFF_F7E0));
        put(gid::RESET_CAUSE, r(RCU + 0x24) >> 26);
        w(RCU + 0x24, 1 << 24);
        // High-driver mode, as the manual asks above 84 MHz.
        w(RCU + 0x1C, 1 << 28 | 1 << 27);
        set(PMU, 1 << 16);
        wait(8, PMU + 4, 1 << 16, 1 << 16);
        set(PMU, 1 << 17);
        wait(8, PMU + 4, 1 << 17, 1 << 17);
        set(RCU, 1 << 16);
        wait(9, RCU, 1 << 17, 1 << 17);
        let cfg = 13 << 18 | 1 << 27 | 1 << 17 | 1 << 16 | 4 << 8 | 2 << 14;
        w(RCU + 4, cfg);
        set(RCU, 1 << 24);
        wait(10, RCU, 1 << 25, 1 << 25);
        w(RCU + 4, cfg | 2);
        wait(11, RCU + 4, 0xC, 0x8);
        put(gid::CLOCK, r(RCU + 4));
        put(gid::CLOCK2, r(RCU));
        // DMA0, SRAM, FMC, CRC; all of APB2 up to USART0; APB1 blocks.
        w(RCU + 0x14, 0x14 | 1 << 6 | 1);
        w(RCU + 0x18, 1 << 14 | 1 << 11 | 1 << 9 | 7 << 2 | 1);
        w(RCU + 0x1C, 1 << 28 | 1 << 27 | 1 << 21 | 1 << 18 | 1 << 14 | 1 << 11 | 1 << 4 | 2);
        // The bit-band alias of APB2EN bit 11 (TIMER0).
        put(gid::BITBAND, r(0x4200_0000 + (0x2_1018 << 5) + (11 << 2)));
    }

    /// SysTick against 1 ms of TIMER5, which runs from the APB1 timer clock.
    pub fn systick_rate() {
        w(TIMER5 + 0x28, 119);
        w(TIMER5 + 0x2C, 999);
        w(TIMER5 + 0x14, 1);
        w(TIMER5 + 0x10, 0);
        w(TIMER5, 1);
        let t = systick();
        wait(12, TIMER5 + 0x10, 1, 1);
        put(id::SYSTICK, elapsed(t));
        w(TIMER5, 0);
    }

    // EXTI2: EXC_RETURN and FPCCR.LSPACT are taken before any FP
    // instruction, then the handler overwrites every FP register.
    global_asm!(
        ".global exti2",
        ".thumb_func",
        "exti2:",
        "ldr r1, ={r}",
        "str lr, [r1, #{lr}]",
        "movw r0, #0xEF34",
        "movt r0, #0xE000",
        "ldr r2, [r0]",
        "and r2, r2, #1",
        "str r2, [r1, #{act}]",
        "vmov.f32 s0, #1.0",
        "ldr r2, [r0]",
        "and r2, r2, #1",
        "str r2, [r1, #{after}]",
        "vpush {{d8-d15}}",
        "vmov.f32 s1, #2.5",
        "vadd.f32 s2, s0, s1",
        "vstr s2, [r1, #{sum}]",
        "vmov.f32 s0, #-1.0",
        ".irp n, 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31",
        "vmov.f32 s\\n, s0",
        ".endr",
        "mov r2, #0",
        "vmsr fpscr, r2",
        "vpop {{d8-d15}}",
        "movw r0, #0x0414",
        "movt r0, #0x4001",
        "mov r2, #4",
        "str r2, [r0]",
        "dsb",
        "bx lr",
        ".ltorg",
        r = sym R,
        lr = const gid::FPU_LR * 4,
        act = const gid::FPU_LSPACT * 4,
        after = const gid::FPU_AFTER * 4,
        sum = const gid::FPU_SUM * 4,
    );

    /// The FP registers and FPSCR of the interrupted code survive.
    pub fn fpu_context() {
        static mut OUT: [u32; 32] = [0; 32];
        let mut input = [0u32; 32];
        for (i, v) in input.iter_mut().enumerate() {
            *v = 0x4100_0000 + 0x1357 * i as u32;
        }
        irq_prio(8, 0x20);
        irq_on(8);
        set(EXTI, 1 << 2);
        let fpscr: u32;
        unsafe {
            asm!(
                "vldmia {i}, {{s0-s31}}",
                "vmsr fpscr, {rz}",
                "str {line}, [{swi}]",
                "dsb",
                "isb",
                "nop",
                "vstmia {o}, {{s0-s31}}",
                "vmrs {f}, fpscr",
                "vmsr fpscr, {zero}",
                i = in(reg) input.as_ptr(),
                o = in(reg) addr_of_mut!(OUT),
                rz = in(reg) 0x00C0_0000u32, // round towards zero
                line = in(reg) 1u32 << 2,
                swi = in(reg) EXTI + 0x10,
                zero = in(reg) 0u32,
                f = out(reg) fpscr,
                out("d0") _, out("d1") _, out("d2") _, out("d3") _,
                out("d4") _, out("d5") _, out("d6") _, out("d7") _,
                out("d8") _, out("d9") _, out("d10") _, out("d11") _,
                out("d12") _, out("d13") _, out("d14") _, out("d15") _,
            );
        }
        let o = at(addr_of!(OUT));
        let bad = (0..32).filter(|&i| r(o + 4 * i) != input[i as usize]).count();
        put(gid::FPU_BAD, bad as u32);
        put(gid::FPU_FPSCR, fpscr);
    }

    /// 20 kHz, 37.5 % on PA6 (TIMER2) and 50 kHz, 25 % on PA8 (TIMER0).
    pub fn pwm() {
        w(GPIOA, 0x4B44_4444);
        w(GPIOA + 4, r(GPIOA + 4) & !0xF | 0xB);
        for (t, psc, car, cv) in [(TIMER2, 5, 999, 375), (TIMER0, 0, 2399, 600)] {
            w(t + 0x28, psc);
            w(t + 0x2C, car);
            w(t + 0x34, cv);
            w(t + 0x18, 6 << 4 | 1 << 3);
            w(t + 0x20, 1);
            w(t + 0x14, 1);
            if t == TIMER0 {
                w(t + 0x44, 1 << 15);
            }
            w(t, 1 << 7 | 1);
        }
    }

    static mut RX: [u8; 8] = [0; 8];

    /// USART2 receives by DMA0 channel 2 until the line goes idle.
    pub fn usart2_dma() {
        let c = DMA0 + 8 + 20 * 2;
        w(c + 4, 8);
        w(c + 8, USART2 + 4);
        w(c + 12, at(addr_of!(RX)));
        w(c, 1 << 7 | 1);
        w(USART2 + 8, 521);
        w(USART2 + 0x14, 1 << 6);
        w(USART2 + 0x0C, 1 << 13 | 1 << 2);
        wait(13, USART2, 1 << 4, 1 << 4);
        let b = at(addr_of!(RX));
        put(gid::UART2_DMA, r(b));
        put(gid::UART2_DMA + 1, r(b + 4));
        put(gid::UART2_LEFT, r(c + 4));
        w(c, 0);
        w(USART2 + 0x0C, 0);
    }

    fn i2c_address(b: u32) {
        set(I2C0, 1 << 8);
        wait(14, I2C0 + 0x14, 1, 1);
        w(I2C0 + 0x10, b);
        wait(15, I2C0 + 0x14, 1 << 1, 1 << 1);
    }
    fn i2c_send(b: u32) {
        wait(16, I2C0 + 0x14, 1 << 7, 1 << 7);
        w(I2C0 + 0x10, b);
    }
    fn i2c_pointer(p: u32) {
        i2c_address(0x50 << 1);
        r(I2C0 + 0x18);
        i2c_send(p);
        wait(17, I2C0 + 0x14, 1 << 2, 1 << 2);
    }

    static mut BUF: [u32; 4] = [0; 4];

    /// I2C0, 400 kHz, against a register file at 0x50.
    pub fn i2c() {
        w(GPIOB, 0xFF44_4443);
        w(I2C0 + 4, 60);
        w(I2C0 + 0x1C, 1 << 15 | 50);
        w(I2C0 + 0x20, 19);
        w(I2C0, 1);
        // Three registers from 4 on.
        i2c_pointer(4);
        for b in [0xC1, 0xC2, 0xC3] {
            i2c_send(b);
        }
        wait(17, I2C0 + 0x14, 1 << 2, 1 << 2);
        // One byte.
        i2c_pointer(5);
        w(I2C0, 1);
        i2c_address(0x50 << 1 | 1);
        r(I2C0 + 0x18);
        w(I2C0, 1 | 1 << 9);
        wait(18, I2C0 + 0x14, 1 << 6, 1 << 6);
        put(gid::I2C_ONE, r(I2C0 + 0x10));
        wait(19, I2C0, 1 << 9, 0);
        // Two bytes with POAP.
        i2c_pointer(6);
        w(I2C0, 1 | 1 << 11);
        i2c_address(0x50 << 1 | 1);
        r(I2C0 + 0x18);
        wait(18, I2C0 + 0x14, 1 << 2, 1 << 2);
        w(I2C0, 1 | 1 << 11 | 1 << 9);
        let a = r(I2C0 + 0x10);
        put(gid::I2C_TWO, a << 8 | r(I2C0 + 0x10));
        wait(19, I2C0, 1 << 9, 0);
        // Six by DMA0 channel 6, the last one not acknowledged.
        w(I2C0, 1);
        i2c_pointer(3);
        let c = DMA0 + 8 + 20 * 6;
        w(c + 4, 6);
        w(c + 8, I2C0 + 0x10);
        w(c + 12, at(addr_of!(BUF)));
        w(c, 1 << 7 | 1);
        w(I2C0 + 4, 60 | 1 << 12 | 1 << 11);
        w(I2C0, 1 | 1 << 10);
        i2c_address(0x50 << 1 | 1);
        r(I2C0 + 0x18);
        wait(20, DMA0, 1 << 25, 1 << 25);
        w(I2C0, 1 | 1 << 9);
        wait(19, I2C0, 1 << 9, 0);
        w(I2C0 + 4, 60);
        w(c, 0);
        let b = at(addr_of!(BUF));
        put(gid::I2C_DMA, r(b));
        put(gid::I2C_DMA + 1, r(b + 4));
        // Nobody at 0x51.
        set(I2C0, 1 << 8);
        wait(14, I2C0 + 0x14, 1, 1);
        w(I2C0 + 0x10, 0x51 << 1);
        wait(15, I2C0 + 0x14, 1 << 10, 1 << 10);
        put(gid::I2C_AERR, r(I2C0 + 0x14));
        w(I2C0 + 0x14, 0);
        w(I2C0, 1 | 1 << 9);
        wait(19, I2C0, 1 << 9, 0);
    }

    static PATTERN: [u8; 16] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];

    /// SPI1 at 30 MHz with DMA0 channels 3 (receive) and 4 (transmit),
    /// then one 16-bit frame.
    pub fn spi_dma() {
        let b = at(addr_of!(BUF));
        let (rx, tx) = (DMA0 + 8 + 20 * 3, DMA0 + 8 + 20 * 4);
        w(DMA0 + 4, 0xFF << 12);
        w(SPI1, 0);
        w(SPI1 + 4, 3);
        for (c, m, dir) in [(rx, b, 0), (tx, at(addr_of!(PATTERN)), 1 << 4)] {
            w(c, 0);
            w(c + 4, 16);
            w(c + 8, SPI1 + 0x0C);
            w(c + 12, m);
            w(c, 1 << 7 | dir | 1);
        }
        w(SPI1, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2);
        wait(21, DMA0, 1 << 13, 1 << 13);
        for i in 0..4 {
            put(gid::SPI_DMA + i, r(b + 4 * i as u32));
        }
        w(rx, 0);
        w(tx, 0);
        w(SPI1, 0);
        w(SPI1 + 4, 0);
        w(SPI1, 1 << 11 | 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2);
        w(SPI1 + 0x0C, 0x1234);
        wait(7, SPI1 + 8, 1, 1);
        put(gid::SPI16, r(SPI1 + 0x0C));
        w(GPIOB + 0x10, 1 << 12);
    }

    /// ADC0: calibration, then channels 1, 10, 17 by DMA0 channel 0.
    pub fn adc() {
        let on = 7 << 17 | 1 << 20 | 1 << 23 | 1 << 8 | 1;
        w(GPIOA, r(GPIOA) & !0xF0);
        w(GPIOC, 0x4444_4440);
        w(ADC0 + 8, on);
        let t = systick();
        while elapsed(t) < 2 * 14 * 6 {}
        w(ADC0 + 8, on | 1 << 3);
        wait(22, ADC0 + 8, 1 << 3, 0);
        let t = systick();
        w(ADC0 + 8, on | 1 << 2);
        wait(22, ADC0 + 8, 1 << 2, 0);
        put(gid::ADC_CALIB, elapsed(t));
        w(ADC0 + 4, 1 << 8);
        w(ADC0 + 0x0C, 7 << 21); // channel 17: 239.5 cycles
        w(ADC0 + 0x2C, 2 << 20);
        w(ADC0 + 0x34, 1 | 10 << 5 | 17 << 10);
        let b = at(addr_of!(BUF));
        w(b + 4, 0);
        let c = DMA0 + 8;
        w(DMA0 + 4, 0xF);
        w(c + 4, 3);
        w(c + 8, ADC0 + 0x4C);
        w(c + 12, b);
        w(c, 1 << 10 | 1 << 8 | 1 << 7 | 1);
        w(ADC0 + 8, on | 1 << 22);
        wait(23, DMA0, 2, 2);
        put(gid::ADC, r(b));
        put(gid::ADC + 1, r(b + 4));
        w(ADC0 + 8, 0);
    }

    pub extern "C" fn rtc_alarm() {
        w(EXTI + 0x14, 1 << 17);
        put(gid::RTC_ALARMS, get(gid::RTC_ALARMS) + 1);
    }

    /// RTC on IRC40K, 1 kHz; alarm at 105 through EXTI line 17.
    pub fn rtc() {
        set(PMU, 1 << 8);
        w(BKP + 4, 0x4D47);
        set(RCU + 0x24, 1);
        wait(24, RCU + 0x24, 2, 2);
        w(RCU + 0x20, 1 << 15 | 2 << 8);
        w(RTC + 4, 0);
        wait(25, RTC + 4, 1 << 3, 1 << 3);
        wait(26, RTC + 4, 1 << 5, 1 << 5);
        w(RTC + 4, 1 << 4);
        w(RTC + 8, 0);
        w(RTC + 0xC, 39);
        w(RTC + 0x18, 0);
        w(RTC + 0x1C, 100);
        w(RTC + 0x20, 0);
        w(RTC + 0x24, 105);
        w(RTC + 4, 0);
        wait(26, RTC + 4, 1 << 5, 1 << 5);
        set(EXTI + 8, 1 << 17);
        set(EXTI, 1 << 17);
        irq_on(41);
        wait_result(27, gid::RTC_ALARMS, 1);
        put(gid::RTC_CNT, r(RTC + 0x18) << 16 | r(RTC + 0x1C));
    }

    pub extern "C" fn wwdgt() {
        w(WWDGT + 8, 0);
        put(gid::WWDGT_EWI, r(WWDGT) & 0x7F);
        // Refresh inside the window, and take no further warning.
        w(WWDGT, 1 << 7 | 0x7F);
        w(0xE000_E180, 1);
    }

    /// The early warning of the window watchdog, then the free watchdog
    /// ends the first run. 0x7F at PCLK1/4096/8: 34 ms to the reset, the
    /// free watchdog's 12.8 ms come first.
    pub fn watchdogs() -> ! {
        irq_on(0);
        w(WWDGT + 4, 3 << 7 | 1 << 9 | 0x7F);
        w(WWDGT, 1 << 7 | 0x43);
        wait_result(28, gid::WWDGT_EWI, 0x40);
        w(FWDGT, 0x5555);
        w(FWDGT + 4, 1);
        w(FWDGT + 8, 63);
        w(FWDGT, 0xCCCC);
        w(id_mark(), 0x600D_0001);
        loop {}
    }
    fn id_mark() -> u32 {
        at(addr_of!(R))
    }

    /// After the watchdog reset.
    pub fn second_run() -> ! {
        put(gid::RESET_CAUSE + 64, r(RCU + 0x24) >> 26);
        w(RCU + 0x1C, 1 << 28 | 1 << 27);
        put(gid::BKP, r(BKP + 4));
        put(id::MARK, 0x600D_0002);
        loop {}
    }

    extern "C" {
        pub fn exti2();
    }
}

#[no_mangle]
extern "C" fn main() -> ! {
    #[cfg(not(feature = "shared"))]
    if get(id::MARK) == 0x600D_0001 {
        gd32::second_run();
    }
    for i in 0..128 {
        put(i, 0);
    }
    #[cfg(not(feature = "shared"))]
    gd32::clocks();
    #[cfg(feature = "shared")]
    {
        w(RCU + 0x14, 0x14 | 1 << 6 | 1);
        w(RCU + 0x18, 1 << 14 | 7 << 2 | 1);
        w(RCU + 0x1C, 1 << 14 | 2);
    }
    w(0xE000_E014, 0xFF_FFFF);
    w(0xE000_E018, 0);
    w(0xE000_E010, 5);
    #[cfg(not(feature = "shared"))]
    gd32::systick_rate();
    gpio();
    nested_interrupts();
    timer_interrupts();
    dma_copy();
    crc();
    usart(if cfg!(feature = "shared") { 69 } else { 1042 });
    flash();
    spi();
    #[cfg(not(feature = "shared"))]
    {
        gd32::fpu_context();
        gd32::pwm();
        gd32::usart2_dma();
        gd32::i2c();
        gd32::spi_dma();
        gd32::adc();
        gd32::rtc();
        gd32::watchdogs();
    }
    #[cfg(feature = "shared")]
    {
        put(id::MARK, 0x600D_0002);
        loop {}
    }
}

// ---- startup ----------------------------------------------------------------

global_asm!(
    ".section .text.Reset, \"ax\"",
    ".global Reset",
    ".thumb_func",
    "Reset:",
    // CP10 and CP11 full access (no effect on a core without the FPU).
    "movw r0, #0xED88",
    "movt r0, #0xE000",
    "ldr r1, [r0]",
    "orr r1, r1, #0xF00000",
    "str r1, [r0]",
    "dsb",
    "isb",
    "ldr r0, =_sbss",
    "ldr r1, =_ebss",
    "movs r2, #0",
    "1: cmp r0, r1",
    "itt lo",
    "strlo r2, [r0], #4",
    "blo 1b",
    "ldr r0, =_sdata",
    "ldr r1, =_edata",
    "ldr r3, =_sidata",
    "2: cmp r0, r1",
    "ittt lo",
    "ldrlo r2, [r3], #4",
    "strlo r2, [r0], #4",
    "blo 2b",
    "bl main",
    "udf #0",
    ".ltorg",
);

extern "C" {
    fn Reset() -> !;
    static _stack_top: u32;
}

#[derive(Clone, Copy)]
union Vector {
    sp: *const u32,
    f: unsafe extern "C" fn(),
    never: extern "C" fn() -> !,
    reset: unsafe extern "C" fn() -> !,
}
unsafe impl Sync for Vector {}

#[link_section = ".vectors"]
#[used]
static VECTORS: [Vector; 16 + 60] = {
    let mut v = [Vector { never: fault }; 16 + 60];
    v[0] = Vector { sp: addr_of!(_stack_top) };
    v[1] = Vector { reset: Reset };
    v[16 + 6] = Vector { f: exti0 };
    v[16 + 7] = Vector { f: exti1 };
    v[16 + 9] = Vector { f: exti3 };
    v[16 + 14] = Vector { f: dma0_ch3 };
    v[16 + 29] = Vector { f: timer2 };
    v[16 + 37] = Vector { f: usart0 };
    #[cfg(not(feature = "shared"))]
    {
        v[16] = Vector { f: gd32::wwdgt };
        v[16 + 8] = Vector { f: gd32::exti2 };
        v[16 + 41] = Vector { f: gd32::rtc_alarm };
    }
    v
};

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    fault()
}
