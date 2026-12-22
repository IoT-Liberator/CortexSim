//! Probe firmware for the RTL8762C models: drives each modelled block the
//! way a driver would and leaves what it measured in RAM (`slots.rs`). It
//! judges nothing; the expectations are in
//! crates/core/tests/rtl8762c_probe.rs.
//!
//! It has never run on the chip and would not work there as it is: no
//! clock is enabled and no pad assigned, because how is not known (see
//! docs/chips/RTL8762C.md). The block addresses are unconfirmed as well.
#![no_std]
#![no_main]

mod slots;
use slots::*;

use core::arch::asm;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

const GPIO: u32 = 0x4000_1000;
const TIM: u32 = 0x4000_2000;
const SPI0: u32 = 0x4001_3000;
const I2C0: u32 = 0x4001_5000;
const GDMA: u32 = 0x4002_7000;
const SYSTICK: u32 = 0xE000_E010;
const NVIC_ISER: u32 = 0xE000_E100;
const NVIC_IPR: u32 = 0xE000_E400;

fn rd(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}
fn wr(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn put(slot: u32, v: u32) {
    wr(REPORT + 4 * slot, v)
}
fn step(n: u32) {
    put(STEP, n)
}
/// Wait for `f`, for a bounded number of polls.
fn wait(f: impl Fn() -> bool) {
    for _ in 0..100_000u32 {
        if f() {
            return;
        }
    }
    put(TIMEOUTS, rd(REPORT + 4 * TIMEOUTS) + 1);
}
const fn tim(n: u32) -> u32 {
    TIM + 0x14 * n
}
/// Ticks of timer 7, which runs freely from the start.
fn now() -> u32 {
    !rd(tim(7) + 4)
}

// ---- interrupt handlers ----------------------------------------------------

static TICKS: AtomicU32 = AtomicU32::new(0);
static EDGES_4: AtomicU32 = AtomicU32::new(0);
static EDGES_14: AtomicU32 = AtomicU32::new(0);
static T2: AtomicU32 = AtomicU32::new(0);
static T4: AtomicU32 = AtomicU32::new(0);
static T5: AtomicU32 = AtomicU32::new(0);
static DMA0: AtomicU32 = AtomicU32::new(0);

fn inc(c: &AtomicU32) {
    c.store(c.load(Relaxed) + 1, Relaxed);
}
extern "C" fn unexpected() -> ! {
    step(rd(REPORT + 4 * STEP) | 0x8000_0000);
    loop {}
}
extern "C" fn systick() {
    inc(&TICKS);
}
extern "C" fn gpio4() {
    wr(GPIO + 0x4C, 1 << PIN_OWN_LINE);
    inc(&EDGES_4);
}
extern "C" fn gpio_group2() {
    if rd(GPIO + 0x40) & 1 << PIN_GROUP != 0 {
        wr(GPIO + 0x4C, 1 << PIN_GROUP);
        inc(&EDGES_14);
    }
}
extern "C" fn timer2() {
    rd(tim(2) + 0xC);
    inc(&T2);
}
/// One line for four timers: the status register tells which.
extern "C" fn timers4_7() {
    let s = rd(TIM + 0xA0);
    for (n, c) in [(4, &T4), (5, &T5)] {
        if s & 1 << n != 0 {
            rd(tim(n) + 0xC);
            inc(c);
        }
    }
}
extern "C" fn gdma0() {
    wr(GDMA + 0x338, 1);
    inc(&DMA0);
}

#[link_section = ".vectors"]
#[used]
#[no_mangle]
static VECTORS: [unsafe extern "C" fn(); 47] = {
    let bad = unsafe { core::mem::transmute::<extern "C" fn() -> !, unsafe extern "C" fn()>(unexpected) };
    let mut v = [bad; 47];
    v[0] = start;
    v[14] = systick;
    v[15 + 4] = timer2;
    v[15 + 8] = timers4_7;
    v[15 + 9] = gpio4;
    v[15 + 20] = gdma0;
    v[15 + 27] = gpio_group2;
    v
};

unsafe extern "C" fn start() {
    // The compiler may use the FPU anywhere, so turn it on first.
    wr(0xE000_ED88, 0xF << 20);
    asm!("dsb", "isb");
    main()
}

// ---- steps -------------------------------------------------------------------

#[inline(never)]
fn core_and_memory() {
    step(1);
    put(CPUID, rd(0xE000_ED00));
    put(VTOR, rd(0xE000_ED08));
    let x = f32::from_bits(core::hint::black_box(0x4049_0FDB)); // pi
    put(FPU, (x * x).to_bits());
    wr(NVIC_IPR, 0xFFFF_FFFF);
    put(IPR, rd(NVIC_IPR));
    wr(NVIC_IPR, 0);
    // The header, past the cache.
    put(UNCACHED, rd(IMAGE + 0x0100_0000));

    step(2);
    let f: extern "C" fn(u32, u32, u32, u32, u32) -> u32 = unsafe { core::mem::transmute(ROM_FN | 1) };
    put(ROM_RESULT, f(1, 2, 3, 4, 5));

    step(3);
    wr(SYSTICK + 4, 4_000 - 1);
    let t = now();
    wr(SYSTICK, 7);
    wait(|| TICKS.load(Relaxed) >= 5);
    put(SYSTICK_TICKS, now().wrapping_sub(t));
    wr(SYSTICK, 0);
}

#[inline(never)]
fn pins() {
    step(4);
    let ins = 1 << PIN_OWN_LINE | 1 << PIN_GROUP;
    wr(GPIO, 0);
    wr(GPIO + 0x04, 1 << PIN_OUT);
    wr(GPIO + 0x38, ins); // edges
    wr(GPIO + 0x3C, ins); // rising
    wr(GPIO + 0x4C, ins);
    wr(GPIO + 0x34, !ins);
    wr(GPIO + 0x30, ins);
    for n in 1..=3 {
        wr(GPIO, 1 << PIN_OUT);
        wait(|| EDGES_4.load(Relaxed) == n && EDGES_14.load(Relaxed) == n);
        wr(GPIO, 0);
        wait(|| rd(GPIO + 0x50) & ins == 0);
    }
    put(PIN_EDGES_4, EDGES_4.load(Relaxed));
    put(PIN_EDGES_14, EDGES_14.load(Relaxed));
    put(PIN_RAW_END, rd(GPIO + 0x44));
}

#[inline(never)]
fn timers() {
    step(5);
    let periodic = |n: u32, ticks: u32| {
        wr(tim(n) + 8, 0);
        wr(tim(n), ticks - 1);
        wr(tim(n) + 8, 3);
    };
    let t = now();
    periodic(2, 2_000);
    wait(|| T2.load(Relaxed) >= 20);
    put(TIM2_TICKS, now().wrapping_sub(t));
    wr(tim(2) + 8, 0);
    step(6);
    periodic(4, 3_000);
    periodic(5, 1_000);
    wait(|| T4.load(Relaxed) >= 4);
    wr(tim(4) + 8, 0);
    wr(tim(5) + 8, 0);
    put(TIM4_IRQS, T4.load(Relaxed));
    put(TIM5_IRQS, T5.load(Relaxed));
}

fn i2c_target(addr: u32) {
    wr(I2C0 + 0x6C, 0);
    wr(I2C0 + 0x04, addr);
    wr(I2C0 + 0x6C, 1);
}

#[inline(never)]
fn i2c() {
    step(7);
    wr(I2C0 + 0x6C, 0);
    wr(I2C0, 1 << 6 | 1 << 5 | 2 << 1 | 1); // master, fast mode
    wr(I2C0 + 0x1C, 37); // 400 kHz from 40 MHz
    wr(I2C0 + 0x20, 59);
    wr(I2C0 + 0x30, 0);
    i2c_target(0x50);
    // Register address, then four bytes. Never more than two commands or
    // bytes in a queue, for its length is not known.
    let t = now();
    let room = || wait(|| rd(I2C0 + 0x74) == 0);
    wr(I2C0 + 0x10, 0x10);
    let mut v = 0;
    for n in 0..4 {
        room();
        let first = if n == 0 { 1 << 10 } else { 0 };
        let last = if n == 3 { 1 << 9 } else { 0 };
        wr(I2C0 + 0x10, 1 << 8 | first | last);
        wait(|| rd(I2C0 + 0x78) != 0);
        v = v << 8 | rd(I2C0 + 0x10);
    }
    wait(|| rd(I2C0 + 0x34) & 1 << 9 != 0);
    put(I2C_TICKS, now().wrapping_sub(t));
    put(I2C_READ, v);
    put(I2C_RAW, rd(I2C0 + 0x34));
    rd(I2C0 + 0x40);

    step(8);
    i2c_target(0x23); // nobody
    wr(I2C0 + 0x10, 1 << 9);
    wait(|| rd(I2C0 + 0x34) & 1 << 9 != 0);
    put(I2C_ABORT, rd(I2C0 + 0x80) | rd(I2C0 + 0x34) << 16);
    rd(I2C0 + 0x40);
}

fn spi(mode: u32, frames: u32) {
    wr(SPI0 + 0x08, 0);
    wr(SPI0 + 0x2C, 0);
    wr(SPI0, mode << 8 | 7);
    wr(SPI0 + 0x04, frames - 1);
    wr(SPI0 + 0x14, 40); // 1 MHz
    wr(SPI0 + 0x10, 0);
    wr(SPI0 + 0x08, 1);
}

#[inline(never)]
fn spi_flash_id() {
    step(9);
    spi(3, 3); // send, then receive three frames
    wr(SPI0 + 0x60, 0x9F);
    let t = now();
    wr(SPI0 + 0x10, 1);
    let mut v = 0;
    for _ in 0..3 {
        wait(|| rd(SPI0 + 0x28) & 8 != 0);
        v = v << 8 | rd(SPI0 + 0x60);
    }
    put(SPI_TICKS, now().wrapping_sub(t));
    put(SPI_ID, v);
    put(SPI_SR_END, rd(SPI0 + 0x28));
}

#[repr(C, align(4))]
struct Buf([u32; 16]);
static mut SRC: Buf = Buf([0; 16]);
static mut DST: Buf = Buf([0; 16]);

fn channel(n: u32, src: u32, dst: u32, ctl: u32, items: u32, cfg_hi: u32) {
    let c = GDMA + 0x58 * n;
    wr(c, src);
    wr(c + 0x08, dst);
    wr(c + 0x18, ctl);
    wr(c + 0x1C, items);
    wr(c + 0x40, 0);
    wr(c + 0x44, cfg_hi);
}

#[inline(never)]
fn dma() {
    step(10);
    let (src, dst) = (&raw mut SRC as u32, &raw mut DST as u32);
    for i in 0..16 {
        wr(src + 4 * i, 0x0302_0100 + i * 0x0404_0404);
    }
    wr(GDMA + 0x398, 1);
    wr(GDMA + 0x310, 0x101); // transfer interrupt of channel 0
    channel(0, src, dst, 1 | 2 << 1 | 2 << 4, 16, 0);
    wr(GDMA + 0x3A0, 0x101);
    wait(|| DMA0.load(Relaxed) == 1);
    let same = (0..16).filter(|i| rd(dst + 4 * i) == rd(src + 4 * i)).count();
    put(DMA_COPY, same as u32);

    step(11);
    spi(0, 1);
    wr(SPI0 + 0x4C, 3);
    channel(1, SPI0 + 0x60, dst, 2 << 20 | 2 << 9, 32, HS_RX << 7);
    channel(0, src, SPI0 + 0x60, 1 | 1 << 20 | 2 << 7, 32, HS_TX << 11);
    wr(GDMA + 0x3A0, 0x303);
    wr(SPI0 + 0x10, 1);
    wait(|| rd(GDMA + 0x3A0) == 0);
    put(DMA_IRQS, DMA0.load(Relaxed));
    put(DMA_RAW, rd(GDMA + 0x2C0));
    let good = (0..8).filter(|i| rd(dst + 4 * i) == !rd(src + 4 * i)).count();
    put(DMA_SPI, good as u32 | u32::from(rd(dst + 32) == rd(src + 32)) << 8);
}

fn main() {
    put(DONE, 1);
    put(TIMEOUTS, 0);
    // Free running, interrupt masked.
    wr(tim(7), !0);
    wr(tim(7) + 8, 1 << 2 | 1);
    wr(NVIC_ISER, 1 << 4 | 1 << 8 | 1 << 9 | 1 << 20 | 1 << 27);
    core_and_memory();
    pins();
    timers();
    i2c();
    spi_flash_id();
    dma();
    put(DONE, 2);
    loop {
        unsafe { asm!("wfi") }
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    unexpected()
}
