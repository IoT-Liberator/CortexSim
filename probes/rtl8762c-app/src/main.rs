//! An application for the RTL8762C models that starts as shipped ones do:
//! the boot code calls its entry function, which leaves two pointers for
//! the boot code to follow; tasks, queues, flash and pads come from
//! functions in ROM; UART0 receives by DMA and tells the end of a message
//! by a quiet line. Written for this repository. It has not run on a chip.
#![no_std]
#![no_main]
#![allow(unused_unsafe)]

mod plan;
use plan::*;

use core::arch::{asm, global_asm};
use core::mem::transmute;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

const UART: u32 = 0x4001_2000;
const GATES: u32 = 0x4000_0200;
const DMA: u32 = 0x4002_7000;
/// Channel 4.
const CH: u32 = DMA + 4 * 0x58;
const HANDSHAKE: u32 = 1;
const BLOCK: u32 = 64;
const FOREVER: u32 = u32::MAX;

fn rd(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}
fn wr(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn put(slot: u32, v: u32) {
    wr(REPORT + 4 * slot, v)
}
fn add(slot: u32, v: u32) {
    put(slot, rd(REPORT + 4 * slot).wrapping_add(v))
}

/// Address of a ROM function, found while compiling.
const fn rom(name: &str) -> usize {
    let (mut i, n) = (0, name.as_bytes());
    while i < FUNCTIONS.len() {
        let f = FUNCTIONS[i].0.as_bytes();
        let mut k = 0;
        while k < n.len() && k < f.len() && n[k] == f[k] {
            k += 1;
        }
        if k == n.len() && k == f.len() {
            return FUNCTIONS[i].1 as usize | 1;
        }
        i += 1;
    }
    panic!()
}
macro_rules! call {
    ($name:literal $(, $a:expr)*) => {{
        const F: usize = rom($name);
        let f: extern "C" fn($(call!(@ $a)),*) -> u32 = unsafe { transmute(F) };
        f($($a as u32),*)
    }};
    (@ $a:expr) => { u32 };
}

global_asm!(".section .entry,\"ax\"", ".global entry", ".thumb_func", "entry:", "ldr r0, =boot", "bx r0", ".ltorg");

// A direct call into the ROM, as linkers write them.
global_asm!(
    ".thumb_func", "made_up_directly:", "push {{r4, lr}}", "bl made_up", "pop {{r4, pc}}",
);
extern "C" {
    fn made_up_directly(a: u32, b: u32, c: u32) -> u32;
}

#[no_mangle]
extern "C" fn boot() {
    if call!("boot_mode_query") == 0 && rd(BOOT_FLAG) & 1 != 0 {
        wr(HOOK_START, start as *const () as u32);
        wr(HOOK_MAIN, main as *const () as u32);
    }
}

extern "C" {
    static data_from: u8;
    static mut data_start: u8;
    static data_end: u8;
    static mut bss_start: u8;
    static bss_end: u8;
}

static mut MAGIC: u32 = 0x1234_5678;
static mut SEM_FRAME: u32 = 0;
static mut SEM_NEVER: u32 = 0;
static mut QUEUE: u32 = 0;
static mut SMALL: u32 = 0;
static mut RECEIVED: [u8; BLOCK as usize] = [0; BLOCK as usize];
static mut LENGTH: u32 = 0;

extern "C" fn start() {
    unsafe {
        asm!("cpsid i");
        let (d, b) = (addr_of!(data_start) as u32, addr_of!(bss_start) as u32);
        call!("copy_bytes", d, addr_of!(data_from) as u32, addr_of!(data_end) as u32 - d);
        call!("zero_fill", b, addr_of!(bss_end) as u32 - b);
    }
    // Own handlers into the RAM table, where the entry is unused.
    let table = rd(0xE000_ED08);
    for (irq, f) in [(12, uart_irq as *const () as u32), (24, dma_irq as *const () as u32)] {
        if rd(table + 4 * (16 + irq)) == UNUSED_VECTOR {
            wr(table + 4 * (16 + irq), f);
        }
    }
}

extern "C" fn main() {
    call!("trace_log", 0x0ABC_0000u32, 0, 0);
    let mut w = 0u32;
    let (at, p) = (IMAGE + 0x400, addr_of_mut!(w) as u32);
    call!("flash_read", at, 4, p);
    put(STATE_FIRST, unsafe { read_volatile(&w) });
    if unsafe { read_volatile(&w) } == u32::MAX {
        unsafe { write_volatile(&mut w, 0x0F0F_0004) };
        call!("flash_write", at, 4, p);
    }
    put(STATE_AFTER, rd(at));
    put(MADE_UP, unsafe { made_up_directly(1, 2, 3) });
    unsafe {
        call!("semaphore_create", addr_of_mut!(SEM_FRAME) as u32, 0, 1);
        call!("semaphore_create", addr_of_mut!(SEM_NEVER) as u32, 0, 1);
    }
    let mut h = 0u32;
    call!("task_create", addr_of_mut!(h) as u32, c"app".as_ptr() as u32, app as *const () as u32, 7, 0x400, 2);
    call!("scheduler_start");
    put(MADE_UP, 0xBAD);
}

/// Work that keeps values in the high floating point registers across
/// whatever interrupts it.
fn float_check(seed: u32) {
    let (mut x, mut sum) = (seed as f32, 0.0f32);
    for _ in 0..50 {
        x += 1.0;
        sum += x;
    }
    if sum != 50.0 * seed as f32 + 1275.0 {
        add(FLOAT_ERRORS, 1);
    }
}

/// The more urgent task: owns the queues and waits in them.
extern "C" fn app(parameter: u32) {
    let file = c"main".as_ptr() as u32;
    unsafe {
        call!("queue_create", addr_of_mut!(QUEUE) as u32, 4, 8, file, 1);
        call!("queue_create", addr_of_mut!(SMALL) as u32, 1, 1, file, 2);
    }
    let mut n = [0u8; 4];
    let p = addr_of_mut!(n) as u32;
    put(NEVER_STORED, call!("nv_load", p, 0x10, 4));
    n[0] = n[0].wrapping_add(1);
    unsafe { write_volatile(p as *mut u8, n[0]) };
    call!("nv_store", p, 0x10, 4);
    put(BOOTS, rd(p));
    put(EMPTY, unsafe { call!("queue_receive", SMALL, p, 0, file, 3) });
    let mut h = 0u32;
    call!("task_create", addr_of_mut!(h) as u32, c"link".as_ptr() as u32, link as *const () as u32, 0, 0x600, 1);
    let mut item = [0u32; 2];
    let i = addr_of_mut!(item) as u32;
    loop {
        let got = unsafe { call!("queue_receive", QUEUE, i, FOREVER, file, 4) };
        add(ITEMS, got);
        add(ITEM_SUM, rd(i).wrapping_mul(parameter).wrapping_add(rd(i + 4)));
        float_check(rd(i));
    }
}

fn systick_now() -> u32 {
    // 40 MHz, one tick a millisecond, counting down.
    rd(0xE000_E018)
}

/// The other task: owns UART0 and echoes each message, every byte plus one.
extern "C" fn link(_: u32) {
    let file = c"main".as_ptr() as u32;
    unsafe { asm!("cpsie i") };
    float_check(3);
    // An item for the task that waits: it runs before the call returns.
    let item = [5u32, 6u32];
    unsafe { call!("queue_send", QUEUE, item.as_ptr() as u32, 0, file, 5) };
    put(PING, rd(REPORT + 4 * ITEM_SUM));
    let b = [1u8];
    unsafe {
        call!("queue_send", SMALL, b.as_ptr() as u32, 0, file, 6);
        put(FULL, call!("queue_send", SMALL, b.as_ptr() as u32, 0, file, 7));
        // Give up after 3 ms.
        put(TAKE_TIMEOUT, call!("semaphore_take", SEM_NEVER, 3));
    }
    put(TIMEOUT_TICKS, systick_now());
    call!("delay", 5);
    services();
    put(DELAY_TICKS, systick_now());

    for (pin, f) in [(26, 0x23), (27, 0x24)] {
        call!("pad_configure", pin, 1, 1, 1, 0, 1);
        call!("pin_function_select", pin, f);
    }
    uart_on();
    dma_on();
    for irq in [12u8, 24] {
        // Line, priority, enable; the order is this program's own.
        let r = [irq, 3, 1];
        call!("irq_configure", r.as_ptr() as u32);
    }
    loop {
        if unsafe { call!("semaphore_take", SEM_FRAME, FOREVER) } != 1 {
            add(REFUSED_WAIT, 1);
        }
        float_check(11);
        let n = unsafe { read_volatile(addr_of!(LENGTH)) };
        for i in 0..n {
            // At most ten bytes at a time, then wait until all are out.
            if i % 10 == 0 {
                while rd(UART + 0x14) & 0x40 == 0 {}
            }
            let b = unsafe { read_volatile((addr_of!(RECEIVED) as *const u8).add(i as usize)) };
            wr(UART + 0x24, u32::from(b.wrapping_add(1)));
        }
        add(FRAMES, 1);
    }
}

extern "C" fn on_timer(_: u32) {
    add(TIMER_RUNS, 1);
}
extern "C" fn on_event(a: u32, b: u32, c: u32, d: u32) {
    put(CALLED_WITH, a | b << 8 | c << 16 | d << 24);
}
fn services() {
    let (mut t, mut n) = (0u32, 0u32);
    let p = addr_of_mut!(t) as u32;
    call!("timer_create", p, c"second".as_ptr() as u32, 1, 10, 1, on_timer as *const () as u32);
    call!("timer_start", unsafe { read_volatile(&t) });
    call!("nameless_1", addr_of_mut!(n) as u32, 0, 1);
    put(SERVICE_NUMBER, unsafe { read_volatile(&n) });
    let m = call!("nameless_2", 0, 36, 0, 0);
    wr(m + 32, 0x55);
    put(MEMORY, m);
    put(CALLBACK, on_event as *const () as u32);
}

fn uart_on() {
    wr(GATES + 0x18, rd(GATES + 0x18) | 1);
    wr(GATES + 0x34, rd(GATES + 0x34) | 3);
    let set = |o: u32, v: u32| wr(UART + o, v);
    set(0x04, 0);
    rd(UART + 0x14);
    set(0x08, 6);
    set(0x0C, 0x80);
    set(0x20, 0xC << 4);
    set(0x1C, 0x252 << 16);
    set(0x00, 20);
    set(0x04, 0);
    set(0x0C, 1);
    set(0x08, 0x801);
    set(0x10, 0x22);
    set(0x28, 1 << 2 | 1 << 8);
    set(0x40, 1);
    idle_irq(true);
}
fn idle_irq(on: bool) {
    let set = |o: u32, v: u32| wr(UART + o, v);
    if on {
        set(0x20, rd(UART + 0x20) | 8);
        set(0x20, rd(UART + 0x20) & !8);
        set(0x48, rd(UART + 0x48) | 1);
    }
    let v = rd(UART + 0x40) & 0x7FFF_FFFF;
    set(0x40, v | u32::from(on) << 31);
}

fn dma_on() {
    wr(DMA + 0x398, 1);
    for k in 0..5 {
        wr(DMA + 0x338 + 8 * k, 1 << 4);
    }
    // Transfer and block interrupts, bit 4 with its write enable.
    wr(DMA + 0x310, 0x1010);
    wr(DMA + 0x318, 0x1010);
    wr(CH, UART + 0x24);
    arm();
}
/// Bytes from the fixed data register to rising addresses, single items.
fn arm() {
    wr(CH + 8, addr_of!(RECEIVED) as u32);
    wr(CH + 0x18, 1 | 2 << 9 | 2 << 20);
    wr(CH + 0x1C, BLOCK);
    wr(CH + 0x40, 0);
    wr(CH + 0x44, HANDSHAKE << 7);
    wr(DMA + 0x3A0, 0x1010);
}
fn disarm() {
    wr(DMA + 0x3A0, 0x1000);
    for k in 0..5 {
        wr(DMA + 0x338 + 8 * k, 1 << 4);
    }
}

extern "C" fn uart_irq() {
    if rd(UART + 0x44) & 1 == 0 {
        return;
    }
    idle_irq(false);
    wr(CH + 0x40, rd(CH + 0x40) | 1 << 8);
    let n = rd(CH + 0x1C) & 0xFFF;
    let mut polls = 0;
    while rd(CH + 0x40) & 7 != 7 && polls < 31 {
        polls += 1;
    }
    disarm();
    unsafe {
        write_volatile(addr_of_mut!(LENGTH), n);
        call!("semaphore_give", SEM_FRAME);
        // Give the same thing to nobody twice: it holds one at most.
        write_volatile(addr_of_mut!(MAGIC), n);
    }
    arm();
    idle_irq(true);
}
extern "C" fn dma_irq() {
    disarm();
    add(DMA_BLOCKS, 1);
    arm();
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    put(MADE_UP, 0xDEAD);
    loop {}
}
