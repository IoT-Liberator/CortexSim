//! The other end of the co-simulation protocol's tests, on an STM32F412RE
//! at its reset clock (HSI, 16 MHz). USART1 (PA9/PA10) runs at 115200 Bd.
//!
//! At start it sends `C` when SRAM holds no mark of an earlier run (a cold
//! start) or `W` when it does (a reset), and leaves the mark. Then it
//! answers each byte: `F` erases sector 4 and programs 16 bytes there, then
//! sends `f`; `P` sends the first of them; `X` reads an address no model
//! covers; `U` branches to an even address (ARM state, which the core has
//! not); `R` resets the chip; `D` sends the level of PB4 (the 3H's door) as
//! `0` or `1`; `L` puts `log` on USART2; any other byte comes back as it is.
#![no_std]
#![no_main]

use core::arch::asm;
use core::ptr::{read_volatile, write_volatile};

const RCC: u32 = 0x4002_3800;
const FLASH: u32 = 0x4002_3C00;
const GPIOA: u32 = 0x4002_0000;
const GPIOB: u32 = 0x4002_0400;
const USART1: u32 = 0x4001_1000;
const USART2: u32 = 0x4000_4400;
/// Sector 4.
const SECTOR: u32 = 0x0801_0000;
const MARK_AT: u32 = 0x2000_0100;
const MARK: u32 = 0x600D_CAFE;

fn w(a: u32, v: u32) {
    unsafe { write_volatile(a as *mut u32, v) }
}
fn r(a: u32) -> u32 {
    unsafe { read_volatile(a as *const u32) }
}

fn send(usart: u32, b: u8) {
    while r(usart) & 1 << 7 == 0 {}
    w(usart + 4, b as u32);
}
fn flash_ready() {
    while r(FLASH + 0x0C) & 1 << 16 != 0 {}
}

fn program() {
    w(FLASH + 4, 0x4567_0123);
    w(FLASH + 4, 0xCDEF_89AB);
    // SER, sector 4, then STRT.
    w(FLASH + 0x10, 1 << 1 | 4 << 3);
    w(FLASH + 0x10, 1 << 16 | 1 << 1 | 4 << 3);
    flash_ready();
    // PG, a byte at a time.
    w(FLASH + 0x10, 1);
    for i in 0..16u32 {
        unsafe { write_volatile((SECTOR + i) as *mut u8, 0xA0 | i as u8) };
        flash_ready();
    }
    w(FLASH + 0x10, 1 << 31);
}

#[no_mangle]
extern "C" fn Reset() -> ! {
    w(RCC + 0x30, r(RCC + 0x30) | 3); // GPIOA, GPIOB
    w(RCC + 0x44, 1 << 4); // USART1
    w(RCC + 0x40, 1 << 17); // USART2
    // PA2, PA9, PA10: alternate function 7.
    w(GPIOA, r(GPIOA) | 2 << 4 | 2 << 18 | 2 << 20);
    w(GPIOA + 0x20, 7 << 8);
    w(GPIOA + 0x24, 7 << 4 | 7 << 8);
    // PB4 is NJTRST out of reset: make it an input.
    w(GPIOB, r(GPIOB) & !(3 << 8));
    for u in [USART1, USART2] {
        w(u + 8, 139);
        w(u + 0x0C, 1 << 13 | 1 << 3 | 1 << 2);
    }
    send(USART1, if r(MARK_AT) == MARK { b'W' } else { b'C' });
    w(MARK_AT, MARK);
    loop {
        while r(USART1) & 1 << 5 == 0 {}
        let b = r(USART1 + 4) as u8;
        match b {
            b'F' => {
                program();
                send(USART1, b'f');
            }
            b'P' => send(USART1, unsafe { read_volatile(SECTOR as *const u8) }),
            b'X' => {
                r(0x3000_0000);
            }
            b'U' => unsafe { asm!("bx {}", in(reg) 0x0800_0100) },
            b'R' => {
                w(0xE000_ED0C, 0x05FA_0004);
                loop {}
            }
            b'D' => send(USART1, b'0' + (r(GPIOB + 0x10) >> 4 & 1) as u8),
            b'L' => b"log".iter().for_each(|&c| send(USART2, c)),
            _ => send(USART1, b),
        }
    }
}

#[link_section = ".vectors"]
#[used]
static VECTORS: [unsafe extern "C" fn() -> !; 1] = [Reset];

core::arch::global_asm!(".section .vectors.sp, \"a\"", ".word 0x20008000");

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
