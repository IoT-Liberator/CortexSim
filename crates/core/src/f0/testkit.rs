//! Helpers of the F0 model tests: a chip spinning in place, driven through
//! its bus as the core would.

use crate::chip::STM32F030C8;
use crate::mcu::Mcu;
pub use crate::test_util::machine::{errors, r, run, w};

pub const RCC_AHBENR: u32 = 0x4002_1014;
pub const RCC_APB2ENR: u32 = 0x4002_1018;
pub const RCC_APB1ENR: u32 = 0x4002_101C;

/// `b .` from a minimal vector table; strict errors are collected.
pub fn chip() -> Mcu {
    let mut m = Mcu::new(&STM32F030C8);
    let mut img = vec![];
    for x in [0x2000_1000u32, 0x0800_00C1] {
        img.extend(x.to_le_bytes());
    }
    img.resize(0xC0, 0);
    img.extend([0xFE, 0xE7]);
    m.load(&img, 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    m.stop_on_strict = false;
    m
}

/// All peripheral clocks on.
pub fn clocked() -> Mcu {
    let m = chip();
    w(&m, RCC_AHBENR, 0x005E_0055);
    w(&m, RCC_APB2ENR, 0x0047_5A01);
    w(&m, RCC_APB1ENR, 0x1062_4912);
    m
}

#[track_caller]
pub fn assert_clean(m: &Mcu) {
    assert!(errors(m).is_empty(), "strict errors at {:x?}", errors(m));
}
pub fn pending(m: &Mcu, irq: i32) -> bool {
    m.sys.p.nvic.borrow().is_pending(irq)
}
