//! Helpers of the F0 model tests: a chip spinning in place, driven through
//! its bus as the core would.

use crate::chip::STM32F030C8;
use crate::mcu::{Mcu, Stop};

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

pub fn r(m: &Mcu, a: u32) -> u32 {
    m.sys.p.read(&m.sys, a, 4)
}
pub fn w(m: &Mcu, a: u32, v: u32) {
    m.sys.p.write(&m.sys, a, 4, v)
}
pub fn run(m: &mut Mcu, cycles: u64) {
    let until = m.now() + cycles;
    assert_eq!(m.run_until(until, &mut |_, _| Ok(None)), Stop::Reached);
}
pub fn errors(m: &Mcu) -> Vec<u32> {
    m.sys.strict.errors.borrow().iter().map(|e| e.addr).collect()
}
#[track_caller]
pub fn assert_clean(m: &Mcu) {
    assert!(errors(m).is_empty(), "strict errors at {:x?}", errors(m));
}
pub fn pending(m: &Mcu, irq: i32) -> bool {
    m.sys.p.nvic.borrow().is_pending(irq)
}
