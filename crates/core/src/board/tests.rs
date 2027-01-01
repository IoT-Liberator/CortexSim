//! The board interface against the chips.
//!
//! New code of this repository.

use super::{Board, NoUarts};
use crate::chip::{RTL8762CMF, STM32F412RE};
use crate::mcu::Mcu;
use crate::soc::Context;
use crate::system::System;
use crate::test_util::machine::{r, run, w};

#[test]
fn a_driven_pin_reads_back_on_each_family_s_pins() {
    for chip in [&STM32F412RE, &RTL8762CMF] {
        let sys = System::new_chip(chip);
        let board: &dyn Context = &sys;
        assert!(!board.pin_level(0, 5), "{}", chip.name);
        board.drive_pin(0, 5, Some(true));
        assert!(board.pin_level(0, 5), "{}", chip.name);
        board.drive_pin(0, 5, None);
        assert!(!board.pin_level(0, 5), "{}", chip.name);
    }
}

#[test]
fn a_pin_the_rtl8762c_does_not_have_changes_nothing() {
    let sys = System::new_chip(&RTL8762CMF);
    for pin in [32, 40, 255] {
        sys.drive_pin(0, pin, Some(true));
        assert!(!sys.pin_level(0, pin), "{pin}");
        assert!((0..32).all(|p| !sys.pin_level(0, p)), "{pin} drove another pin");
    }
}

#[test]
fn time_is_the_cycles_under_the_clocks() {
    let sys = System::new_chip(&STM32F412RE);
    sys.advance_instruction_count(16_000);
    assert_eq!(sys.cycle(), 16_000);
    assert_eq!(sys.now_ps(), 1_000_000_000, "1 ms at 16 MHz");
    assert_eq!(sys.ps(16_000), sys.now_ps());
    assert_eq!(sys.cycle_at_ps(1_000_000_000), 16_000);
}

#[test]
fn uarts_the_board_cannot_reach_are_an_error_not_a_loss() {
    let rtl = System::new_chip(&RTL8762CMF);
    assert_eq!(rtl.uart_send(0, 0x4001_1000, b"x"), Err(NoUarts));
    assert_eq!(rtl.uart_take_sent(), Err(NoUarts));
    let st = System::new_chip(&STM32F412RE);
    assert_eq!(st.uart_take_sent(), Ok(Vec::new()));
}

/// With nothing attached, SPI reads all ones and no I2C address answers.
#[test]
fn a_bus_with_no_device_attached_reads_ones_and_nacks() {
    const SPI1: u32 = 0x4001_3000;
    const I2C1: u32 = 0x4000_5400;
    let mut m = Mcu::new(&STM32F412RE);
    let mut img = Vec::new();
    img.extend(0x2000_1000u32.to_le_bytes());
    img.extend(0x0800_0009u32.to_le_bytes());
    img.extend([0xFE, 0xE7]); // b .
    m.load(&img, 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    w(&m, 0x4002_3844, 1 << 12); // SPI1EN
    w(&m, 0x4002_3840, 1 << 21); // I2C1EN

    w(&m, SPI1, 0x344); // MSTR, SSM, SSI, SPE
    w(&m, SPI1 + 0x0C, 0x5A);
    run(&mut m, 1_000);
    assert_eq!(r(&m, SPI1 + 8) & 1, 1, "RXNE");
    assert_eq!(r(&m, SPI1 + 0x0C), 0xFF);

    w(&m, I2C1 + 4, 16);
    w(&m, I2C1 + 0x1C, 80);
    w(&m, I2C1 + 0x20, 17);
    w(&m, I2C1, 1);
    w(&m, I2C1, 1 | 1 << 8); // START
    run(&mut m, 2_000);
    assert_eq!(r(&m, I2C1 + 0x14) & 1, 1, "SB");
    w(&m, I2C1 + 0x10, 0xA0);
    run(&mut m, 2_000);
    assert_eq!(r(&m, I2C1 + 0x14) & (1 << 10 | 2), 1 << 10, "AF and no ADDR");
}
