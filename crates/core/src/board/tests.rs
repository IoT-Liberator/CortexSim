//! The board interface against the chips.
//!
//! New code of this repository.

use super::{Board, NoUarts};
use crate::chip::{RTL8762CMF, STM32F412RE};
use crate::soc::Context;
use crate::system::System;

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
