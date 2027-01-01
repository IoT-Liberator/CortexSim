//! The board interface against the chips.
//!
//! New code of this repository.

use super::Board;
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
fn time_is_the_cycles_under_the_clocks() {
    let sys = System::new_chip(&STM32F412RE);
    sys.advance_instruction_count(16_000);
    assert_eq!(sys.cycle(), 16_000);
    assert_eq!(sys.now_ps(), 1_000_000_000, "1 ms at 16 MHz");
    assert_eq!(sys.ps(16_000), sys.now_ps());
    assert_eq!(sys.cycle_at_ps(1_000_000_000), 16_000);
}
