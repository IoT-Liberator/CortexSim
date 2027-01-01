//! The STM32F4 as a family.
//!
//! New code of this repository.

use crate::board::PORT_PINS;
use crate::chip::Family;
use crate::family::{Descriptor, Policies};
use crate::peripherals::Peripherals;

pub(crate) struct Stm32F4;

impl Descriptor for Stm32F4 {
    fn identity(&self) -> &'static Family {
        &Family::Stm32F4
    }

    fn policies(&self) -> Policies {
        Policies { merged_store_is_word: true, models_stop_mode: true, board_uarts: true, pins: &PORT_PINS, ..Policies::PLAIN }
    }

    /// The clock enable registers out of reset gate the models.
    fn bus_built(&self, ps: &Peripherals) {
        let enr = super::rcc::Rcc::new();
        for i in 0..5 {
            ps.chip_gates(0, i, enr.enr(i as usize));
        }
    }
}
