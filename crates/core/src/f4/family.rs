//! The STM32F4 as a family.
//!
//! New code of this repository.

use crate::chip::{ChipDesc, Family};
use crate::family::{Descriptor, Policies};
use crate::peripherals::Peripherals;

pub(crate) struct Stm32F4;

impl Descriptor for Stm32F4 {
    fn identity(&self) -> Family {
        Family::Stm32F4
    }

    fn policies(&self, _chip: &ChipDesc) -> Policies {
        Policies { merged_store_is_word: true, deep_sleep_stops_clocks: true, ..Policies::PLAIN }
    }

    /// The clock enable registers out of reset gate the models.
    fn bus_built(&self, ps: &Peripherals) {
        let enr = super::rcc::Rcc::new();
        for i in 0..5 {
            ps.chip_gates(0, i, enr.enr(i as usize));
        }
    }
}
