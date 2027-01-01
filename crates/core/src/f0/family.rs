//! The STM32F0 as a family.
//!
//! New code of this repository.

use crate::board::PORT_PINS;
use crate::chip::Family;
use crate::family::{Descriptor, Policies};
use crate::peripherals::Peripherals;
use crate::st::{Hooks, PortState};

pub(crate) struct Stm32F0;

impl Descriptor for Stm32F0 {
    fn identity(&self) -> &'static Family {
        &Family::Stm32F0
    }

    fn policies(&self) -> Policies {
        // The models' bridge knows what a narrow write does.
        Policies { narrow_stores_reach_model: true, has_sram_bitband: false, board_uarts: true, pins: &PORT_PINS, ..Policies::PLAIN }
    }

    fn st_hooks(&self) -> Hooks {
        super::HOOKS
    }

    fn port_reset_state(&self, port: u8) -> PortState {
        super::gpio::reset_state(port)
    }

    fn power_on(&self, ps: &Peripherals) {
        ps.st.exti.borrow_mut().imr = super::exti::IMR_RESET;
        ps.soc.core.system_memory.set(super::flash::SYSMEM_BASE);
        ps.soc.core.options_base.set(super::flash::OPTIONS_BASE);
        ps.soc.core.options.set(Some(super::flash::OPTIONS_FACTORY));
    }
}
