//! The GD32F30x as a family.
//!
//! New code of this repository.

use crate::board::PORT_PINS;
use crate::chip::{ChipDesc, Family, PeriphDesc};
use crate::family::{Descriptor, Policies};
use crate::peripherals::{Peripheral, Peripherals};

pub(crate) struct Gd32F30x;

impl Descriptor for Gd32F30x {
    fn identity(&self) -> &'static Family {
        &Family::Gd32F30x
    }

    fn policies(&self) -> Policies {
        Policies { sysmem_stores_go_to_flash_controller: true, timers_run_with_zero_reload: true, board_uarts: true, pins: &PORT_PINS, ..Policies::PLAIN }
    }

    fn dma_names(&self) -> [&'static str; 2] {
        ["DMA0", "DMA1"]
    }

    fn flash_name(&self) -> &'static str {
        "FMC"
    }

    fn power_on(&self, ps: &Peripherals) {
        super::gpio::init(&ps.st, &ps.gd);
    }

    fn adapt(&self, d: &PeriphDesc, chip: &'static ChipDesc, model: Box<dyn Peripheral>) -> Box<dyn Peripheral> {
        super::adapt(d, chip, model)
    }
}
