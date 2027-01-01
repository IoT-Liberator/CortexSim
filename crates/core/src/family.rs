//! What tells one chip family from another. Each family declares its
//! [`Descriptor`] in its own module: the identity, what the chip is like out
//! of reset and its [`Policies`]. The registry here, [`of`], is the place
//! that names them all.
//!
//! New code of this repository.

use crate::chip::{ChipDesc, Family, Model, PeriphDesc, Region};
use crate::peripherals::{Peripheral, Peripherals};
use crate::st::{Hooks, PortState};
use crate::system::System;

#[cfg(test)]
mod tests;

/// How a chip behaves where families differ, read once when the bus is built
/// and kept beside it.
#[derive(Clone, Copy)]
pub struct Policies {
    /// A byte or halfword store to a peripheral reaches its model as it is,
    /// without being merged into a word first.
    pub narrow_stores_reach_model: bool,
    /// A sub-word store merged into a word is given to the model as a word.
    pub merged_store_is_word: bool,
    /// The bit-band alias of SRAM exists.
    pub has_sram_bitband: bool,
    /// An access to unmapped memory is reported by its first byte, not by its
    /// last one.
    pub unmapped_reported_by_first_byte: bool,
    /// A CPU store into system memory goes through the flash controller.
    pub sysmem_stores_go_to_flash_controller: bool,
    /// Deep sleep enters stop or standby.
    pub deep_sleep_stops_clocks: bool,
    /// A timer with a zero reload value keeps counting steps.
    pub timers_run_with_zero_reload: bool,
    /// Refuses accesses to core addresses the part is not known to have:
    /// (address, value written) and true when refused.
    pub core_refusal: Option<fn(&System, u32, Option<u32>) -> bool>,
    /// (base, size) of a mask ROM without content: a fetch from it enters the
    /// host.
    pub host_rom: Option<(u32, u32)>,
}

impl Policies {
    /// What a bus without a chip description has, and what a family starts
    /// from.
    pub const PLAIN: Policies = Policies {
        narrow_stores_reach_model: false,
        merged_store_is_word: false,
        has_sram_bitband: true,
        unmapped_reported_by_first_byte: false,
        sysmem_stores_go_to_flash_controller: false,
        deep_sleep_stops_clocks: false,
        timers_run_with_zero_reload: false,
        core_refusal: None,
        host_rom: None,
    };
}

/// A chip family. It holds no state: that belongs to the instance.
pub(crate) trait Descriptor: Sync {
    fn identity(&self) -> Family;

    fn policies(&self, chip: &ChipDesc) -> Policies;

    /// Memory regions besides the main flash and RAM.
    fn regions(&self) -> &'static [Region] {
        &[]
    }

    /// Names of the DMA controllers.
    fn dma_names(&self) -> [&'static str; 2] {
        ["DMA1", "DMA2"]
    }

    /// Name of the flash controller.
    fn flash_name(&self) -> &'static str {
        "FLASH"
    }

    /// What the family hears of the shared pins and EXTI lines.
    fn st_hooks(&self) -> Hooks {
        Hooks::default()
    }

    /// Pin state of port `port` out of reset.
    fn port_reset_state(&self, port: u8) -> PortState {
        crate::st::gpio::reset_state(port)
    }

    /// Set what is not zero in the shared state out of reset, before the
    /// models are built.
    fn power_on(&self, _ps: &Peripherals) {}

    /// What the family puts around a model of one of its windows.
    fn adapt(&self, _d: &PeriphDesc, _chip: &'static ChipDesc, model: Box<dyn Peripheral>) -> Box<dyn Peripheral> {
        model
    }

    /// The bus is complete.
    fn bus_built(&self, _ps: &Peripherals) {}
}

/// The registry of the families.
pub(crate) fn of(family: Family) -> &'static dyn Descriptor {
    match family {
        Family::Stm32F4 => &crate::f4::Stm32F4,
        Family::Stm32F0 => &crate::f0::Stm32F0,
        Family::Gd32F30x => &crate::gd32f30x::Gd32F30x,
        Family::Rtl8762c => &crate::rtl8762c::Rtl8762c,
    }
}

/// The block lists of the families, for what is done with any block.
impl Model {
    /// Order of a system reset: timers first, so their pins stop before the
    /// GPIO ports return to inputs; the clock controller last, so the other
    /// models see the reset clock tree only after their own reset.
    pub fn reset_order(&self) -> u8 {
        match self {
            Model::St(b) => b.reset_order(),
            Model::F4(b) => b.reset_order(),
            Model::F0(k) => k.reset_order(),
            Model::Gd32F30x(b) => b.reset_order(),
            Model::Rtl(_) => 1,
        }
    }

    /// The model of the window `d` of `chip`, for the bus `ps`.
    pub(crate) fn build(self, d: &PeriphDesc, chip: &'static ChipDesc, ps: &Peripherals) -> Box<dyn Peripheral> {
        match self {
            Model::St(b) => b.build(d, chip.idcode, ps.policies.timers_run_with_zero_reload),
            Model::F4(b) => b.build(d),
            Model::F0(k) => crate::f0::build(k, d, chip),
            Model::Gd32F30x(b) => crate::gd32f30x::build(b, d, chip),
            Model::Rtl(k) => crate::rtl8762c::build(k, d, &ps.rtl),
        }
    }
}
