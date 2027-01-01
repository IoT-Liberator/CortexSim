//! What tells one chip family from another. Each family declares its
//! [`Descriptor`] in its own module: the identity, what the chip is like out
//! of reset and its [`Policies`]. The registry here, [`of`], is the place
//! that names them all.
//!
//! New code of this repository.

use crate::board::Pins;
use crate::chip::{ChipDesc, Family, Model, PeriphDesc, Region};
use crate::peripherals::{Peripheral, Peripherals};
#[cfg(feature = "st")]
use crate::st::{Hooks, PortState};
use crate::system::System;

// They compare the families with one another.
#[cfg(all(test, feature = "stm32f4", feature = "stm32f0", feature = "gd32f30x", feature = "rtl8762c"))]
mod tests;

/// How a chip behaves where families differ, read once when the bus is built
/// and kept beside it. [`Policies::PLAIN`] holds the default of each field,
/// which a bus without a chip description keeps; a family's descriptor
/// changes what its parts do otherwise.
#[derive(Clone, Copy)]
pub struct Policies {
    /// A byte or halfword store to a peripheral reaches its model as it is.
    /// Off (default): it is merged into a word first. On: STM32F030,
    /// RTL8762CMF.
    pub narrow_stores_reach_model: bool,
    /// A sub-word store merged into a word is given to the model as a word,
    /// not with the size of the store. Off (default). On: STM32F412.
    pub merged_store_is_word: bool,
    /// The bit-band alias of SRAM exists. On (default): STM32F412, GD32F30x,
    /// the F103. Off: STM32F030, a Cortex-M0 without bit-banding, and
    /// RTL8762CMF, where the option is unknown.
    pub has_sram_bitband: bool,
    /// An access to unmapped memory is reported by its first byte. Off
    /// (default): by its last one. On: RTL8762CMF.
    pub unmapped_reported_by_first_byte: bool,
    /// A CPU store into system memory goes through the flash controller. Off
    /// (default). On: GD32F30x.
    pub sysmem_stores_go_to_flash_controller: bool,
    /// The STM32F4's stop and standby modes are modelled: deep sleep enters
    /// them by PWR_CR, only the RTC and the IWDG run on, and a wake-up
    /// restarts the clocks. Off (default): deep sleep is a sleep like any
    /// other. On: STM32F412.
    pub models_stop_mode: bool,
    /// A timer with a zero reload value keeps counting steps. Off (default).
    /// On: GD32F30x.
    pub timers_run_with_zero_reload: bool,
    /// Refuses accesses to core addresses the part is not known to have:
    /// (address, value written) and true when refused. None (default).
    /// Set: RTL8762CMF.
    pub core_refusal: Option<fn(&System, u32, Option<u32>) -> bool>,
    /// (base, size) of a mask ROM without content: a fetch from it enters the
    /// host. None (default). Set: RTL8762CMF.
    pub host_rom: Option<(u32, u32)>,
    /// How a board reaches the pins. None, inert (default). The ST ports:
    /// STM32F412, STM32F030, GD32F30x. RTL8762CMF: its own GPIO block.
    pub pins: &'static Pins,
    /// The chip has the ST-lineage USARTs, which a board reaches. Off
    /// (default): the F103 without a description and RTL8762CMF. On:
    /// STM32F412, STM32F030, GD32F30x.
    pub board_uarts: bool,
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
        models_stop_mode: false,
        timers_run_with_zero_reload: false,
        core_refusal: None,
        host_rom: None,
        pins: &Pins::INERT,
        board_uarts: false,
    };
}

/// A chip family. It holds no state: that belongs to the instance.
pub(crate) trait Descriptor: Sync {
    fn identity(&self) -> &'static Family;

    fn policies(&self) -> Policies;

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
    #[cfg(feature = "st")]
    fn st_hooks(&self) -> Hooks {
        Hooks::default()
    }

    /// Pin state of port `port` out of reset.
    #[cfg(feature = "st")]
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
pub(crate) fn of(family: &Family) -> &'static dyn Descriptor {
    match *family {
        #[cfg(feature = "stm32f4")]
        Family::Stm32F4 => &crate::f4::Stm32F4,
        #[cfg(feature = "stm32f0")]
        Family::Stm32F0 => &crate::f0::Stm32F0,
        #[cfg(feature = "gd32f30x")]
        Family::Gd32F30x => &crate::gd32f30x::Gd32F30x,
        #[cfg(feature = "rtl8762c")]
        Family::Rtl8762c => &crate::rtl8762c::Rtl8762c,
        #[cfg(test)]
        Family::Bare => &crate::chip::bare::Bare,
        #[cfg(test)]
        Family::BareM0 => &crate::chip::bare::BareM0,
    }
}

/// The block lists of the families, for what is done with any block. This
/// stays on [`Model`], not on the descriptor: a model names its block list,
/// not its family (the ST blocks serve several), so a descriptor would have to
/// refuse the other lists at run time where this match is checked when built.
impl Model {
    /// Order of a system reset: timers first, so their pins stop before the
    /// GPIO ports return to inputs; the clock controller last, so the other
    /// models see the reset clock tree only after their own reset.
    pub fn reset_order(&self) -> u8 {
        match *self {
            #[cfg(feature = "st")]
            Model::St(b) => b.reset_order(),
            #[cfg(feature = "stm32f4")]
            Model::F4(b) => b.reset_order(),
            #[cfg(feature = "stm32f0")]
            Model::F0(k) => k.reset_order(),
            #[cfg(feature = "gd32f30x")]
            Model::Gd32F30x(b) => b.reset_order(),
            #[cfg(feature = "rtl8762c")]
            Model::Rtl(_) => 1,
        }
    }

    /// The model of the window `d` of `chip`, for the bus `ps`.
    pub(crate) fn build(self, d: &PeriphDesc, chip: &'static ChipDesc, ps: &Peripherals) -> Box<dyn Peripheral> {
        // Which of them a model takes depends on the families built in.
        let _ = (d, chip, ps);
        match self {
            #[cfg(feature = "st")]
            Model::St(b) => b.build(d, chip.idcode, ps.policies.timers_run_with_zero_reload),
            #[cfg(feature = "stm32f4")]
            Model::F4(b) => b.build(d),
            #[cfg(feature = "stm32f0")]
            Model::F0(k) => crate::f0::build(k, d, chip),
            #[cfg(feature = "gd32f30x")]
            Model::Gd32F30x(b) => crate::gd32f30x::build(b, d, chip),
            #[cfg(feature = "rtl8762c")]
            Model::Rtl(k) => crate::rtl8762c::build(k, d, &ps.rtl),
        }
    }
}
