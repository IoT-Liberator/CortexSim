//! What the ST-lineage families (STM32F4, STM32F0, GD32F30x) share. No code
//! here names a family; each model's header says whose register layout it
//! follows and who uses it.
//!
//! New code of this repository.

mod block;
mod clock;
pub mod dbgmcu;
pub mod dma;
pub mod exti;
pub mod gpio;
mod hub;
pub mod rtc;
pub mod signals;
pub mod tim;
pub mod usart;

pub use block::Block;
pub use clock::{ClockTree, Clocks, Domain};
pub use hub::{Hooks, StHub};

use crate::soc::device::I2cError;

/// Where the ST controllers, and the GD32's, note a bus error.
impl I2cError {
    #[cfg(any(feature = "stm32f4", feature = "gd32f30x"))]
    /// Set `BERR` or `ARLO` of a status register, `LOSTARB` on the GD32.
    pub(crate) fn note(self, status: &mut u32) {
        let bit = match self {
            Self::Misplaced => 8,
            Self::Arbitration => 9,
        };
        *status |= 1 << bit;
    }
}

pub const PORTS: usize = 8;

/// Pin state shared by the GPIO models, EXTI/SYSCFG and the board.
#[derive(Clone, Copy, Debug, Default)]
pub struct PortState {
    pub moder: u32,
    pub otyper: u32,
    pub ospeedr: u32,
    pub pupdr: u32,
    pub odr: u32,
    pub lckr: u32,
    /// Progress of the LCKR lock sequence (writes seen).
    pub lock_step: u8,
    pub afr: [u32; 2],
    /// Level driven from outside (the board), per pin; `ext_mask` says
    /// which pins are driven. Undriven inputs follow their pull (pull-down
    /// or floating read 0, pull-up reads 1).
    pub ext_level: u32,
    pub ext_mask: u32,
}

impl PortState {
    pub fn mode(&self, pin: u8) -> u32 {
        (self.moder >> (2 * pin)) & 3
    }
    /// The level the pin is at (what IDR reads).
    pub fn level(&self, pin: u8) -> bool {
        let bit = 1u32 << pin;
        match self.mode(pin) {
            // Analog: the Schmitt trigger is off and reads 0, pulls are
            // disconnected (RM0402 §7.3.12).
            3 => false,
            // Output: the pin follows ODR (push-pull) unless an open-drain
            // output is released and something outside drives it.
            1 => {
                if self.otyper & bit != 0 && self.odr & bit != 0 && self.ext_mask & bit != 0 {
                    self.ext_level & bit != 0
                } else {
                    self.odr & bit != 0
                }
            }
            _ => {
                if self.ext_mask & bit != 0 {
                    self.ext_level & bit != 0
                } else {
                    (self.pupdr >> (2 * pin)) & 3 == 1
                }
            }
        }
    }
    pub fn idr(&self) -> u32 {
        (0..16u8).fold(0, |a, p| a | (u32::from(self.level(p)) << p))
    }
}

/// EXTI controller state (lines 0..22 on the F412).
#[derive(Clone, Copy, Debug, Default)]
pub struct ExtiState {
    pub imr: u32,
    pub emr: u32,
    pub rtsr: u32,
    pub ftsr: u32,
    pub pr: u32,
    pub swier: u32,
}

/// The reset flags after another reset: they add up until firmware clears them, but a
/// power-on reset (bit 27 on every family) leaves only its own.
pub fn flags_after(kept: u32, new: u32) -> u32 {
    const POWER_ON: u32 = 1 << 27;
    if new & POWER_ON != 0 {
        new
    } else {
        kept | new
    }
}
