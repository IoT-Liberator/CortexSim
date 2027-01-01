//! Models of components that sit around the chip, and generic instruments
//! ([`PwmOut`], [`UartPeer`]). What they are connected to and what they
//! report is the consumer's. They live outside `cortexsim-core` and see it
//! only through its pins, buses and serial lines:
//!
//! - [`Device`] for anything that reacts to pin levels or waveforms or acts
//!   on its own at scheduled times (switches, sensors on a UART), served
//!   together by [`Devices`];
//! - `cortexsim_core::soc::I2cDevice` / `SpiDevice` for bus targets.
//!
//! Times are picoseconds of virtual time (`Io::now_ps`).

use cortexsim_core::soc::{PinEvent, WaveEvent};
use cortexsim_core::board::Board;
use cortexsim_core::soc::Context;
use cortexsim_core::system::System;

pub mod clrc663;
pub mod driver;
pub mod ee24;
pub mod led_digits;
pub mod ntag213;
pub mod pms;
pub mod pwm_out;
pub mod sgp30;
pub mod sht3x;
pub mod sht4x;
pub mod ssd1320;
pub mod ssd1327;
pub mod switch;
pub mod trace;
pub mod uart_peer;

pub use clrc663::Clrc663;
pub use driver::{Devices, Output};
pub use ee24::Ee24;
pub use led_digits::LedDigits;
pub use ntag213::{Ntag, NtagConfig, Password};
pub use pms::{CubicAnswers, Pms, PmsConfig};
pub use pwm_out::PwmOut;
pub use sgp30::{RawSignals, Sgp30};
pub use sht3x::Sht3x;
pub use sht4x::Sht4x;
pub use ssd1320::Ssd1320;
pub use ssd1327::Ssd1327;
pub use trace::{record, wave_words, Trace};
pub use uart_peer::UartPeer;

/// What a device can do to the chip.
pub struct Io<'a> {
    pub sys: &'a System,
}

impl<'a> Io<'a> {
    pub fn new(sys: &'a System) -> Self {
        Io { sys }
    }
    /// Virtual time now.
    pub fn now_ps(&self) -> u64 {
        self.sys.now_ps()
    }
    /// Virtual time at a cycle.
    pub fn ps(&self, cycle: u64) -> u64 {
        self.sys.ps(cycle)
    }
    /// Drive a pin from outside (None: release it).
    pub fn drive(&self, port: u8, pin: u8, level: Option<bool>) {
        self.sys.drive_pin(port, pin, level);
    }
    /// The level a pin is at.
    pub fn level(&self, port: u8, pin: u8) -> bool {
        self.sys.pin_level(port, pin)
    }
    /// Start sending a byte into USART `index`'s receiver. Panics on a chip
    /// whose UARTs are not the ST-lineage ones: the board is wired wrong.
    pub fn uart_send(&self, index: usize, base: u32, byte: u8) {
        self.sys.uart_send(index, base, &[byte]).expect("the chip has ST-lineage USARTs");
    }
}

/// Anything that reacts to pins or serial lines, or acts at its own times.
pub trait Device {
    /// A pin changed level (cycle in the event).
    fn pin(&mut self, _io: &Io, _e: &PinEvent) {}
    /// A timer-capable pin changed what it carries.
    fn wave(&mut self, _io: &Io, _e: &WaveEvent) {}
    /// A byte the MCU finished sending on USART `index`.
    fn uart(&mut self, _io: &Io, _index: usize, _byte: u8, _cycle: u64) {}
    /// Next time the device wants to act, if any.
    fn next_ps(&self) -> Option<u64> {
        None
    }
    /// Act at `now_ps` (called once `next_ps()` is due).
    fn act(&mut self, _io: &Io, _now_ps: u64) {}
}
