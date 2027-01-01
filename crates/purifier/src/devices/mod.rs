//! Board devices of the purifier boards. They live outside `cortexsim-core`
//! and see the chip only through its pins, buses and serial lines:
//!
//! - [`Device`] for anything that reacts to pin levels or waveforms or acts
//!   on its own at scheduled times (fan, switches, sensors on a UART);
//! - `cortexsim_core::f4::I2cDevice` / `SpiDevice` for bus targets.
//!
//! Times are picoseconds of virtual time (`Io::now_ps`).
//!
//! The component models come from `cortexsim-devices` and keep their names
//! here; this crate adds the devices of its own boards.

pub use cortexsim_devices::{clrc663, ee24, led_digits, pms, sgp30, sht3x, sht4x, ssd1320, ssd1327, switch, uart_peer};
pub use cortexsim_devices::{Clrc663, Device, Ee24, Io, LedDigits, Ntag, Password, Pms, PwmOut, Sgp30, Sht3x, Sht4x, Ssd1320, Ssd1327, UartPeer};

mod chime;
pub mod fan;
pub mod touch;
pub mod touch_keys;

/// The passive observer and the chime built on it.
pub mod pwm_out {
    pub use super::chime::Chime;
    pub use cortexsim_devices::pwm_out::PwmOut;
}

pub use chime::Chime;
pub use touch::Touch;
pub use touch_keys::TouchKeys;
