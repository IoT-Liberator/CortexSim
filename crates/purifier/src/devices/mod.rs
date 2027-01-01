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

pub use cortexsim_devices::{clrc663, ee24, led_digits, ntag213, pms, sgp30, sht3x, sht4x, ssd1320, ssd1327, switch, uart_peer};
pub use cortexsim_devices::{Clrc663, Device, Ee24, Io, LedDigits, Ntag, NtagConfig, Password, Pms, PwmOut, Sgp30, Sht3x, Sht4x, Ssd1320, Ssd1327, UartPeer};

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

/// A filter's tag as the purifiers carry it: pages from 4 on need the
/// password to read and to write, and PACK is 80 80.
pub fn filter_tag(uid: [u8; 7], password: Password) -> Ntag {
    Ntag::new(uid, password, NtagConfig { auth0: 4, access: 0x80, pack: [0x80, 0x80] })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_filter_tag_is_protected_from_page_4() {
        let t = filter_tag([4, 1, 2, 3, 4, 5, 6], Password::Any);
        assert_eq!(t.pages[ntag213::PAGE_CFG0], [0x04, 0x00, 0x00, 0x04]);
        assert_eq!(t.pages[ntag213::PAGE_ACCESS], [0x80, 0x05, 0x00, 0x00]);
        assert_eq!(t.pack, [0x80, 0x80]);
    }
}
