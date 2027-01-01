//! Board devices of the purifier boards. They live outside `cortexsim-core`
//! and see the chip only through its pins, buses and serial lines:
//!
//! - [`Device`] for anything that reacts to pin levels or waveforms or acts
//!   on its own at scheduled times (fan, switches, sensors on a UART);
//! - `cortexsim_core::soc::I2cDevice` / `SpiDevice` for bus targets.
//!
//! Times are picoseconds of virtual time (`Io::now_ps`).
//!
//! The component models come from `cortexsim-devices` and keep their names
//! here; this crate adds the devices of its own boards.

pub use cortexsim_devices::{clrc663, ee24, led_digits, ntag213, pms, sgp30, sht3x, sht4x, ssd1320, ssd1327, switch, uart_peer};
pub use cortexsim_devices::{Devices, Output, CubicAnswers, Clrc663, Device, Ee24, Io, LedDigits, Ntag, NtagConfig, Password, Pms, PmsConfig, PwmOut, RawSignals, Sgp30, Sht3x, Sht4x, Ssd1320, Ssd1327, UartPeer};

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

/// The particle sensor as the purifiers start with it: frames of kind
/// `header`, PM2.5 of 86, and the Cubic sensor's answers (version,
/// synthetic serial number, calibration 115).
pub fn particle_sensor(header: u8) -> PmsConfig {
    PmsConfig {
        header,
        pm25: 86,
        cubic: CubicAnswers {
            version: b"PM V3.01.1.01".to_vec(),
            serial: vec![0, 0, 0, 1, 0, 2, 0, 3, 0, 4],
            calibration: vec![115],
        },
        ..PmsConfig::default()
    }
}

/// The SHT3x as the purifiers start with it: 21.5 degC and 40 %RH.
pub fn climate_sht3x() -> Sht3x {
    let mut s = Sht3x::new();
    (s.temp_deci_c, s.rh_permille) = (215, 400);
    s
}

/// The SHT4x as the purifiers start with it: 22 degC and 47.8 %RH.
pub fn climate_sht4x() -> Sht4x {
    let mut s = Sht4x::new();
    (s.temp_deci_c, s.rh_permille) = (220, 478);
    s
}

/// The gas sensor as the purifiers start with it: 400 ppm and 0 ppb, a
/// constant hydrogen signal and an ethanol signal that falls by 100 per
/// measurement and starts over after 12 (the firmware repository's Renode
/// model).
pub fn gas_sensor() -> Sgp30 {
    let mut s = Sgp30::new();
    (s.eco2_ppm, s.tvoc_ppb) = (400, 0);
    s.raw = (0..12).map(|i| RawSignals { hydrogen: 12345, ethanol: 19500 - 100 * i }).collect();
    s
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

    #[test]
    fn the_gas_sensor_repeats_its_raw_signals_every_12() {
        let s = gas_sensor();
        assert_eq!((s.eco2_ppm, s.tvoc_ppb, s.raw.len()), (400, 0, 12));
        assert_eq!((s.raw[0].ethanol, s.raw[1].ethanol, s.raw[11].ethanol), (19500, 19400, 18400));
        assert!(s.raw.iter().all(|r| r.hydrogen == 12345));
    }

    #[test]
    fn the_particle_sensor_starts_at_86() {
        let p = Pms::new(6, 0, (0, 15), particle_sensor(0x44));
        let f = p.frame();
        assert_eq!((f[0], u16::from_be_bytes([f[6], f[7]])), (0x44, 86));
        assert_eq!(p.cubic.version, b"PM V3.01.1.01");
        assert_eq!((p.cubic.serial.len(), &p.cubic.calibration[..]), (10, &[115u8][..]));
    }
}
