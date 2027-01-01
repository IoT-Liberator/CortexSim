//! SHT4x temperature/humidity sensor (I2C 0x44) as far as a host uses it:
//! one-byte commands, one measurement per command (0xFD high, 0xF6 medium,
//! 0xE0 low precision), serial number (0x89) and soft reset (0x94). A read
//! before the measurement is over, or with nothing to read, is NACKed in
//! the address phase. Frames are T and RH, each big-endian with a CRC-8
//! (poly 0x31, init 0xFF); T = -45 + 175 x/65535, RH = -6 + 125 x/65535.
//!
//! The measurement times are the maxima of the Sensirion datasheet. The
//! heater commands are not modelled; the serial number is synthetic. The
//! consumer gives the bus address when it attaches the sensor.
//!
//! Scriptable: temperature, humidity (25.0 degC and 50.0 %RH until the
//! consumer says otherwise), `corrupt_crc`, `silent` (absent).

use super::sht3x::crc8;
use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;

pub struct Sht4x {
    pub temp_deci_c: i32,
    pub rh_permille: u32,
    pub corrupt_crc: bool,
    pub silent: bool,
    cmd: Vec<u8>,
    out: Vec<u8>,
    pos: usize,
    ready_ps: u64,
    // Observations.
    pub measurements: u64,
    pub frames_read: u64,
    pub nacked_reads: u64,
    pub unknown_commands: u64,
}

fn now_ps(sys: &System) -> u64 {
    sys.p.f4.ps(F4Hub::now(sys))
}

/// Words as Sensirion sensors send them: big-endian, each with its CRC.
pub fn words(w: &[u16]) -> Vec<u8> {
    w.iter().flat_map(|v| { let b = v.to_be_bytes(); [b[0], b[1], crc8(&b)] }).collect()
}

/// The raw word for `value` on a scale of `span` over 65535, rounded up so
/// a host that truncates gets the value back.
fn raw(value: i64, span: i64) -> u16 {
    ((value.max(0) * 65535 + span - 1) / span).min(65534) as u16
}

impl Sht4x {
    /// The supply was gone: nothing measured, no transfer under way. The
    /// values and the injected faults stay.
    pub fn power_cut(&mut self) {
        self.cmd.clear();
        self.out.clear();
        self.pos = 0;
        self.ready_ps = 0;
    }
    pub fn new() -> Self {
        Sht4x {
            temp_deci_c: 250,
            rh_permille: 500,
            corrupt_crc: false,
            silent: false,
            cmd: vec![],
            out: vec![],
            pos: 0,
            ready_ps: 0,
            measurements: 0,
            frames_read: 0,
            nacked_reads: 0,
            unknown_commands: 0,
        }
    }

    fn command(&mut self, now: u64) {
        let cmd = std::mem::take(&mut self.cmd);
        let (us, out) = match cmd[..] {
            [] => return,
            [c @ (0xFD | 0xF6 | 0xE0)] => {
                self.measurements += 1;
                let mut f = words(&[raw(self.temp_deci_c as i64 + 450, 1750), raw(self.rh_permille as i64 + 60, 1250)]);
                if self.corrupt_crc {
                    f[2] ^= 0xFF;
                    f[5] ^= 0xFF;
                }
                (match c { 0xFD => 8300, 0xF6 => 4500, _ => 1600 }, f)
            }
            // A synthetic serial number.
            [0x89] => (10, words(&[0x0001, 0x0002])),
            [0x94] => (1000, vec![]),
            _ => {
                self.unknown_commands += 1;
                return;
            }
        };
        self.ready_ps = now + us * 1_000_000;
        self.out = out;
        self.pos = 0;
    }
}

impl Default for Sht4x {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Sht4x {
    fn start(&mut self, sys: &System, read: bool) -> bool {
        let now = now_ps(sys);
        self.command(now);
        if self.silent {
            return false;
        }
        if read && (now < self.ready_ps || self.out.is_empty()) {
            self.nacked_reads += 1;
            return false;
        }
        self.frames_read += u64::from(read);
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        self.cmd.push(byte);
        !self.silent
    }
    fn read(&mut self, _sys: &System) -> u8 {
        let b = self.out.get(self.pos).copied().unwrap_or(0xFF);
        self.pos += 1;
        b
    }
    fn stop(&mut self, sys: &System) {
        self.command(now_ps(sys));
        if self.pos > 0 {
            // A result is read once.
            self.out.clear();
            self.pos = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_measurement_takes_its_time_and_is_read_once() {
        let mut s = Sht4x::new();
        (s.temp_deci_c, s.rh_permille) = (220, 478);
        s.cmd = vec![0xFD];
        s.command(1000);
        assert_eq!(s.ready_ps, 1000 + 8_300_000_000);
        assert_eq!(s.out, [0x62, 0x03, crc8(&[0x62, 0x03]), 0x6E, 0x2F, crc8(&[0x6E, 0x2F])]);
        // The conversion the hosts use gives the values back.
        let t = u16::from_be_bytes([s.out[0], s.out[1]]) as i64;
        assert_eq!(t * 1750 / 65535 - 450, 220);
        s.cmd = vec![0x20, 0x03];
        s.command(0);
        assert_eq!(s.unknown_commands, 1);
    }
}
