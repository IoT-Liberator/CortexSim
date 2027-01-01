//! SGP30-type gas sensor (I2C 0x58): two-byte commands, answers in words
//! with a CRC-8 each. Modelled: serial number (0x3682), feature set
//! (0x202F), start (0x2003), air quality (0x2008), raw signals (0x2050),
//! absolute humidity (0x2061, CRC checked). While a
//! command runs, or with nothing to read, the device NACKs its address;
//! the run times are the maxima as recalled from the Sensirion datasheet
//! (not re-read for this model).
//!
//! The readings and the serial number ([`Sgp30::serial`]) are the
//! consumer's: the air quality pair
//! ([`Sgp30::eco2_ppm`], [`Sgp30::tvoc_ppb`]) and the raw signals
//! ([`Sgp30::raw`], one entry a measurement, in turn). Until
//! [`Sgp30::warmup_ms`] has passed since the start command (and before
//! one), the air quality answers are the datasheet's 400 ppm and 0 ppb.
//! Scriptable faults: `silent`, `corrupt_crc`.

use super::sht3x::crc8;
use super::sht4x::words;
use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;

/// The air quality answers while the sensor warms up (datasheet).
const WARMUP_ECO2_PPM: u16 = 400;
const WARMUP_TVOC_PPB: u16 = 0;

/// The two raw signals of one measurement.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RawSignals {
    pub hydrogen: u16,
    pub ethanol: u16,
}

pub struct Sgp30 {
    pub silent: bool,
    /// Every answered word carries a wrong CRC.
    pub corrupt_crc: bool,
    /// The three words of the serial number; 1, 2, 3 until the consumer
    /// sets them.
    pub serial: [u16; 3],
    /// Feature set word (product version 0x20: takes humidity commands).
    pub features: u16,
    /// The air quality answer after the warm-up.
    pub eco2_ppm: u16,
    pub tvoc_ppb: u16,
    /// What successive raw measurements answer, starting over after the
    /// last; empty: zeros.
    pub raw: Vec<RawSignals>,
    /// Warm-up after the start command (15 s in the datasheet; 0: none).
    pub warmup_ms: u64,
    /// When the start command was last received.
    started_ps: Option<u64>,
    cmd: Vec<u8>,
    out: Vec<u8>,
    pos: usize,
    busy_until_ps: u64,
    // Observations.
    pub measurements: u64,
    /// Accepted humidity commands, and the last value (8.8 g/m3).
    pub compensations: u64,
    pub humidity: u16,
    pub nacks: u64,
    pub crc_errors: u64,
    pub unknown_commands: u64,
}

fn now_ps(sys: &System) -> u64 {
    sys.p.f4.ps(F4Hub::now(sys))
}

impl Sgp30 {
    /// The supply was gone: idle, without humidity compensation, no
    /// transfer under way.
    pub fn power_cut(&mut self) {
        self.started_ps = None;
        self.cmd.clear();
        self.out.clear();
        self.pos = 0;
        self.busy_until_ps = 0;
        self.humidity = 0;
    }
    pub fn new() -> Self {
        Sgp30 {
            silent: false,
            corrupt_crc: false,
            serial: [1, 2, 3],
            features: 0x0020,
            eco2_ppm: WARMUP_ECO2_PPM,
            tvoc_ppb: WARMUP_TVOC_PPB,
            raw: Vec::new(),
            warmup_ms: 15_000,
            started_ps: None,
            cmd: vec![],
            out: vec![],
            pos: 0,
            busy_until_ps: 0,
            measurements: 0,
            compensations: 0,
            humidity: 0,
            nacks: 0,
            crc_errors: 0,
            unknown_commands: 0,
        }
    }
    /// The start command was received.
    pub fn started(&self) -> bool {
        self.started_ps.is_some()
    }
    /// The air quality answers are still the warm-up's at `now_ps`.
    pub fn warming_up(&self, now_ps: u64) -> bool {
        self.warmup_ms > 0 && self.started_ps.is_none_or(|t| now_ps < t + self.warmup_ms * 1_000_000_000)
    }

    fn command(&mut self, now: u64) {
        let cmd = std::mem::take(&mut self.cmd);
        let (us, mut out) = match cmd[..] {
            [] => return,
            [0x36, 0x82] => (500, words(&self.serial)),
            // INFERRED: not checked against a part.
            [0x20, 0x2F] => (1_000, words(&[self.features])),
            [0x20, 0x03] => {
                self.started_ps = Some(now);
                (10_000, vec![])
            }
            [0x20, 0x08] => {
                let pair = if self.warming_up(now) {
                    [WARMUP_ECO2_PPM, WARMUP_TVOC_PPB]
                } else {
                    [self.eco2_ppm, self.tvoc_ppb]
                };
                (12_000, words(&pair))
            }
            [0x20, 0x50] => {
                let at = self.measurements as usize % self.raw.len().max(1);
                let r = self.raw.get(at).copied().unwrap_or_default();
                self.measurements += 1;
                (25_000, words(&[r.hydrogen, r.ethanol]))
            }
            [0x20, 0x61, a, b, c] => {
                if crc8(&[a, b]) == c {
                    self.compensations += 1;
                    self.humidity = u16::from_be_bytes([a, b]);
                } else {
                    self.crc_errors += 1;
                }
                (10_000, vec![])
            }
            _ => {
                self.unknown_commands += 1;
                return;
            }
        };
        if self.corrupt_crc {
            out.iter_mut().skip(2).step_by(3).for_each(|c| *c ^= 0xFF);
        }
        self.busy_until_ps = now + us * 1_000_000;
        self.out = out;
        self.pos = 0;
    }
}

impl Default for Sgp30 {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Sgp30 {
    fn start(&mut self, sys: &System, read: bool) -> bool {
        let now = now_ps(sys);
        self.command(now);
        if self.silent || now < self.busy_until_ps || (read && self.out.is_empty()) {
            self.nacks += 1;
            return false;
        }
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        self.cmd.push(byte);
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        let b = self.out.get(self.pos).copied().unwrap_or(0xFF);
        self.pos += 1;
        b
    }
    fn stop(&mut self, sys: &System) {
        self.command(now_ps(sys));
        if self.pos > 0 {
            self.out.clear();
            self.pos = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The words a command answers at `now`, each with its CRC checked.
    fn ask(s: &mut Sgp30, now: u64, cmd: [u8; 2]) -> Vec<u16> {
        s.cmd = cmd.to_vec();
        s.command(now);
        s.out.chunks(3).map(|w| {
            assert_eq!(crc8(&w[..2]), w[2]);
            u16::from_be_bytes([w[0], w[1]])
        }).collect()
    }

    #[test]
    fn raw_signals_cycle_and_humidity_needs_its_crc() {
        let mut s = Sgp30::new();
        assert_eq!(ask(&mut s, 0, [0x20, 0x50]), [0, 0]);
        s.measurements = 0;
        s.raw = (0..3).map(|i| RawSignals { hydrogen: 10 + i, ethanol: 20 + i }).collect();
        let got: Vec<Vec<u16>> = (0..4).map(|_| ask(&mut s, 0, [0x20, 0x50])).collect();
        assert_eq!(got, [[10, 20], [11, 21], [12, 22], [10, 20]]);
        assert_eq!(s.busy_until_ps, 25_000_000_000);
        s.cmd = vec![0x20, 0x61, 0x09, 0x80, 0x00];
        s.command(0);
        s.cmd = vec![0x20, 0x61, 0x09, 0x80, crc8(&[0x09, 0x80])];
        s.command(0);
        assert_eq!((s.crc_errors, s.compensations, s.humidity), (1, 1, 0x0980));
    }

    #[test]
    fn the_air_quality_is_the_consumers_after_the_warm_up() {
        const S: u64 = 1_000_000_000_000;
        let mut s = Sgp30::new();
        (s.eco2_ppm, s.tvoc_ppb) = (900, 125);
        assert_eq!(ask(&mut s, S, [0x20, 0x08]), [400, 0], "not started");
        ask(&mut s, 2 * S, [0x20, 0x03]);
        assert_eq!(ask(&mut s, 17 * S - 1, [0x20, 0x08]), [400, 0]);
        assert_eq!(ask(&mut s, 17 * S, [0x20, 0x08]), [900, 125]);
        s.power_cut();
        assert!(!s.started() && s.warming_up(30 * S));
        s.warmup_ms = 0;
        assert_eq!(ask(&mut s, 30 * S, [0x20, 0x08]), [900, 125]);
    }

    #[test]
    fn the_serial_number_is_the_consumers() {
        let mut s = Sgp30::new();
        assert_eq!(ask(&mut s, 0, [0x36, 0x82]), [1, 2, 3]);
        s.serial = [0x0123, 0x4567, 0x89AB];
        assert_eq!(ask(&mut s, 0, [0x36, 0x82]), [0x0123, 0x4567, 0x89AB]);
    }

    #[test]
    fn a_crc_fault_spoils_every_word() {
        let mut s = Sgp30::new();
        s.corrupt_crc = true;
        s.cmd = vec![0x20, 0x50];
        s.command(0);
        assert_eq!(s.out.len(), 6);
        assert!(s.out.chunks(3).all(|w| crc8(&w[..2]) == w[2] ^ 0xFF));
    }
}
