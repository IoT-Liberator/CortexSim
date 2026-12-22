//! SGP30-type gas sensor (I2C 0x58): two-byte commands, answers in words
//! with a CRC-8 each. Modelled: serial number (0x3682), feature set
//! (0x202F), start (0x2003), air quality (0x2008), raw signals (0x2050),
//! absolute humidity (0x2061, CRC checked). While a
//! command runs, or with nothing to read, the device NACKs its address;
//! the run times are the maxima as recalled from the Sensirion datasheet
//! (not re-read for this model).
//!
//! The part on the board is not identified. The raw signals follow the
//! firmware repository's Renode model: a constant hydrogen word and an
//! ethanol word that falls by 100 per measurement and starts over after 12.

use super::sht3x::crc8;
use super::sht4x::words;
use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;

pub struct Sgp30 {
    pub silent: bool,
    /// Feature set word (product version 0x20: takes humidity commands).
    pub features: u16,
    pub hydrogen: u16,
    pub ethanol: u16,
    started: bool,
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
        self.started = false;
        self.cmd.clear();
        self.out.clear();
        self.pos = 0;
        self.busy_until_ps = 0;
        self.humidity = 0;
    }
    pub fn new() -> Self {
        Sgp30 {
            silent: false,
            features: 0x0020,
            hydrogen: 12345,
            ethanol: 19500,
            started: false,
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
        self.started
    }

    fn command(&mut self, now: u64) {
        let cmd = std::mem::take(&mut self.cmd);
        let (us, out) = match cmd[..] {
            [] => return,
            [0x36, 0x82] => (500, words(&[1, 2, 3])),
            // INFERRED: a stock image reads it 2 ms after the command.
            [0x20, 0x2F] => (1_000, words(&[self.features])),
            [0x20, 0x03] => {
                self.started = true;
                (10_000, vec![])
            }
            // Fixed answers of the first 15 s: 400 ppm, 0 ppb.
            [0x20, 0x08] => (12_000, words(&[400, 0])),
            [0x20, 0x50] => {
                let e = self.ethanol.saturating_sub(100 * (self.measurements % 12) as u16);
                self.measurements += 1;
                (25_000, words(&[self.hydrogen, e]))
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

    #[test]
    fn raw_signals_cycle_and_humidity_needs_its_crc() {
        let mut s = Sgp30::new();
        let mut ethanol = vec![];
        for _ in 0..13 {
            s.cmd = vec![0x20, 0x50];
            s.command(0);
            ethanol.push(u16::from_be_bytes([s.out[3], s.out[4]]));
        }
        assert_eq!((ethanol[0], ethanol[1], ethanol[11], ethanol[12]), (19500, 19400, 18400, 19500));
        assert_eq!(s.busy_until_ps, 25_000_000_000);
        s.cmd = vec![0x20, 0x61, 0x09, 0x80, 0x00];
        s.command(0);
        s.cmd = vec![0x20, 0x61, 0x09, 0x80, crc8(&[0x09, 0x80])];
        s.command(0);
        assert_eq!((s.crc_errors, s.compensations, s.humidity), (1, 1, 0x0980));
    }
}
