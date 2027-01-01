//! SHT3x temperature/humidity sensor (I2C 0x44), after the Sensirion
//! datasheet as far as a host uses it:
//! - periodic mode (0x20xx..0x27xx: 0.5, 1, 2, 4, 10 measurements per
//!   second), single shot without clock stretching (0x24xx), fetch
//!   (0xE000), break (0x3093), soft reset (0x30A2), status (0xF32D) and
//!   clear status (0x3041);
//! - a result exists only once a measurement has completed (tMEAS after
//!   the start, then once per period); reading with no new result is
//!   NACKed in the address phase, as the datasheet says;
//! - 6-byte frames: T and RH, each big-endian with a CRC-8 (poly 0x31,
//!   init 0xFF).
//!
//! Scriptable: temperature (0.1 degC) and humidity (0.1 %RH), and faults:
//! `corrupt_crc` (both CRCs inverted), `silent` (the device NACKs
//! everything, as if absent), `lose_mode` (periodic mode lost, as after a
//! supply glitch). The consumer gives the bus address when it attaches
//! the sensor, and what it measures; until then 25.0 degC and 50.0 %RH.

use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;

const PS_PER_MS: u64 = 1_000_000_000;

pub struct Sht3x {
    pub temp_deci_c: i32,
    pub rh_permille: u32,
    pub corrupt_crc: bool,
    pub silent: bool,
    /// Measurement time (high repeatability 15 ms, medium 6 ms).
    pub t_meas_us: u64,
    /// Periodic measurement period (None: single-shot mode).
    period_ps: Option<u64>,
    periodic_start_ps: u64,
    /// Results completed so far and fetched so far.
    fetched: u64,
    single_shot_ready_ps: Option<u64>,
    cmd: Vec<u8>,
    out: Vec<u8>,
    pos: usize,
    status: u16,
    // Observations.
    pub start_commands: u64,
    pub fetches: u64,
    pub frames_read: u64,
    pub nacked_reads: u64,
    pub unknown_commands: u64,
}

fn now_ps(sys: &System) -> u64 {
    sys.p.f4.ps(F4Hub::now(sys))
}

pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0xFFu8;
    for &v in data {
        crc ^= v;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x31 } else { crc << 1 };
        }
    }
    crc
}

fn encode(value: i64, scale: i64) -> u16 {
    if value <= 0 {
        0
    } else {
        ((value * 65535 + scale - 1) / scale).min(65534) as u16
    }
}

impl Sht3x {
    pub fn new() -> Self {
        Sht3x {
            temp_deci_c: 250,
            rh_permille: 500,
            corrupt_crc: false,
            silent: false,
            t_meas_us: 6000,
            period_ps: None,
            periodic_start_ps: 0,
            fetched: 0,
            single_shot_ready_ps: None,
            cmd: vec![],
            out: vec![],
            pos: 0,
            status: 0x8010, // alert pending, system reset detected
            start_commands: 0,
            fetches: 0,
            frames_read: 0,
            nacked_reads: 0,
            unknown_commands: 0,
        }
    }
    pub fn periodic(&self) -> bool {
        self.period_ps.is_some()
    }
    /// Leave periodic mode (as after a supply glitch).
    pub fn lose_mode(&mut self) {
        self.period_ps = None;
    }

    /// The supply was gone: single-shot mode, nothing measured, no
    /// transfer under way. The values and the injected faults stay.
    pub fn power_cut(&mut self) {
        self.period_ps = None;
        self.single_shot_ready_ps = None;
        self.fetched = 0;
        self.cmd.clear();
        self.out.clear();
        self.pos = 0;
        self.status = 0x8010;
    }

    fn completed(&self, now: u64) -> u64 {
        match self.period_ps {
            Some(p) => {
                let first = self.periodic_start_ps + self.t_meas_us * 1_000_000;
                if now < first { 0 } else { 1 + (now - first) / p }
            }
            None => 0,
        }
    }

    fn frame(&self) -> Vec<u8> {
        let t = encode(self.temp_deci_c as i64 + 450, 1750);
        let rh = encode(self.rh_permille as i64, 1000);
        let mut f = vec![(t >> 8) as u8, t as u8, 0, (rh >> 8) as u8, rh as u8, 0];
        f[2] = crc8(&f[0..2]);
        f[5] = crc8(&f[3..5]);
        if self.corrupt_crc {
            f[2] ^= 0xFF;
            f[5] ^= 0xFF;
        }
        f
    }

    fn command(&mut self, now: u64) {
        let cmd = std::mem::take(&mut self.cmd);
        for c in cmd.chunks(2) {
            let [hi, lo] = c else {
                self.unknown_commands += 1;
                continue;
            };
            let mps = match hi {
                0x20 => Some(2000),
                0x21 => Some(1000),
                0x22 => Some(500),
                0x23 => Some(250),
                0x27 => Some(100),
                _ => None,
            };
            match (hi, lo) {
                (_, _) if mps.is_some() => {
                    self.period_ps = Some(mps.unwrap() * PS_PER_MS);
                    self.periodic_start_ps = now;
                    self.fetched = 0;
                    self.start_commands += 1;
                }
                (0xE0, 0x00) => self.fetches += 1,
                (0x24, _) | (0x2C, _) if self.period_ps.is_none() => {
                    self.single_shot_ready_ps = Some(now + self.t_meas_us * 1_000_000);
                }
                (0x30, 0x93) => self.period_ps = None,
                (0x30, 0xA2) => {
                    self.period_ps = None;
                    self.status |= 0x0010;
                }
                (0x30, 0x41) => self.status &= !0x8C13,
                (0xF3, 0x2D) => {
                    let s = [(self.status >> 8) as u8, self.status as u8];
                    self.out = vec![s[0], s[1], crc8(&s)];
                    self.pos = 0;
                }
                _ => self.unknown_commands += 1,
            }
        }
    }
}

impl Default for Sht3x {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Sht3x {
    fn start(&mut self, sys: &System, read: bool) -> bool {
        if self.silent {
            self.cmd.clear();
            return false;
        }
        let now = now_ps(sys);
        self.command(now);
        if !read {
            return true;
        }
        if !self.out.is_empty() && self.pos == 0 && self.out.len() == 3 {
            // Status register answer.
            return true;
        }
        // A new result: periodic (completed and not yet fetched) or a
        // finished single shot.
        let ready_periodic = self.completed(now) > self.fetched;
        let ready_single = self.single_shot_ready_ps.is_some_and(|t| now >= t);
        if !(ready_periodic || ready_single) {
            self.nacked_reads += 1;
            return false;
        }
        if ready_periodic {
            self.fetched = self.completed(now);
        } else {
            self.single_shot_ready_ps = None;
        }
        self.out = self.frame();
        self.pos = 0;
        self.frames_read += 1;
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        if self.silent {
            return false;
        }
        self.cmd.push(byte);
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        let b = self.out.get(self.pos).copied().unwrap_or(0xFF);
        self.pos += 1;
        if self.pos >= self.out.len() {
            self.out.clear();
            self.pos = 0;
        }
        b
    }
    fn stop(&mut self, sys: &System) {
        if !self.silent {
            let now = now_ps(sys);
            self.command(now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::chip::STM32F412RE;
    use cortexsim_core::mcu::Mcu;

    fn cmd(s: &mut Sht3x, sys: &System, c: [u8; 2]) {
        assert!(s.start(sys, false));
        s.write(sys, c[0]);
        s.write(sys, c[1]);
        s.stop(sys);
    }
    fn fetch(s: &mut Sht3x, sys: &System) -> Option<Vec<u8>> {
        cmd(s, sys, [0xE0, 0x00]);
        if !s.start(sys, true) {
            return None;
        }
        let v = (0..6).map(|_| s.read(sys)).collect();
        s.stop(sys);
        Some(v)
    }
    fn ms(m: &Mcu, ms: u64) {
        m.sys.advance_instruction_count(ms * 16_000);
    }

    #[test]
    fn crc_of_the_datasheet_example() {
        assert_eq!(crc8(&[0xBE, 0xEF]), 0x92);
    }

    #[test]
    fn periodic_results_once_per_period_with_nack_in_between() {
        let m = Mcu::new(&STM32F412RE);
        let mut s = Sht3x::new();
        (s.temp_deci_c, s.rh_permille) = (215, 400);
        cmd(&mut s, &m.sys, [0x21, 0x26]);
        assert!(fetch(&mut s, &m.sys).is_none(), "no result before tMEAS");
        ms(&m, 7);
        let f = fetch(&mut s, &m.sys).unwrap();
        assert_eq!(f[2], crc8(&f[0..2]));
        assert_eq!(f[5], crc8(&f[3..5]));
        // 21.5 degC: raw = (21.5 + 45) / 175 * 65535.
        let t = (f[0] as u32) << 8 | f[1] as u32;
        assert!((t as i64 - 24903).abs() <= 1, "{t}");
        assert!(fetch(&mut s, &m.sys).is_none(), "same period: NACK");
        assert_eq!(s.nacked_reads, 2);
        ms(&m, 1000);
        assert!(fetch(&mut s, &m.sys).is_some());
    }

    #[test]
    fn faults() {
        let m = Mcu::new(&STM32F412RE);
        let mut s = Sht3x::new();
        cmd(&mut s, &m.sys, [0x21, 0x26]);
        ms(&m, 10);
        s.corrupt_crc = true;
        let f = fetch(&mut s, &m.sys).unwrap();
        assert_ne!(f[2], crc8(&f[0..2]));
        s.silent = true;
        assert!(!s.start(&m.sys, false));
        s.silent = false;
        s.lose_mode();
        ms(&m, 2000);
        assert!(fetch(&mut s, &m.sys).is_none(), "no periodic results after losing the mode");
    }
}
